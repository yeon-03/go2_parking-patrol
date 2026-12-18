#!/usr/bin/env python3
"""
vehicle_observer — 카메라로 차를 찾고, 위치(지도 좌표)·번호판·통로 여부를 매 프레임 발행

입력
  /camera/image_raw, /camera/camera_info   (go2_ros2_sdk)
  /point_cloud2 (기본, odom 프레임)         LiDAR. /pointcloud/downsampled 등으로 바꿔도 됨
  TF: map -> odom -> base_link -> ... -> front_camera
출력
  /parking/observations (std_msgs/String, JSON)
     {"stamp": 초, "observations": [{"x","y","in_aisle","zone","plate","plate_conf","valid","reason",
                                     "method":"lidar|lidar_plate|ground","n_points","car_box","plate_box","image"}, ...]}
       method: lidar=차 bbox 안 LiDAR / lidar_plate=차는 못 찾고 번호판 주변 LiDAR / ground=바닥 교차점
  /parking/debug_image (sensor_msgs/Image)   차·번호판 박스 + 통로 여부 표시 (rviz/rqt 확인용)

처리 순서 (process_hz 마다 최신 프레임 1장)
  차 찾기(YOLO) -> 번호판 찾기 + 읽기 -> 차 위치: bbox 안 LiDAR 점 중 가장 가까운 면
  (점이 모자라면 bbox 아래쪽 가운데의 바닥 교차점) -> 지도 좌표 -> 통로 구역 판정 -> 통로 안이면 증거 사진 저장
"""
import json
import os
import threading
import time

import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from std_msgs.msg import String
import tf2_ros

from .geometry import ZoneFilter, estimate_vehicle_point, front_object, grade_of, ground_point_from_bbox, passage_width, transform_points
from .ros_util import cloud_to_xyz, image_to_rgb, rgb_to_image, tf_to_T


class VehicleObserver(Node):
    def __init__(self):
        super().__init__("vehicle_observer")
        P = self.declare_parameter
        P("image_topic", "/camera/image_raw"); P("camera_info_topic", "/camera/camera_info")
        P("cloud_topic", "/point_cloud2"); P("map_frame", "map"); P("camera_frame", "")
        P("process_hz", 1.0); P("cloud_max_age", 1.5); P("max_image_age", 3.0)
        P("zones_file", ""); P("site_file", ""); P("detect_objects", True); P("evidence_dir", os.path.expanduser("~/parking_guard_logs/evidence"))
        P("car_model", "yolov8n.pt"); P("plate_model", ""); P("ocr_weights", "")
        P("min_plate_conf", 0.8); P("min_plate_w", 80)
        P("use_ground_fallback", True); P("ground_z", 0.0); P("publish_debug_image", True)
        # 남은 통로 폭 (README '통로 폭 등급')
        P("fire_pass_width", 3.0); P("car_pass_width", 2.5); P("car_width", 1.85); P("gap_slab", 1.0)
        P("obstacle_z_min", 0.15); P("obstacle_z_max", 2.0)
        g = lambda n: self.get_parameter(n).value

        self.map_frame = g("map_frame"); self.camera_frame = g("camera_frame")
        self.cloud_max_age = float(g("cloud_max_age")); self.max_image_age = float(g("max_image_age")); self._last_stamp = None; self.ground_z = float(g("ground_z"))
        self.use_ground = bool(g("use_ground_fallback")); self.evidence_dir = g("evidence_dir")
        self.gap_kw = dict(slab=float(g("gap_slab")), z_lo=float(g("obstacle_z_min")), z_hi=float(g("obstacle_z_max")),
                           ground_z=self.ground_z, car_width=float(g("car_width")))
        self.fire_pass, self.car_pass = float(g("fire_pass_width")), float(g("car_pass_width"))
        os.makedirs(self.evidence_dir, exist_ok=True)
        zf, sf = g("zones_file"), g("site_file")
        self.site = None
        if sf and os.path.exists(sf):
            # 지도 없이: 출발점 기준 site.yaml 로 통로·주차줄·기둥을 만들고 aisle 프레임에서 판정
            from .site import Site
            self.site = Site.load(sf); zones = self.site.zones(); self.map_frame = zones["frame"]
        else:
            zones = yaml.safe_load(open(zf, encoding="utf-8")) if zf and os.path.exists(zf) else {}
        self.detect_objects = bool(g("detect_objects"))
        if not zones:
            self.get_logger().warn("통로 구역(zones_file)이 없음 -> 모든 차를 '통로 밖'으로 판정. config/zones.yaml 을 채우세요")
        self.zones = ZoneFilter(zones or {})

        from .plate.plate_pipeline import PlatePipeline
        self.get_logger().info("차·번호판 모델 불러오는 중...")
        self.pp = PlatePipeline(car_model=g("car_model"), plate_model=g("plate_model") or None,
                                ocr_weights=g("ocr_weights") or None,
                                min_conf=float(g("min_plate_conf")), min_plate_w=int(g("min_plate_w")))

        self.tf_buf = tf2_ros.Buffer(); self.tf_listener = tf2_ros.TransformListener(self.tf_buf, self)
        self._img = None; self._K = None; self._cloud = None; self._lock = threading.Lock()
        # 최신 1개만 유지: 인식이 느려도 오래된 영상이 쌓여서 '지난 화면'을 처리하지 않게
        latest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        sub_grp = ReentrantCallbackGroup()            # 인식 중에도 영상/LiDAR 는 계속 받음
        self.create_subscription(Image, g("image_topic"), self._on_img, latest, callback_group=sub_grp)
        self.create_subscription(CameraInfo, g("camera_info_topic"), self._on_info, latest, callback_group=sub_grp)
        self.create_subscription(PointCloud2, g("cloud_topic"), self._on_cloud, latest, callback_group=sub_grp)
        self.pub = self.create_publisher(String, "/parking/observations", 10)
        self.dbg_pub = self.create_publisher(Image, "/parking/debug_image", 2) if g("publish_debug_image") else None
        self.create_timer(1.0 / max(0.1, float(g("process_hz"))), self._process,
                          callback_group=MutuallyExclusiveCallbackGroup())
        self.get_logger().info(f"vehicle_observer 시작 (지도 프레임 {self.map_frame}, 구역 {len(self.zones.aisles)}개)")

    # ---------- 입력 ----------
    def _on_img(self, m):
        with self._lock:
            self._img = m

    def _on_info(self, m):
        self._K = np.array(m.k, dtype=float).reshape(3, 3)
        if not self.camera_frame:
            self.camera_frame = m.header.frame_id

    def _on_cloud(self, m):
        c = (m.header.frame_id, cloud_to_xyz(m), time.time())
        with self._lock:
            self._cloud = c

    def _lookup(self, target, source):
        try:
            return tf_to_T(self.tf_buf.lookup_transform(target, source, rclpy.time.Time()))
        except Exception as e:
            self.get_logger().warn(f"TF {target}<-{source} 없음: {e}", throttle_duration_sec=5.0)
            return None

    # ---------- 처리 ----------
    def _process(self):
        with self._lock:
            img, cloud = self._img, self._cloud
        if img is None or self._K is None:
            self.get_logger().info("카메라 영상/보정값 기다리는 중", throttle_duration_sec=5.0)
            return
        cam = self.camera_frame or img.header.frame_id
        st = (img.header.stamp.sec, img.header.stamp.nanosec)
        if st == self._last_stamp:
            return                                       # 새 영상이 아직 안 옴 -> 같은 화면을 두 번 세지 않음
        age = time.time() - (st[0] + st[1] * 1e-9)
        if self.max_image_age > 0 and age > self.max_image_age:
            self.get_logger().warn(f"영상이 {age:.1f}초 전 것이라 건너뜀 (카메라 멈춤/지연, 또는 로봇·노트북 시계 차이)",
                                   throttle_duration_sec=10.0)
            return
        self._last_stamp = st
        rgb = image_to_rgb(img)
        results = self.pp.analyze(rgb, objects=self.detect_objects)
        results = self._drop_marker_plates(rgb, results)
        T_map_cam = self._lookup(self.map_frame, cam)
        pts_cam = None
        if cloud is not None and time.time() - cloud[2] <= self.cloud_max_age and len(cloud[1]):
            T_cam_cloud = self._lookup(cam, cloud[0])
            if T_cam_cloud is not None:
                pts_cam = transform_points(T_cam_cloud, cloud[1])

        stamp = time.time(); obs = []
        H, W = rgb.shape[:2]
        pts_map = transform_points(T_map_cam, pts_cam) if pts_cam is not None and T_map_cam is not None else None
        robot_xy = T_map_cam[:2, 3] if T_map_cam is not None else None
        for k, r in enumerate(results):
            p_map, method, n, face = None, "", 0, None
            no_car = r["car_class"] == "none"
            if no_car:
                # 차는 못 찾고 번호판만 찾음 (차 바로 앞이라 차 전체가 화면에 안 들어온 경우 등)
                # -> 번호판 주변(가로 3배, 세로 4배)을 차 앞/뒷면으로 보고 그 안의 LiDAR 점으로 위치를 정함
                if not r["plate_box"] or pts_cam is None or T_map_cam is None:
                    continue
                x1, y1, x2, y2 = r["plate_box"]; cx, cy, w, h = (x1 + x2) / 2, (y1 + y2) / 2, x2 - x1, y2 - y1
                r["car_box"] = [int(max(0, cx - 1.5 * w)), int(max(0, cy - 2.5 * h)),
                                int(min(W, cx + 1.5 * w)), int(min(H, cy + 1.5 * h))]
            if pts_cam is not None and T_map_cam is not None:
                p_cam, n, face = estimate_vehicle_point(pts_cam, self._K, r["car_box"], shrink=0.0 if no_car else 0.1,
                                                        return_points=True)
                if p_cam is not None:
                    p_map, method = transform_points(T_map_cam, [p_cam])[0], "lidar_plate" if no_car else "lidar"
            if p_map is None and no_car:
                continue
            if p_map is None and self.use_ground and T_map_cam is not None:
                p = ground_point_from_bbox(r["car_box"], self._K, T_map_cam, self.ground_z)
                if p is not None:
                    p_map, method = p, "ground"
            if p_map is None:
                continue
            if r.get("kind") == "object":
                # 사람·가방 등: 위치만 (사람이면 순찰이 멈춤, 차 앞 물체 판정은 LiDAR 로 따로)
                obs.append({"kind": "object", "cls": r["car_class"], "x": round(float(p_map[0]), 3),
                            "y": round(float(p_map[1]), 3), "zone_kind": self.zones.kind(float(p_map[0]), float(p_map[1]))[0],
                            "method": method, "car_box": r["car_box"]})
                continue
            in_aisle, zone = self.zones.classify(float(p_map[0]), float(p_map[1]))
            zkind, zname, zd = self.zones.kind(float(p_map[0]), float(p_map[1]))
            extra = {"kind": "vehicle", "cls": r["car_class"], "zone_kind": zkind, "img_w": W}
            small = r["car_class"] in ("motorcycle", "bicycle")
            if self.site is not None:
                from .site import vehicle_center
                cx, cy, protrude, seg = vehicle_center(self.site, float(p_map[0]), float(p_map[1]), small=small)
                extra.update(cx=round(cx, 3), cy=round(cy, 3), seg=None if seg is None else seg.i,
                             protrude_m=None if protrude is None else round(protrude, 2))
                # 판정은 '보이는 면'이 아니라 차 중심으로: 앞면이 주차선을 조금 넘어도 중심이 칸 안이면 주차된 차
                k2, n2, z2 = self.zones.kind(cx, cy)
                if k2 == "slot":
                    zkind, zname, zd, in_aisle, zone = k2, n2, z2, False, n2
                elif k2 == "aisle":
                    zkind, in_aisle, zone = "aisle", True, n2
                extra["zone_kind"] = zkind
            if zkind == "slot" and zd is not None and pts_map is not None and face is not None:
                # 주차된 차 앞(번호판 쪽)에 놓인 물체
                fo = front_object(pts_map, transform_points(T_map_cam, face), zd["front"], ground_z=self.ground_z,
                                  robot_xy=robot_xy)
                extra["front"] = fo
                extra["seg"] = zd.get("seg", extra.get("seg"))
            img_path, gap = "", None
            if in_aisle and pts_map is not None and face is not None:
                # 차 옆에 남은 통로 폭: LiDAR 로 잰 벽·기둥·다른 차 + 이 차 (README 참고)
                z = self.zones.aisle(zone)
                if z is not None:
                    gap, _, _ = passage_width(pts_map, transform_points(T_map_cam, face), p_map[:2], robot_xy,
                                              z["polygon"], **self.gap_kw)
            grade, grade_ko = grade_of(gap, self.fire_pass, self.car_pass)
            if in_aisle or extra.get("front"):            # 통로 차, 또는 앞에 물체가 있는 주차 차 → 증거 사진
                img_path = self._save_evidence(rgb, r, stamp, k)
            obs.append({"x": round(float(p_map[0]), 3), "y": round(float(p_map[1]), 3), "in_aisle": in_aisle,
                        "zone": zone, "plate": r["text"] if r["valid"] else "", "plate_conf": r["conf"],
                        "valid": r["valid"], "reason": r["reason"], "method": method, "n_points": int(n),
                        "car_box": r["car_box"], "plate_box": r["plate_box"], "image": img_path,
                        "gap_m": None if gap is None else round(float(gap), 2), "grade": grade, **extra})
        self.get_logger().info(
            f"[상태] 차/번호판 결과 {len(results)}개 -> 위치 정한 것 {len(obs)}개 | "
            f"LiDAR {'있음' if pts_cam is not None else '없음(또는 오래됨/TF없음)'} | "
            f"TF {self.map_frame}<-{cam} {'있음' if T_map_cam is not None else '없음'}", throttle_duration_sec=5.0)
        pose = None
        T_mb = self._lookup(self.map_frame, "base_link")
        if T_mb is not None:
            from .geometry import yaw_of
            pose = [round(float(T_mb[0, 3]), 3), round(float(T_mb[1, 3]), 3), round(float(yaw_of(T_mb)), 3)]
        self.pub.publish(String(data=json.dumps({"stamp": stamp, "frame": self.map_frame, "robot": pose,
                                                 "observations": obs}, ensure_ascii=False)))
        if obs:
            self.get_logger().info(" | ".join(
                f"{o.get('cls') if o['kind'] == 'object' else ('통로' if o['in_aisle'] else o.get('zone_kind') or '밖')} "
                f"({o['x']:.1f},{o['y']:.1f}) {o['method']} {o.get('plate') or o.get('reason', '')}"
                + (f" 남은폭 {o['gap_m']:.1f}m {o['grade']}" if o.get('gap_m') is not None else "")
                + (" 앞물체!" if o.get("front") else "")
                for o in obs))
        if self.dbg_pub is not None:
            self.dbg_pub.publish(rgb_to_image(self._draw(rgb, results, obs), cam, img.header.stamp))

    def _drop_marker_plates(self, rgb, results):
        """ArUco 마커 종이를 번호판으로 잘못 잡은 것 버리기 (2026-12-05 실측: 마커를 '4', '4234' 같은 번호판으로 잡아 미판독·통로 점유 오보)"""
        if not any(r.get("plate_box") for r in results):
            return results
        try:
            import cv2
            if getattr(self, "_aruco", None) is None:
                self._aruco = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), cv2.aruco.DetectorParameters())
            cs, ids, _ = self._aruco.detectMarkers(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY))
        except Exception:
            return results
        if ids is None:
            return results
        boxes = []
        for c in cs:
            q = c.reshape(-1, 2); w, h = q[:, 0].max() - q[:, 0].min(), q[:, 1].max() - q[:, 1].min()
            boxes.append((q[:, 0].min() - 0.5 * w, q[:, 1].min() - 0.5 * h, q[:, 0].max() + 0.5 * w, q[:, 1].max() + 0.7 * h))   # 종이 여백·아래 글씨까지
        out = []
        for r in results:
            pb = r.get("plate_box")
            if pb:
                cx, cy = (pb[0] + pb[2]) / 2, (pb[1] + pb[3]) / 2
                if any(b[0] <= cx <= b[2] and b[1] <= cy <= b[3] for b in boxes):
                    if r.get("car_class") == "none":
                        continue                                     # 번호판만 잡힌 것 = 마커 자체
                    r = dict(r); r.update(plate_box=None, text="", valid=False, reason="marker")
            out.append(r)
        return out

    def _save_evidence(self, rgb, r, stamp, k):
        import cv2
        x1, y1, x2, y2 = r["car_box"]; h, w = rgb.shape[:2]
        pad = int(0.15 * (x2 - x1))
        crop = rgb[max(0, y1 - pad):min(h, y2 + pad), max(0, x1 - pad):min(w, x2 + pad)]
        name = time.strftime("%Y%m%d_%H%M%S", time.localtime(stamp)) + f"_{k}_{r['text'] or r['reason']}.jpg"
        path = os.path.join(self.evidence_dir, name)
        cv2.imwrite(path, cv2.cvtColor(crop, cv2.COLOR_RGB2BGR))
        return path

    def _draw(self, rgb, results, obs):
        import cv2
        out = rgb.copy()
        boxes = {tuple(o["car_box"]): o for o in obs}
        order, cnt = {}, {}                                   # 같은 이름끼리 화면 왼쪽부터 1, 2, 3 (car 1, car 2, person 1 …)
        for r in sorted(results, key=lambda r: r["car_box"][0]):
            k = str(r.get("car_class") or "car"); cnt[k] = cnt.get(k, 0) + 1; order[id(r)] = cnt[k]
        for r in results:
            o = boxes.get(tuple(r["car_box"]))
            col = (255, 60, 60) if o and o.get("in_aisle") else (80, 200, 255)
            x1, y1, x2, y2 = r["car_box"]
            cv2.rectangle(out, (x1, y1), (x2, y2), col, 2)
            # 2026-12-18 사용자: 'slot' 만 나와서 무엇을 잡은 건지 모르겠음 → YOLO 이름 + 화면 왼쪽부터 번호 (car 1, car 2 …). 통로에 있으면 뒤에 AISLE
            what = str((o.get("cls") if o else None) or r.get("car_class") or "car")
            what = "plate" if what == "none" else what          # 차 없이 번호판 모양만 잡힌 것
            label = f"{what} {order[id(r)]}" + (" AISLE" if o and o.get("in_aisle") else "")
            if o and o.get("gap_m") is not None:
                label += f" gap {o['gap_m']:.1f}m {o['grade']}"
            cv2.putText(out, label, (x1, max(15, y1 - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)
            if r["plate_box"]:
                px1, py1, px2, py2 = r["plate_box"]
                cv2.rectangle(out, (px1, py1), (px2, py2), (0, 220, 0) if r["valid"] else (255, 0, 0), 2)
        self._draw_markers(out, rgb)
        return out

    def _draw_markers(self, out, rgb):
        """2026-12-18 사용자: 카메라 화면에 ArUco 마커 인식도 보이게 — 노란 테두리 + 'marker 11  2.9m', 화면 가운데 세로선과 마커 중심의 어긋남(정렬 상태)"""
        try:
            import cv2
            from .markers import make_detector
            if getattr(self, "_mk_det", None) is None:
                self._mk_det = make_detector()
            corners, ids, _ = self._mk_det.detectMarkers(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY))
            if ids is None:
                return
            size = float(getattr(self.site, "marker_size", 0.16) or 0.16) if self.site is not None else 0.16
            K = getattr(self, "_K", None); fx = float(K[0][0]) if K is not None else 0.0
            h, w = out.shape[:2]; col = (255, 220, 0)
            for c, i in zip(corners, ids.flatten()):
                q = c.reshape(4, 2); cx, cy = q.mean(axis=0)
                cv2.polylines(out, [q.astype(np.int32)], True, col, 3)
                side = float(np.mean(np.linalg.norm(q - np.roll(q, 1, axis=0), axis=1)))
                label = f"marker {int(i)}"
                if fx > 0 and side > 1:
                    d = fx * size / side; label += f"  {d:.1f}m  {(cx - w / 2) / fx * d:+.2f}m"      # 거리, 화면 가운데에서 옆으로 어긋난 거리 (+ 오른쪽)
                cv2.putText(out, label, (int(q[:, 0].min()), max(18, int(q[:, 1].min()) - 10)), cv2.FONT_HERSHEY_SIMPLEX, 0.7, col, 2)
                cv2.line(out, (w // 2, int(cy) - 40), (w // 2, int(cy) + 40), col, 1)             # 화면 가운데 (정렬 기준선)
                cv2.line(out, (w // 2, int(cy)), (int(cx), int(cy)), col, 1)
        except Exception as e:
            self.get_logger().warn(f"마커 표시 실패: {e!r}", throttle_duration_sec=30.0)


def main():
    rclpy.init()
    n = VehicleObserver()
    ex = MultiThreadedExecutor(num_threads=3); ex.add_node(n)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
