#!/usr/bin/env python3
"""
marker_node — 카메라로 ArUco 마커를 찾아 순찰 노드에 알려줌 (위치 보정용)

입력   /camera/image_raw, /camera/camera_info, TF (camera ← base_link, aisle ← base_link)
       site.yaml 의 markers: [{id, x, y, z, yaw}], marker_size (m)
출력   /parking/marker_obs (String JSON)  [{"id","bx","by","yaw","dist","view","raw":[x,y,yaw]}]
         bx, by: 로봇 기준 마커 위치 / yaw: 마커로 본 로봇 방향 / raw: 그 순간 오도메트리 위치
       /parking/marker_debug (Image)      찾은 마커 표시 (rqt 로 확인)
patrol_node 가 받아서 patrol_logic.PatrolBrain.marker_fix 로 보정
"""
import json
import math
import threading

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
import tf2_ros

from .geometry import yaw_of
from .markers import detect, make_detector, marker_world_T, robot_pose_from_marker, view_angle
from .ros_util import image_to_rgb, rgb_to_image, tf_to_T
from .site import Site


class MarkerNode(Node):
    def __init__(self):
        super().__init__("marker_node")
        P = self.declare_parameter
        P("site_file", ""); P("image_topic", "/camera/image_raw"); P("camera_info_topic", "/camera/camera_info")
        P("aisle_frame", "aisle"); P("base_frame", "base_link"); P("rate", 5.0)
        P("max_view_deg", 60.0); P("min_side_px", 18.0); P("publish_debug", True)
        g = lambda n: self.get_parameter(n).value
        self.g = g
        self.site = Site.load(g("site_file")) if g("site_file") else None
        if self.site is None:
            from types import SimpleNamespace
            self.site = SimpleNamespace(markers={}, marker_size=float(self.declare_parameter("marker_size", 0.16).value))
        if not self.site.markers:
            self.get_logger().warn("site.yaml 에 markers 가 없음 → 마커 보정 안 함 (차·기둥 줄 보정만)")
        self.size = self.site.marker_size
        self.det = make_detector()
        self.K = self.D = None; self.cam_frame = ""; self.img = None; self.last = None
        self.lock = threading.Lock()
        self.tf = tf2_ros.Buffer(); self.tl = tf2_ros.TransformListener(self.tf, self)
        q = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(Image, g("image_topic"), self._on_img, q)
        self.create_subscription(CameraInfo, g("camera_info_topic"), self._on_info, q)
        self.pub = self.create_publisher(String, "/parking/marker_obs", 10)
        # 위치를 모르는 마커도 '로봇 기준 어디 있는지'는 내보냄 → walk_test 가 줄자 대신 씀
        self.raw_pub = self.create_publisher(String, "/parking/marker_raw", 10)
        self.dbg = self.create_publisher(Image, "/parking/marker_debug", 2) if g("publish_debug") else None
        self.create_timer(1.0 / float(g("rate")), self._process)
        self.get_logger().info(f"marker_node 시작 — 마커 {sorted(self.site.markers)} (한 변 {self.size * 100:.0f}cm)")

    def _on_img(self, m):
        with self.lock:
            self.img = m

    def _on_info(self, m):
        self.K = np.array(m.k, float).reshape(3, 3); self.D = np.array(m.d, float) if len(m.d) else None
        self.cam_frame = self.cam_frame or m.header.frame_id

    def _T(self, target, source):
        try:
            return tf_to_T(self.tf.lookup_transform(target, source, rclpy.time.Time()))
        except Exception:
            return None

    def _process(self):
        with self.lock:
            m = self.img
        if m is None or m is self.last or self.K is None:
            return
        self.last = m
        cam = self.cam_frame or m.header.frame_id
        T_cam_base = self._T(cam, self.g("base_frame"))
        T_ab = self._T(self.g("aisle_frame"), self.g("base_frame"))
        if T_cam_base is None:
            self.get_logger().warn("TF 없음 (카메라)", throttle_duration_sec=5.0)
            return
        raw = [float(T_ab[0, 3]), float(T_ab[1, 3]), float(yaw_of(T_ab))] if T_ab is not None else None
        rgb = image_to_rgb(m)
        out, rawl = [], []
        found = detect(rgb, self.K, self.D, self.size, self.det)
        T_base_cam = np.linalg.inv(T_cam_base)
        for mid, T_cm, dist, side in found:
            T_bm = T_base_cam @ T_cm
            rawl.append({"id": mid, "bx": round(float(T_bm[0, 3]), 3), "by": round(float(T_bm[1, 3]), 3),
                         "nyaw": round(math.atan2(T_bm[1, 2], T_bm[0, 2]), 4),   # 마커 면 방향 (로봇 기준)
                         "dist": round(dist, 2), "view": round(view_angle(T_cm), 1), "side_px": round(side, 1)})
        if rawl:
            self.raw_pub.publish(String(data=json.dumps(rawl)))
        if raw is None:
            return
        for mid, T_cm, dist, side in found:
            mk = self.site.markers.get(mid)
            view = view_angle(T_cm)
            if mk is None or view > float(self.g("max_view_deg")) or side < float(self.g("min_side_px")):
                continue
            p_base = (np.linalg.inv(T_cam_base) @ T_cm[:, 3])[:2]
            _, _, yaw_m = robot_pose_from_marker(marker_world_T(mk), T_cm, T_cam_base)
            out.append({"id": mid, "bx": round(float(p_base[0]), 3), "by": round(float(p_base[1]), 3),
                        "yaw": round(yaw_m, 4), "dist": round(dist, 2), "view": round(view, 1), "raw": raw})
        if out:
            self.pub.publish(String(data=json.dumps(out)))
        if self.dbg is not None and out:
            import cv2
            img = rgb.copy()
            for o in out:
                cv2.putText(img, f"ID {o['id']}  {o['dist']:.1f}m  {o['view']:.0f}deg", (20, 40 + 30 * out.index(o)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 220, 0), 2)
            self.dbg.publish(rgb_to_image(img, cam, m.header.stamp))


def main():
    rclpy.init()
    n = MarkerNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
