#!/usr/bin/env python3
"""
sim_node — 로봇 없이 전체 흐름 시험용 가짜 주차장 (sim_world 를 ROS 로 감쌈)

  /cmd_vel 받아 움직임 → TF odom->base_link, /point_cloud2 (odom 프레임), /parking/observations (vehicle_observer 대신)
  site.yaml 기준으로 차 11대 + ①-5 차 앞 상자 + ③ 통로 불법주차 차 1대를 놓음 (파라미터로 끌 수 있음)

고장 넣기: /sim/fail (String)
  "cloud_off 5"   LiDAR 5초 끊김         "pose_off 3"   위치 TF 3초 끊김
  "misread"       다음 번호판 1번 틀리게  "person 4"     로봇 앞 1m 에 사람 4초
  "remove_box"    상자 치우기             "drift 0.01"   1m 당 0.01rad 방향 오차
"""
import json
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from rclpy.node import Node
from std_msgs.msg import String
import tf2_ros

from .patrol_logic import rot
from .ros_util import rgb_to_image, xyz_to_cloud
from .sim_world import SimWorld, rect_pts
from .site import Site

PLATES = ['12가3456', '45나7812', '231더5604', '67라1290', '58마3317', '109버2245', '33사8801', '71아6623',
          '82자4410', '154호7735', '26거9081']


def yaw_q(y):
    return 0.0, 0.0, float(np.sin(y / 2)), float(np.cos(y / 2))


class SimNode(Node):
    def __init__(self):
        super().__init__("sim_world")
        P = self.declare_parameter
        P("site_file", ""); P("rate", 20.0); P("camera_hz", 1.0)
        P("box", True); P("lane_car", True); P("seed", 0)
        g = lambda n: self.get_parameter(n).value
        self.site = Site.load(g("site_file"))
        w = self.w = SimWorld(self.site, seed=int(g("seed")))
        # site.yaml 에 있는 주차줄마다 차를 놓음 (두 번째 칸은 비워 둠)
        k = 0
        rows = [sg for sg in self.site.segments if sg.row is not None and sg.plates]
        for sg in rows:
            for i in range(len(sg.row.slots)):
                if i == 1:
                    continue
                w.add_slot_car(sg.i, i, PLATES[k % len(PLATES)], pass_ok=(k % 2 == 0)); k += 1
        if g("box") and len(w.cars) > 2:
            c = w.cars[2]; w.add_box(*(c.face + c.front * 0.5), 0.6, 0.6)
        if g("lane_car") and len(rows) >= 2:
            w.add_lane_car(rows[-1].i, rows[-1].length * 0.4, plate="38더7720")
        self.cmd = (0.0, 0.0, 0.0); self.cmd_t = 0.0
        self.fail = {}; self.misread = False
        self.tfb = tf2_ros.TransformBroadcaster(self)
        P("cmd_topic", "/go2/key_cmd_vel"); P("near_radius", 2.2)
        P("odom_yaw_rate_deg_min", 0.0); P("imu_yaw_rate_deg_min", 0.0)   # 정지 중 방향이 도는 속도 (실측 흉내)
        self.create_subscription(Twist, g("cmd_topic"), self._on_cmd, 10)
        self.near_pub = self.create_publisher(__import__("sensor_msgs.msg", fromlist=["PointCloud2"]).PointCloud2, "/go2/cloud_near", 2)
        self.create_subscription(String, "/sim/fail", self._on_fail, 10)
        self.cloud_pub = self.create_publisher(__import__("sensor_msgs.msg", fromlist=["PointCloud2"]).PointCloud2, "/point_cloud2", 2)
        self.obs_pub = self.create_publisher(String, "/parking/observations", 10)
        self.mk_pub = self.create_publisher(String, "/parking/marker_obs", 10)
        self.truth_pub = self.create_publisher(String, "/sim/truth", 10)       # 시험 확인용: 실제 위치 vs 로봇이 아는 위치
        self.create_timer(1.0, lambda: self.truth_pub.publish(String(data=json.dumps(
            {"true": self.w.true.round(3).tolist(), "odom": self.w.odom.round(3).tolist(), "min_clear": round(self.w.min_clear, 3)}))))
        self.raw_pub = self.create_publisher(String, "/parking/marker_raw", 10)

        def _mk():
            obs = self.w.marker_obs(self.site)
            if obs:
                self.mk_pub.publish(String(data=json.dumps(obs))); self.raw_pub.publish(String(data=json.dumps(obs)))
        self.create_timer(0.2, _mk)
        self.w.odom_yaw_rate = math.radians(float(g("odom_yaw_rate_deg_min"))) / 60
        self.w.imu_yaw_rate = math.radians(float(g("imu_yaw_rate_deg_min"))) / 60
        from sensor_msgs.msg import Imu
        self.imu_pub = self.create_publisher(Imu, "/go2/imu", 20)
        self.create_timer(0.02, self._imu)
        self.dt = 1.0 / float(g("rate"))
        self.create_timer(self.dt, self._tick)
        self.create_timer(0.1, self._cloud)
        self.create_timer(1.0 / float(g("camera_hz")), self._camera)
        # 점검 패널용 가짜 카메라 영상 (작은 회색 화면 10fps)
        from sensor_msgs.msg import Image
        self.img_pub = self.create_publisher(Image, "/camera/image_raw", 2)
        from sensor_msgs.msg import CompressedImage
        self.cimg_pub = self.create_publisher(CompressedImage, "/camera/image_raw/compressed", 2)   # go2_link 와 같은 이름
        self.create_timer(0.1, self._fake_image)
        self.get_logger().info("가짜 주차장 준비 (차 %d대)" % len(w.cars))

    def _fake_image(self):
        st = self.get_clock().now().to_msg()
        self.img_pub.publish(rgb_to_image(np.full((48, 64, 3), 90, np.uint8), "front_camera", st))
        from sensor_msgs.msg import CompressedImage
        c = CompressedImage(); c.header.stamp = st; c.header.frame_id = "front_camera"; c.format = "jpeg"
        c.data = bytes([0xFF, 0xD8, 0xFF, 0xD9])          # 빈 jpeg (점검용 fps 만)
        self.cimg_pub.publish(c)

    def _on_cmd(self, m):
        self.cmd = (m.linear.x, m.linear.y, m.angular.z); self.cmd_t = time.time()

    def _on_fail(self, m):
        a = m.data.split(); k = a[0]; v = float(a[1]) if len(a) > 1 else 0.0
        if k in ("cloud_off", "pose_off", "person"):
            self.fail[k] = time.time() + v
            if k == "person":
                p = self.w.true.copy(); c = p[:2] + rot(p[2]) @ np.array([1.3, 0.0])
                self.w.moving.append(lambda t, c=c, until=self.fail[k]: rect_pts(*c, 0.4, 0.4) if time.time() < until else np.zeros((0, 2)))
                self.person_at = c
        elif k == "misread":
            self.misread = True
        elif k == "remove_box":
            self.w.boxes = []
        elif k == "drift":
            self.w.drift_yaw = v
        elif k == "flaky":                       # LiDAR 가 자주 끊김: v = 끊길 확률 (0~1), 끊기면 0.3~1.8초
            self.flaky = v
        elif k == "scale":                       # 걸음 거리 오차 (0.03 = 실제로 3% 더 감)
            self.w.drift_scale = v
        elif k == "odom_spin":                   # 가만히 있어도 odom 방향이 도는 양 (°/분)
            self.w.odom_yaw_rate = math.radians(v) / 60
        elif k == "turn":                        # 실제 회전 비율 오차 (0.05 = 5% 더 돎)
            self.w.turn_scale = v
        elif k == "marker_p":                    # 마커 잡힐 확률
            self.w.marker_p = v
        self.get_logger().warn(f"고장 넣음: {m.data}")

    def _on(self, k):
        return time.time() < self.fail.get(k, 0)

    def _tick(self):
        cmd = self.cmd if time.time() - self.cmd_t < 0.5 else (0.0, 0.0, 0.0)   # 명령 끊기면 멈춤 (Go2 와 같게)
        self.w.move(cmd, self.dt)
        if self._on("pose_off"):
            return
        x, y, yaw = self.w.odom
        t = TransformStamped(); t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "odom"; t.child_frame_id = "base_link"
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = float(x), float(y), 0.3
        q = yaw_q(yaw); t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = q
        self.tfb.sendTransform(t)

    def _imu(self):
        from sensor_msgs.msg import Imu
        m = Imu(); m.header.stamp = self.get_clock().now().to_msg(); m.header.frame_id = "imu"
        y = self.w.imu_yaw
        m.orientation.z, m.orientation.w = math.sin(y / 2), math.cos(y / 2)
        self.imu_pub.publish(m)

    def _cloud(self):
        if self._on("cloud_off"):
            return
        if getattr(self, "flaky", 0) and self.w.rng.random() < self.flaky * 0.1:
            self.fail["cloud_off"] = time.time() + float(self.w.rng.uniform(0.3, 1.8)); return
        loc = self.w.lidar()
        odom = self.w.odom[:2] + loc @ rot(self.w.odom[2]).T
        g = self.w.odom[:2] + self.w.rng.uniform(-2.5, 2.5, (400, 2))          # 바닥 점 (실제 LiDAR 처럼)
        pts = np.vstack([np.c_[odom, np.full(len(odom), 0.3)], np.c_[odom, np.full(len(odom), 0.8)],
                         np.c_[g, self.w.rng.normal(0.0, 0.01, len(g))]])
        stamp = self.get_clock().now().to_msg()
        self.cloud_pub.publish(xyz_to_cloud(pts, "odom", stamp))
        r = float(self.get_parameter("near_radius").value)          # go2_link 의 /go2/cloud_near 흉내 (로봇 주변만)
        near = pts[np.hypot(pts[:, 0] - self.w.odom[0], pts[:, 1] - self.w.odom[1]) < r]
        self.near_pub.publish(xyz_to_cloud(near, "odom", stamp))

    def _camera(self):
        obs = self.w.camera()
        for o in obs:
            r = self.site.nearest_row(o["x"], o["y"])
            if o["zone_kind"] == "slot" and r is not None:
                o["seg"] = r[0].i
            else:
                o["zone_kind"] = "aisle"; o["in_aisle"] = True
            o.setdefault("in_aisle", False); o["method"] = "sim"; o["image"] = ""
            if o["zone_kind"] == "slot":
                # 차 앞 1.5m 안 상자 → vehicle_observer 의 front_object 와 같은 모양
                car = min(self.w.cars, key=lambda c: np.hypot(*(c.face - [o["x"], o["y"]])))
                for bx, by, bw, bh in self.w.boxes:
                    d = float(np.dot(np.array([bx, by]) - car.face, car.front))
                    side = abs(float(np.cross(car.front, np.array([bx, by]) - car.face)))
                    if 0 < d < 1.5 and side < 1.2:
                        o["front"] = {"x": bx, "y": by, "dist": round(d, 2), "width": bw, "n": 20}
            if self.misread and o["plate"]:
                o["plate"] = o["plate"][:-1] + "0"; self.misread = False
        if self._on("person"):
            c = self.person_at
            obs.append({"kind": "object", "cls": "person", "x": float(c[0]), "y": float(c[1]), "zone_kind": "aisle"})
        self.obs_pub.publish(String(data=json.dumps({"stamp": time.time(), "frame": "aisle",
                                                     "robot": self.w.odom.round(3).tolist(), "observations": obs},
                                                    ensure_ascii=False)))


def main():
    rclpy.init()
    n = SimNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
