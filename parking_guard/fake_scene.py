#!/usr/bin/env python3
"""
fake_scene — 로봇 없이 노드들을 시험하기 위한 가짜 카메라/LiDAR/TF

  ros2 run parking_guard fake_scene --ros-args -p image_file:=car.jpg -p distance:=4.0

발행
  /camera/image_raw, /camera/camera_info   image_file 사진을 계속 (비워 두면 빈 화면 = 차 없음)
  /point_cloud2 (base_link)                 가짜 주차장 통로 LiDAR:
       통로 양쪽 벽 (y = ±aisle_half_width), 바닥, 차 (뒷면이 x=distance, 가운데 y=car_y, 폭 1.8m)
       차 면은 사진 속 번호판 높이와 상관없이 잡히게 위아래로 길게 만듦 (가짜라서)
       car_y 를 바꾸면 남은 통로 폭이 바뀜: 폭 6m 통로에서 car_y=0 -> 2.1m(통행 불가),
       0.6 -> 2.7m(소방차 불가), 1.9 -> 4.0m(여유)
       사진은 차가 화면에 찍힐 가로 위치에 맞춰 놓음
  TF  map -> odom -> base_link -> front_camera (앞 0.3m, 높이 0.1m, 광학 프레임)
       robot_x, robot_y 파라미터로 로봇 위치를 바꿀 수 있음

실행 중 바꾸기:  ros2 param set /fake_scene image_file none      (차 치움)
               ros2 param set /fake_scene image_file car2.jpg  (다른 차)
               ros2 param set /fake_scene car_y 1.9             (차를 옆으로)
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from .ros_util import rgb_to_image, xyz_to_cloud

# 광학 프레임(z=앞, x=오른쪽, y=아래) -> base_link(x=앞, y=왼쪽, z=위) 회전 = rpy(-90°, 0, -90°)
Q_OPTICAL = (-0.5, 0.5, -0.5, 0.5)


def tfmsg(parent, child, xyz, q, stamp):
    t = TransformStamped(); t.header.frame_id = parent; t.child_frame_id = child; t.header.stamp = stamp
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (float(v) for v in xyz)
    t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = (float(v) for v in q)
    return t


class FakeScene(Node):
    def __init__(self):
        super().__init__("fake_scene")
        for n, v in (("image_file", ""), ("distance", 4.0), ("rate", 5.0), ("robot_x", 0.0), ("robot_y", 0.0),
                     ("robot_yaw", 0.0), ("width", 1280), ("height", 720), ("fx", 700.0),
                     ("car_y", 0.0), ("aisle_half_width", 3.0)):
            self.declare_parameter(n, v)
        self.img_pub = self.create_publisher(Image, "/camera/image_raw", 5)
        self.info_pub = self.create_publisher(CameraInfo, "/camera/camera_info", 5)
        self.cloud_pub = self.create_publisher(PointCloud2, "/point_cloud2", 5)
        self.tfb = TransformBroadcaster(self); self.stb = StaticTransformBroadcaster(self)
        now = self.get_clock().now().to_msg()
        self.stb.sendTransform([tfmsg("map", "odom", (0, 0, 0), (0, 0, 0, 1), now),
                                tfmsg("base_link", "front_camera", (0.3, 0, 0.1), Q_OPTICAL, now)])
        self._cache = (None, None, None)
        self.create_timer(1.0 / float(self.get_parameter("rate").value), self._tick)
        self.get_logger().info("fake_scene 시작")

    def _image(self, w, h, u_center):
        f = self.get_parameter("image_file").value
        key = (f, int(u_center))
        if self._cache[0] == key:
            return self._cache[1]
        if self._cache[2] != f:
            self.get_logger().info(f"장면 사진: {f or '없음(빈 화면)'}")
        if f and f.lower() not in ("none", "empty"):
            import cv2
            bgr = cv2.imread(f)
            if bgr is None:
                self.get_logger().error(f"사진을 못 읽음: {f}"); rgb = np.full((h, w, 3), 90, np.uint8)
            else:
                # 화면 크기에 맞춰 가운데 아래쪽에 놓기 (바닥 위 차처럼)
                rgb = np.full((h, w, 3), 90, np.uint8)
                src = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
                s = min(w * 0.6 / src.shape[1], h * 0.7 / src.shape[0])
                src = cv2.resize(src, (int(src.shape[1] * s), int(src.shape[0] * s)))
                y0 = h - src.shape[0] - int(h * 0.1)
                x0 = int(min(max(0, u_center - src.shape[1] / 2), w - src.shape[1]))
                rgb[y0:y0 + src.shape[0], x0:x0 + src.shape[1]] = src
        else:
            rgb = np.full((h, w, 3), 90, np.uint8)
        self._cache = (key, rgb, f)
        return rgb

    def _tick(self):
        g = lambda n: self.get_parameter(n).value
        w, h, fx = int(g("width")), int(g("height")), float(g("fx"))
        stamp = self.get_clock().now().to_msg()
        yaw = float(g("robot_yaw"))
        self.tfb.sendTransform(tfmsg("odom", "base_link", (float(g("robot_x")), float(g("robot_y")), 0.3),
                                     (0, 0, math.sin(yaw / 2), math.cos(yaw / 2)), stamp))
        info = CameraInfo(); info.header.frame_id = "front_camera"; info.header.stamp = stamp
        info.width, info.height = w, h
        info.k = [fx, 0.0, w / 2.0, 0.0, fx, h / 2.0, 0.0, 0.0, 1.0]
        info.p = [fx, 0.0, w / 2.0, 0.0, 0.0, fx, h / 2.0, 0.0, 0.0, 0.0, 1.0, 0.0]
        self.info_pub.publish(info)
        d, cy, hw = float(g("distance")), float(g("car_y")), float(g("aisle_half_width"))
        rx, ry = float(g("robot_x")), float(g("robot_y"))
        # 지도 좌표로 장면을 만들고 base_link 로 옮김
        xs = np.arange(0.0, 14.0, 0.1)
        walls = [np.c_[xs, np.full_like(xs, sy), np.full_like(xs, z)] for sy in (-hw, hw) for z in (0.3, 0.8, 1.3, 1.8)]
        fx_, fy_ = np.meshgrid(np.arange(0.0, 14.0, 0.5), np.arange(-hw, hw, 0.5))
        floor = np.c_[fx_.ravel(), fy_.ravel(), np.zeros(fx_.size)]
        has_car = bool(g("image_file")) and str(g("image_file")).lower() not in ("none", "empty")
        parts = walls + [floor]
        if has_car:
            ys, zs = np.meshgrid(np.arange(cy - 0.9, cy + 0.9 + 1e-9, 0.05), np.arange(-2.0, 1.5, 0.1))
            parts.append(np.c_[np.full(ys.size, d), ys.ravel(), zs.ravel()])          # 차 뒷면
            near_y = cy - 0.9 if cy > ry else cy + 0.9                                 # 로봇 쪽 옆면
            sx, sz = np.meshgrid(np.arange(d, d + 4.5, 0.1), np.arange(0.2, 1.4, 0.2))
            parts.append(np.c_[sx.ravel(), np.full(sx.size, near_y), sz.ravel()])
        pm = np.vstack(parts)
        c, s_ = math.cos(yaw), math.sin(yaw)
        R = np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1]])
        pts = (pm - np.array([rx, ry, 0.3])) @ R              # = R^T (p - t)
        # 차 뒷면 가운데가 화면 가로 어디에 찍히는지 -> 사진 위치
        cb = (np.array([d, cy, 0.6]) - np.array([rx, ry, 0.3])) @ R
        u_c = w / 2.0 - fx * (cb[1] - 0.0) / max(0.5, cb[0] - 0.3)
        self.img_pub.publish(rgb_to_image(self._image(w, h, u_c), "front_camera", stamp))
        self.cloud_pub.publish(xyz_to_cloud(pts, "base_link", stamp))


def main():
    rclpy.init()
    n = FakeScene()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
