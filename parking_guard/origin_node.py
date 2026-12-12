#!/usr/bin/env python3
"""
origin_node — 출발점 기준 좌표계(aisle)를 만든다

  /parking/set_origin (std_msgs/Empty)  지금 로봇 위치·방향 = 출발점 A (0,0), x = 로봇 정면
  /parking/origin_correction (geometry_msgs/Pose2D)  방향 보정 노드가 보내는 작은 보정 (x, y, theta)
  TF: odom_frame -> aisle (정적, 다시 설정하면 바뀜)

맵 없이 돌기 때문에 위치는 다리 오도메트리(odom)에 의존한다. 출발점에서 다시 설정하면 오차가 지워진다.
설정값은 ~/parking_guard_logs/origin.yaml 에 저장해서 노드를 다시 켜도 유지한다.
"""
import math
import os

import rclpy
import yaml
from geometry_msgs.msg import Pose2D, TransformStamped
from rclpy.node import Node
from std_msgs.msg import Empty, String
import tf2_ros


def yaw_from_q(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class OriginNode(Node):
    def __init__(self):
        super().__init__("origin_node")
        P = self.declare_parameter
        P("odom_frame", "odom"); P("base_frame", "base_link"); P("aisle_frame", "aisle")
        P("auto_set", True)     # 처음 TF 가 들어오면 그 자리를 출발점으로 (시작 버튼으로 다시 설정 가능)
        P("state_file", os.path.expanduser("~/parking_guard_logs/origin.yaml"))
        g = lambda n: self.get_parameter(n).value
        self.odom, self.base, self.aisle = g("odom_frame"), g("base_frame"), g("aisle_frame")
        self.file = g("state_file"); os.makedirs(os.path.dirname(self.file), exist_ok=True)
        self.buf = tf2_ros.Buffer(); self.lis = tf2_ros.TransformListener(self.buf, self)
        self.stb = tf2_ros.StaticTransformBroadcaster(self)
        self.o = None
        if os.path.exists(self.file):
            try:
                self.o = yaml.safe_load(open(self.file)) or None
            except Exception:
                self.o = None
        self.pub_state = self.create_publisher(String, "/parking/origin_state", 10)
        self.create_subscription(Empty, "/parking/set_origin", lambda m: self.set_here(), 10)
        self.create_subscription(Pose2D, "/parking/origin_correction", self.correct, 10)
        self.create_timer(0.5, self.tick)
        if self.o:
            self.publish()
            self.get_logger().info(f"저장된 출발점 불러옴: {self.o}")

    def tick(self):
        if self.o is None and self.get_parameter("auto_set").value:
            self.set_here()

    def set_here(self):
        try:
            t = self.buf.lookup_transform(self.odom, self.base, rclpy.time.Time())
        except Exception as e:
            self.get_logger().warn(f"출발점 설정 못 함 (TF {self.odom}<-{self.base} 없음): {e}", throttle_duration_sec=5.0)
            return
        tr = t.transform.translation
        self.o = {"x": tr.x, "y": tr.y, "yaw": yaw_from_q(t.transform.rotation)}
        self.save(); self.publish()
        self.get_logger().info(f"출발점 설정: odom ({self.o['x']:.2f}, {self.o['y']:.2f}) 방향 {math.degrees(self.o['yaw']):.1f}°")

    def correct(self, m):
        """aisle 좌표에서 본 보정 (로봇이 실제로는 x+dx 에 있다) -> 원점을 그만큼 옮김"""
        if self.o is None:
            return
        c, s = math.cos(self.o["yaw"]), math.sin(self.o["yaw"])
        # aisle 의 점 p 는 odom 에서 O + R p. 로봇 추정을 p -> p + d 로 바꾸려면 원점을 -R d 만큼, 방향을 -dθ 만큼
        self.o["x"] -= c * m.x - s * m.y; self.o["y"] -= s * m.x + c * m.y; self.o["yaw"] -= m.theta
        self.save(); self.publish()

    def save(self):
        with open(self.file, "w") as f:
            yaml.safe_dump(self.o, f)

    def publish(self):
        t = TransformStamped(); t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.odom; t.child_frame_id = self.aisle
        t.transform.translation.x, t.transform.translation.y = float(self.o["x"]), float(self.o["y"])
        t.transform.rotation.z, t.transform.rotation.w = math.sin(self.o["yaw"] / 2), math.cos(self.o["yaw"] / 2)
        self.stb.sendTransform(t)
        import json
        self.pub_state.publish(String(data=json.dumps(self.o)))


def main():
    rclpy.init(); n = OriginNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
