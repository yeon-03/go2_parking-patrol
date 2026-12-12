#!/usr/bin/env python3
"""
odom_drift_test — 다리 오도메트리가 10m 걸으면 얼마나 틀리는지 재기 (지도 없이 도는 방식이 되는지 판단)

방법
  1) 로봇을 바닥 테이프 출발선에 놓고 실행:  ros2 run parking_guard odom_drift_test
  2) Enter → 출발점 기록. 리모컨(또는 cmd_vel)으로 똑바로 10m 걷게 함
  3) 멈추면 Enter → 오도메트리가 생각하는 이동거리·옆으로 밀림·방향 변화가 나옴
  4) 줄자로 잰 실제 앞 거리, 옆 밀림(왼쪽 +, cm)을 입력 → ~/parking_guard_logs/odom_drift.csv 에 저장
  5) 3번 이상 반복. 같은 길을 되돌아오는 것도 같이 재기 (출발점 복귀 오차)
판단 기준 (대략): 10m 에 거리 오차 3% 이하, 방향 3° 이하면 한 바퀴(약 50m) 돌고 출발점 재설정으로 충분
"""
import csv
import math
import os
import threading
import time

import rclpy
from rclpy.node import Node
import tf2_ros


class DriftTest(Node):
    def __init__(self):
        super().__init__("odom_drift_test")
        self.declare_parameter("odom_frame", "odom"); self.declare_parameter("base_frame", "base_link")
        self.buf = tf2_ros.Buffer(); self.l = tf2_ros.TransformListener(self.buf, self)

    def pose(self):
        t = self.buf.lookup_transform(self.get_parameter("odom_frame").value, self.get_parameter("base_frame").value,
                                      rclpy.time.Time())
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw


def ask(msg, default=None):
    v = input(msg).strip()
    return float(v) if v else default


def main():
    rclpy.init()
    n = DriftTest()
    threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()
    path = os.path.expanduser("~/parking_guard_logs/odom_drift.csv"); os.makedirs(os.path.dirname(path), exist_ok=True)
    k = 1
    try:
        while True:
            input(f"\n[{k}번째] 로봇을 출발선에 놓고 Enter (끝내려면 Ctrl+C) ")
            try:
                p0 = n.pose()
            except Exception as e:
                print("TF 없음:", e); continue
            input("걷게 한 뒤 멈추면 Enter ")
            p1 = n.pose()
            dx, dy = p1[0] - p0[0], p1[1] - p0[1]
            c, s = math.cos(p0[2]), math.sin(p0[2])
            fwd, side = c * dx + s * dy, -s * dx + c * dy
            dyaw = math.degrees((p1[2] - p0[2] + math.pi) % (2 * math.pi) - math.pi)
            print(f"오도메트리: 앞 {fwd:.3f} m, 옆 {side * 100:+.1f} cm, 방향 {dyaw:+.1f}°")
            real = ask("줄자로 잰 실제 앞 거리 (m, 엔터=건너뜀): ")
            real_side = ask("실제 옆 밀림 (cm, 왼쪽 +, 엔터=0): ", 0.0)
            row = [time.strftime("%Y-%m-%d %H:%M:%S"), k, round(fwd, 3), round(side, 3), round(dyaw, 2), real, real_side]
            if real:
                err = (fwd - real) / real * 100
                print(f"→ 거리 오차 {err:+.1f}%  옆 오차 {(side * 100 - real_side):+.1f} cm  "
                      f"(1m 당 방향 {dyaw / max(real, 0.1):+.2f}°)")
                row.append(round(err, 2))
            new = not os.path.exists(path)
            with open(path, "a", newline="", encoding="utf-8-sig") as f:
                w = csv.writer(f)
                if new:
                    w.writerow(["시각", "회", "odom앞m", "odom옆m", "odom방향deg", "실제앞m", "실제옆cm", "거리오차%"])
                w.writerow(row)
            print("저장:", path); k += 1
    except (KeyboardInterrupt, EOFError):
        pass
    rclpy.shutdown()
