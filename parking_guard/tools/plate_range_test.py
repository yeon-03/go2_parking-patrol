#!/usr/bin/env python3
"""
plate_range_test — 번호판이 몇 m·몇 도에서 읽히는지 재기 (plate_approach, 비스듬히 읽기 각도 정하는 용도)

  차 앞에 로봇을 거리·각도별로 세우고 실행 (각 자리에서 seconds 동안 영상을 읽어 통계):
  ros2 run parking_guard plate_range_test --ros-args -p distance:=1.3 -p angle:=0 -p expect:=12가3456
  결과: ~/parking_guard_logs/plate_range.csv (거리, 각도, 프레임 수, 읽힘 비율, 정답 비율, 평균 확신도, 번호판 폭 px)
  권장 표: 거리 0.8 / 1.0 / 1.3 / 1.6 / 2.0 / 2.5 m × 각도 0 / 15 / 30 / 45°  (밝은 곳·어두운 곳 각각)
"""
import csv
import os
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

from ..ros_util import image_to_rgb


class PlateRange(Node):
    def __init__(self):
        super().__init__("plate_range_test")
        P = self.declare_parameter
        P("image_topic", "/camera/image_raw"); P("distance", 1.3); P("angle", 0.0); P("expect", "")
        P("seconds", 10.0); P("light", ""); P("car_model", "yolov8n.pt")
        g = lambda k: self.get_parameter(k).value
        self.g = g
        from ..plate.plate_pipeline import PlatePipeline
        self.pp = PlatePipeline(car_model=g("car_model"))
        self.img = None
        q = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(Image, g("image_topic"), lambda m: setattr(self, "img", m), q)


def main():
    rclpy.init()
    n = PlateRange(); g = n.g
    t_end, last, rows = time.time() + float(g("seconds")), None, []
    n.get_logger().info(f"{g('distance')} m / {g('angle')}° 에서 {g('seconds')}초 읽는 중...")
    while time.time() < t_end and rclpy.ok():
        rclpy.spin_once(n, timeout_sec=0.1)
        m = n.img
        if m is None or m is last:
            continue
        last = m
        res = [r for r in n.pp.analyze(image_to_rgb(m)) if r.get("plate_box")]
        if not res:
            rows.append((False, False, 0.0, 0)); continue
        r = max(res, key=lambda r: r["plate_box"][2] - r["plate_box"][0])
        rows.append((bool(r["valid"]), r["text"] == g("expect"), float(r["conf"]), int(r["plate_box"][2] - r["plate_box"][0])))
    k = len(rows)
    if not k:
        print("영상이 안 들어옴"); return
    a = np.array(rows, dtype=float)
    out = [time.strftime("%Y-%m-%d %H:%M:%S"), g("distance"), g("angle"), g("light"), k, round(a[:, 0].mean(), 2),
           round(a[:, 1].mean(), 2) if g("expect") else "", round(a[:, 2].mean(), 3), int(np.median(a[:, 3]))]
    print(f"프레임 {k}장 · 읽힘 {out[5] * 100:.0f}% · 정답 {out[6]} · 확신도 {out[7]} · 번호판 폭 {out[8]}px")
    path = os.path.expanduser("~/parking_guard_logs/plate_range.csv"); os.makedirs(os.path.dirname(path), exist_ok=True)
    new = not os.path.exists(path)
    with open(path, "a", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        if new:
            w.writerow(["시각", "거리m", "각도deg", "조명", "프레임", "읽힘비율", "정답비율", "평균확신도", "번호판폭px"])
        w.writerow(out)
    n.destroy_node(); rclpy.shutdown()
