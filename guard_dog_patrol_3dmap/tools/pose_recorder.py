#!/usr/bin/env python3

import argparse, signal, numpy as np, rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener
ap = argparse.ArgumentParser(); ap.add_argument("out"); ap.add_argument("--odom"); ap.add_argument("--tf", nargs=2)
a = ap.parse_args(); rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
n = rclpy.create_node("pose_recorder", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)]); R = []
if a.odom:
    def cb(m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        R.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.x, p.y, p.z, q.x, q.y, q.z, q.w))
    n.create_subscription(Odometry, a.odom, cb, QoSProfile(depth=1000, reliability=ReliabilityPolicy.BEST_EFFORT))
else:
    buf = Buffer(); TransformListener(buf, n); last = [0.0]
    def tick():
        try:
            T = buf.lookup_transform(a.tf[0], a.tf[1], rclpy.time.Time()); s = T.header.stamp.sec + T.header.stamp.nanosec * 1e-9
            if s > last[0]:
                p, q = T.transform.translation, T.transform.rotation; R.append((s, p.x, p.y, p.z, q.x, q.y, q.z, q.w)); last[0] = s
        except Exception:
            pass
    n.create_timer(0.1, tick)
stop = [False]; signal.signal(signal.SIGINT, lambda *_: stop.__setitem__(0, True)); signal.signal(signal.SIGTERM, lambda *_: stop.__setitem__(0, True))
while rclpy.ok() and not stop[0]:
    rclpy.spin_once(n, timeout_sec=0.1)
np.save(a.out, np.array(R)); print(f"기록 {len(R)}개 → {a.out}")
