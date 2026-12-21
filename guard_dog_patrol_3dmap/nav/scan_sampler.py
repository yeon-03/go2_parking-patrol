#!/usr/bin/env python3

import os, sys, math, time, numpy as np
os.environ.update(ROS_DOMAIN_ID="161", RMW_IMPLEMENTATION="rmw_cyclonedds_cpp", CYCLONEDDS_URI="file://" + os.path.expanduser("~/map_sim/nav/cyclone_local.xml")); os.environ.pop("ROS_LOCALHOST_ONLY", None)
import rclpy
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
OUT = sys.argv[1]; rclpy.init(); n = rclpy.create_node("scan_sampler", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
buf = Buffer(); TransformListener(buf, n, spin_thread=True); S = {"hi": None, "last": 0.0, "k": 0}
xy = lambda sc: (lambda r, a: np.stack([r * np.cos(a), r * np.sin(a)], 1))(*(lambda r, a, k: (r[k], a[k]))(np.array(sc.ranges), sc.angle_min + np.arange(len(sc.ranges)) * sc.angle_increment, np.isfinite(np.array(sc.ranges)) & (np.array(sc.ranges) < 15)))
n.create_subscription(LaserScan, "/scan_high", lambda m: S.__setitem__("hi", xy(m)), 10)
def on_scan(m):
    st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    if st - S["last"] < 20 or S["hi"] is None: return
    try: t = buf.lookup_transform("map", "base_footprint", rclpy.time.Time()); q = t.transform.rotation
    except Exception: return
    lo = xy(m); B = np.concatenate([np.c_[lo, np.zeros(len(lo))], np.c_[S["hi"], np.ones(len(S["hi"]))]])
    np.savez(f"{OUT}_{S['k']:02d}.npz", B=B, pose=[t.transform.translation.x, t.transform.translation.y, 2 * math.atan2(q.z, q.w)]); S["k"] += 1; S["last"] = st
n.create_subscription(LaserScan, "/scan", on_scan, 10); rclpy.spin(n)
