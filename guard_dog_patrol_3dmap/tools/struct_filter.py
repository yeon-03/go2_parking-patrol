#!/usr/bin/env python3

import argparse, numpy as np, rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformListener
from scipy.spatial.transform import Rotation as Rot
from scipy.spatial import cKDTree
ap = argparse.ArgumentParser(); ap.add_argument("--parent", default="odom"); ap.add_argument("--junk", action="store_true"); ap.add_argument("--live", action="store_true", help="실시간(로봇) — sim time 안 씀"); ap.add_argument("--min-range", type=float, default=0.0, help="라이다에서 이 거리 안 점 버림 (로봇 자기 다리, 실측 0.65)")
ap.add_argument("--zoff", type=float, default=0.0, help="부모 프레임 z=0 이 바닥보다 얼마나 위인지 (pl_odom 은 0.31)"); ap.add_argument("--hmin", type=float, default=0.15); ap.add_argument("--hmax", type=float, default=2.3)
a = ap.parse_args(); rclpy.init()
n = rclpy.create_node("struct_filter", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=not a.live)])
buf = Buffer(); TFL = TransformListener(buf, n, spin_thread=True); pub = n.create_publisher(PointCloud2, "/utlidar/cloud_struct", qos_profile_sensor_data)
DT = np.dtype({"names": ["x", "y", "z", "intensity"], "formats": ["<f4"] * 4, "offsets": [0, 4, 8, 16], "itemsize": 32})
cnt = [0, 0, 0]
def cb(m):
    try:
        T = buf.lookup_transform(a.parent, m.header.frame_id, m.header.stamp, timeout=rclpy.duration.Duration(seconds=0.0 if a.live else 0.2))
    except Exception:
        if not a.live:
            return
        try:
            T = buf.lookup_transform(a.parent, m.header.frame_id, rclpy.time.Time())
        except Exception:
            return
    q = T.transform.rotation; R = Rot.from_quat([q.x, q.y, q.z, q.w]); yaw = R.as_euler("ZYX")[0]
    Rl = Rot.from_euler("z", -yaw) * R
    arr = np.frombuffer(m.data, DT, count=m.width * m.height); P = np.stack([arr["x"], arr["y"], arr["z"]], 1).astype(float)
    h = Rl.apply(P)[:, 2] + T.transform.translation.z + a.zoff
    keep = (h > a.hmin) & (h < a.hmax) & (np.linalg.norm(P, axis=1) > a.min_range); cnt[0] += len(P)
    if a.junk and keep.any():
        keep &= arr["intensity"] > 35
        idx = np.where(keep)[0]
        if len(idx) > 3:
            tr = cKDTree(P[idx]); k = np.array([len(x) for x in tr.query_ball_point(P[idx], 0.25)])
            keep[idx[k < 3]] = False
    cnt[1] += keep.sum()
    out = PointCloud2(); out.header = m.header; out.height = 1; out.width = int(keep.sum()); out.fields = m.fields
    out.is_bigendian = m.is_bigendian; out.point_step = m.point_step; out.row_step = out.point_step * out.width; out.is_dense = True
    out.data = np.frombuffer(m.data, np.uint8).reshape(-1, m.point_step)[keep].tobytes(); pub.publish(out)
n.create_subscription(PointCloud2, "/utlidar/cloud", cb, qos_profile_sensor_data)
try:
    rclpy.spin(n)
except Exception:
    pass
