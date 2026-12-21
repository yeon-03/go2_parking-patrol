#!/usr/bin/env python3

import sys, math, numpy as np, rclpy
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, LaserScan
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from scipy.spatial.transform import Rotation as Rot
SIM = "--sim" in sys.argv
L = np.load(os.path.expanduser("~") + "/map_sim/field/R_base_lidar_cloudbase.npz"); R_BL, T_BL = L["R"], L["t"]
DT = np.dtype({"names": ["x", "y", "z"], "formats": ["<f4"] * 3, "offsets": [0, 4, 8], "itemsize": 32})
rclpy.init(); n = rclpy.create_node("go2_loc_bridge", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=SIM)])
br = TransformBroadcaster(n); scan_pub = n.create_publisher(LaserScan, "/scan", 10); st = {"rp": Rot.identity(), "h": 0.32, "od": (0.0, 0.0, 0.0)}
from collections import deque
ACC = deque(maxlen=8)
def tf(stamp, parent, child, xyz, q):
    t = TransformStamped(); t.header.stamp = stamp; t.header.frame_id = parent; t.child_frame_id = child
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = map(float, xyz)
    t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = map(float, q); return t
import os
ODOM_K = float(os.environ.get("ODOM_K", "1.2"))

WEBRTC = os.environ.get("WEBRTC_EMU") is not None
VOX = {"k": np.zeros((0, 3), np.int32), "t": 0.0}
def qmul(a, b):
    ax, ay, az, aw = a; bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw, aw * bw - ax * bx - ay * by - az * bz)
def on_odom(m):

    if WEBRTC:
        tm0 = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if tm0 - st.get("t_wr", 0) < 0.053: return
        st["t_wr"] = tm0
    p = m.pose.pose.position; o = m.pose.pose.orientation; q = (o.x, o.y, o.z, o.w)
    yaw = math.atan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y * o.y + o.z * o.z))
    qy = (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)); qrp = qmul((0.0, 0.0, -qy[2], qy[3]), q)
    raw = st.get("raw"); st["raw"] = (p.x, p.y)
    if raw is None: st["sx"], st["sy"] = p.x, p.y
    else: st["sx"] += ODOM_K * (p.x - raw[0]); st["sy"] += ODOM_K * (p.y - raw[1])
    px_, py_ = st["sx"], st["sy"]
    st["qrp"] = qrp; st["h"] = p.z; st["od"] = (px_, py_, yaw)
    tm_ = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    if tm_ - st.get("t_tf", 0) < 0.019: return
    st["t_tf"] = tm_
    br.sendTransform([tf(m.header.stamp, "odom", "base_footprint", (px_, py_, 0), qy), tf(m.header.stamp, "base_footprint", "base_link", (0, 0, p.z), qrp)])
ACC_HI = deque(maxlen=8); ACC_OB = deque(maxlen=5)
pub_hi = n.create_publisher(LaserScan, "/scan_high", 10); pub_ob = n.create_publisher(LaserScan, "/scan_obs", 10); pub_cl = n.create_publisher(LaserScan, "/scan_clear", 10)
def accum(acc, B2):

    ox, oy, oyaw = st["od"]; c, s_ = math.cos(oyaw), math.sin(oyaw)
    acc.append(np.stack([ox + c * B2[:, 0] - s_ * B2[:, 1], oy + s_ * B2[:, 0] + c * B2[:, 1]], 1))
    Wo = np.concatenate(list(acc)) - [ox, oy]; return np.stack([c * Wo[:, 0] + s_ * Wo[:, 1], -s_ * Wo[:, 0] + c * Wo[:, 1]], 1)
def make_scan(B2, stamp):
    s = LaserScan(); s.header.stamp = stamp; s.header.frame_id = "base_footprint"
    s.angle_min, s.angle_max, s.angle_increment = -math.pi, math.pi - math.radians(1), math.radians(1)
    s.range_min, s.range_max, s.scan_time = 0.3, 20.0, 1 / 15
    r = np.full(360, np.inf); i = ((np.arctan2(B2[:, 1], B2[:, 0]) + math.pi) / math.radians(1)).astype(int) % 360
    np.minimum.at(r, i, np.hypot(B2[:, 0], B2[:, 1])); s.ranges = r.astype(np.float32).tolist(); return s
def on_cloud(m):
    a = np.frombuffer(m.data, DT, count=m.width * m.height); P = np.stack([a["x"], a["y"], a["z"]], 1).astype(float)
    B = Rot.from_quat(st.get("qrp", (0, 0, 0, 1))).apply(P @ R_BL.T + T_BL); B[:, 2] += st["h"]
    if WEBRTC:
        ox, oy, oyaw = st["od"]; c, s_ = math.cos(oyaw), math.sin(oyaw)
        W = np.stack([ox + c * B[:, 0] - s_ * B[:, 1], oy + s_ * B[:, 0] + c * B[:, 1], B[:, 2]], 1)
        k = np.floor(W / 0.05).astype(np.int32); k = np.unique(np.concatenate([VOX["k"], k]), axis=0)
        C = (k + 0.5) * 0.05; keep = (np.abs(C[:, 0] - ox) < 3.2) & (np.abs(C[:, 1] - oy) < 3.2) & (C[:, 2] > -0.1) & (C[:, 2] < 1.25); VOX["k"] = k[keep]
        tm_ = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if tm_ - VOX["t"] < 0.13: return
        VOX["t"] = tm_; C = (VOX["k"] + 0.5) * 0.05 - [ox, oy, 0]
        B = np.stack([c * C[:, 0] + s_ * C[:, 1], -s_ * C[:, 0] + c * C[:, 1], C[:, 2]], 1)
    B = B[~((np.abs(B[:, 0]) < 0.45) & (np.abs(B[:, 1]) < 0.25))]
    z = B[:, 2]
    scan_pub.publish(make_scan(accum(ACC, B[(z > 0.2) & (z < 1.2), :2]), m.header.stamp))
    pub_hi.publish(make_scan(accum(ACC_HI, B[(z > 1.6) & (z < 2.5), :2]), m.header.stamp))
    Oa = accum(ACC_OB, B[(z > 0.3) & (z < 1.6), :2]); pub_ob.publish(make_scan(Oa, m.header.stamp))
    Ob, Fl = Oa, B[z < 0.12, :2]
    sc = make_scan(Ob, m.header.stamp); r = np.array(sc.ranges); r = np.minimum(r, np.minimum(np.roll(r, 1), np.roll(r, -1))) - 0.1; rf = np.full(360, -np.inf)
    k = ((np.arctan2(Fl[:, 1], Fl[:, 0]) + math.pi) / math.radians(1)).astype(int) % 360; np.maximum.at(rf, k, np.hypot(Fl[:, 0], Fl[:, 1]))
    r = np.where(np.isfinite(r), r, np.where(np.isfinite(rf), rf, np.inf)); sc.ranges = r.astype(np.float32).tolist(); pub_cl.publish(sc)
n.create_subscription(Odometry, "/utlidar/robot_odom", on_odom, qos_profile_sensor_data)
n.create_subscription(PointCloud2, "/utlidar/cloud", on_cloud, qos_profile_sensor_data)
rclpy.spin(n)
