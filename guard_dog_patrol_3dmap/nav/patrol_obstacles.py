#!/usr/bin/env python3

import os
import sys, json, math, time, numpy as np, yaml, rclpy
from PIL import Image
from scipy.ndimage import distance_transform_edt
from matplotlib.path import Path as MPath
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from std_msgs.msg import Float32, Float32MultiArray
from scipy.ndimage import label
from tf2_ros import Buffer, TransformListener
MAP = sys.argv[1]; SIM = "--sim" in sys.argv
Y = yaml.safe_load(open(MAP + ".yaml")); RES = Y["resolution"]; O = np.array(Y["origin"][:2])
DF = distance_transform_edt(np.array(Image.open(MAP + ".png"))[::-1] > 128) * RES; H_, W_ = DF.shape
Z = json.load(open(os.path.expanduser("~") + "/map_sim/nav/zones_v2.json")); R = np.array(Z["site_to_map"]["R"]); t0 = np.array(Z["site_to_map"]["site_center"]); tt = np.array(Z["site_to_map"]["t"])
ZONE = MPath((np.array([[-0.8, -1.9], [15.8, -1.9], [15.8, 3.7], [-0.8, 3.7]]) - t0) @ R.T + tt)
rclpy.init(); n = rclpy.create_node("patrol_obstacles", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=SIM)])
buf = Buffer(); TransformListener(buf, n, spin_thread=True)
from collections import deque
p_mov = n.create_publisher(Float32MultiArray, "/patrol/moving", 10); TRK = deque()
p_obs = n.create_publisher(PointCloud2, "/patrol/obstacles", 10); p_ahead = n.create_publisher(Float32, "/patrol/ahead", 10)
from collections import deque
NEAR = {}; p_near = n.create_publisher(Float32, "/patrol/near", 10); p_rot = n.create_publisher(Float32, "/patrol/rot_ok", 10)
MEMO = deque(); SEEN = {}
FIELDS = [PointField(name=k, offset=o, datatype=7, count=1) for k, o in (("x", 0), ("y", 4), ("z", 8))]; ST = {"dt": []}
def on_scan(sc):
    t_in = time.perf_counter()
    try: tf = buf.lookup_transform("map", "base_footprint", rclpy.time.Time())
    except Exception: return
    r = np.array(sc.ranges); a = sc.angle_min + np.arange(len(r)) * sc.angle_increment; k = np.isfinite(r) & (r < 8)
    Bb = np.stack([r[k] * np.cos(a[k]), r[k] * np.sin(a[k])], 1); q = tf.transform.rotation; yaw = 2 * math.atan2(q.z, q.w)
    c, s = math.cos(yaw), math.sin(yaw); Wm = Bb @ np.array([[c, s], [-s, c]]) + [tf.transform.translation.x, tf.transform.translation.y]
    f = np.clip(((Wm - O) / RES).astype(int), 0, [W_ - 1, H_ - 1]); new = DF[f[:, 1], f[:, 0]] > 0.25
    inz = ZONE.contains_points(Wm); ob = new & inz
    m = PointCloud2(); m.header.stamp = sc.header.stamp; m.header.frame_id = "map"; m.height = 1; m.width = int(ob.sum()); m.fields = FIELDS
    m.point_step = 12; m.row_step = 12 * m.width; m.is_dense = True; m.data = np.concatenate([Wm[ob], np.full((ob.sum(), 1), 0.5)], 1).astype(np.float32).tobytes(); p_obs.publish(m)
    now = time.time(); MEMO.append((now, Wm[ob]));
    while MEMO and now - MEMO[0][0] > 2.0: MEMO.popleft()
    Wmem = np.concatenate([w for _, w in MEMO]) - [tf.transform.translation.x, tf.transform.translation.y]
    Bo = np.stack([c * Wmem[:, 0] + s * Wmem[:, 1], -s * Wmem[:, 0] + c * Wmem[:, 1]], 1)
    for cc in map(tuple, np.floor(Wm[ob] / 0.1).astype(int)): NEAR[cc] = now
    if now - ST.get("t_near_gc", 0) > 2: ST["t_near_gc"] = now; [NEAR.pop(k_) for k_ in [k_ for k_, v in NEAR.items() if now - v > 20]]
    if NEAR:
        Cn = (np.array(list(NEAR.keys())) + 0.5) * 0.1; dn = np.sort(np.linalg.norm(Cn - [tf.transform.translation.x, tf.transform.translation.y], axis=1))
        p_near.publish(Float32(data=float(dn[2] if len(dn) > 2 else 99.0)))
    else: p_near.publish(Float32(data=99.0))

    rot = 3.0
    if NEAR:
        Wn = Cn - [tf.transform.translation.x, tf.transform.translation.y]; Wn = Wn[np.hypot(Wn[:, 0], Wn[:, 1]) < 0.9]
        if len(Wn):
            Bn = np.stack([c * Wn[:, 0] + s * Wn[:, 1], -s * Wn[:, 0] + c * Wn[:, 1]], 1)
            inb = lambda Q: int(((np.abs(Q[:, 0]) < 0.46) & (np.abs(Q[:, 1]) < 0.265)).sum()); n0 = inb(Bn)
            for bit, sg in ((1, 1.0), (2, -1.0)):
                for dth in np.radians(np.arange(5, 95, 5)):
                    cc_, ss_ = math.cos(-sg * dth), math.sin(-sg * dth)
                    if inb(Bn @ np.array([[cc_, ss_], [-ss_, cc_]])) >= max(2, n0 + 1): rot -= bit; break
    p_rot.publish(Float32(data=rot))
    Ck = [k_ for k_, v in NEAR.items() if now - v < 8.0]
    if Ck:
        W8 = (np.array(Ck) + 0.5) * 0.1 - [tf.transform.translation.x, tf.transform.translation.y]
        Bo = np.concatenate([Bo, np.stack([c * W8[:, 0] + s * W8[:, 1], -s * W8[:, 0] + c * W8[:, 1]], 1)])
    fw = (Bo[:, 0] > 0) & (np.abs(Bo[:, 1]) < 0.22); p_ahead.publish(Float32(data=float(Bo[fw, 0].min() - 0.37) if fw.any() else 99.0))
    P = Wm[ob]; mov = []
    if len(P) >= 3:
        g = np.floor(P / 0.2).astype(int); lo = g.min(0); G = np.zeros(g.max(0) - lo + 1, bool); G[tuple((g - lo).T)] = True
        L, nL = label(G, structure=np.ones((3, 3))); lab = L[tuple((g - lo).T)]
        cents = []
        for i in range(1, nL + 1):
            Pi = P[lab == i]
            if len(Pi) < 3: continue
            cells = [tuple(c_) for c_ in np.floor(Pi / 0.2).astype(int)]
            fresh = np.mean([now - SEEN.get(c_, now) < 0.7 for c_ in cells])
            if fresh > 0.2: cents.append(Pi.mean(0))
    for c_ in map(tuple, np.floor(P / 0.2).astype(int)): SEEN.setdefault(c_, now)
    if len(SEEN) > 20000: [SEEN.pop(k) for k in [k for k, v in SEEN.items() if now - v > 30]]
    else: cents = []
    TRK.append((now, cents))
    while TRK and now - TRK[0][0] > 1.0: TRK.popleft()
    old_t, old_c = TRK[0]
    if now - old_t > 0.8 and old_c:
        for c_ in cents:
            d = np.linalg.norm(np.array(old_c) - c_, axis=1); j = int(d.argmin())
            v = (c_ - old_c[j]) / (now - old_t)
            if 0.6 < np.linalg.norm(v) < 3.5 and d[j] < 2.5: mov += [float(c_[0]), float(c_[1]), float(v[0]), float(v[1])]
    p_mov.publish(Float32MultiArray(data=mov))
    ST["dt"].append((time.perf_counter() - t_in) * 1000)
    if len(ST["dt"]) >= 150: print(f"[계산시간] 장애물 감지 평균 {np.mean(ST['dt']):.1f} ms", flush=True); ST["dt"] = []
n.create_subscription(LaserScan, "/scan_obs", on_scan, 10)
rclpy.spin(n)
