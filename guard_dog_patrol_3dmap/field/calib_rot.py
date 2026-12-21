#!/usr/bin/env python3

import os
import sys, glob, numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as Rot
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2, Imu

bag = sys.argv[1] if len(sys.argv) > 1 else sorted(glob.glob(os.path.expanduser("~") + "/map_sim/field/rot_*"))[-1]
STEP = 3
dt = np.dtype({"names": ["x", "y", "z", "time"], "formats": ["<f4"] * 4, "offsets": [0, 4, 8, 24], "itemsize": 32})
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr", "cdr"))
CL, IM = [], []
while r.has_next():
    tp, data, _ = r.read_next()
    if tp == "/utlidar/cloud":
        m = deserialize_message(data, PointCloud2); a = np.frombuffer(bytes(m.data), dt)
        CL.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, np.stack([a["x"], a["y"], a["z"]], 1).astype(float), a["time"].astype(float)))
    elif tp == "/utlidar/imu":
        m = deserialize_message(data, Imu)
        IM.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z,
                   m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z))
IM = np.array(IM); ti = IM[:, 0]; W = IM[:, 1:4]
print(f"bag {bag}: 스캔 {len(CL)}, IMU {len(IM)}, 길이 {ti[-1]-ti[0]:.0f}s")
yaw_total = np.degrees(np.trapz(W, ti, axis=0)); print("자이로 적분 각(도, IMU 축별):", np.round(yaw_total, 0))

def prep(P):
    rr = np.linalg.norm(P, axis=1); P = P[(rr > 0.5) & (rr < 15)]

    k = np.floor(P / 0.05).astype(np.int64); _, u = np.unique(k, axis=0, return_index=True); return P[u]

def normals(P, tree, k=10):
    _, idx = tree.query(P, k); N = np.zeros_like(P)
    for i in range(len(P)):
        Q = P[idx[i]] - P[idx[i]].mean(0); N[i] = np.linalg.svd(Q, full_matrices=False)[2][2]
    return N

def icp(src, dst, Ndst, tree, it=25):
    R = np.eye(3); t = np.zeros(3)
    for _ in range(it):
        S = src @ R.T + t; d, j = tree.query(S); ok = d < 0.3
        if ok.sum() < 50: return None
        p, q, n = S[ok], dst[j[ok]], Ndst[j[ok]]
        A = np.hstack([np.cross(p, n), n]); b = ((q - p) * n).sum(1)
        x, *_ = np.linalg.lstsq(A, b, rcond=None)
        dR = Rot.from_rotvec(x[:3]).as_matrix(); R = dR @ R; t = dR @ t + x[3:]
        if np.linalg.norm(x) < 1e-5: break
    S = src @ R.T + t; d, _ = tree.query(S); return R, t, np.median(d), (d < 0.05).mean()

PRE = [prep(c[1]) for c in CL]; ts = np.array([c[0] for c in CL])
pairs = []
for k in range(0, len(CL) - STEP, 2):
    dst = PRE[k]; tr = cKDTree(dst); N = normals(dst, tr); res = icp(PRE[k + STEP], dst, N, tr)
    if res is None or res[3] < 0.5: continue
    R = res[0]
    pairs.append((ts[k], ts[k + STEP], Rot.from_matrix(R).as_rotvec(), res[3]))
print(f"ICP 성공 구간 {len(pairs)}개")

def imu_rot(a, b, off):
    m = (ti + off >= a) & (ti + off <= b); tt = ti[m] + off
    if len(tt) < 5: return None
    q = Rot.identity()
    for i in range(len(tt) - 1): q = q * Rot.from_rotvec(W[m][i] * (tt[i + 1] - tt[i]))
    return q.as_rotvec()

best = None
for off_ms in range(-80, 81, 4):
    A, B = [], []
    for a, b, rvL, _ in pairs:
        rvI = imu_rot(a + 0.031, b + 0.031, off_ms * 1e-3)
        if rvI is not None and np.linalg.norm(rvI) > np.radians(3): A.append(rvI); B.append(rvL)
    A, B = np.array(A), np.array(B)
    if len(A) < 10: continue
    U, _, Vt = np.linalg.svd(B.T @ A); D = np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))]); R = U @ D @ Vt
    e = np.degrees(np.median(np.linalg.norm(B - A @ R.T, axis=1)))
    if best is None or e < best[0]: best = (e, off_ms, R, len(A))
e, off, R, n = best
print(f"\n== 결과: 쓴 구간 {n}개, 남은 오차 중앙 {e:.2f}° (구간당), IMU 시간차 {off:+d} ms (IMU 시각에 더할 값)")
print("R_LI (IMU 축 → 라이다 축):"); print(np.round(R, 4))
print("오일러(라이다←IMU) xyz 도:", np.round(Rot.from_matrix(R).as_euler("xyz", degrees=True), 2))

g = IM[:200, 4:7].mean(0); upL = R @ (g / np.linalg.norm(g))
P = CL[0][1]; rr = np.linalg.norm(P, axis=1); q = P[rr > 0.5]
rng = np.random.default_rng(0); bb = (0, None)
for _ in range(300):
    a_, b_, c_ = q[rng.choice(len(q), 3, replace=False)]; nv = np.cross(b_ - a_, c_ - a_)
    if np.linalg.norm(nv) < 1e-6: continue
    nv /= np.linalg.norm(nv); d = -nv @ a_; c = (np.abs(q @ nv + d) < 0.03).sum()
    if c > bb[0]: bb = (c, nv if d > 0 else -nv)
floor_up = bb[1]
print(f"검증: IMU 중력→라이다 위쪽 {np.round(upL,3)}  vs  라이다 바닥 위쪽 {np.round(floor_up,3)}  사이각 {np.degrees(np.arccos(np.clip(upL@floor_up,-1,1))):.1f}°")
np.save(bag.rstrip("/") + "_R_LI.npy", R)
