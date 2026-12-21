#!/usr/bin/env python3

import os
import rclpy, time, sys, numpy as np
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, Imu
from nav_msgs.msg import Odometry
SEC = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
rclpy.init(); n = rclpy.create_node("sensor_check_rx")
dt = np.dtype({"names": ["x", "y", "z", "intensity", "ring", "time"], "formats": ["<f4", "<f4", "<f4", "<f4", "<u2", "<f4"], "offsets": [0, 4, 8, 16, 20, 24], "itemsize": 32})
CL, IM, OD = [], [], []
now = lambda: time.time()
def st(h): return h.stamp.sec + h.stamp.nanosec * 1e-9
n.create_subscription(PointCloud2, "/utlidar/cloud", lambda m: CL.append((now(), st(m.header), np.frombuffer(bytes(m.data), dt).copy(), m.point_step)), qos_profile_sensor_data)
n.create_subscription(Imu, "/utlidar/imu", lambda m: IM.append((now(), st(m.header), m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z, m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z, m.header.frame_id)), qos_profile_sensor_data)
n.create_subscription(Odometry, "/utlidar/robot_odom", lambda m: OD.append((now(), st(m.header), m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z)), qos_profile_sensor_data)
t0 = now()
while now() - t0 < 2: rclpy.spin_once(n, timeout_sec=0.05)
CL.clear(); IM.clear(); OD.clear(); t0 = now()
while now() - t0 < SEC: rclpy.spin_once(n, timeout_sec=0.02)
print(f"== 수집 {SEC:.0f}초: 라이다 {len(CL)} 스캔, IMU {len(IM)}, odom {len(OD)}")

P = np.concatenate([c[2] for c in CL]); xyz = np.stack([P["x"], P["y"], P["z"]], 1).astype(float); r = np.linalg.norm(xyz, axis=1)
cnt = np.array([len(c[2]) for c in CL]); hs = np.array([c[1] for c in CL]); rx = np.array([c[0] for c in CL])
print(f"[라이다] point_step {CL[0][3]}, 스캔당 점 {cnt.min()}~{cnt.max()} (중앙 {int(np.median(cnt))})")
print(f"  스캔 간격(헤더) 중앙 {np.median(np.diff(hs))*1e3:.1f} ms, 표준편차 {np.std(np.diff(hs))*1e3:.1f} ms")
print(f"  헤더시각-노트북 수신시각: 중앙 {np.median(rx-hs)*1e3:.0f} ms  (시계 차이 포함)")
tt = [c[2]["time"] for c in CL]; tmn = np.array([t.min() for t in tt]); tmx = np.array([t.max() for t in tt])
mono = np.mean([np.all(np.diff(t) >= 0) for t in tt])
print(f"  점별 time: 최소 {np.median(tmn)*1e3:.1f} ms, 최대 {np.median(tmx)*1e3:.1f} ms, 스캔 안 증가순서 {mono*100:.0f}%")
print(f"  ring 값 종류 {np.unique(P['ring'])[:5]}")
print(f"  거리: 최소 {r.min():.2f}, 중앙 {np.median(r):.2f}, 99% {np.percentile(r,99):.1f}, 99.9% {np.percentile(r,99.9):.1f}, 최대 {r.max():.1f} m")
print(f"  거리 분포 [<0.35 몸통, 0.35~1, 1~3, 3~5, 5~10, 10~20, >20 m]:", np.histogram(r, [0, .35, 1, 3, 5, 10, 20, 999])[0])
I = P["intensity"]; print(f"  강도: 최소 {I.min():.0f}, 중앙 {np.median(I):.0f}, 최대 {I.max():.0f}, <35 비율 {np.mean(I<35)*100:.2f}%")
nan = ~np.isfinite(xyz).all(1); zero = r < 1e-3; print(f"  NaN {nan.sum()}, 0점 {zero.sum()}")

q = xyz[(r > 0.35) & np.isfinite(r)]; rng = np.random.default_rng(0); best = (0, None)
for _ in range(300):
    a, b, c = q[rng.choice(len(q), 3, replace=False)]; nv = np.cross(b - a, c - a); L = np.linalg.norm(nv)
    if L < 1e-6: continue
    nv /= L; d = -nv @ a; inl = np.abs(q @ nv + d) < 0.03
    if inl.sum() > best[0]: best = (inl.sum(), (nv, d))
nv, d = best[1];
if d < 0: nv, d = -nv, -d
print(f"  바닥 평면: 법선 {np.round(nv,3)}, 라이다 높이 {d:.3f} m, 바닥 점 비율 {best[0]/len(q)*100:.0f}%")

A = np.array([i[2:5] for i in IM]); W = np.array([i[5:8] for i in IM]); ih = np.array([i[1] for i in IM])
g = A.mean(0); print(f"[IMU] frame {IM[0][8]}, 주기 중앙 {np.median(np.diff(ih))*1e3:.2f} ms")
print(f"  가속 평균 {np.round(g,3)} |a|={np.linalg.norm(g):.3f}, 흔들림(표준편차) {np.round(A.std(0),3)}")
print(f"  자이로 평균(바이어스) {np.round(W.mean(0),4)} rad/s, 표준편차 {np.round(W.std(0),4)}")
up = g / np.linalg.norm(g); print(f"  IMU 기준 위쪽 {np.round(up,3)} → 기울기 roll {np.degrees(np.arctan2(up[1],up[2])):.1f}°, pitch {np.degrees(np.arcsin(-up[0])):.1f}°")
ang = np.degrees(np.arccos(abs(nv @ up))); print(f"  (참고) 라이다 바닥법선과 IMU 위쪽 사이 각 {ang:.1f}°  ← 두 좌표가 같다면 0°")
print(f"  IMU 헤더 - 라이다 헤더 시계 차이: {np.median(ih)-np.median(hs):+.3f} s (같은 시계면 ~0)")
O = np.array([o[2:5] for o in OD]); print(f"[odom] 위치 변화 {np.round(O.max(0)-O.min(0),3)} m (정지면 ~0)")
np.savez_compressed(os.path.expanduser("~") + f"/map_sim/field/sensor_check_{time.strftime('%H%M%S')}.npz", pts=P, cnt=cnt, hs=hs, imu=np.array([i[:8] for i in IM], float), odom=np.array(OD, float))
print("저장 완료"); rclpy.shutdown()
