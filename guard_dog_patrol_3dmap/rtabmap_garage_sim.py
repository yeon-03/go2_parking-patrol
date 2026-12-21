#!/usr/bin/env python3

import argparse, json, math, time
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster, Buffer, TransformListener

LIDAR_XYZ = np.array([0.28945, 0.0, -0.046825]); LIDAR_PITCH = 2.8782
BODY_H = 0.31
PIL = 0.6; SLOT_W = 2.2

def world_boxes(cars, ceil, beams, seed):
    rng = np.random.default_rng(seed); B = []
    def box(cx, cy, w, h, z0, z1):
        B.append((cx - w / 2, cx + w / 2, cy - h / 2, cy + h / 2, z0, z1))
    for x in (0.0, 7.5, 15.0):
        for y in (-2.0 - PIL / 2, 5.6 + PIL / 2):
            box(x, y, PIL, PIL, 0, ceil)
    slots = [(x0 + SLOT_W * (k + 0.5), y0, s) for x0 in (0.3, 8.1) for k in range(3) for y0, s in ((-2.0, -1), (5.6, 1))]
    n = {"full": 12, "half": 6, "none": 0}[cars]
    for i in rng.choice(12, n, replace=False):
        cx, y0, s = slots[i]
        box(cx + rng.uniform(-0.15, 0.15), y0 + s * 3.0, 1.85, 4.8, 0, rng.uniform(1.45, 1.75))
    if beams:
        for y in (-2.3, 5.9):
            box(7.5, y, 15.6, 0.4, ceil - 0.5, ceil)
        for x in (0.0, 7.5, 15.0):
            box(x, 1.8, 0.4, 8.2, ceil - 0.5, ceil)
    return np.array(B, float)

def raycast(o, d, B, ceil, rmax):

    with np.errstate(divide="ignore", invalid="ignore"):
        inv = 1.0 / d
        t1 = (B[None, :, [0, 2, 4]] - o[[0, 1, 2]]) * inv[:, None, :]
        t2 = (B[None, :, [1, 3, 5]] - o[[0, 1, 2]]) * inv[:, None, :]
        tn = np.nanmax(np.minimum(t1, t2), 2); tf = np.nanmin(np.maximum(t1, t2), 2)
        hit = (tf >= tn) & (tf > 0)
        t = np.where(hit, np.where(tn > 0, tn, np.inf), np.inf).min(1)
        tfl = np.where(d[:, 2] < 0, -o[2] / d[:, 2], np.inf)
        tce = np.where(d[:, 2] > 0, (ceil - o[2]) / d[:, 2], np.inf)
    t = np.minimum(t, np.minimum(tfl, tce))
    t[(t < 0.05) | (t > rmax)] = np.inf
    return t

def rotz(a):
    c, s = math.cos(a), math.sin(a); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])

def rot_rpy(r, p, y):
    cr, sr, cp, sp = math.cos(r), math.sin(r), math.cos(p), math.sin(p)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]); Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    return rotz(y) @ Ry @ Rx

R_MOUNT = rot_rpy(0, LIDAR_PITCH, 0)

def quat(r, p, y):
    cy, sy, cp, sp, cr, sr = math.cos(y / 2), math.sin(y / 2), math.cos(p / 2), math.sin(p / 2), math.cos(r / 2), math.sin(r / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)

def path(v=0.3, w=0.5, dt=0.1):

    P = [(0.0, 0.0, 0.0, 0)]
    for _ in range(20):
        P.append(P[-1])
    def walk(L):
        x, y, th, _ = P[-1]; n = int(L / v / dt)
        for i in range(1, n + 1):
            P.append((x + math.cos(th) * L * i / n, y + math.sin(th) * L * i / n, th, 0))
    def turn(a):
        x, y, th, _ = P[-1]; n = max(1, int(abs(a) / w / dt))
        for i in range(1, n + 1):
            P.append((x, y, th + a * i / n, 1))
    walk(15); turn(-math.pi / 2); turn(math.pi); walk(3.6); turn(math.pi / 2)
    walk(15); turn(-math.pi / 2); turn(math.pi); walk(3.6); turn(math.pi / 2)
    for _ in range(20):
        P.append(P[-1])
    return np.array(P), dt

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cars", default="half"); ap.add_argument("--ceil", type=float, default=2.7)
    ap.add_argument("--beams", action="store_true"); ap.add_argument("--range", type=float, default=20.0)
    ap.add_argument("--npts", type=int, default=4000); ap.add_argument("--sway", type=float, default=2.0, help="걸을 때 roll/pitch 흔들림 (도)")
    ap.add_argument("--drift", type=float, default=1.0, help="오도메트리 틀어짐 배수 (1 = 거리 3% + 1m당 0.2° + 회전 2%)")
    ap.add_argument("--seed", type=int, default=0); ap.add_argument("--out", default="")
    ap.add_argument("--speedup", type=float, default=1.0)
    a = ap.parse_args()
    B = world_boxes(a.cars, a.ceil, a.beams, 100 + a.seed); P, dt = path(); rng = np.random.default_rng(a.seed)

    rclpy.init(); n = rclpy.create_node("garage_sim")
    pc = n.create_publisher(PointCloud2, "/utlidar/cloud", qos_profile_sensor_data)
    ps = n.create_publisher(PointCloud2, "/utlidar/cloud_struct", qos_profile_sensor_data)
    po = n.create_publisher(Odometry, "/utlidar/robot_odom", 10)
    tfb = TransformBroadcaster(n); buf = Buffer(); TransformListener(buf, n)
    fields = [PointField(name=k, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, k in enumerate("xyz")] +\
             [PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1)]

    odo = np.array([0.0, 0.0, 0.0]); res = []; wall0 = time.time()
    print(f"차 {a.cars}, 천장 {a.ceil} m, 보 {a.beams}, LiDAR {a.range} m / {a.npts}점, 흔들림 {a.sway}°, 오도메트리 틀어짐 x{a.drift}", flush=True)
    time.sleep(4.0)
    for i in range(len(P)):
        x, y, th, turning = P[i]; t = i * dt
        if i:
            px, py, pth, _ = P[i - 1]
            c, s = math.cos(pth), math.sin(pth); dx, dy = x - px, y - py
            fx, fy, dth = c * dx + s * dy, -s * dx + c * dy, th - pth; L = math.hypot(fx, fy)
            k = a.drift
            fx *= 1 - 0.03 * k; dth = dth * (1 + 0.02 * k) + math.radians(0.2) * k * L + rng.normal(0, 0.001)
            co, so = math.cos(odo[2]), math.sin(odo[2])
            odo += [co * fx - so * fy + rng.normal(0, 0.002), so * fx + co * fy + rng.normal(0, 0.002), dth]
        moving = (i > 0 and (abs(P[i][0] - P[i - 1][0]) + abs(P[i][1] - P[i - 1][1]) + abs(P[i][2] - P[i - 1][2])) > 1e-6)
        amp = math.radians(a.sway) * (1.5 if turning else 1.0) * (1 if moving else 0.1)
        roll = amp * math.sin(2 * math.pi * 1.9 * t) + rng.normal(0, math.radians(0.3))
        pitch = amp * 0.8 * math.sin(2 * math.pi * 1.9 * t + 1.1) + rng.normal(0, math.radians(0.3))

        Rb = rot_rpy(roll, pitch, th); ob = np.array([x, y, BODY_H])
        Rl = Rb @ R_MOUNT; ol = ob + Rb @ LIDAR_XYZ
        az = rng.uniform(-math.pi, math.pi, a.npts); el = rng.uniform(0, math.pi / 2, a.npts)
        dl = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], 1)
        rr = raycast(ol, dl @ Rl.T, B, a.ceil, a.range); ok = np.isfinite(rr)
        pts = (dl[ok] * (rr[ok] + rng.normal(0, 0.02, ok.sum()))[:, None]).astype(np.float32)
        stamp = n.get_clock().now().to_msg()
        m = PointCloud2(); m.header.stamp = stamp; m.header.frame_id = "utlidar_lidar"
        m.height, m.width = 1, len(pts); m.fields = fields; m.is_bigendian = False; m.point_step = 16
        m.row_step = 16 * len(pts); m.is_dense = True
        m.data = np.hstack([pts, np.ones((len(pts), 1), np.float32)]).tobytes()
        q = quat(roll, pitch, odo[2])
        tr = TransformStamped(); tr.header.stamp = stamp; tr.header.frame_id = "odom"; tr.child_frame_id = "base_link"
        tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z = float(odo[0]), float(odo[1]), BODY_H
        tr.transform.rotation.x, tr.transform.rotation.y, tr.transform.rotation.z, tr.transform.rotation.w = q
        tfb.sendTransform(tr)
        o = Odometry(); o.header = tr.header; o.child_frame_id = "base_link"
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = float(odo[0]), float(odo[1]), BODY_H
        o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z, o.pose.pose.orientation.w = q
        po.publish(o); pc.publish(m)
        Rrp = rot_rpy(roll, pitch, 0.0)
        h = (pts.astype(float) @ (Rrp @ R_MOUNT).T)[:, 2] + (Rrp @ LIDAR_XYZ)[2] + BODY_H
        sp = pts[(h > 0.15) & (h < 2.3)]
        m2 = PointCloud2(); m2.header = m.header; m2.height, m2.width = 1, len(sp); m2.fields = fields
        m2.is_bigendian = False; m2.point_step = 16; m2.row_step = 16 * len(sp); m2.is_dense = True
        m2.data = np.hstack([sp, np.ones((len(sp), 1), np.float32)]).tobytes(); ps.publish(m2)
        if i % 5 == 0:
            try:
                T = buf.lookup_transform("map", "base_link", rclpy.time.Time())
                ex, ey = T.transform.translation.x, T.transform.translation.y
                res.append((t, x, y, ex, ey, odo[0], odo[1]))
            except Exception:
                pass
        if i % 100 == 0 and res:
            r = res[-1]
            print(f"  t={t:5.1f}s 실제 ({x:5.2f},{y:5.2f})  RTAB-Map 오차 {math.hypot(r[3]-r[1], r[4]-r[2]):.2f} m  오도메트리만 {math.hypot(r[5]-r[1], r[6]-r[2]):.2f} m  점 {len(pts)}", flush=True)
        end = wall0 + (i + 1) * dt / a.speedup
        while time.time() < end:
            rclpy.spin_once(n, timeout_sec=0.005)
    t_end = time.time() + 3
    while time.time() < t_end:
        rclpy.spin_once(n, timeout_sec=0.01)
    try:
        T = buf.lookup_transform("map", "base_link", rclpy.time.Time())
        res.append((t, x, y, T.transform.translation.x, T.transform.translation.y, odo[0], odo[1]))
    except Exception:
        pass
    R = np.array(res)
    if len(R):
        e = np.hypot(R[:, 3] - R[:, 1], R[:, 4] - R[:, 2]); eo = np.hypot(R[:, 5] - R[:, 1], R[:, 6] - R[:, 2])
        s = dict(end=float(e[-1]), max=float(e.max()), mean=float(e.mean()), odo_end=float(eo[-1]), odo_max=float(eo.max()))
        print(f"결과: RTAB-Map 끝 오차 {s['end']:.2f} m, 최대 {s['max']:.2f} m, 평균 {s['mean']:.2f} m | 오도메트리만 끝 {s['odo_end']:.2f} m, 최대 {s['odo_max']:.2f} m")
        if a.out:
            np.save(a.out + ".npy", R); json.dump(s, open(a.out + ".json", "w"))
    else:
        print("결과 없음: RTAB-Map 이 map 좌표를 안 냄 (로그 확인)")
    n.destroy_node(); rclpy.shutdown()

if __name__ == "__main__":
    main()
