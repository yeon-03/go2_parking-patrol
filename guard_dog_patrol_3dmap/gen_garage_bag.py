#!/usr/bin/env python3

import argparse, math, os, shutil
import numpy as np
from scipy.ndimage import gaussian_filter1d
import rosbag2_py
from rclpy.serialization import serialize_message
from builtin_interfaces.msg import Time
from sensor_msgs.msg import PointCloud2, PointField, Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage

LIDAR_XYZ = np.array([0.28945, 0.0, -0.046825]); LIDAR_PITCH = 2.8782
BODY_H = 0.31; PIL = 0.6; SLOT_W = 2.2; G = 9.81
T0 = 1_800_000_000.0

def rot_rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])

R_MOUNT = rot_rpy(0, LIDAR_PITCH, 0)

def quat_from_R(R):
    w = math.sqrt(max(0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return x, y, z, w

def stamp(t):
    s = T0 + t; m = Time(); m.sec = int(s); m.nanosec = int(round((s - int(s)) * 1e9)) % 1_000_000_000; return m

def world(cars, ceil, beams, seed):
    rng = np.random.default_rng(seed); B = []; dark = []
    def box(cx, cy, w, h, z0, z1, dk=False):
        B.append((cx - w / 2, cx + w / 2, cy - h / 2, cy + h / 2, z0, z1)); dark.append(dk)
    for x in (0.0, 7.5, 15.0):
        for y in (-2.0 - PIL / 2, 5.6 + PIL / 2):
            box(x, y, PIL, PIL, 0, ceil)
    slots = [(x0 + SLOT_W * (k + 0.5), y0, s) for x0 in (0.3, 8.1) for k in range(3) for y0, s in ((-2.0, -1), (5.6, 1))]
    n = {"full": 12, "half": 6, "none": 0}[cars]
    for i in rng.choice(12, n, replace=False):
        cx, y0, s = slots[i]
        box(cx + rng.uniform(-0.15, 0.15), y0 + s * 3.0, 1.85, 4.8, 0, rng.uniform(1.45, 1.75), dk=bool(rng.random() < 0.4))
    if beams:
        for y in (-2.3, 5.9):
            box(7.5, y, 15.6, 0.4, ceil - 0.5, ceil)
        for x in (0.0, 7.5, 15.0):
            box(x, 1.8, 0.4, 8.2, ceil - 0.5, ceil)
    return np.array(B, float), np.array(dark)

def raycast(o, d, B, ceil):

    o = np.broadcast_to(o, d.shape)
    with np.errstate(divide="ignore", invalid="ignore"):
        inv = 1.0 / d
        t1 = (B[None, :, [0, 2, 4]] - o[:, None, :]) * inv[:, None, :]
        t2 = (B[None, :, [1, 3, 5]] - o[:, None, :]) * inv[:, None, :]
        tn = np.nanmax(np.minimum(t1, t2), 2); tf = np.nanmin(np.maximum(t1, t2), 2)
        tb = np.where((tf >= tn) & (tf > 0) & (tn > 0), tn, np.inf)
        k = tb.argmin(1); t = tb[np.arange(len(d)), k]
        tfl = np.where(d[:, 2] < 0, -o[:, 2] / d[:, 2], np.inf); tce = np.where(d[:, 2] > 0, (ceil - o[:, 2]) / d[:, 2], np.inf)
    hit = np.where(np.isfinite(t), k, -3)
    m = tfl < t; t = np.where(m, tfl, t); hit = np.where(m, -1, hit)
    m = tce < t; t = np.where(m, tce, t); hit = np.where(m, -2, hit)
    return t, hit

def trajectory(v=0.3, w=0.5, hz=200, sway=2.0, seed=0):
    dt = 1.0 / hz; P = [(0.0, 0.0, 0.0)] * int(3 * hz)
    def walk(L):
        x, y, th = P[-1]; n = int(L / v * hz)
        P.extend((x + math.cos(th) * L * i / n, y + math.sin(th) * L * i / n, th) for i in range(1, n + 1))
    def turn(a):
        x, y, th = P[-1]; n = max(1, int(abs(a) / w * hz))
        P.extend((x, y, th + a * i / n) for i in range(1, n + 1))
    def stay(s):
        P.extend([P[-1]] * int(s * hz))
    walk(15); stay(1); turn(-math.pi / 2); stay(1); turn(math.pi); stay(1); walk(3.6); stay(1); turn(math.pi / 2); stay(1)
    walk(15); stay(1); turn(-math.pi / 2); stay(1); turn(math.pi); stay(1); walk(3.6); stay(1); turn(math.pi / 2); stay(3)
    P = np.array(P); S = np.stack([gaussian_filter1d(P[:, k], 0.25 * hz, mode="nearest") for k in range(3)], 1)
    t = np.arange(len(S)) * dt
    sp = np.hypot(np.gradient(S[:, 0], dt), np.gradient(S[:, 1], dt)); wz = np.abs(np.gradient(S[:, 2], dt))
    act = np.clip(np.maximum(sp / v, wz / w), 0, 1)
    rng = np.random.default_rng(seed); f = 1.9
    amp = math.radians(sway) * (0.15 + 0.85 * act) * (1 + 0.5 * (wz > 0.1 * w))
    roll = amp * np.sin(2 * math.pi * f * t) + gaussian_filter1d(rng.normal(0, math.radians(0.6), len(t)), 10)
    pitch = 0.8 * amp * np.sin(2 * math.pi * f * t + 1.1) + gaussian_filter1d(rng.normal(0, math.radians(0.6), len(t)), 10)
    z = BODY_H + 0.012 * act * np.sin(2 * math.pi * 2 * f * t)
    return t, S, roll, pitch, z

def body_R(roll, pitch, yaw):
    return rot_rpy(roll, pitch, yaw)

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out"); ap.add_argument("--cars", default="half"); ap.add_argument("--ceil", type=float, default=2.7)
    ap.add_argument("--beams", action="store_true"); ap.add_argument("--range", type=float, default=20.0)
    ap.add_argument("--npts", type=int, default=4000); ap.add_argument("--sway", type=float, default=2.0)
    ap.add_argument("--drift", type=float, default=1.0); ap.add_argument("--junk", type=float, default=1.0, help="이상한 점 배수 (0 = 없음)")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--isaac", default="", help="Isaac Sim 스캔(npz) 을 LiDAR 로 사용 (seed·sway·cars 는 Isaac 실행과 같아야 함)")
    a = ap.parse_args(); rng = np.random.default_rng(a.seed)
    B, dark = world(a.cars, a.ceil, a.beams, 100 + a.seed)
    t, S, roll, pitch, zb = trajectory(sway=a.sway, seed=a.seed); hz = 200; dt = 1 / hz; N = len(t)
    Rb = np.array([body_R(roll[i], pitch[i], S[i, 2]) for i in range(N)])
    pb = np.stack([S[:, 0], S[:, 1], zb], 1)
    Rl = Rb @ R_MOUNT; pl = pb + Rb @ LIDAR_XYZ

    if os.path.exists(a.out):
        shutil.rmtree(a.out)
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=a.out, storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    for name, typ in [("/utlidar/cloud", "sensor_msgs/msg/PointCloud2"), ("/utlidar/imu", "sensor_msgs/msg/Imu"),
                      ("/utlidar/robot_odom", "nav_msgs/msg/Odometry"), ("/tf", "tf2_msgs/msg/TFMessage"),
                      ("/tf_static", "tf2_msgs/msg/TFMessage")]:
        w.create_topic(rosbag2_py.TopicMetadata(name=name, type=typ, serialization_format="cdr"))
    def put(topic, msg, tt):
        w.write(topic, serialize_message(msg), int((T0 + tt) * 1e9))

    st = TransformStamped(); st.header.stamp = stamp(0); st.header.frame_id = "base_link"; st.child_frame_id = "utlidar_lidar"
    st.transform.translation.x, st.transform.translation.y, st.transform.translation.z = map(float, LIDAR_XYZ)
    st.transform.rotation.x, st.transform.rotation.y, st.transform.rotation.z, st.transform.rotation.w = quat_from_R(R_MOUNT)
    put("/tf_static", TFMessage(transforms=[st]), 0.0)

    acc_w = np.stack([np.gradient(np.gradient(pl[:, k], dt), dt) for k in range(3)], 1) + [0, 0, G]
    gb = np.array([0.004, -0.003, 0.002]); ab = np.array([0.05, -0.04, 0.03])
    for i in range(N):
        j0, j1 = max(i - 1, 0), min(i + 1, N - 1)
        dR = Rl[i].T @ (Rl[j1] - Rl[j0]) / ((j1 - j0) * dt); om = np.array([dR[2, 1] - dR[1, 2], dR[0, 2] - dR[2, 0], dR[1, 0] - dR[0, 1]]) / 2
        m = Imu(); m.header.stamp = stamp(t[i]); m.header.frame_id = "utlidar_lidar"
        g = om + gb + rng.normal(0, 0.003, 3); ac = Rl[i].T @ acc_w[i] + ab + rng.normal(0, 0.05, 3)
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = map(float, g)
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = map(float, ac)
        m.orientation.w = 1.0; m.orientation_covariance[0] = -1.0
        put("/utlidar/imu", m, t[i])

    odo = np.zeros(3); k = a.drift
    for i in range(0, N, 4):
        if i:
            p0, p1 = S[i - 4], S[i]; c, s = math.cos(p0[2]), math.sin(p0[2]); dx, dy = p1[0] - p0[0], p1[1] - p0[1]
            fx, fy, dth = c * dx + s * dy, -s * dx + c * dy, p1[2] - p0[2]; L = math.hypot(fx, fy)
            fx *= 1 - 0.03 * k; dth = dth * (1 + 0.02 * k) + math.radians(0.2) * k * L + rng.normal(0, 0.0005)
            co, so = math.cos(odo[2]), math.sin(odo[2]); odo += [co * fx - so * fy, so * fx + co * fy, dth]
        q = quat_from_R(body_R(roll[i], pitch[i], odo[2]))
        tr = TransformStamped(); tr.header.stamp = stamp(t[i]); tr.header.frame_id = "odom"; tr.child_frame_id = "base_link"
        tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z = float(odo[0]), float(odo[1]), float(zb[i])
        tr.transform.rotation.x, tr.transform.rotation.y, tr.transform.rotation.z, tr.transform.rotation.w = q
        put("/tf", TFMessage(transforms=[tr]), t[i])
        o = Odometry(); o.header = tr.header; o.child_frame_id = "base_link"
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = float(odo[0]), float(odo[1]), float(zb[i])
        o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z, o.pose.pose.orientation.w = q
        put("/utlidar/robot_odom", o, t[i])

    fields = [PointField(name="x", offset=0, datatype=7, count=1), PointField(name="y", offset=4, datatype=7, count=1),
              PointField(name="z", offset=8, datatype=7, count=1), PointField(name="intensity", offset=16, datatype=7, count=1),
              PointField(name="ring", offset=20, datatype=4, count=1), PointField(name="time", offset=24, datatype=7, count=1)]
    dtype = np.dtype({"names": ["x", "y", "z", "intensity", "ring", "time"], "formats": ["<f4"] * 3 + ["<f4", "<u2", "<f4"],
                      "offsets": [0, 4, 8, 16, 20, 24], "itemsize": 32})
    scan_T = 1 / 15; stats = np.zeros(6); J = a.junk
    if a.isaac:
        Z = np.load(a.isaac); off = np.concatenate([[0], np.cumsum(Z["cnt"])])
        scan_T = float(np.median(np.diff(Z["ts_ns"]))) * 1e-9
        p99 = float(np.percentile(Z["inten"][Z["inten"] > 0], 99)) if (Z["inten"] > 0).any() else 1.0
        for k in range(len(Z["cnt"])):
            P = Z["pts"][off[k]:off[k + 1]]; I = Z["inten"][off[k]:off[k + 1]]; to = Z["toff"][off[k]:off[k + 1]].astype(np.float64) * 1e-9
            ts = (Z["ts_ns"][k] - Z["t_sim0_ns"]) * 1e-9; ts_end = ts + scan_T
            if ts < 0 or ts_end > t[-1]:
                continue
            tt = (to - to.min()) if len(to) else to
            ok = np.isfinite(P).all(1) & (np.linalg.norm(P, axis=1) > 0.05)
            arr = np.zeros(ok.sum(), dtype); arr["x"], arr["y"], arr["z"] = P[ok, 0], P[ok, 1], P[ok, 2]
            Iv = 255.0 * np.sqrt(np.clip(I[ok] / p99, 0, 1))
            arr["intensity"] = np.clip(Iv, 1, 255); arr["ring"] = 1; arr["time"] = tt[ok]
            m = PointCloud2(); m.header.stamp = stamp(ts); m.header.frame_id = "utlidar_lidar"
            m.height, m.width = 1, len(arr); m.fields = fields; m.is_bigendian = False; m.point_step = 32
            m.row_step = 32 * len(arr); m.is_dense = True; m.data = arr.tobytes()
            put("/utlidar/cloud", m, ts_end); stats[5] += len(arr)
    for ts in (np.arange(0, t[-1] - scan_T, scan_T) if not a.isaac else []):
        n = a.npts; tp = np.sort(rng.uniform(0, scan_T, n)); idx = np.minimum(((ts + tp) * hz).astype(int), N - 1)
        az = rng.uniform(-math.pi, math.pi, n); el = rng.uniform(0, math.pi / 2, n)
        dl = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], 1)
        dw = np.einsum("nij,nj->ni", Rl[idx], dl); o = pl[idx]
        r, hit = raycast(o, dw, B, a.ceil)
        inten = np.where(hit == -1, 90.0, np.where(hit == -2, 70.0, 160.0)) + rng.normal(0, 15, n)
        ok = np.isfinite(r) & (r > 0.05) & (r < a.range)

        dk = (hit >= 0) & dark[np.clip(hit, 0, len(dark) - 1)]
        drop = dk & (rng.random(n) < 0.6 * min(J, 1.5)); ok &= ~drop; inten = np.where(dk, inten * 0.35, inten); stats[2] += drop.sum()

        fl = ok & (hit == -1) & (np.abs(dw[:, 2]) < math.sin(math.radians(35))) & (rng.random(n) < 0.04 * J)
        if fl.any():
            o2 = o[fl] + dw[fl] * r[fl, None]; d2 = dw[fl] * [1, 1, -1]
            r2, h2 = raycast(o2, d2, B, a.ceil); good = np.isfinite(r2) & (h2 >= 0) & (r[fl] + r2 < a.range)
            ii = np.where(fl)[0][good]; r[ii] = r[ii] + r2[good]; inten[ii] = 25 + rng.normal(0, 8, len(ii)); stats[1] += len(ii)

        ed = ok & (hit >= 0) & (rng.random(n) < 0.01 * J); r = np.where(ed, r * rng.uniform(1.05, 1.8, n), r); stats[4] += ed.sum()

        sp = rng.random(n) < 0.004 * J; r = np.where(sp, rng.uniform(0.5, a.range, n), r); inten = np.where(sp, rng.uniform(5, 40, n), inten)
        ds = rng.random(n) < 0.003 * J; r = np.where(ds, rng.uniform(0.1, 0.4, n), r); inten = np.where(ds, rng.uniform(5, 30, n), inten)
        ok |= sp | ds; stats[0] += sp.sum(); stats[3] += ds.sum()
        r = r + rng.normal(0, 0.02, n)
        p = (dl * r[:, None])[ok]
        arr = np.zeros(ok.sum(), dtype); arr["x"], arr["y"], arr["z"] = p[:, 0], p[:, 1], p[:, 2]
        arr["intensity"] = np.clip(inten[ok], 1, 255); arr["ring"] = 1; arr["time"] = tp[ok]
        m = PointCloud2(); m.header.stamp = stamp(ts); m.header.frame_id = "utlidar_lidar"
        m.height, m.width = 1, len(arr); m.fields = fields; m.is_bigendian = False; m.point_step = 32
        m.row_step = 32 * len(arr); m.is_dense = True; m.data = arr.tobytes()
        put("/utlidar/cloud", m, ts + scan_T); stats[5] += len(arr)
    w = None
    np.savez(a.out + "_truth.npz", t=t + T0, pl=pl, Rl=Rl, pb=pb, Rb=Rb)
    tot = stats[5]
    print(f"녹화 {a.out}: {t[-1]:.0f}초, 점 {int(tot)}개.  이상한 점: 튐 {stats[0]/tot*100:.2f}%  바닥반사 {stats[1]/tot*100:.2f}%  "
          f"모서리 {stats[4]/tot*100:.2f}%  먼지 {stats[3]/tot*100:.2f}%  (검은 차에서 빠진 점 {int(stats[2])})")

if __name__ == "__main__":
    main()
