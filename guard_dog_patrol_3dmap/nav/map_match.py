#!/usr/bin/env python3

import sys, math, time, numpy as np, yaml, rclpy
from PIL import Image
from scipy.ndimage import distance_transform_edt, sobel
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from std_msgs.msg import Float32
from tf2_ros import Buffer, TransformListener, TransformBroadcaster
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
MAP = sys.argv[1]; SIM = "--sim" in sys.argv; GLOBAL = "--global" in sys.argv
import json, os
HINT = None
if GLOBAL and os.path.exists(MAP + "_start.json"): _h = json.load(open(MAP + "_start.json")); HINT = (_h["x"], _h["y"], _h["yaw"])
Y = yaml.safe_load(open(MAP + ".yaml")); RES = Y["resolution"]; O = np.array(Y["origin"][:2])
img = np.array(Image.open(MAP + ".png"))[::-1]; DF = np.minimum(distance_transform_edt(img > 128) * RES, 0.6)

LAYERS = [DF]
if os.path.exists(MAP + "_high.png"):
    imh = np.array(Image.open(MAP + "_high.png"))[::-1]; LAYERS.append(np.minimum(distance_transform_edt(imh > 128) * RES, 0.6))
DFS = np.stack(LAYERS); GXS = np.stack([sobel(a, 1) / (8 * RES) for a in LAYERS]); GYS = np.stack([sobel(a, 0) / (8 * RES) for a in LAYERS])
H_, W_ = DF.shape; WL = np.array([1.0, 2.0])

def _dyn_mask(ext=0.3):
    import json as _j
    Z = _j.load(open(os.path.expanduser("~/map_sim/nav/zones_v2.json"))); R_ = np.array(Z["site_to_map"]["R"]); t_ = np.array(Z["site_to_map"]["t"]); C_ = np.array(Z["site_to_map"]["site_center"])
    jj, ii = np.mgrid[:H_, :W_]; P = np.stack([O[0] + (ii.ravel() + 0.5) * RES, O[1] + (jj.ravel() + 0.5) * RES], 1); A = (P - t_) @ R_ + C_
    x, y = A[:, 0], A[:, 1]; m = np.zeros(len(A), bool)
    for s in Z["slots"]:
        c = (np.array(s["corners"]) - t_) @ R_ + C_; x0, x1 = c[:, 0].min() + 0.05, c[:, 0].max() - 0.05; ylo, yhi = c[:, 1].min(), c[:, 1].max()
        if s["id"].startswith("아래"): m |= (x > x0) & (x < x1) & (y > ylo + 0.25) & (y < yhi + ext)
        else: m |= (x > x0) & (x < x1) & (y > ylo - ext) & (y < yhi - 0.25)
    return m.reshape(H_, W_)
DYN = _dyn_mask() if os.environ.get("NODYN") is None else np.zeros_like(DF, bool)

DYNQ = _dyn_mask(float(os.environ.get("DYN_EXT", "1.0"))) if os.environ.get("NODYN") is None else DYN

DF_STATIC = DFS[0].copy(); CARHIT = np.zeros((H_, W_), np.uint16); CAR = {"near": np.zeros((H_, W_), bool), "t": 0.0, "n": 0}
ONLINE_CARS = os.environ.get("NOCARS") is None
def dyn(P, L):
    i = np.clip(((P - O) / RES).astype(int), 0, [W_ - 1, H_ - 1]); return DYNQ[i[:, 1], i[:, 0]] & ~(CAR["near"][i[:, 1], i[:, 0]] & (L == 0))
def learn_cars(B3, x, y, th):
    B, L = split(B3); c, s = math.cos(th), math.sin(th); P = B @ np.array([[c, s], [-s, c]]) + [x, y]
    i = np.clip(((P - O) / RES).astype(int), 0, [W_ - 1, H_ - 1]); k = (L == 0) & DYN[i[:, 1], i[:, 0]]
    if k.any(): u = np.unique(i[k], axis=0); CARHIT[u[:, 1], u[:, 0]] = np.minimum(CARHIT[u[:, 1], u[:, 0]] + 1, 60000)
def rebuild_cars():
    occ = (CARHIT >= 8) & DYN; nc = int(occ.sum())
    if nc == 0 or nc == CAR["n"]: return
    CAR["n"] = nc; dfd = np.minimum(distance_transform_edt(~occ) * RES, 0.6); D0 = np.minimum(DF_STATIC, dfd)
    DFS[0] = D0; GXS[0] = sobel(D0, 1) / (8 * RES); GYS[0] = sobel(D0, 0) / (8 * RES); CAR["near"] = dfd < 0.3
def sample(P, L=None):

    L = np.zeros(len(P), int) if L is None else L
    f = (P - O) / RES; i = np.clip(f.astype(int), 0, [W_ - 2, H_ - 2]); u, v = f[:, 0] - i[:, 0], f[:, 1] - i[:, 1]; u, v = np.clip(u, 0, 1), np.clip(v, 0, 1)
    bl = lambda A: A[L, i[:, 1], i[:, 0]] * (1 - u) * (1 - v) + A[L, i[:, 1], i[:, 0] + 1] * u * (1 - v) + A[L, i[:, 1] + 1, i[:, 0]] * (1 - u) * v + A[L, i[:, 1] + 1, i[:, 0] + 1] * u * v
    return bl(DFS), bl(GXS), bl(GYS)
def split(B):

    return (B[:, :2], B[:, 2].astype(int)) if B.shape[1] == 3 else (B, np.zeros(len(B), int))
def quality(B, x, y, th):

    B, L = split(B); c, s = math.cos(th), math.sin(th); d = sample(B @ np.array([[c, s], [-s, c]]) + [x, y], L)[0]; near = (d < 0.6) & ~dyn(B @ np.array([[c, s], [-s, c]]) + [x, y], L)
    S_Q["nuse"] = int(near.sum())
    return float(np.mean(d[near] < 0.15)) if near.sum() >= 20 else float('nan'), int((d < 0.15).sum())
S_Q = {"nuse": 0}
MM_RATE = float(os.environ.get("MM_RATE", "0.2")); MM_MV = float(os.environ.get("MM_MV", "1.0"))
def match(B3, x, y, th, limit=None):
    B, L = split(B3); x0, y0, th0 = x, y, th; Hs = None
    for _ in range(15):
        c, s = math.cos(th), math.sin(th); P = B @ np.array([[c, s], [-s, c]]) + [x, y]
        d, gx, gy = sample(P, L); w = np.where(d < 0.2, 1.0, 0.2 / np.maximum(d, 1e-6)) * WL[L]; w[d >= 0.55] = 0
        w[dyn(P, L)] = 0
        dPdth = np.stack([-s * B[:, 0] - c * B[:, 1], c * B[:, 0] - s * B[:, 1]], 1)
        J = np.stack([gx, gy, gx * dPdth[:, 0] + gy * dPdth[:, 1]], 1); A = (J * w[:, None]).T @ J; b = (J * w[:, None]).T @ d
        ev, V = np.linalg.eigh(A + np.diag([1e-6, 1e-6, 1e-6])); good = ev > 0.005 * ev.max()
        dx = -(V[:, good] @ ((V[:, good].T @ b) / ev[good])); dx = np.clip(dx, -0.1, 0.1); x, y, th = x + dx[0], y + dx[1], th + dx[2]; Hs = good
        if np.abs(dx).max() < 1e-4: break
    if limit is not None:
        dl, da = limit; v = np.array([x - x0, y - y0]); n_ = np.linalg.norm(v)
        if n_ > dl: x, y = x0 + v[0] * dl / n_, y0 + v[1] * dl / n_
        th = th0 + max(-da, min(da, math.remainder(th - th0, 2 * math.pi)))
    q, ninl = quality(B3, x, y, th)
    return x, y, th, q
def global_search(B, hint=None):

    B3 = B; Bs3 = B[np.random.default_rng(0).choice(len(B), min(len(B), 160), replace=False)]; Bs, Ls = split(Bs3)
    def score(C, yaws, Bs, Ls, sg):
        sc = np.zeros((len(C), len(yaws)))
        for k, th in enumerate(yaws):
            c, s = math.cos(th), math.sin(th); Pr = Bs @ np.array([[c, s], [-s, c]])
            for i0 in range(0, len(C), 2000):
                P = (C[i0:i0 + 2000, None, :] + Pr[None]).reshape(-1, 2); f = ((P - O) / RES).astype(int); f = np.clip(f, 0, [W_ - 1, H_ - 1])
                d = DFS[np.tile(Ls, len(P) // len(Bs)), f[:, 1], f[:, 0]].reshape(-1, len(Bs)); sc[i0:i0 + 2000, k] = np.exp(-(d / sg) ** 2).mean(1)
        return sc

    _t = [time.time()]
    rr, cc = np.mgrid[:H_, :W_]; free = np.argwhere((DF > 0.3) & (DF < 3.0) & (rr % 10 == 0) & (cc % 10 == 0))
    C1 = O + (free[:, ::-1] + 0.5) * RES; y1 = np.radians(np.arange(0, 360, 10)); m60 = min(len(Bs), 60)
    s1 = score(C1, y1, Bs[:m60], Ls[:m60], 0.35); top = np.argsort(s1.ravel())[::-1][:60]
    C, yaws, rows = [], np.radians(np.arange(0, 360, 5)), []
    for q in top:
        i, k = divmod(q, len(y1))
        for dx in (-0.25, 0, 0.25):
            for dy in (-0.25, 0, 0.25): C.append(C1[i] + [dx, dy]); rows.append(k)
    C = np.array(C); sc = np.full((len(C), len(yaws)), -1.0); full = score(C, yaws, Bs, Ls, 0.15)
    for j, k in enumerate(rows):
        kk = [(2 * k + d) % len(yaws) for d in (-2, -1, 0, 1, 2)]; sc[j, kk] = full[j, kk]
    sc = np.maximum(sc, 0)
    _t.append(time.time()); idx = np.argsort(sc.ravel())[::-1][:300]; cands = []
    for q in idx:
        i, k = divmod(q, len(yaws)); p = (C[i, 0], C[i, 1], yaws[k])
        if all(math.hypot(p[0] - c_[0], p[1] - c_[1]) > 1.0 or abs(math.remainder(p[2] - c_[2], 2 * math.pi)) > math.radians(30) for c_ in cands): cands.append(p)
        if len(cands) >= 25: break
    if hint is not None:
        for dx in (-0.4, 0, 0.4):
            for dy in (-0.4, 0, 0.4):
                for da in (-0.15, 0, 0.15): cands.append((hint[0] + dx, hint[1] + dy, hint[2] + da))
    ref = sorted([match(B3, *c_) for c_ in cands], key=lambda r: -(r[3] if r[3] == r[3] else 0))
    _t.append(time.time()); print(f"[계산시간] 시작위치: 훑기 {_t[1]-_t[0]:.1f}초, 다듬기 {_t[2]-_t[1]:.1f}초 (점 {len(B3)}개, 칸 {len(free)}+{len(C)})", flush=True)
    best = ref[0]; second = next((r for r in ref[1:] if math.hypot(r[0] - best[0], r[1] - best[1]) > 1.0 or abs(math.remainder(r[2] - best[2], 2 * math.pi)) > math.radians(30)), (0, 0, 0, 0.0))
    if best[3] > 0.7 and best[3] - second[3] > 0.08: return best[:3], best[3], second[3], "확실"
    if hint is not None:
        ref = sorted(ref, key=lambda r: -((r[3] if r[3] == r[3] else 0) * 1000 + quality(B3, *r[:3])[1]))
        close = [r for r in ref if r[3] > best[3] - 0.08 and math.hypot(r[0] - hint[0], r[1] - hint[1]) < 2.0 and abs(math.remainder(r[2] - hint[2], 2 * math.pi)) < math.radians(45)]
        if close and close[0][3] > 0.7: return close[0][:3], close[0][3], second[3], "후보 비슷 → 출발 위치 정보로 고름"
    if hint is not None and os.environ.get("WEBRTC_EMU") is not None:
        close = [r for r in ref if r[3] > best[3] - 0.25 and math.hypot(r[0] - hint[0], r[1] - hint[1]) < 1.5 and abs(math.remainder(r[2] - hint[2], 2 * math.pi)) < math.radians(30)]
        if close and close[0][3] > 0.6: return close[0][:3], close[0][3], second[3], "애매 → 출발점 근처 최선 (무선)"
    return best[:3], best[3], second[3], "애매함"

rclpy.init(); n = rclpy.create_node("map_match", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=SIM)])
buf = Buffer(); TransformListener(buf, n, spin_thread=True); br = TransformBroadcaster(n)
p_match = n.create_publisher(Float32, "/loc/match", 10); p_pose = n.create_publisher(PoseWithCovarianceStamped, "/loc/pose", 10); p_init = n.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
S = {"mo": None, "amcl": None, "bad_since": None, "t_sync": time.time(), "n": 0}
def comp(a, b): c, s = math.cos(a[2]), math.sin(a[2]); return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])
def inv(a): c, s = math.cos(a[2]), math.sin(a[2]); return (-(c * a[0] + s * a[1]), -(-s * a[0] + c * a[1]), -a[2])
def on_amcl(m):
    p = m.pose.pose; S["amcl"] = (p.position.x, p.position.y, 2 * math.atan2(p.orientation.z, p.orientation.w))
n.create_subscription(PoseWithCovarianceStamped, "/initialpose", lambda m: S.__setitem__("human", (m.pose.pose.position.x, m.pose.pose.position.y, 2 * math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w))) if S["mo"] is None else None, 10)
n.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", on_amcl, QoSProfile(depth=2, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
def odom_pose():
    t = buf.lookup_transform("odom", "base_footprint", rclpy.time.Time()); q = t.transform.rotation
    return (t.transform.translation.x, t.transform.translation.y, 2 * math.atan2(q.z, q.w))
def pub_tf(stamp):
    mo = S["mo"]; t = TransformStamped(); t.header.stamp = stamp; t.header.frame_id = "map"; t.child_frame_id = "odom"
    t.transform.translation.x, t.transform.translation.y = mo[0], mo[1]; t.transform.rotation.z, t.transform.rotation.w = math.sin(mo[2] / 2), math.cos(mo[2] / 2); br.sendTransform(t)
def on_scan(sc):
    _t0 = time.perf_counter()
    _on_scan(sc)
    S.setdefault('dt', []).append((time.perf_counter() - _t0) * 1000)
    if len(S['dt']) >= 100: print(f"[계산시간] 스캔 매칭 평균 {np.mean(S['dt']):.1f} ms, 최대 {np.max(S['dt']):.1f} ms", flush=True); S['dt'] = []
def _on_scan(sc):
    try: od = odom_pose()
    except Exception: return
    r = np.array(sc.ranges); a = sc.angle_min + np.arange(len(r)) * sc.angle_increment; k = np.isfinite(r) & (r < 15)
    B = np.stack([r[k] * np.cos(a[k]), r[k] * np.sin(a[k]), np.zeros(k.sum())], 1)
    if S.get("hi") is not None and len(DFS) > 1 and abs((sc.header.stamp.sec + sc.header.stamp.nanosec * 1e-9) - S["hi_t"]) < 0.3:
        h = S["hi"]; B = np.concatenate([B, np.stack([h[:, 0], h[:, 1], np.ones(len(h))], 1)])
    if S["mo"] is None:
        if GLOBAL and not S.get("gdone"):
            if len(B) < 40: return
            np.save(os.path.expanduser("~/map_sim/nav/logs/global_B.npy"), B); t0 = time.time(); pose0, sc1, sc2, why = global_search(B, HINT); S["gdone"] = True
            print(f">>> 시작 위치 자동 찾기 ({time.time()-t0:.1f}초): ({pose0[0]:.2f}, {pose0[1]:.2f}) {math.degrees(pose0[2]):.0f}°  일치 {sc1*100:.0f}% (2등 {sc2*100:.0f}%) → {why}", flush=True)
            if why == "애매함": print("!! 위치가 애매해서 자동 시작 안 함 — RViz '2D Pose Estimate' 로 알려주세요", flush=True); return
            S["mo"] = comp(pose0, inv(od)); S["t_sync"] = 0.0
        elif GLOBAL:
            if S.get("human") is None: return
            S["mo"] = comp(S["human"], inv(od)); print("사람이 준 위치로 시작", flush=True)
        else:
            if S["amcl"] is None: return
            S["mo"] = comp(S["amcl"], inv(od)); print("AMCL 값으로 시작", flush=True)
    pred = comp(S["mo"], od); now = time.time()
    po = S.get("od_prev"); S["od_prev"] = (od, now)
    wz = abs(math.remainder(od[2] - po[0][2], 2 * math.pi)) / max(now - po[1], 1e-3) if po else 0.0
    S["turn_t"] = now if wz > 0.2 else S.get("turn_t", 0.0)
    if now - S["turn_t"] < 0.6: B = B[:0]
    if len(B) >= 30:
        dts = min(max(now - S.get("t_corr", now - 0.07), 0.02), 0.3); S["t_corr"] = now
        lo_ = S.get("od_corr"); S["od_corr"] = od; mv = math.hypot(od[0] - lo_[0], od[1] - lo_[1]) if lo_ else 0.0
        S.setdefault("t_first", now)
        dl = min(0.05, MM_RATE * dts) if now - S["t_first"] < 10 else min(0.05, MM_RATE * dts, MM_MV * mv if MM_MV > 0 and S.get("ok_last", 1.0) >= 0.6 else 1.0)
        x, y, th, ok = match(B, *pred, limit=(dl, math.radians(1.0) if dl > 0.001 else 0.0))
        q_pred = quality(B, *pred)[0]; nuse = S_Q["nuse"]
        if q_pred == q_pred and q_pred < 0.4 and nuse >= 50:
            x2, y2, th2, ok2 = match(B, *pred)
            if ok2 == ok2 and ok2 > 0.8 and math.hypot(x2 - pred[0], y2 - pred[1]) < 1.0: x, y, th, ok = x2, y2, th2, ok2; print(f"!! 위치 크게 다시 맞춤 ({math.hypot(x2 - pred[0], y2 - pred[1])*100:.0f} cm)", flush=True)
        if not (ok == ok and q_pred == q_pred) or nuse < 25: pose, ok = pred, S.get("ok_last", 1.0)
        elif ok > 0.6 or ok > q_pred + 0.05:
            S["mo"] = comp((x, y, th), inv(od)); pose = (x, y, th)
        else:
            pose = pred; ok = q_pred
    else: pose, ok = pred, (S.get("ok_last", 1.0) if len(B) == 0 else 0.0)
    S["ok_last"] = ok
    if ONLINE_CARS and len(B) and ok == ok and ok >= 0.85 and S_Q["nuse"] >= 40 and S.get("gdone", True):
        learn_cars(B, *pose)
        if now - CAR["t"] > 2.0: CAR["t"] = now; t_r = time.time(); n0 = CAR["n"]; rebuild_cars(); (CAR["n"] != n0 and S.setdefault("car_log", 0) < 5 and (S.__setitem__("car_log", S["car_log"] + 1), print(f"[차 배우기] 차 칸 {CAR['n']}개 ({(time.time()-t_r)*1000:.0f} ms)", flush=True)))
    if os.environ.get("MMDBG") and len(B) and now - S.get("t_dbg", 0) > 2.0:
        S["t_dbg"] = now; S["k_dbg"] = S.get("k_dbg", 0) + 1; os.makedirs(os.environ["MMDBG"], exist_ok=True)
        np.savez(f'{os.environ["MMDBG"]}/b{S["k_dbg"]:04d}.npz', B=B, pred=pred, pose=pose, ok=ok, nuse=S_Q["nuse"], t=sc.header.stamp.sec + sc.header.stamp.nanosec * 1e-9)
    if S["amcl"] is not None and len(B) and now - S.get("t_amcl_chk", 0) > 0.5:
        S["t_amcl_chk"] = now
        dd = math.hypot(S["amcl"][0] - pose[0], S["amcl"][1] - pose[1])
        ok_amcl = quality(B, *S["amcl"])[0]; ok_amcl = ok_amcl if ok_amcl == ok_amcl else 0.0
        if dd > 0.5 and ok_amcl > ok + 0.2:
            S["bad_since"] = S["bad_since"] or now
            if now - S["bad_since"] > 3: S["mo"] = comp(S["amcl"], inv(od)); S["bad_since"] = None; print("!! 스캔 매칭이 AMCL 과 어긋남 → AMCL 값으로 다시 시작", flush=True)
        else: S["bad_since"] = None
    if now - S["t_sync"] > 5 and ok > 0.7:
        S["t_sync"] = now; m = PoseWithCovarianceStamped(); m.header.frame_id = "map"; m.header.stamp = sc.header.stamp
        m.pose.pose.position.x, m.pose.pose.position.y = pose[0], pose[1]; m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
        c = [0.0] * 36; c[0] = c[7] = 0.05 ** 2; c[35] = math.radians(2) ** 2; m.pose.covariance = c; p_init.publish(m)
    pub_tf(sc.header.stamp); p_match.publish(Float32(data=float(ok)))
    m = PoseWithCovarianceStamped(); m.header.frame_id = "map"; m.header.stamp = sc.header.stamp; m.pose.pose.position.x, m.pose.pose.position.y = pose[0], pose[1]
    m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2); p_pose.publish(m)
def on_high(sc):
    r = np.array(sc.ranges); a = sc.angle_min + np.arange(len(r)) * sc.angle_increment; k = np.isfinite(r) & (r < 15)
    S["hi"] = np.stack([r[k] * np.cos(a[k]), r[k] * np.sin(a[k])], 1); S["hi_t"] = sc.header.stamp.sec + sc.header.stamp.nanosec * 1e-9
n.create_subscription(LaserScan, "/scan_high", on_high, 10)
n.create_subscription(LaserScan, "/scan", on_scan, 10)
def keep_tf():
    if S["mo"] is not None: pub_tf(n.get_clock().now().to_msg())
n.create_timer(0.1, keep_tf)
rclpy.spin(n)
