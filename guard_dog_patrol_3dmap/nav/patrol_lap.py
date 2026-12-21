#!/usr/bin/env python3

import os, sys, json, math, time, csv
if "--isaac" in sys.argv:
    os.environ.update(ROS_DOMAIN_ID="161", RMW_IMPLEMENTATION="rmw_cyclonedds_cpp", CYCLONEDDS_URI="file://" + os.path.expanduser("~/map_sim/nav/cyclone_local.xml")); os.environ.pop("ROS_LOCALHOST_ONLY", None)
import numpy as np, rclpy
from rclpy.action import ActionClient
from geometry_msgs.msg import Twist, PoseStamped
from nav2_msgs.action import NavigateToPose
from tf2_ros import Buffer, TransformListener
arg = lambda k, d: type(d)(sys.argv[sys.argv.index(k) + 1]) if k in sys.argv else d
HOLD, LAPS = arg("--hold", 3.0), arg("--laps", 1)
Z = json.load(open(os.path.expanduser("~/map_sim/nav/zones_v2.json"))); W = {k: np.array(v) for k, v in Z["walk"].items()}
yx = Z["aisle_yaw_rad"]; ex = np.array([math.cos(yx), math.sin(yx)]); ey = np.array([-ex[1], ex[0]])

def slot_c(s): return np.mean(np.array(s["corners"]), 0)
low = sorted([s for s in Z["slots"] if s["id"].startswith("아래")], key=lambda s: (slot_c(s) - W["A"]) @ ex)
up = sorted([s for s in Z["slots"] if s["id"].startswith("위")], key=lambda s: -((slot_c(s) - W["A"]) @ ex))
plan = [("go", W["A"], yx, "A")]
for s in low: plan.append(("look", W["A"] + ((slot_c(s) - W["A"]) @ ex) * ex, yx, s["id"], yx - math.pi / 2, slot_c(s)))
plan += [("go", W["B"], yx, "B"), ("go", W["C"], yx + math.pi / 2, "C")]
for s in up: plan.append(("look", W["D"] + ((slot_c(s) - W["D"]) @ ex) * ex, yx + math.pi, s["id"], yx + math.pi / 2, slot_c(s)))
plan += [("go", W["D"], yx + math.pi, "D"), ("go", W["A"], yx - math.pi / 2, "A")]
rclpy.init(); n = rclpy.create_node("patrol_lap"); buf = Buffer(); TransformListener(buf, n, spin_thread=False)
nav = ActionClient(n, NavigateToPose, "navigate_to_pose"); cmd = n.create_publisher(Twist, "/nav/cmd_vel", 10)
TRUE = {"p": None}; n.create_subscription(PoseStamped, "/sim/true_pose", lambda m: TRUE.__setitem__("p", (m.pose.position.x, m.pose.position.y, 2 * math.atan2(m.pose.orientation.z, m.pose.orientation.w))), 10)
LOG = os.path.expanduser(f"~/map_sim/nav/logs/patrol_{time.strftime('%m%d_%H%M%S')}.csv"); lf = open(LOG, "w"); lw = csv.writer(lf)
lw.writerow(["t", "kind", "name", "goal_x", "goal_y", "amcl_x", "amcl_y", "amcl_yaw_deg", "true_x", "true_y", "true_yaw_deg", "result"])
wrap = lambda a: (a + math.pi) % (2 * math.pi) - math.pi
def spin(s=0.05): rclpy.spin_once(n, timeout_sec=s)
def pose():
    for _ in range(40):
        try:
            t = buf.lookup_transform("map", "base_footprint", rclpy.time.Time()); q = t.transform.rotation
            return t.transform.translation.x, t.transform.translation.y, 2 * math.atan2(q.z, q.w)
        except Exception: spin()
    return None
def log(kind, name, g, res):
    p = pose() or (np.nan,) * 3; tp = TRUE["p"] or (np.nan,) * 3
    lw.writerow([f"{time.time():.1f}", kind, name, f"{g[0]:.2f}", f"{g[1]:.2f}", f"{p[0]:.3f}", f"{p[1]:.3f}", f"{math.degrees(p[2]):.1f}", f"{tp[0]:.3f}", f"{tp[1]:.3f}", f"{math.degrees(tp[2]):.1f}", res]); lf.flush()
    if TRUE["p"]: print(f"   위치 오차(실제-목표) {math.hypot(tp[0]-g[0], tp[1]-g[1])*100:.0f} cm, AMCL 오차 {math.hypot(tp[0]-p[0], tp[1]-p[1])*100:.0f} cm", flush=True)
CM = {"g": None}
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
n.create_subscription(OccupancyGrid, "/global_costmap/costmap", lambda m: CM.__setitem__("g", m), QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
OB = {"p": np.zeros((0, 2)), "t": 0.0}
from sensor_msgs.msg import PointCloud2
MEM = {}
def on_obs(m):
    P = np.frombuffer(m.data, np.float32).reshape(-1, 3)[:, :2].copy(); OB.update(p=P, t=time.time())
    for c in map(tuple, np.floor(P / 0.1).astype(int)): MEM[c] = time.time()
n.create_subscription(PointCloud2, "/patrol/obstacles", on_obs, 10)
from scipy.ndimage import label
def obstacle_boxes():

    now = time.time(); [MEM.pop(k) for k in [k for k, v in MEM.items() if now - v > 20]]
    if not MEM: return []
    C = np.array(list(MEM.keys())); lo = C.min(0); G = np.zeros(C.max(0) - lo + 1, bool); G[tuple((C - lo).T)] = True
    from scipy.ndimage import binary_dilation; L, nL = label(binary_dilation(G, iterations=2))
    out = []
    for i in range(1, nL + 1):
        Ci = C[L[tuple((C - lo).T)] == i]
        if len(Ci) >= 3: out.append(((Ci.min(0)) * 0.1, (Ci.max(0) + 1) * 0.1))
    return out
def blocked(xy, rad=0.25):

    if time.time() - OB["t"] < 0.5 and len(OB["p"]) and (np.linalg.norm(OB["p"] - np.array(xy), axis=1) < 0.45).sum() >= 3: return True
    for lo, hi in obstacle_boxes():
        if (np.array(xy) > lo - 0.3).all() and (np.array(xy) < hi + 0.3).all(): return True
    g = CM["g"]
    if g is None: return False
    G = np.array(g.data, dtype=np.int16).reshape(g.info.height, g.info.width); res = g.info.resolution
    c = ((np.array(xy) - [g.info.origin.position.x, g.info.origin.position.y]) / res).astype(int); k = int(rad / res) + 1
    sub = G[max(0, c[1] - k):c[1] + k + 1, max(0, c[0] - k):c[0] + k + 1]; yy, xx = np.mgrid[:sub.shape[0], :sub.shape[1]]
    return bool(((sub >= 100) & ((yy - min(k, c[1])) ** 2 + (xx - min(k, c[0])) ** 2 <= k * k)).any())
def snap(slot):

    p = pose(); print(f"   (사진 자리: {slot}, 위치 {p[0]:.2f},{p[1]:.2f})" if p else "", flush=True)
from std_msgs.msg import Float32MultiArray
MOV = {"hist": []}
def on_mov(m):
    d = np.array(m.data).reshape(-1, 4)
    if len(d): MOV["hist"].append((time.time(), d))
    MOV["hist"] = [h for h in MOV["hist"] if time.time() - h[0] < 1.5]
n.create_subscription(Float32MultiArray, "/patrol/moving", on_mov, 10)
REFUGE = [((np.array(q) - np.array(Z["site_to_map"]["site_center"])) @ np.array(Z["site_to_map"]["R"]).T + np.array(Z["site_to_map"]["t"])) for q in json.load(open(os.path.expanduser("~/map_sim/nav/garage_v2_nav_refuge.json")))] if os.path.exists(os.path.expanduser("~/map_sim/nav/garage_v2_nav_refuge.json")) else []
def mover_near(rad=7.0):

    p = pose()
    if p is None: return False
    pts = []
    for _, d in MOV["hist"]:
        dd = np.linalg.norm(d[:, :2] - p[:2], axis=1)
        if (dd < rad).any(): pts.append(d[dd.argmin(), :2])
    return len(pts) >= 3 and np.linalg.norm(pts[-1] - pts[0]) > 0.8
def take_refuge():

    p = pose()
    if p is None: return
    mv = np.concatenate([d[:, :2] for _, d in MOV["hist"]]) if MOV["hist"] else np.zeros((0, 2))
    m0 = mv[np.linalg.norm(mv - p[:2], axis=1).argmin()] if len(mv) else None
    ok = []
    for q in REFUGE:
        v1 = np.array(q) - p[:2]; d1 = np.linalg.norm(v1)
        if m0 is None: ok.append((d1, q)); continue
        v2 = m0 - p[:2]; cosang = v1 @ v2 / max(d1 * np.linalg.norm(v2), 1e-6)
        if d1 < 0.4 * np.linalg.norm(np.array(q) - m0) and cosang < 0.9 and d1 < 6.0: ok.append((d1, q))
    t0 = time.time()
    if ok:
        rf = min(ok)[1]; print(f"   ▲ 사람/차 진입 감지 → 대피 칸 ({rf[0]:.1f}, {rf[1]:.1f}) 으로 비켜 섬", flush=True); go(rf, yx, "대피", watch=False)
    else:
        print("   ▲ 사람/차 진입 감지 → 안전한 대피 칸 없음, 그 자리 정지", flush=True); cmd.publish(Twist())
    quiet = time.time()
    while time.time() - t0 < 90:
        spin(0.1)
        if mover_near(6.0): quiet = time.time()
        if time.time() - quiet > 4: break
    print(f"   ▲ 통로 비었음 ({time.time()-t0:.0f}초 대기) → 순찰 이어서", flush=True)
def go(xy, yaw, name, watch=True):
    g = NavigateToPose.Goal(); g.pose.header.frame_id = "map"; g.pose.pose.position.x, g.pose.pose.position.y = map(float, xy)
    g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    nav.wait_for_server(); f = nav.send_goal_async(g)
    while not f.done(): spin()
    h = f.result()
    if not h.accepted: return "거절"
    r = h.get_result_async(); t0 = time.time()
    while not r.done():
        spin()
        if time.time() - t0 > 120: h.cancel_goal_async(); return "시간초과"
        if watch and REFUGE and mover_near():
            h.cancel_goal_async(); cmd.publish(Twist()); return "양보"
    return {4: "도착", 5: "취소", 6: "실패"}.get(r.result().status, str(r.result().status))
def sweep_blocked(rad=0.45):

    p = pose()
    if p is None: return True
    pts = [OB["p"]] if time.time() - OB["t"] < 1.0 and len(OB["p"]) else []
    now = time.time(); mem = [k for k, v in MEM.items() if now - v < 20]
    if mem: pts.append((np.array(mem) + 0.5) * 0.1)
    if not pts: return False
    P = np.concatenate(pts); dd = np.linalg.norm(P - p[:2], axis=1); k = dd < rad
    if k.sum() >= 4: print(f"   (회전 공간: {rad} m 안 장애물 점 {k.sum()}개, 가장 가까운 {dd.min():.2f} m, 위치 {np.round(P[k][:3], 2).tolist()})", flush=True)
    return bool(k.sum() >= 4)
def turn(yaw):
    t0 = time.time()
    while time.time() - t0 < 25:
        p = pose()
        if p is None: break
        e = wrap(yaw - p[2])
        if abs(e) < math.radians(5): break
        m = Twist(); m.angular.z = math.copysign(min(0.6, max(0.3, 1.2 * abs(e))), e); cmd.publish(m); spin(0.1)
    cmd.publish(Twist()); t1 = time.time()
    while time.time() - t1 < 0.6: spin()
    p = pose(); return abs(wrap(yaw - p[2])) if p else math.pi
print(f"=== 순찰 {LAPS}바퀴: 멈춤 지점 {sum(1 for p in plan if p[0]=='look')}곳, 보기 {HOLD}초.  기록 {LOG}", flush=True)
for _ in range(30): spin(0.1)
T0 = time.time(); SEEN = []
try:
    for lap in range(LAPS):
        for st in plan:
            if st[0] == "go":
                print(f"→ {st[3]} 로 이동", flush=True); r = go(st[1], st[2], st[3])
                k_ = -1; ny = 0
                while k_ < 2 and ny < 10:
                    if r == "양보": ny += 1; take_refuge(); r = go(st[1], st[2], st[3]); continue
                    k_ += 1
                    if r == "도착": break
                    print(f"   다시 시도 {k_+1} ({r})", flush=True); r = go(st[1], st[2], st[3])
                print(f"   {r}", flush=True); log("go", st[3], st[1], r)
                e = turn(st[2]); print(f"   방향 맞춤 오차 {math.degrees(e):.0f}°", flush=True)
            else:
                print(f"→ {st[3]} 칸 앞", flush=True)
                r = "막힘(지도)" if blocked(st[1]) else go(st[1], st[2], st[3])
                k_ = -1; ny = 0
                while k_ < 2 and ny < 10:
                    if r == "양보": ny += 1; take_refuge(); r = go(st[1], st[2], st[3]); continue
                    k_ += 1
                    if r == "도착" or r.startswith("막힘"): break
                    for _ in range(10): spin(0.1)
                    if blocked(st[1]): r = "막힘(지도)"; break
                    print(f"   다시 시도 {k_+1} ({r})", flush=True); r = go(st[1], st[2], st[3])
                if r == "도착" and sweep_blocked():
                    for _ in range(10): spin(0.1)
                    if sweep_blocked(): r = "회전 공간 없음"
                if r == "도착":
                    e = turn(st[4]); print(f"   도착, 칸 쪽으로 회전 (오차 {math.degrees(e):.0f}°), {HOLD}초 보기", flush=True); log("look", st[3], st[1], "확인")
                    SEEN.append((st[3], "확인")); t1 = time.time()
                    while time.time() - t1 < HOLD: spin()
                    turn(st[2])
                else:
                    print(f"   ■ {st[3]}: 접근 불가 — 앞 장애물로 번호판 인식 불가 ({r})", flush=True); log("look", st[3], st[1], "접근불가:" + r)
                    SEEN.append((st[3], "접근불가")); snap(st[3])
    REPORT = {"time": time.strftime("%F %T"), "slots": [{"slot": k, "status": v} for k, v in SEEN]}
    json.dump(REPORT, open(LOG.replace(".csv", "_결과.json"), "w"), ensure_ascii=False, indent=1)
except KeyboardInterrupt: print("중단", flush=True)
finally:
    cmd.publish(Twist()); print(f"=== 끝: {time.time()-T0:.0f}초.  기록 {LOG}", flush=True)
    names = [p[3] for p in plan if p[0] == "look"]; seen = {a: b for a, b in SEEN}
    print(f"=== 결과 파일: {LOG.replace('.csv', '_결과.json')}", flush=True)
    print("=== 칸 확인: " + "  ".join(f"{k}:{seen.get(k, '안감')}" for k in names), flush=True)
