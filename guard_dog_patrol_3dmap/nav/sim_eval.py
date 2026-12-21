#!/usr/bin/env python3

import os, sys, json, math, time, socket, struct, csv, numpy as np
os.environ.update(ROS_DOMAIN_ID="161", RMW_IMPLEMENTATION="rmw_cyclonedds_cpp", CYCLONEDDS_URI="file://" + os.path.expanduser("~/map_sim/nav/cyclone_local.xml")); os.environ.pop("ROS_LOCALHOST_ONLY", None)
import rclpy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Float32
from tf2_ros import Buffer, TransformListener
MOVER = "--mover" in sys.argv; OUT = sys.argv[1]; POP = (float(sys.argv[sys.argv.index("--popup") + 1]), float(sys.argv[sys.argv.index("--popup") + 2])) if "--popup" in sys.argv else None
Z = json.load(open(os.path.expanduser("~/map_sim/nav/zones_v2.json"))); R = np.array(Z["site_to_map"]["R"]); tt = np.array(Z["site_to_map"]["t"]); C0 = np.array(Z["site_to_map"]["site_center"])
tm = lambda q: (np.array(q) - C0) @ R.T + tt; ts = lambda p: (np.array(p) - tt) @ R + C0
rclpy.init(); n = rclpy.create_node("sim_eval"); buf = Buffer(); TransformListener(buf, n, spin_thread=True); S = {"true": None, "obs": None, "ahead": 99}
n.create_subscription(PoseStamped, "/sim/true_pose", lambda m: S.__setitem__("true", (m.pose.position.x, m.pose.position.y, 2 * math.atan2(m.pose.orientation.z, m.pose.orientation.w))), 10)
n.create_subscription(PointCloud2, "/patrol/obstacles", lambda m: S.__setitem__("obs", np.frombuffer(m.data, np.float32).reshape(-1, 3)[:, :2].copy()), 10)
n.create_subscription(Float32, "/patrol/ahead", lambda m: S.__setitem__("ahead", m.data), 10)
f = open(OUT, "w"); w = csv.writer(f); w.writerow(["t", "true_x", "true_y", "true_yaw", "est_x", "est_y", "est_yaw", "err_cm", "err_deg", "ahead"])
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
def box_aisle(x0, x1, y0, y1, h, kind=b"O"):
    Q = np.array([tm((x, y)) for x in (x0, x1) for y in (y0, y1)]); lo, hi = Q.min(0), Q.max(0)
    sock.sendto(kind + struct.pack("<5d", lo[0], hi[0], lo[1], hi[1], h), ("127.0.0.1", 47002))
STATIC = [(4.6, 6.4, -0.3, 0.3, 1.0), (10.0, 12.5, 0.9, 2.7, 1.5)]
MV = {"x": None, "t": None, "min": 99.0, "done": False}
pop_t = None; det_t = None; min_clear = 99.0; last = 0
while rclpy.ok():
    rclpy.spin_once(n, timeout_sec=0.05); now = time.time()
    if S["true"] is None: continue
    tq = ts(S["true"][:2])
    if POP and pop_t is None and 0 < POP[0] - tq[0] < 1.6 and abs(tq[1] - POP[1]) < 0.6:
        c = tm((POP[0], POP[1])); sock.sendto(b"O" + struct.pack("<5d", c[0] - 0.25, c[0] + 0.25, c[1] - 0.25, c[1] + 0.25, 1.7), ("127.0.0.1", 47002)); pop_t = now
        print(f"[시험] 사람 크기 장애물 등장: 통로 ({POP[0]}, {POP[1]}), 로봇과 {POP[0]-tq[0]:.2f} m", flush=True)
    if pop_t:
        cp = tm(POP)
        if det_t is None and S["obs"] is not None and len(S["obs"]) and (np.linalg.norm(S["obs"] - cp, axis=1) < 0.5).sum() >= 2:
            det_t = now; print(f"[시험] 장애물 감지까지 {(det_t-pop_t)*1000:.0f} ms", flush=True)
        dx = np.abs(ts(S["true"][:2]) - POP); gap = math.hypot(max(dx[0] - 0.25 - 0.37, 0), max(dx[1] - 0.25 - 0.175, 0)); min_clear = min(min_clear, gap)
    if MOVER and not MV["done"]:
        if MV["t"] is None and tq[1] > 1.2 and tq[0] < 11.5: MV["t"] = now; print(f"[시험] 움직이는 차 진입 (로봇 통로 x {tq[0]:.1f})", flush=True)
        if MV["t"] is not None and now - S.get("mv_last", 0) > 0.2:
            S["mv_last"] = now; x = -3.0 + (now - MV["t"]) * 1.0
            if x < 18: box_aisle(x - 4.5, x, 0.0, 1.8, 1.5, b"M")
            else:
                sock.sendto(b"M" + struct.pack("<5d", 0, 0, 0, 0, 0.0), ("127.0.0.1", 47002)); MV["done"] = True; print(f"[시험] 움직이는 차 나감. 차와 로봇 몸 사이 최소 거리 {MV['min']*100:.0f} cm", flush=True)
            dx = max(abs(tq[0] - (x - 2.25)) - 2.25 - 0.37, 0); dy = max(abs(tq[1] - 0.9) - 0.9 - 0.175, 0); MV["min"] = min(MV["min"], math.hypot(dx, dy))
    if now - last > 0.2:
        last = now
        try:
            t = buf.lookup_transform("map", "base_footprint", rclpy.time.Time()); q = t.transform.rotation; est = (t.transform.translation.x, t.transform.translation.y, 2 * math.atan2(q.z, q.w))
            e = math.hypot(est[0] - S["true"][0], est[1] - S["true"][1]) * 100; ea = math.degrees(abs(math.remainder(est[2] - S["true"][2], 2 * math.pi)))
            w.writerow([f"{now:.2f}", *[f"{v:.3f}" for v in S["true"]], *[f"{v:.3f}" for v in est], f"{e:.1f}", f"{ea:.2f}", f"{S['ahead']:.2f}"]); f.flush()
        except Exception: pass
    if pop_t and now - pop_t > 5 and not S.get("rep"):
        S["rep"] = 1; print(f"[시험] 사람 장애물과 몸 사이 최소 거리(대략) {min_clear*100:.0f} cm", flush=True)
