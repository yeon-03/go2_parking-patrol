#!/usr/bin/env python3

import os, sys, json, math, time, select, termios, tty
if "--isaac" in sys.argv:
    os.environ.update(ROS_DOMAIN_ID="161", RMW_IMPLEMENTATION="rmw_cyclonedds_cpp", CYCLONEDDS_URI="file://" + os.path.expanduser("~/map_sim/nav/cyclone_local.xml")); os.environ.pop("ROS_LOCALHOST_ONLY", None)
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32
from unitree_api.msg import Request
GO = "--go" in sys.argv; VX, VY, WZ = 0.30, 0.20, 0.6
rclpy.init(); n = rclpy.create_node("go2_cmd_bridge")
pub = n.create_publisher(Request, "/api/sport/request", 10)
S = {"cmd": None, "t_cmd": 0.0, "t_pose": 0.0, "t_scan": 0.0, "match": 1.0, "ahead": 99.0, "t_badmatch": None, "std": 9.0, "armed": False, "moving": False, "last_print": 0.0}
def send(api, param=""):
    if not GO: return
    r = Request(); r.header.identity.id = int(time.time() * 1000) % 2147483647; r.header.identity.api_id = api; r.parameter = param; pub.publish(r)
def stop(why):
    for _ in range(3): send(1003)
    if S["moving"] or S["armed"]: print(f"\n>>> 정지: {why}", flush=True)
    S["moving"] = False
def on_cmd(m): S["cmd"] = m; S["t_cmd"] = time.time()
def on_pose(m): c = m.pose.covariance; S["std"] = math.sqrt(max(c[0], c[7])); S["t_pose"] = time.time()
n.create_subscription(Float32, "/patrol/near", lambda m: (S.__setitem__("near", m.data), S.__setitem__("t_near", time.time())), 10)
n.create_subscription(Float32, "/patrol/rot_ok", lambda m: (S.__setitem__("rot_ok", int(m.data)), S.__setitem__("t_rot", time.time())), 10); n.create_subscription(Float32, "/patrol/ahead", lambda m: (S.__setitem__("ahead", m.data), S.__setitem__("t_ahead", time.time())), 10); n.create_subscription(Float32, "/loc/match", lambda m: S.__setitem__("match", m.data), 10); n.create_subscription(LaserScan, "/scan", lambda m: S.__setitem__("t_scan", time.time()), 10); n.create_subscription(Twist, "/nav/cmd_vel", on_cmd, 10); n.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", on_pose, QoSProfile(depth=2, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
clip = lambda v, a: max(-a, min(a, v))
tty_ok = sys.stdin.isatty(); old = termios.tcgetattr(sys.stdin) if tty_ok else None
if tty_ok: tty.setcbreak(sys.stdin.fileno())
if "--auto" in sys.argv and "--isaac" in sys.argv: S["armed"] = True
print(f"=== Go2 명령 다리 ({'실제 전송' if GO else '연습: 전송 안 함'}) === 정지 상태. g=출발 허용  space=정지  x=종료", flush=True)
try:
    while rclpy.ok():
        rclpy.spin_once(n, timeout_sec=0.05); now = time.time()
        if tty_ok and select.select([sys.stdin], [], [], 0)[0]:
            k = sys.stdin.read(1)
            if k in "gGㅎ": S["armed"] = True; print("\n>>> 출발 허용 (space 로 즉시 정지)", flush=True)
            elif k == " ": S["armed"] = False; stop("space")
            elif k in "xXㅌ": break
        if not S["armed"]: continue
        S["t_badmatch"] = (S["t_badmatch"] or now) if S["match"] < 0.4 else None
        why = None
        if S["t_pose"] == 0.0: why = "AMCL 위치 아직 없음"
        elif now - S["t_scan"] > 0.5: why = "라이다 스캔 끊김"
        elif S["std"] > 0.4 and S["match"] < 0.6: why = f"AMCL 흩어짐 {S['std']:.2f} m (일치율 {S['match']*100:.0f}%)"
        elif S["match"] < 0.4 and S["t_badmatch"] and now - S["t_badmatch"] > 1.0: why = f"지도와 스캔 불일치 ({S['match']*100:.0f}%) — 위치를 확인하세요"
        elif S["cmd"] is None or now - S["t_cmd"] > 0.3: why = "Nav2 명령 없음/끊김 (목표 도착 또는 대기)"
        if why:
            if S["moving"]: stop(why)
            continue
        c = S["cmd"]; vx = clip(max(c.linear.x, 0.0), VX); vy = clip(c.linear.y, VY); wz = clip(c.angular.z, WZ)
        if abs(vx) + abs(vy) + abs(wz) < 1e-3:
            if S["moving"]: stop("Nav2 가 0 속도")
            continue
        if vx > 0 and time.time() - S.get("t_ahead", 0) > 0.5:
            if S["moving"]: stop("장애물 감지기 신호 없음")
            continue
        nr = S.get("near", 99.0) if time.time() - S.get("t_near", 0) < 1.0 else 99.0
        ro = S.get("rot_ok", 3) if time.time() - S.get("t_rot", 0) < 1.0 else 3
        dir_ok = bool(ro & (1 if wz > 0 else 2))

        rot_blk = abs(wz) > 0.05 and ((abs(vx) < 0.05 and not dir_ok) or nr < 0.25)
        if rot_blk:
            wz = 0.0
            if now - S.get("t_near_print", 0) > 2: S["t_near_print"] = now; print(f"\n>>> 회전 막음: {S['near']:.2f} m 안 장애물, 가능 방향 {ro}", flush=True)
            if abs(vy) + abs(vx) < 1e-3:
                if S["moving"]: stop("제자리 회전 막음")
                continue
        if vx > 0 and S["ahead"] < 0.6: vx = min(vx, max(0.06, 0.5 * (S["ahead"] - 0.25) + 0.06))
        if vx > 0 and S["ahead"] < 0.25:
            vx = 0.0
            if abs(vy) + abs(wz) < 1e-3:
                if S["moving"]: stop(f"앞 {S['ahead']:.2f} m 장애물")
                continue
        send(1008, json.dumps({"x": round(vx, 3), "y": round(vy, 3), "z": round(wz, 3)})); S["moving"] = True
        if now - S["last_print"] > 0.5:
            S["last_print"] = now; print(f"\r{'보냄' if GO else '(연습)'} 앞 {vx:.2f} m/s 옆 {vy:.2f} 회전 {wz:.2f} rad/s | AMCL 흩어짐 {S['std']*100:.0f} cm   ", end="", flush=True)
except KeyboardInterrupt: pass
finally:
    if old is not None: termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
    for _ in range(5): send(1003); time.sleep(0.05)
    print("\nStopMove 전송, 종료", flush=True)
