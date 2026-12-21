#!/usr/bin/env python3

import argparse, json, math, os, signal, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from unitree_api.msg import Request
from unitree_go.msg import SportModeState

API_BALANCE, API_STOP, API_EULER = 1002, 1003, 1007
ap = argparse.ArgumentParser()
ap.add_argument("--go", action="store_true", help="실제로 로봇에 보냄 (없으면 연습)")
ap.add_argument("--ang", type=float, default=10.0, help="최대 기울기(도), 기본 10")
ap.add_argument("--rate", type=float, default=20.0)
ap.add_argument("--hold", action="store_true", help="8방향으로 기울여 3초씩 멈춤 (가속 보정용)")
ap.add_argument("--max-tilt", type=float, default=25.0, help="실제 기울기 자동정지 기준(도)")
a = ap.parse_args()
A = math.radians(min(a.ang, 25.0))

def ramp(t, T):
    return 0.5 * (1 - math.cos(2 * math.pi * t / T)) if 0 <= t <= T else 0.0

PLAN = [("가만히", 4, lambda t: (0, 0, 0)),
        ("앞으로 숙이기", 5, lambda t: (0, A * ramp(t, 5), 0)),
        ("뒤로 젖히기", 5, lambda t: (0, -A * ramp(t, 5), 0)),
        ("오른쪽 기울이기", 5, lambda t: (A * ramp(t, 5), 0, 0)),
        ("왼쪽 기울이기", 5, lambda t: (-A * ramp(t, 5), 0, 0)),
        ("왼쪽 비틀기", 5, lambda t: (0, 0, A * ramp(t, 5))),
        ("오른쪽 비틀기", 5, lambda t: (0, 0, -A * ramp(t, 5))),
        ("원 그리기 x2", 12, lambda t: (A * 0.8 * math.sin(2 * math.pi * t / 6) * min(1, t / 2, (12 - t) / 2),
                                       A * 0.8 * math.cos(2 * math.pi * t / 6) * min(1, t / 2, (12 - t) / 2) - 0, 0)),
        ("가만히", 4, lambda t: (0, 0, 0))]
def hold(T=7.0, up=2.0, keep=3.0):
    return lambda t: (min(1, t / up) if t < up + keep else max(0, 1 - (t - up - keep) / (T - up - keep)))
if a.hold:
    PLAN = [("가만히", 4, lambda t: (0, 0, 0))]
    for nm, dr, dp in [("앞", 0, 1), ("앞-오른쪽", 0.7, 0.7), ("오른쪽", 1, 0), ("뒤-오른쪽", 0.7, -0.7),
                       ("뒤", 0, -1), ("뒤-왼쪽", -0.7, -0.7), ("왼쪽", -1, 0), ("앞-왼쪽", -0.7, 0.7)]:
        h = hold(); PLAN.append((nm + " 기울여 3초 멈춤", 7, lambda t, h=h, dr=dr, dp=dp: (A * dr * h(t), A * dp * h(t), 0)))
        PLAN.append(("원위치 2초", 2, lambda t: (0, 0, 0)))
    PLAN.append(("가만히", 4, lambda t: (0, 0, 0)))
TOTAL = sum(p[1] for p in PLAN)

class Tilt(Node):
    def __init__(self):
        super().__init__("tilt_test")
        self.pub = self.create_publisher(Request, "/api/sport/request", 10) if a.go else None
        self.st = None; self.st_t = 0.0; self.p0 = None
        self.create_subscription(SportModeState, "/sportmodestate", self.on_st, qos_profile_sensor_data)

    def on_st(self, m):
        self.st = m; self.st_t = time.time()

    def send(self, api, param=""):
        if not a.go:
            return
        r = Request(); r.header.identity.id = int(time.time() * 1000) % 2147483647
        r.header.identity.api_id = api; r.parameter = param; self.pub.publish(r)

    def euler(self, r, p, y):
        self.send(API_EULER, json.dumps({"x": float(r), "y": float(p), "z": float(y)}))

    def safe_stop(self, why):
        STOP["why"] = STOP["why"] or why
        print(f"\n■ 멈춤: {why} → 자세 원위치 + StopMove", flush=True)
        for _ in range(10):
            self.euler(0, 0, 0); rclpy.spin_once(self, timeout_sec=0.02)
        for _ in range(3):
            self.send(API_STOP); rclpy.spin_once(self, timeout_sec=0.02)

STOP = {"why": None}
signal.signal(signal.SIGTERM, lambda *_: STOP.update(why="SIGTERM"))
rclpy.init(); n = Tilt()
print(f"{'■ 실제 모드 (로봇에 보냄)' if a.go else '□ 연습 모드 (아무것도 안 보냄)'}  최대 {math.degrees(A):.0f}°, 총 {TOTAL}초", flush=True)
t0 = time.time()
while n.st is None and time.time() - t0 < 5:
    rclpy.spin_once(n, timeout_sec=0.1)
if n.st is None:
    print("로봇 상태(/sportmodestate) 수신 안 됨 → 중단"); sys.exit(1)
s = n.st; print(f"시작 상태: mode {s.mode}, 몸 높이 {s.body_height:.2f} m, rpy(도) {[round(math.degrees(v),1) for v in s.imu_state.rpy]}", flush=True)
if a.go and s.body_height < 0.25:
    print("로봇이 서 있지 않음(몸 높이 < 0.25 m) → 리모컨으로 세운 뒤 다시"); sys.exit(1)
n.p0 = list(s.position[:2]); rpy0 = list(s.imu_state.rpy)
if os.path.exists("/tmp/tilt_stop"):
    os.remove("/tmp/tilt_stop")
try:
    n.send(API_BALANCE); time.sleep(0.3)
    T0 = time.time(); last = ""
    while True:
        t = time.time() - T0
        if t >= TOTAL: break
        acc = 0
        for name, L, f in PLAN:
            if t < acc + L: cur = (name, f(t - acc)); break
            acc += L
        name, (r, p, y) = cur
        n.euler(r, p, y)
        rclpy.spin_once(n, timeout_sec=1 / a.rate)
        st = n.st; now = time.time()
        if name != last:
            print(f"  {t:5.1f}s  {name}", flush=True); last = name
        if STOP["why"]: n.safe_stop(STOP["why"]); break
        if os.path.exists("/tmp/tilt_stop"): n.safe_stop("정지 파일"); break
        if now - n.st_t > 0.5: n.safe_stop("로봇 상태 수신 끊김"); break
        tilt = max(abs(st.imu_state.rpy[0]), abs(st.imu_state.rpy[1]))
        if tilt > math.radians(a.max_tilt): n.safe_stop(f"기울기 {math.degrees(tilt):.0f}° 초과"); break
        if math.hypot(st.position[0] - n.p0[0], st.position[1] - n.p0[1]) > 0.25: n.safe_stop("몸 위치 0.25 m 넘게 이동"); break
        if a.go and st.body_height < 0.20: n.safe_stop("몸 높이 낮아짐"); break
    if not STOP["why"]:
        for _ in range(20):
            n.euler(0, 0, 0); rclpy.spin_once(n, timeout_sec=0.05)
        print("끝: 자세 원위치", flush=True)
except KeyboardInterrupt:
    n.safe_stop("Ctrl+C")
s = n.st; print(f"끝 상태: 몸 높이 {s.body_height:.2f} m, 위치 이동 {math.hypot(s.position[0]-n.p0[0], s.position[1]-n.p0[1]):.2f} m", flush=True)
rclpy.shutdown()
