#!/usr/bin/env python3
"""
imu_check — 로봇 방향값(IMU / 지금 쓰는 odom)이 믿을 만한지 확인 (받기만 함, 로봇을 움직이지 않음)

  ros2 run parking_guard imu_check
  로봇은 사람이 키보드/리모컨으로 움직임. 이 프로그램은 방향값과 마커만 기록
  보는 값: ① /go2/imu (sensor_msgs/Imu, go2_link 에 추가해야 나옴)  ② TF odom→base_link 방향  ③ 마커 (/parking/marker_raw, 기준)

시험 4가지 (메뉴에서 고름)
  1 가만히  : 로봇을 세워두고 60초. 방향값이 얼마나 혼자 돌아가는지
  2 돌았다 돌아오기 : 마커를 정면으로 보고 시작 → 오른쪽 90° → 다시 왼쪽 90° → 마커 정면에서 끝
                     마커로 잰 '실제로 돌아온 정도'와 방향값을 비교
  3 직진    : 10 m 정도 똑바로 걷고 끝. 방향값 변화, odom 거리 (줄자 값을 넣으면 거리 비율도)
  4 한 바퀴 : 마커를 정면으로 보고 시작 → 왼쪽으로 한 바퀴(360°) → 다시 마커 정면에서 끝. 회전 비율
결과: 경우 판정 (괜찮음 / 1 꾸준히 돎 / 2 회전 비율 틀림 / 3 들쭉날쭉 / 4 값 없음) + ~/parking_guard_logs/imu_check.csv
      + config/params.yaml 에 붙여 넣을 보정값 (p_odom_scale, p_yaw_per_m_deg, p_yaw_per_min_deg, p_turn_scale)
"""
import csv
import json
import math
import os
import threading
import time

import numpy as np
import rclpy
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
import tf2_ros

LOG = os.path.expanduser("~/parking_guard_logs/imu_check.csv")


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Rec:
    """방향값 기록 (각각 끊어지지 않게 이어 붙인 누적 각도)"""
    def __init__(self):
        self.t, self.v, self.last, self.acc = [], [], None, 0.0

    def add(self, t, yaw):
        if self.last is not None:
            self.acc += wrap(yaw - self.last)
        self.last = yaw
        self.t.append(t); self.v.append(self.acc)

    def reset(self):
        self.__init__()

    def span(self):
        return (self.v[-1] - self.v[0]) if len(self.v) > 1 else None

    def rate_per_min(self):
        if len(self.t) < 10:
            return None
        a, b = np.polyfit(np.array(self.t) - self.t[0], np.degrees(self.v), 1)
        return float(a * 60.0)

    def window_rates(self, win=15.0):
        """15초 구간마다 도는 속도 → 들쭉날쭉한지"""
        if len(self.t) < 20:
            return []
        t = np.array(self.t) - self.t[0]; v = np.degrees(self.v); out = []
        for s in np.arange(0, t[-1] - win + 1e-9, win):
            m = (t >= s) & (t < s + win)
            if m.sum() > 5:
                out.append(float(np.polyfit(t[m], v[m], 1)[0] * 60))
        return out


def main():
    rclpy.init()
    n = rclpy.create_node("imu_check")
    n.declare_parameter("imu_topic", "/go2/imu"); n.declare_parameter("marker", 11)
    n.declare_parameter("odom_frame", "odom"); n.declare_parameter("base_frame", "base_link")
    g = lambda k: n.get_parameter(k).value
    imu, tf, mk = Rec(), Rec(), []
    st = {"rec": False, "imu_seen": 0.0, "tf_seen": 0.0}
    tfb = tf2_ros.Buffer(); tf2_ros.TransformListener(tfb, n)
    from sensor_msgs.msg import Imu

    def on_imu(m):
        q = m.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        st["imu_seen"] = time.time()
        if st["rec"]:
            imu.add(time.time(), yaw)

    def on_mk(m):
        for o in json.loads(m.data):
            if int(o["id"]) == int(g("marker")) and st["rec"]:
                mk.append((time.time(), o["nyaw"], o["dist"]))
    q = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
    n.create_subscription(Imu, g("imu_topic"), on_imu, q)
    n.create_subscription(String, "/parking/marker_raw", on_mk, 10)

    def tf_tick():
        try:
            t = tfb.lookup_transform(g("odom_frame"), g("base_frame"), rclpy.time.Time())
        except Exception:
            return
        r = t.transform.rotation
        yaw = math.atan2(2 * (r.w * r.z + r.x * r.y), 1 - 2 * (r.y * r.y + r.z * r.z))
        st["tf_seen"] = time.time(); st["pos"] = (t.transform.translation.x, t.transform.translation.y)
        if st["rec"]:
            tf.add(time.time(), yaw)
    n.create_timer(0.05, tf_tick)
    threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()

    def mk_yaw(sel):
        """마커 면 방향(로봇 기준)의 중앙값. 로봇이 돌면 반대로 돔"""
        v = [x[1] for x in sel]
        return float(np.median(v)) if len(v) >= 3 else None

    results = {}
    print(__doc__.split("시험 4가지")[0])
    t_w = time.time()
    while time.time() - t_w < 6 and not (time.time() - st["imu_seen"] < 1 and time.time() - st["tf_seen"] < 1):
        time.sleep(0.2)
    print(f"수신 상태: IMU {'있음' if time.time() - st['imu_seen'] < 1 else '없음 (go2_link 에 IMU 추가 필요 → docs/go2_link_IMU추가.md)'}"
          f" · TF {'있음' if time.time() - st['tf_seen'] < 1 else '없음'}")
    try:
        while True:
            c = input("\n시험 고르기: 1 가만히(60초) / 2 돌았다 돌아오기 / 3 직진 / 4 한 바퀴 / q 끝내고 판정 > ").strip()
            if c == "q":
                break
            imu.reset(); tf.reset(); mk.clear()
            if c == "1":
                input("로봇을 세워 두고 Enter (60초 동안 건드리지 말기) ")
                st["rec"] = True; t0 = time.time()
                while time.time() - t0 < 60:
                    time.sleep(1); print(f"\r  {60 - int(time.time() - t0):2d}초 남음", end="", flush=True)
                st["rec"] = False; print()
                r = {k: (src.rate_per_min(), src.window_rates()) for k, src in (("imu", imu), ("tf", tf))}
                m = mk[:]
                mk_change = (math.degrees(wrap(mk_yaw(m[-10:]) - mk_yaw(m[:10]))) if len(m) >= 20 else None)
                for k, (rate, wins) in r.items():
                    if rate is not None:
                        print(f"  {k:3s}: 1분에 {rate:+.2f}° 돎  (15초 구간별 {', '.join(f'{w:+.1f}' for w in wins)})")
                if mk_change is not None:
                    print(f"  마커로 본 실제 회전: {mk_change:+.2f}° (0 에 가까워야 정상 = 로봇은 안 돎)")
                results.setdefault("still", []).append({k: v for k, v in r.items()})
                results.setdefault("still_mk", []).append(mk_change)
                row = ["가만히", r["imu"][0], r["tf"][0], mk_change, ""]
            elif c == "2":
                input(f"마커 {g('marker')} 를 정면으로 보게 세우고 Enter ")
                st["rec"] = True; t_start = time.time(); time.sleep(1.5)
                input("키보드로 오른쪽 90° 돌고 → 다시 왼쪽 90° 돌아서 마커 정면에 오면 Enter ")
                t_stop = time.time(); time.sleep(1.5); st["rec"] = False
                m = mk[:]
                # 시작 직후 1.5초, 끝 직후 1.5초에 본 마커만 (그 사이 지나가며 본 것은 안 씀)
                y0 = mk_yaw([x for x in m if t_start <= x[0] <= t_start + 1.5])
                y1 = mk_yaw([x for x in m if t_stop <= x[0] <= t_stop + 1.5])
                real = math.degrees(-wrap(y1 - y0)) if (y0 is not None and y1 is not None) else None
                peak = {k: (math.degrees(max(np.abs(src.v))) if src.v else None) for k, src in (("imu", imu), ("tf", tf))}
                net = {k: (math.degrees(src.span()) if src.span() is not None else None) for k, src in (("imu", imu), ("tf", tf))}
                for k in ("imu", "tf"):
                    if net[k] is not None:
                        err = net[k] - real if real is not None else None
                        print(f"  {k:3s}: 제일 많이 돈 각도 {peak[k]:.1f}°, 시작→끝 {net[k]:+.1f}°"
                              + (f"  → 마커 기준 오차 {err:+.1f}°" if err is not None else ""))
                print(f"  마커로 본 실제 시작→끝: {real:+.1f}°" if real is not None else "  마커를 시작·끝에 못 봄 (정면에 오게 해서 다시)")
                results.setdefault("turn", []).append({k: (net[k] - real) if (net[k] is not None and real is not None) else None
                                                       for k in ("imu", "tf")})
                row = ["돌았다 돌아오기", net["imu"], net["tf"], real, peak]
            elif c == "3":
                input("출발선에 세우고 Enter ")
                st["rec"] = True; p0 = st.get("pos")
                input("키보드로 똑바로 10 m 정도 걷고 멈추면 Enter ")
                time.sleep(1.0); st["rec"] = False; p1 = st.get("pos")
                d = math.hypot(p1[0] - p0[0], p1[1] - p0[1]) if p0 and p1 else None
                net = {k: (math.degrees(src.span()) if src.span() is not None else None) for k, src in (("imu", imu), ("tf", tf))}
                for k in ("imu", "tf"):
                    if net[k] is not None:
                        print(f"  {k:3s}: 방향 변화 {net[k]:+.1f}°")
                print(f"  odom 거리 {d:.2f} m" if d else "  odom 위치 없음")
                real = input("  줄자로 잰 실제 거리 m (엔터=건너뜀): ").strip()
                side = input("  실제로 옆으로 휜 거리 cm, 오른쪽이면 - (엔터=건너뜀): ").strip()
                wk = {"net": net}
                try:
                    if real and d:
                        wk["scale"] = float(real) / d
                        print(f"  → 실제 ÷ odom = {wk['scale']:.2f}")
                    if side and real:
                        true_turn = math.degrees(math.atan2(float(side) / 100 * 2, float(real)))   # 일정하게 휘었다고 보고 끝 방향 추정
                        print(f"  → 실제로 휜 방향 약 {true_turn:+.1f}° (끝 위치로 추정)")
                        # 걸을 때 1m 당: (실제 방향 변화 - 방향값 변화) / 실제 거리
                        wk["per_m"] = {k: (true_turn - net[k]) / float(real) for k in ("imu", "tf") if net[k] is not None}
                except ValueError:
                    print("  숫자가 아니라 건너뜀")
                results.setdefault("walk", []).append(wk)
                row = ["직진", net["imu"], net["tf"], real, f"odom {d} / 옆 {side}"]
            elif c == "4":
                input(f"마커 {g('marker')} 를 정면으로 보게 세우고 Enter ")
                st["rec"] = True; t_start = time.time(); time.sleep(1.5)
                input("키보드로 왼쪽으로 한 바퀴(360°) 돌아서 다시 마커 정면에 오면 Enter ")
                t_stop = time.time(); time.sleep(1.5); st["rec"] = False
                m = mk[:]
                y0 = mk_yaw([x for x in m if t_start <= x[0] <= t_start + 1.5])
                y1 = mk_yaw([x for x in m if t_stop <= x[0] <= t_stop + 1.5])
                net = {k: (math.degrees(src.span()) if src.span() is not None else None) for k, src in (("imu", imu), ("tf", tf))}
                real = (360.0 + math.degrees(-wrap(y1 - y0))) if (y0 is not None and y1 is not None) else None
                for k in ("imu", "tf"):
                    if net[k] is not None:
                        print(f"  {k:3s}: 방향값으로 {net[k]:+.1f}°" + (f"  → 실제 ÷ 방향값 = {real / net[k]:.3f}" if real and abs(net[k]) > 180 else ""))
                print(f"  마커로 본 실제 회전: {real:+.1f}°" if real is not None else "  마커를 시작·끝에 못 봄 (정면에 오게 해서 다시)")
                results.setdefault("spin", []).append({k: (real / net[k]) if (real and net[k] and abs(net[k]) > 180) else None
                                                       for k in ("imu", "tf")})
                row = ["한 바퀴", net["imu"], net["tf"], real, ""]
            else:
                continue
            new = not os.path.exists(LOG); os.makedirs(os.path.dirname(LOG), exist_ok=True)
            with open(LOG, "a", newline="", encoding="utf-8-sig") as f:
                w = csv.writer(f)
                if new:
                    w.writerow(["시각", "시험", "IMU", "TF(odom)", "마커/줄자", "기타"])
                w.writerow([time.strftime("%Y-%m-%d %H:%M:%S")] + row)
    except (KeyboardInterrupt, EOFError):
        pass

    # ---------- 판정 ----------
    print("\n===== 판정 =====")
    for k, name in (("imu", "IMU"), ("tf", "지금 쓰는 odom 방향")):
        still = [r[k] for r in results.get("still", []) if r[k][0] is not None]
        turns = [r[k] for r in results.get("turn", []) if r.get(k) is not None]
        if not still and not turns:
            seen = time.time() - st[f"{k}_seen"] < 3 if st.get(f"{k}_seen") else False
            if seen:
                print(f"{name}: 값은 들어옴 — 1(가만히)·2(돌았다 돌아오기)를 안 해서 판정 없음")
            else:
                print(f"{name}: 경우 4 — 값이 안 들어옴" + (" (go2_link 에 IMU 추가: docs/go2_link_IMU추가.md)" if k == "imu" else ""))
            continue
        rate = float(np.median([s[0] for s in still])) if still else None
        wins = [w for s in still for w in s[1]]
        spread = float(np.std(wins)) if len(wins) >= 3 else 0.0
        terr = float(np.median(np.abs(turns))) if turns else None
        tspread = float(np.std(turns)) if len(turns) >= 2 else 0.0
        parts = ([f"가만히 {rate:+.2f}°/분"] if rate is not None else []) + ([f"돌았다 돌아오기 오차 {terr:.1f}°"] if terr is not None else [])
        msg = f"{name}: " + ", ".join(parts)
        if spread > 1.0 or tspread > 3.0:
            verdict = "경우 3 — 들쭉날쭉 (보정으로 못 잡음 → 번호판 볼 때 도는 동작 줄이기)"
        elif rate is not None and abs(rate) > 1.0:
            verdict = "경우 1 — 꾸준히 돎 (출발 전 30초 재서 빼면 됨, 워밍업 2~3분)"
        elif terr is not None and terr > 3.0:
            verdict = "경우 2 — 회전 각도가 틀림 (회전 보정값 또는 차 앞면 정렬)"
        else:
            verdict = "괜찮음 — 계획대로 진행"
        print(f"{msg}\n  → {verdict}")
    # ---------- 붙여 넣을 보정값 ----------
    src = "imu" if st.get("imu_seen") and time.time() - st["imu_seen"] < 3 else "tf"
    med = lambda xs: float(np.median(xs)) if xs else None
    sc = med([w["scale"] for w in results.get("walk", []) if "scale" in w])
    pm = med([w["per_m"][src] for w in results.get("walk", []) if src in w.get("per_m", {})])
    pmin = None
    if src == "tf":
        pmin = med([r["tf"][0] - (mc or 0.0) for r, mc in zip(results.get("still", []), results.get("still_mk", [None] * 99))
                    if r["tf"][0] is not None])
    ts = med([r[src] for r in results.get("spin", []) if r.get(src)])
    print(f"\n===== config/params.yaml patrol_node 에 붙여 넣기 (yaw_source: {src}) =====")
    print(f"    yaw_source: {src}")
    print(f"    p_odom_scale: {sc:.3f}" if sc else "    # p_odom_scale: 3번 직진 + 줄자를 하면 나옴")
    print(f"    p_yaw_per_m_deg: {pm:+.3f}" if pm is not None else "    # p_yaw_per_m_deg: 3번 직진 + 옆으로 휜 거리를 넣으면 나옴")
    print(f"    p_yaw_per_min_deg: {pmin:+.3f}" if pmin is not None else "    p_yaw_per_min_deg: 0.0")
    print(f"    p_turn_scale: {ts:.3f}" if ts else "    # p_turn_scale: 4번 한 바퀴를 하면 나옴")
    print("  (값이 이상하게 크면(거리 1.6 넘게, 3°/m 넘게) 한 번 더 재서 비슷한지 확인)")
    print(f"\n기록: {LOG}")
    os._exit(0)
