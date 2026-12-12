#!/usr/bin/env python3
"""
walk_test — "N m 가라" 했을 때 실제로 몇 m 가는지 재기 (직진·회전 정확도)

★ 마커 앞에서 멈추기 (내일 1단계):
  ros2 run parking_guard walk_test --ros-args -p until_marker:=11 -p stop_at:=1.0 -p then_turn:=90
  - 앞으로 똑바로 걷다가 마커 11 이 로봇 앞면에서 stop_at(m) 안에 '연속 2번' 보이면 정지 → then_turn 만큼 회전(왼쪽 +)
  - 마커를 max_dist(기본 6 m, odom) 안에 못 찾으면 정지
  - 멈춘 뒤 마커로 잰 '로봇 앞면 ~ 마커' 거리가 나옴 (줄자로도 재서 비교)

★ 줄자 없이 (마커 모드): 박스에 세운 ArUco 마커를 로봇 앞에 두고
  ros2 run parking_guard walk_test --ros-args -p distance:=2.0 -p marker:=11
  - 출발 전과 멈춘 뒤 같은 마커를 1.5초씩 보고, 마커 기준으로 실제 이동 거리·옆 밀림·회전을 자동 계산
  - 마커 쪽으로 걸음: 마커에서 3.5m 안에서 시작 (예: 3.3m 앞에 마커 → distance 2.0)
  - 더 길게 재려면 뒤로 걷기: -p backward:=true  (마커 1m 앞에서 시작 → 뒤로 3m, 마커는 4m 까지 보임)
  - 회전: -p turn:=360 -p marker:=11  (한 바퀴 돌고 다시 마커를 봐서 몇 도 덜/더 돌았는지)
  - marker_node 가 켜져 있어야 함 (patrol.launch.py 를 켜 두거나 ros2 run parking_guard marker_node)

  직진: ros2 run parking_guard walk_test --ros-args -p distance:=16.5
  회전: ros2 run parking_guard walk_test --ros-args -p turn:=90        (왼쪽 +, 오른쪽 -)
  옵션: -p speed:=0.3 (m/s)  -p stop_dist:=0.8 (앞 장애물 정지 거리)

순서
  1) 로봇을 A 테이프 X 에 앞발 가운데를 맞추고 B 쪽을 보게 세움
  2) 실행 → Enter 를 누르면 출발. 로봇은 자기 오도메트리로 distance 만큼 똑바로 걷고 멈춤
  3) 줄자로 실제 간 거리(앞발 가운데 기준)와 옆으로 밀린 거리를 재서 입력
  4) ~/parking_guard_logs/walk_test.csv 에 저장. 3번 이상 반복
안전
  - 걷는 중 아무 키나 누르면 즉시 정지
  - 앞 stop_dist 안에 장애물(LiDAR)이 있으면 정지
  - 위치(TF)나 LiDAR 가 0.5초 넘게 끊기면 정지
"""
import csv
import math
import os
import select
import sys
import termios
import time
import tty

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
import tf2_ros

from ..geometry import transform_points, yaw_of
from ..ros_util import cloud_to_xyz, tf_to_T


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def main():
    rclpy.init()
    n = rclpy.create_node("walk_test")
    from rcl_interfaces.msg import ParameterDescriptor
    dyn = ParameterDescriptor(dynamic_typing=True)          # 16 처럼 정수로 써도 받게
    P = lambda name, v: n.declare_parameter(name, v, dyn)
    P("distance", 0.0); P("turn", 0.0); P("marker", -1); P("backward", False);
    P("until_marker", -1); P("stop_at", 1.0); P("max_dist", 6.0); P("then_turn", 0.0); P("front_offset", 0.35)
    P("speed", 0.45); P("w_speed", 0.6); P("stop_dist", 0.8)    # 2026-12-05 실물 시험으로 정함 (전 0.3 / 0.4). 0.45 에서 상자 앞 0.7 m 에 섬
    P("aim", True)             # until_marker 일 때: 마커가 보이면 화면 가운데로 오게 방향을 돌림 (odom 방향 대신). false 면 예전 방식
    P("aim_gain", 1.0); P("aim_max_w", 0.3)
    P("aim_max_turn", 35.0)    # 조준하느라 출발 방향에서 이 각도(도)보다 많이 돌면 정지 (엉뚱한 쪽으로 따라가지 않게)
    P("min_w", 0.4)            # 이보다 느린 제자리 회전 명령에는 Go2 가 안 돎 (2026-12-05 실측: 0.30 rad/s 로 65초 동안 0°)
    P("turn_tol", 3.0)         # 회전 끝으로 보는 오차(도). min_w 로 돌다 멈추므로 0.5° 까지 맞추려 하면 왔다 갔다 함
    P("min_h", 0.20)           # 바닥에서 이 높이 아래 점은 장애물로 안 봄. 걸을 때 몸이 0.31→0.265 m 로 낮아져 바닥이 0.12 m 로 떠 보임 (2026-12-05 실측)
    P("min_speed", 0.3)       # 이보다 느린 직진 명령에는 Go2 가 안 걸음 (2026-12-04 다른 노트북 실측). 감속해도 이 속도는 유지
    P("odom_frame", "odom"); P("base_frame", "base_link"); P("cloud_topic", "/go2/cloud_near")
    P("cmd_topic", "/go2/key_cmd_vel"); P("body_height", 0.31)
    g = lambda k: n.get_parameter(k).value
    dist, turn = float(g("distance")), math.radians(float(g("turn")))
    until = int(g("until_marker"))
    if until >= 0:
        dist = float(g("max_dist"))                 # 마커를 못 찾을 때의 상한
    if not dist and not turn:
        print(__doc__); return
    pub = n.create_publisher(Twist, g("cmd_topic"), 10)
    tfb = tf2_ros.Buffer(); tf2_ros.TransformListener(tfb, n)
    st = {"cloud": None, "t": 0.0}

    def on_cloud(m):
        st["cloud"], st["t"] = (m.header.frame_id, cloud_to_xyz(m)), time.time()
    q = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
    n.create_subscription(PointCloud2, g("cloud_topic"), on_cloud, q)
    from std_msgs.msg import String
    import json
    mk_id = until if until >= 0 else int(g("marker")); back = bool(g("backward"))
    st["mk"] = []

    def on_mk(m):
        for o in json.loads(m.data):
            if int(o["id"]) == mk_id:
                st["mk"].append((time.time(), o))
    n.create_subscription(String, "/parking/marker_raw", on_mk, 10)

    def look(sec=1.5):
        """멈춰 서서 마커를 sec 초 동안 보고 평균 (로봇 기준 위치, 마커 면 방향)"""
        st["mk"] = []; t_end = time.time() + sec
        while time.time() < t_end:
            rclpy.spin_once(n, timeout_sec=0.05)
        obs = [o for _, o in st["mk"]]
        if len(obs) < 3:
            return None
        bx = float(np.median([o["bx"] for o in obs])); by = float(np.median([o["by"] for o in obs]))
        ny = float(np.median([o["nyaw"] for o in obs])); d = float(np.median([o["dist"] for o in obs]))
        return bx, by, ny, d, len(obs)

    def pose():
        T = tf_to_T(tfb.lookup_transform(g("odom_frame"), g("base_frame"), rclpy.time.Time()))
        return T, (float(T[0, 3]), float(T[1, 3]), float(yaw_of(T)))

    def front_clear(T_ob):
        c = st["cloud"]
        if c is None or time.time() - st["t"] > 0.5:
            return False, "LiDAR 끊김"
        try:
            T_oc = tf_to_T(tfb.lookup_transform(g("odom_frame"), c[0], rclpy.time.Time()))
        except Exception:
            return False, "TF 없음"
        Pw = transform_points(T_oc, c[1])
        gz = float(T_ob[2, 3]) - float(g("body_height"))      # 바닥 = 몸통 높이 - 0.31 (반사점 때문에 점으로 안 잼)
        Pw = Pw[(Pw[:, 2] > gz + float(g("min_h"))) & (Pw[:, 2] < gz + 1.2)]
        B = transform_points(np.linalg.inv(T_ob), Pw)
        m = (B[:, 0] > 0.35) & (B[:, 0] < 0.35 + float(g("stop_dist"))) & (np.abs(B[:, 1]) < 0.5)
        return (int(m.sum()) < 5), "앞 장애물"

    # 위치가 들어올 때까지
    t0 = time.time()
    while time.time() - t0 < 5:
        rclpy.spin_once(n, timeout_sec=0.1)
        try:
            pose(); break
        except Exception:
            pass
    else:
        print("위치(TF odom→base_link) 없음 — go2_ros2_sdk 확인"); return

    old = termios.tcgetattr(sys.stdin)
    log = os.path.expanduser("~/parking_guard_logs/walk_test.csv"); os.makedirs(os.path.dirname(log), exist_ok=True)
    k = 1
    try:
        while True:
            input(f"\n[{k}번째] {'직진 %.2fm' % dist if dist else '회전 %.0f°' % math.degrees(turn)} — 준비되면 Enter (끝: Ctrl+C) ")
            m0 = None
            if until >= 0:
                m0 = look()        # 멀어서 안 보일 수도 있음 (괜찮음)
                print(f"  마커 {until} " + (f"보임: 앞 {m0[0]:.2f} m" if m0 else "아직 안 보임 — 걸으면서 찾음"))
            elif mk_id >= 0:
                m0 = look()
                if m0 is None:
                    print(f"마커 {mk_id} 가 안 보임 — 로봇 정면 3.5m 안, 마커 면이 로봇 쪽을 보게, marker_node 켜졌는지 확인"); continue
                print(f"  출발 전 마커 {mk_id}: 앞 {m0[0]:.2f} m, 옆 {m0[1] * 100:+.0f} cm ({m0[4]}장)")
            T0, (x0, y0, a0) = pose()
            tty.setcbreak(sys.stdin.fileno())
            why, last_tf = "목표 도착", time.time()
            a_hold, aimed_n, aim_last = a0, 0, None              # 마커 조준: 유지할 방향 / 조준한 주기 수 / 마지막 좌우 각도
            trav, xp, yp = 0.0, x0, y0                           # 실제로 걸은 길이 (돌면서 걸어도 max_dist 가 지켜지게)
            acc, a_prev = 0.0, a0                                    # 회전 누적 (360° 도 셀 수 있게)
            while rclpy.ok():
                for _ in range(20):                                  # 쌓인 TF·LiDAR 다 받기 (늦은 위치로 멈추면 더 감)
                    rclpy.spin_once(n, timeout_sec=0.0)
                if select.select([sys.stdin], [], [], 0.05)[0]:
                    sys.stdin.read(1); why = "키 눌러 정지"; break
                try:
                    T, (x, y, a) = pose(); last_tf = time.time()
                except Exception:
                    if time.time() - last_tf > 0.5:
                        why = "위치 끊김"; break
                    continue
                tw = Twist()
                if dist:
                    c, s = math.cos(a0), math.sin(a0)
                    fwd = c * (x - x0) + s * (y - y0); side = -s * (x - x0) + c * (y - y0)
                    left = dist - (-fwd if back else fwd)
                    if until >= 0:
                        trav += math.hypot(x - xp, y - yp); xp, yp = x, y
                        left = min(left, dist - trav)                           # 출발 방향 기준 거리와 걸은 길이 중 먼저 차는 쪽
                        if abs(wrap(a - a0)) > math.radians(float(g("aim_max_turn"))):
                            why = f"출발 방향에서 {math.degrees(wrap(a - a0)):+.0f}° 돎 — 마커 조준 중단"; break
                    if left <= 0.005:
                        if until >= 0:
                            why = f"마커 {until} 를 {dist:.1f} m 안에 못 찾음"
                        break
                    if until >= 0:
                        rec = [o for t_, o in st["mk"] if time.time() - t_ < 0.6]
                        if len(rec) >= 2 and all(o["bx"] - float(g("front_offset")) <= float(g("stop_at")) for o in rec[-2:]):
                            why = f"마커 {until} 앞 도착"; break
                        left = max(left, 0.5)                                   # 마커 모드: 거리로 감속하지 않음
                        if rec and rec[-1]["bx"] - float(g("front_offset")) < float(g("stop_at")) + 1.0:
                            left = 0.12                                         # 마커 1 m 전부터 천천히 (멈출 때 덜 밀리게)
                    if not back:
                        ok, w = front_clear(T)
                        if not ok and w == "LiDAR 끊김":
                            # 잠깐 끊긴 건 멈춰서 기다렸다가 이어감 (10초 넘으면 끝)
                            pub.publish(Twist()); st["wait"] = st.get("wait") or time.time()
                            if time.time() - st["wait"] > 10:
                                why = "LiDAR 10초 넘게 끊김"; break
                            st["gaps"] = st.get("gaps", 0) + (st.get("was_ok", True))
                            st["was_ok"] = False
                            continue
                        st["wait"] = None; st["was_ok"] = True
                        if not ok:
                            why = w; break
                    tw.linear.x = min(float(g("speed")), max(float(g("min_speed")), 0.8 * left)) * (-1 if back else 1)   # 끝에서 천천히 (걸을 수 있는 속도까지만)
                    tw.linear.y = float(np.clip(-0.8 * side, -0.1, 0.1))            # 옆으로 밀리면 되돌림
                    tw.angular.z = float(np.clip(1.5 * wrap(a_hold - a), -0.4, 0.4))   # 방향 유지
                    if until >= 0 and bool(g("aim")):
                        fresh = [o for t_, o in st["mk"] if time.time() - t_ < 0.5]
                        if fresh:
                            # 마커가 화면 가운데(로봇 정면)에 오게 돌림. odom 방향·옆 밀림 값은 쓰지 않음 (걸을수록 틀어짐)
                            aim_last = math.atan2(fresh[-1]["by"], fresh[-1]["bx"])
                            mw = float(g("aim_max_w"))
                            tw.angular.z = float(np.clip(float(g("aim_gain")) * aim_last, -mw, mw))
                            tw.linear.y = 0.0
                            a_hold = a; aimed_n += 1                 # 마커를 놓치면 지금 방향을 유지
                        elif aimed_n:
                            tw.linear.y = 0.0
                else:
                    acc += wrap(a - a_prev); a_prev = a
                    err = turn - acc
                    if abs(err) < math.radians(float(g("turn_tol"))):
                        break
                    tw.angular.z = float(np.clip(1.5 * err, -float(g("w_speed")), float(g("w_speed"))))
                    if abs(tw.angular.z) < float(g("min_w")):
                        tw.angular.z = math.copysign(float(g("min_w")), err)
                pub.publish(tw)
            for _ in range(10):
                pub.publish(Twist()); time.sleep(0.05)
            if until >= 0 and bool(g("aim")):
                print(f"  (마커 조준 {aimed_n}주기" + (f", 멈출 때 마커 좌우 각도 {math.degrees(aim_last):+.1f}°)" if aim_last is not None else ", 마커를 한 번도 못 봄)"))
            if until >= 0 and why.endswith("앞 도착"):
                time.sleep(0.5); m_stop = look()
                if m_stop:
                    print(f"■ 마커로 잰 '로봇 앞면 ~ 마커' {m_stop[0] - float(g('front_offset')):.2f} m (목표 {float(g('stop_at')):.2f}),"
                          f" 옆 {m_stop[1] * 100:+.0f} cm — 줄자로도 재서 비교")
                tt = math.radians(float(g("then_turn")))
                if tt:
                    _, (_, _, b0) = pose(); accu, bp = 0.0, b0
                    while rclpy.ok():
                        for _ in range(20):
                            rclpy.spin_once(n, timeout_sec=0.0)
                        if select.select([sys.stdin], [], [], 0.05)[0]:
                            sys.stdin.read(1); why += " / 회전 중 키 눌러 정지"; break
                        _, (_, _, bb) = pose(); accu += wrap(bb - bp); bp = bb
                        er = tt - accu
                        if abs(er) < math.radians(float(g("turn_tol"))):
                            break
                        tw = Twist(); tw.angular.z = float(np.clip(1.5 * er, -float(g("w_speed")), float(g("w_speed"))))
                        if abs(tw.angular.z) < float(g("min_w")):
                            tw.angular.z = math.copysign(float(g("min_w")), er)
                        pub.publish(tw)
                    for _ in range(10):
                        pub.publish(Twist()); time.sleep(0.05)
                    print(f"■ 회전: 로봇 계산 {math.degrees(accu):+.1f}° (목표 {math.degrees(tt):+.0f}°) — 바닥 테이프 십자로 실제 각도 확인")
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
            t_end = time.time() + 1.0
            while time.time() < t_end:
                rclpy.spin_once(n, timeout_sec=0.05)
            _, (x, y, a) = pose()
            c, s = math.cos(a0), math.sin(a0)
            fwd = c * (x - x0) + s * (y - y0); side = -s * (x - x0) + c * (y - y0)
            dyaw = math.degrees(acc + wrap(a - a_prev)) if turn else math.degrees(wrap(a - a0))
            print(f"■ {why}. 로봇 생각: 앞 {fwd:.3f} m, 옆 {side * 100:+.1f} cm, 방향 {dyaw:+.1f}°"
                  + (f"  (중간에 LiDAR 끊겨서 {st.get('gaps')}번 멈췄다 감)" if st.get("gaps") else ""))
            st["gaps"] = 0
            if until >= 0:
                k += 1; continue
            if m0 is not None:
                m1 = look()
                if m1 is None:
                    print("멈춘 뒤 마커가 안 보임 (너무 멀거나 각도가 큼) — 거리를 줄여서 다시"); k += 1; continue
                th = wrap(m0[2] - m1[2])                                       # 실제 회전
                c, s_ = math.cos(th), math.sin(th)
                tx = m0[0] - (c * m1[0] - s_ * m1[1]); ty = m0[1] - (s_ * m1[0] + c * m1[1])   # 출발 자세 기준 실제 이동
                goal = (-dist if back else dist) if dist else 0.0
                print(f"■ 마커로 잰 실제: 앞 {tx:.3f} m, 옆 {ty * 100:+.1f} cm, 방향 {math.degrees(th):+.1f}°")
                if dist:
                    print(f"→ 목표 {goal:+.2f} m / 실제 {tx:+.3f} m → 오차 {(tx - goal) * 100:+.1f} cm ({(abs(tx) - dist) / dist * 100:+.1f}%), "
                          f"옆 {ty * 100:+.1f} cm / 로봇 계산과 차이 {(tx - fwd) * 100:+.1f} cm")
                else:
                    e_t = math.degrees(wrap(th - turn))                     # 360° 돌면 마커가 다시 정면 → 남은 각도가 오차
                    print(f"→ 목표 {math.degrees(turn):+.0f}° / 마커로 잰 오차 {e_t:+.1f}° (로봇 계산 {dyaw:+.1f}°)")
                real, real_side = (f"{tx:.3f}" if dist else f"{math.degrees(th):.1f}"), (f"{ty * 100:.1f}" if dist else "")
                row = [time.strftime("%Y-%m-%d %H:%M:%S"), k, ("뒤로 " if back else "") + ("직진" if dist else "회전"),
                       dist or math.degrees(turn), why, round(fwd, 3), round(side * 100, 1), round(dyaw, 1),
                       real, real_side, f"마커{mk_id}"]
                new = not os.path.exists(log)
                with open(log, "a", newline="", encoding="utf-8-sig") as f:
                    w = csv.writer(f)
                    if new:
                        w.writerow(["시각", "회", "종류", "목표", "멈춘이유", "odom앞m", "odom옆cm", "odom방향deg", "실제", "실제옆cm", "잰방법"])
                    w.writerow(row)
                print("저장:", log); k += 1
                continue
            real = input("줄자로 잰 실제 " + ("앞 거리 m" if dist else "회전 각도 °") + " (엔터=건너뜀): ").strip()
            real_side = input("실제 옆 밀림 cm (왼쪽 +, 엔터=0): ").strip() if dist else ""
            row = [time.strftime("%Y-%m-%d %H:%M:%S"), k, "직진" if dist else "회전", dist or math.degrees(turn), why,
                   round(fwd, 3), round(side * 100, 1), round(dyaw, 1), real, real_side]
            if real:
                r = float(real)
                if dist:
                    print(f"→ 목표 {dist:.2f}m / 실제 {r:.2f}m → 오차 {(r - dist) * 100:+.0f} cm ({(r - dist) / dist * 100:+.1f}%)")
                else:
                    print(f"→ 목표 {math.degrees(turn):.0f}° / 실제 {r:.0f}° → 오차 {r - math.degrees(turn):+.0f}°")
            new = not os.path.exists(log)
            with open(log, "a", newline="", encoding="utf-8-sig") as f:
                w = csv.writer(f)
                if new:
                    w.writerow(["시각", "회", "종류", "목표", "멈춘이유", "odom앞m", "odom옆cm", "odom방향deg", "실제", "실제옆cm"])
                w.writerow(row)
            print("저장:", log); k += 1
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        try:
            for _ in range(5):
                pub.publish(Twist()); time.sleep(0.05)
            rclpy.shutdown()
        except Exception:
            pass
