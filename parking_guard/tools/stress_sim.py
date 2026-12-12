#!/usr/bin/env python3
"""
stress_sim — 조건을 무작위로 바꿔 가며 한 바퀴 순찰을 수백 번 돌려 문제를 찾음 (ROS 없이, 순찰 두뇌만)

  python3 -m parking_guard.tools.stress_sim --runs 200 --site config/site.yaml
  python3 -m parking_guard.tools.stress_sim --seed 37 --verbose      (실패한 장면 하나 다시 보기)

매번 바뀌는 것: 차 수·위치·번호판 읽힘, 차 앞 물체, 통로 불법주차 차(위치·방향), 지나가는 사람,
               다가오는 차, 오도메트리 오차(방향·거리), LiDAR 끊김, 마커 박스 유무
실패: STUCK(제한 시간 안에 못 끝냄) / TOO_CLOSE(차·물체에 30cm 안) / COLLISION(닿음) / DRIFT(출발점 50cm 밖) / ERROR(예외)
결과: 표 + 실패 seed 목록 (--seed 로 그대로 다시 돌림) + stress_result.csv
"""
import argparse
import csv
import math
import os
import sys
import time
import traceback
from multiprocessing import Pool

import numpy as np

from ..patrol_logic import PatrolBrain, PatrolParams, rot
from ..sim_world import SimWorld, rect_pts
from ..site import Site

PL = ['12가3456', '45나7812', '231더5604', '67라1290', '58마3317', '109버2245', '33사8801', '71아6623', '82자4410',
      '154호7735', '26거9081', '38더7720', '91누4521', '17구8890', '64모2231']


def scenario(site_path, seed, markers=True):
    markers = markers and not os.environ.get("NO_MARKERS")
    rng = np.random.default_rng(seed)
    site = Site.load(site_path)
    if markers and not site.markers:
        # 통로 양 끝 마커 박스 (꼭짓점에서 긴 변 따라 1.5m)
        from .site_from_sheet import marker_from_corner
        site.markers = {i: {"id": i, **marker_from_corner(site.cfg, c, 1.5, 0.0, 0.45)} for i, c in zip((10, 11, 12, 13), "ABCD")}
    w = SimWorld(site, seed=seed)
    info = {"seed": seed}
    rows = [g for g in site.segments if g.row is not None and g.plates]
    k = 0
    for g in rows:
        for i in range(len(g.row.slots)):
            if rng.random() < 0.7:
                c = w.add_slot_car(g.i, i, PL[k % len(PL)], pass_ok=bool(rng.random() < 0.5), face_ok=bool(rng.random() < 0.9))
                d = float(rng.uniform(-0.4, 0.3))                            # 주차선보다 들어가거나 튀어나옴
                c.face = c.face + c.front * d; c.center = c.center + c.front * d
                c.pts = rect_pts(*c.center, 4.4, 1.85, c.yaw)
                if rng.random() < 0.1:
                    c.invisible = True                                       # 카메라가 못 잡는 차
                k += 1
    info["cars"] = len(w.cars)
    slot_cars = list(w.cars)
    if slot_cars and rng.random() < 0.5:                                     # 차 앞 물체
        c = slot_cars[rng.integers(len(slot_cars))]
        w.add_box(*(c.face + c.front * rng.uniform(0.3, 0.8)), rng.uniform(0.3, 0.8), rng.uniform(0.3, 0.8))
        info["front_box"] = 1
    if rows and rng.random() < 0.6:                                          # 통로 불법주차 차
        g = rows[rng.integers(len(rows))]
        e = float(rng.uniform(-0.4, 1.4)); s = float(rng.uniform(3.0, g.length - 4.0))
        car = w.add_lane_car(g.i, s, e=e, plate=PL[-1])
        info["lane_car"] = f"{g.name} s{s:.1f} e{e:+.1f}"
    if rng.random() < 0.4:                                                   # 지나가는 사람 (경로를 가로지름)
        g = site.segments[0]; s0 = float(rng.uniform(3, g.length - 3)); t0 = float(rng.uniform(5, 60))
        def person(t, g=g, s0=s0, t0=t0):
            if not (t0 < t < t0 + 8):
                return np.zeros((0, 2))
            p = g.world(s0, -2.0 + 0.6 * (t - t0))
            return rect_pts(*p, 0.4, 0.4)
        w.moving.append(person); info["person"] = round(t0)
        w.person_fn = (g, s0, t0)
    if rows and rng.random() < 0.3:                                          # 다가오는 차 (마주 와서 멈춤)
        g = site.segments[0]; t0 = float(rng.uniform(10, 50)); s_stop = float(rng.uniform(6, g.length - 2))
        def oncoming(t, g=g, t0=t0, s_stop=s_stop, w=w):
            if t < t0 or t > t0 + 25:
                return np.zeros((0, 2))
            rs, re_ = g.local(*w.true[:2])
            stop = s_stop if abs(re_) > 1.8 else max(s_stop, rs + 1.5)       # 운전자는 로봇 1.5m 앞에서 멈춤
            s = max(stop, g.length + 4 - 1.0 * (t - t0))
            c = g.world(s + 2.2, 0.9)
            return rect_pts(*c, 4.4, 1.85)
        w.moving.append(oncoming); info["oncoming"] = round(t0)
    w.drift_yaw = float(rng.uniform(-0.004, 0.004))
    w.drift_scale = float(rng.uniform(-0.04, 0.04))
    if os.environ.get("REAL"):
        # 실측에 맞춘 오차: 명령/odom 보다 10~50% 더 감, 걸을 때 방향 0.5~2°/m 휨, 서 있어도 odom 방향 1~4°/분 돎,
        # 회전 ±5%, 마커는 70% 확률로만 잡히고 차·상자에 가리면 안 보임, 4m 까지
        sg = lambda: float(rng.choice([-1, 1]))
        w.drift_scale = float(rng.uniform(0.10, 0.50))
        w.drift_yaw = sg() * math.radians(float(rng.uniform(0.5, 2.0)))
        w.odom_yaw_rate = sg() * math.radians(float(rng.uniform(1.0, 4.0))) / 60
        w.turn_scale = float(rng.uniform(-0.05, 0.05))
        w.marker_p, w.marker_max_d, w.marker_occlude = 0.7, 4.0, True
        imu_bad = os.environ.get("IMU") == "bad"
        w.imu_yaw_rate = sg() * math.radians(float(rng.uniform(3.0, 8.0) if imu_bad else rng.uniform(0.1, 0.6))) / 60
    info["drift"] = (f"{math.degrees(w.drift_yaw):+.2f}°/m {w.drift_scale * 100:+.0f}% odom{math.degrees(w.odom_yaw_rate) * 60:+.1f}°/분 "
                     f"imu{math.degrees(w.imu_yaw_rate) * 60:+.1f}°/분 turn{w.turn_scale * 100:+.0f}%")
    info["flaky"] = round(float(rng.choice([0.0, 0.0, 0.2, 0.5])), 1)
    if markers:
        for m in site.markers.values():                                       # 마커 박스도 장애물
            w.add_box(float(m["x"]), float(m["y"]), 0.3, 0.25)
    return site, w, info, rng


class ImuFuse:
    """patrol_node 의 yaw_source:=imu 와 같은 계산: 방향은 IMU, 이동량은 odom 의 몸 기준 이동을 IMU 방향으로 돌려 쌓음"""
    def __init__(self):
        self.f = None

    def update(self, w):
        tx, ty, tyaw = (float(v) for v in w.odom)
        if self.f is None:
            self.off = tyaw - w.imu_yaw; self.f = [tx, ty, tx, ty, tyaw]; self.yaw = tyaw
        iyaw = math.atan2(math.sin(w.imu_yaw + self.off), math.cos(w.imu_yaw + self.off))
        fx, fy, px, py, pyaw = self.f
        dx, dy = tx - px, ty - py
        lx = math.cos(pyaw) * dx + math.sin(pyaw) * dy; ly = -math.sin(pyaw) * dx + math.cos(pyaw) * dy
        my = self.yaw + 0.5 * math.atan2(math.sin(iyaw - self.yaw), math.cos(iyaw - self.yaw))
        fx += math.cos(my) * lx - math.sin(my) * ly; fy += math.sin(my) * lx + math.cos(my) * ly
        self.f = [fx, fy, tx, ty, tyaw]; self.yaw = iyaw
        return (fx, fy, iyaw)


def run_one(args):
    site_path, seed, T, verbose = args
    try:
        site, w, info, rng = scenario(site_path, seed)
        kw = {}
        if os.environ.get("KNOWN"):
            # 현장에서 미리 잰 값을 넣은 경우 (잰 값도 ±30% 틀렸다고 봄)
            # odom 이 보는 방향 변화 = 실제 - 휨 → 미리 빼 줄 양은 실제 휨 방향 그대로
            e1, e2, e3, e4 = rng.uniform(0.7, 1.3, 4)
            kw = dict(odom_scale=float(1 + w.drift_scale * e1), yaw_per_m_deg=float(math.degrees(w.drift_yaw) * e2))
            if os.environ.get("YAW") != "imu":
                kw["yaw_per_min_deg"] = float(math.degrees(w.odom_yaw_rate) * 60 * e3)
                kw["turn_scale"] = float(1 + w.turn_scale * e4)
        b = PatrolBrain(site, PatrolParams(plates=not os.environ.get("NO_PLATES"), avoid_right=bool(os.environ.get("AVOID_RIGHT")), **kw))
        fuse = ImuFuse() if os.environ.get("YAW") == "imu" else None
        b.command("start", 0)
        t, dt, nxt, stale_until, events = 0.0, 0.1, 0.0, -1.0, []
        last_pts = np.zeros((0, 2)); progress_t, last_prog = 0.0, None
        while t < T:
            obs = []
            if t >= nxt:
                obs, nxt = w.camera(), t + 1.0
                pf = getattr(w, "person_fn", None)
                if pf is not None:
                    g, s0, t0 = pf
                    if t0 < t < t0 + 8:
                        p = g.world(s0, -2.0 + 0.6 * (t - t0))
                        obs.append({"kind": "object", "cls": "person", "x": float(p[0]), "y": float(p[1]), "zone_kind": "aisle"})
            pose = fuse.update(w) if fuse else tuple(w.odom)
            for m in w.marker_obs(site):
                m["raw"] = list(pose)
                b.marker_fix(m, t)
            # LiDAR 끊김: patrol_node 와 같은 규칙 (0.4초~ 천천히, 1.5초~ 정지)
            if info["flaky"] and t > stale_until and rng.random() < info["flaky"] * 0.01:
                stale_until = t + float(rng.uniform(0.3, 2.0))
            if t < stale_until:
                age = t - (stale_until - 2.0)
                pts = last_pts
            else:
                pts = w.lidar(); last_pts = pts; age = 0.0
            cmd, ev = b.step(pose, pts, obs, t)
            if t < stale_until:
                gap = stale_until - t
                cmd = (0.0, 0.0, 0.0) if gap > 1.1 else tuple(float(np.clip(c, -l, l)) for c, l in zip(cmd, (0.1, 0.05, 0.3)))
            for e in ev:
                e["t"] = round(t, 1); events.append(e)
                if verbose:
                    print(e)
            w.move(cmd, dt); t += dt
            if b.state == "DONE":
                break
            key = (b.state, b.seg_i, round(w.true[0], 1), round(w.true[1], 1))
            if key != last_prog:
                last_prog, progress_t = key, t
        end = float(math.hypot(*w.true[:2]))
        fail = []
        kinds0 = [e["event"] for e in events]
        if b.state != "DONE":
            if b.state == "STOP_WAIT" and "PATH_BLOCKED" in kinds0:
                # 왼쪽도 막혀서 알림 보내고 기다림 = 정해 둔 동작 (실패와 따로 셈)
                info["blocked_wait"] = 1
            else:
                fail.append(f"STUCK({b.state}:{b.reason})")
        if w.min_clear_static <= 0.02:
            fail.append("COLLISION")
        elif w.min_clear_static < 0.3:
            fail.append("TOO_CLOSE")                                          # 서 있는 차·물체에 30cm 안
        if w.min_clear <= 0.02 and w.min_clear_static > 0.02:
            info["hit_by_moving"] = 1                                         # 사람·차가 로봇 쪽으로 와서 닿음 (로봇은 멈춰 있었음)
        if b.state == "DONE" and end > 0.5:
            fail.append("DRIFT")
        kinds = [e["event"] for e in events]
        return {**info, "ok": not fail, "fail": " ".join(fail), "time": round(t), "end_m": round(end, 2),
                "min_clear": round(w.min_clear_static, 2), "min_clear_all": round(w.min_clear, 2), "min_at": getattr(w, "min_at", None), "reads": kinds.count("PLATE_READ"),
                "blocked": kinds.count("PLATE_BLOCKED"), "avoid": kinds.count("AVOID_LEFT"), "avoid_right": kinds.count("AVOID_RIGHT"), "replan": kinds.count("AVOID_REPLAN"),
                "path_blocked": kinds.count("PATH_BLOCKED"), "safety": kinds.count("SAFETY_STOP"),
                "skipped": kinds.count("PLATE_SKIPPED") + kinds.count("PLATE_NO_ACCESS") + kinds.count("PLATE_TIMEOUT"),
                "markers": b.marker_n, "state": b.state}
    except Exception as ex:
        return {"seed": seed, "ok": False, "fail": "ERROR " + repr(ex)[:120], "trace": traceback.format_exc()[-800:]}


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", type=int, default=100); ap.add_argument("--start", type=int, default=0)
    ap.add_argument("--seed", type=int, default=None); ap.add_argument("--verbose", action="store_true")
    ap.add_argument("--site", default=os.path.join(os.path.dirname(__file__), "..", "..", "config", "site.yaml"))
    ap.add_argument("--T", type=float, default=1200.0); ap.add_argument("--jobs", type=int, default=os.cpu_count() or 2)
    ap.add_argument("--out", default="stress_result.csv")
    a, _ = ap.parse_known_args(argv)
    seeds = [a.seed] if a.seed is not None else list(range(a.start, a.start + a.runs))
    t0 = time.time()
    jobs = [(a.site, s, a.T, a.verbose) for s in seeds]
    if len(jobs) == 1:
        res = [run_one(jobs[0])]
    else:
        with Pool(a.jobs) as p:
            res = p.map(run_one, jobs, chunksize=1)
    ok = [r for r in res if r["ok"] and not r.get("blocked_wait")]
    bw = [r for r in res if r.get("blocked_wait") and r["ok"]]
    print(f"\n{len(res)}번 중 완주 {len(ok)} / 길 막혀 알림 후 대기 {len(bw)} / 실패 {len(res) - len(ok) - len(bw)}  ({time.time() - t0:.0f}초)")
    for r in bw:
        print(f"  … seed {r['seed']}: 왼쪽까지 막힘 → PATH_BLOCKED 알림 후 대기  lane_car={r.get('lane_car')} front_box={r.get('front_box')}")
    if ok:
        A = lambda k: np.array([r[k] for r in ok], float)
        print(f"  한 바퀴 시간 중앙값 {np.median(A('time')):.0f}초 (최대 {A('time').max():.0f}) · 출발점 오차 중앙값 {np.median(A('end_m')) * 100:.0f}cm "
              f"(최대 {A('end_m').max() * 100:.0f}) · 가장 가까이 간 거리 최소 {A('min_clear').min():.2f}m")
    for r in res:
        if not r["ok"]:
            print(f"  ✗ seed {r['seed']}: {r['fail']}  " + " ".join(f"{k}={r.get(k)}" for k in
                  ("cars", "lane_car", "front_box", "person", "oncoming", "drift", "flaky", "min_clear", "min_at", "end_m") if r.get(k) is not None))
            if r.get("trace"):
                print(r["trace"])
    keys = sorted({k for r in res for k in r if k != "trace"})
    with open(a.out, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader()
        for r in res:
            w.writerow({k: r.get(k) for k in keys})
    print("저장:", a.out)
    return 0 if len(ok) + len(bw) == len(res) else 1


if __name__ == "__main__":
    sys.exit(main())
