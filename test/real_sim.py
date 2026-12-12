"""실물 오차를 넣은 한 바퀴 시뮬 (pytest 가 아님, 직접 실행):  python3 test/real_sim.py
   2026-12-05 실측: LiDAR 2.2 m, 실제 거리 = odom × 1.25, 회전 3% 모자람, 가만히 있어도 1.9°/분, 걸을 때 방향 휨(값 불확실: 0.5~1.7 °/m)
   마커 자리는 가정(꼭짓점 1.5 m 바깥). 차: 오른쪽 4대, 왼쪽 1대"""
import sys, math, copy, os, yaml
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, ROOT)
import numpy as np
from parking_guard.site import Site
from parking_guard.sim_world import SimWorld
from parking_guard.patrol_logic import PatrolBrain, PatrolParams
CFG = yaml.safe_load(open(ROOT + "/config/site.yaml"))
MK = [{"id": 11, "x": 12.3, "y": 0.0, "z": 0.45, "yaw": 180}, {"id": 12, "x": 10.8, "y": 3.0, "z": 0.45, "yaw": -90},
      {"id": 13, "x": -1.5, "y": 1.5, "z": 0.45, "yaw": 0}, {"id": 10, "x": 0.0, "y": -1.5, "z": 0.45, "yaw": 90}]
CARS = [(0, 0, "12가3456"), (0, 1, "345나6789"), (0, 2, "67다8901"), (0, 3, "218라2345"), (2, 2, "90마1234")]

def run(name, drift_deg=0.5, markers=True, T=400, dt=0.1, box=None, quiet=False, **pk):
    cfg = copy.deepcopy(CFG); cfg["markers"] = MK if markers else []
    site = Site(cfg); w = SimWorld(site)
    for s, k, pl in CARS: w.add_slot_car(s, k, pl, pass_ok=False)
    if box: w.add_box(*site.segments[box[0]].world(box[1]), 0.5, 0.5)
    w.drift_scale, w.drift_yaw, w.turn_scale = 0.25, math.radians(drift_deg), -0.03
    w.odom_yaw_rate, w.marker_max_d, w.marker_p = math.radians(1.9) / 60, 5.5, 0.96
    pk = dict(dict(odom_scale=1.25, marker_max_dist=5.0), **pk)
    b = PatrolBrain(site, PatrolParams(**pk)); b.command("start", 0)
    evs, t, nxt, worst, corner = [], 0.0, 0.0, 0.0, []
    while t < T:
        obs = []
        if t >= nxt: obs, nxt = w.camera(), t + 1.0
        for m in w.marker_obs(site, fov=39.5, max_d=5.5): b.marker_fix(m, t)
        st0 = b.state
        cmd, ev = b.step(tuple(w.odom), w.lidar(2.2), obs, t)
        evs += [dict(e, t=round(t)) for e in ev]
        if st0 == "WALK" and b.state in ("CORNER", "END_TURN"):          # 꼭짓점에 선 순간 실제 위치가 꼭짓점에서 얼마나 벗어났나
            corner.append(float(np.hypot(*(w.true[:2] - b.seg.p1))))
        if b.state == "WALK":
            s, e = b.seg.local(*w.true[:2]); worst = max(worst, abs(e)) if 0 < s < b.seg.length else worst
        w.move(cmd, dt); t += dt
        if b.state == "DONE" or (b.paused and b.lost): break
    n = sum(1 for e in evs if e["event"] == "PLATE_READ")
    res = dict(ok=b.state == "DONE", t=t, worst=worst, clear=w.min_clear, plates=n, corner=corner, lost=b.lost)
    if not quiet:
        print("%-40s %-5s %3.0f초 | 길에서 최대 %.2f m | 꼭짓점 오차 %s | 물체와 최소 %.2f m | 번호판 %d/5 | %s" % (name, "완주" if res["ok"] else ("길잃음" if b.lost else b.state), t, worst,
              " ".join("%.2f" % c for c in corner), w.min_clear, n, [e["event"] for e in evs if e["event"] not in ("PLATE_READ", "LAP_DONE")][:5]))
    return res

if __name__ == "__main__":
    for d in (0.5, -0.5, 1.7, -1.7):
        for aim in (False, True):
            run("휨 %+.1f°/m, 마커 조준 %s" % (d, "켬" if aim else "끔"), drift_deg=d, plates=True, marker_aim=aim)
