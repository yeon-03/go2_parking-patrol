"""순찰 두뇌 시뮬레이션 시험: 가짜 주차장에서 로봇을 실제로 움직여 본다"""
import math
import os

import numpy as np
import pytest

from parking_guard.patrol_logic import PatrolBrain, PatrolParams
from parking_guard.sim_world import SimWorld, rect_pts
from parking_guard.site import Site

SITE = os.path.join(os.path.dirname(__file__), "site_example.yaml")
PL = ['12가3456', '45나7812', '231더5604', '67라1290', '58마3317', '109버2245', '33사8801', '71아6623', '82자4410', '154호7735', '26거9081']


def world(box=False, lane_car=False, empty=False):
    site = Site.load(SITE); w = SimWorld(site)
    if not empty:
        k = 0
        for i in [0, 2, 3, 4, 5]:
            w.add_slot_car(0, i, PL[k], pass_ok=(i % 2 == 0)); k += 1
        for i in range(3):
            w.add_slot_car(1, i, PL[k], pass_ok=False); k += 1
        for i in range(3):
            w.add_slot_car(2, i, PL[k]); k += 1
    if box:
        c = w.cars[3]; w.add_box(*(c.face + c.front * 0.5), 0.6, 0.6)
    if lane_car:
        w.add_lane_car(2, 6.0)
    return site, w


def run(site, w, brain=None, T=500, laps=1, dt=0.1, until=None):
    b = brain or PatrolBrain(site)
    evs, t, nxt, right = [], 0.0, 0.0, 0.0
    b.command("start", 0)
    while t < T:
        obs = []
        if t >= nxt:
            obs, nxt = w.camera(), t + 1.0
        cmd, ev = b.step(tuple(w.odom), w.lidar(), obs, t)
        for e in ev:
            e["t"] = t; evs.append(e)
            if e["event"] == "LAP_DONE" and b.lap < laps:
                b.command("start", t)
        if b.state.startswith("AVOID") or b.state == "WALK":
            s, e = b.seg.local(*w.true[:2]); right = min(right, e)
        w.move(cmd, dt); t += dt
        if (b.state == "DONE" and b.lap >= laps) or (until and until(b, evs)):
            break
    return b, evs, t, right


def kinds(evs):
    return [e["event"] for e in evs]


def test_full_lap_reads_all_and_returns_home():
    site, w = world()
    b, evs, t, right = run(site, w)
    assert b.state == "DONE" and "LAP_DONE" in kinds(evs)
    reads = {e["plate"] for e in evs if e["event"] == "PLATE_READ"}
    assert reads == set(PL)
    assert math.hypot(*w.true[:2]) < 0.4            # 출발점 근처로 돌아옴
    assert w.min_clear > 0.25                       # 아무것도 안 부딪힘


def test_plate_blocked_by_box_alerts_and_continues():
    site, w = world(box=True)
    b, evs, t, right = run(site, w)
    k = kinds(evs)
    assert "PLATE_BLOCKED" in k and b.state == "DONE"
    assert w.min_clear > 0.25


def test_lane_car_avoided_on_left_only():
    site, w = world(lane_car=True)
    b, evs, t, right = run(site, w)
    assert "AVOID_LEFT" in kinds(evs) and b.state == "DONE"
    assert right > -0.15                            # 경로선 오른쪽(차 쪽)으로 거의 안 나감
    assert w.min_clear > 0.3


def test_left_blocked_waits_and_alerts():
    site, w = world(empty=True)
    seg = site.segments[0]
    w.add_box(*seg.world(5.0), 0.8, 0.8)                               # 경로 위 상자
    w.walls.append(rect_pts(*seg.world(5.0, 0.9), 2.5, 0.2))            # 왼쪽 벽 (회피 공간 없음)
    b, evs, t, right = run(site, w, T=40)
    assert "PATH_BLOCKED" in kinds(evs) and "AVOID_LEFT" not in kinds(evs)
    assert w.min_clear > 0.2


def test_approaching_vehicle_waits_instead_of_avoiding():
    site, w = world(empty=True)
    seg = site.segments[0]
    # 정면에서 다가오는 차: 0.8m/s 로 다가오다 로봇 바로 앞에서 멈춤
    # [2026-12-05] 멈추는 위치 2.4 → 3.1: 직진 속도를 0.3 → 0.45 로 올려 로봇이 3.03 m 까지 가서 섬 (2.4 면 차가 로봇을 뚫고 지나가는 장면이 됨)
    w.moving.append(lambda t: rect_pts(*(seg.world(max(3.1, 8.0 - 0.8 * max(0, t - 1.0)) + 2.2)), 4.4, 1.8))
    b, evs, t, right = run(site, w, T=9)
    assert "APPROACHING_VEHICLE" in kinds(evs) and "AVOID_LEFT" not in kinds(evs)


def test_second_lap_skips_known_cars():
    site, w = world()
    b, evs, t, right = run(site, w, laps=2, T=1000)
    lap1 = [e for e in evs if e["event"] == "PLATE_READ" and e["lap"] == 1 and e.get("how") == "face"]
    lap2 = [e for e in evs if e["event"] == "PLATE_READ" and e["lap"] == 2 and e.get("how") == "face"]
    assert len(lap1) >= 4 and len(lap2) == 0
    done = [e["t"] for e in evs if e["event"] == "LAP_DONE"]
    assert len(done) == 2 and done[1] - done[0] < done[0] - 30      # 2바퀴째가 더 빠름


def test_estop_stops_immediately():
    site, w = world(empty=True)
    b = PatrolBrain(site); b.command("start", 0)
    for i in range(20):
        cmd, _ = b.step(tuple(w.odom), w.lidar(), [], i * 0.1); w.move(cmd, 0.1)
    b.command("estop")
    cmd, _ = b.step(tuple(w.odom), w.lidar(), [], 2.1)
    assert cmd == (0.0, 0.0, 0.0)


def test_home_command_skips_reading_and_returns():
    site, w = world()
    b = PatrolBrain(site)
    b2, evs, t, right = run(site, w, brain=b, T=600,
                            until=lambda b, e: (b.command("home", 0) if b.seg_i == 1 and not b.going_home else None) or False)
    assert b.state == "DONE" and "LAP_DONE" in kinds(evs)
    assert not any(e["event"] == "PLATE_READ" and e["seg"] in ("②", "③") for e in evs)


def test_person_near_stops_in_any_state():
    site, w = world(empty=True)
    b = PatrolBrain(site); b.command("start", 0)
    cmd, _ = b.step(tuple(w.odom), w.lidar(), [], 0.0)
    assert cmd != (0.0, 0.0, 0.0)
    person = [{"kind": "object", "cls": "person", "x": 0.9, "y": 0.0}]
    cmd, _ = b.step(tuple(w.odom), w.lidar(), person, 0.1)
    assert cmd == (0.0, 0.0, 0.0) and "사람" in b.reason
    cmd, _ = b.step(tuple(w.odom), w.lidar(), [], 0.5)          # 사진 사이 (1.5초 유지)
    assert cmd == (0.0, 0.0, 0.0)
    cmd, _ = b.step(tuple(w.odom), w.lidar(), [], 2.0)
    assert cmd != (0.0, 0.0, 0.0)


def test_site_from_sheet_matches_site_yaml(tmp_path):
    from parking_guard.tools.site_from_sheet import build, read_sheet
    import yaml
    sheet = os.path.join(os.path.dirname(__file__), "..", "docs", "측정시트.csv")
    out = tmp_path / "s.yaml"; out.write_text(yaml.safe_dump(build(read_sheet(sheet)), allow_unicode=True), encoding="utf-8")
    a, b = Site.load(str(out)), Site.load(SITE)
    assert a.aisle == b.aisle
    assert [p["s"] for s in a.segments if s.row for p in s.row.pillars] == [p["s"] for s in b.segments if s.row for p in s.row.pillars]


def test_row_line_corrects_heading_drift():
    ends = {}
    for corr in (False, True):
        site, w = world()
        w.drift_yaw = 0.003                       # 1m 걸을 때마다 0.17° 씩 실제 방향이 틀어짐
        b = PatrolBrain(site, PatrolParams(line_correct=corr, pillar_fix=False))
        b2, evs, t, right = run(site, w, brain=b, T=700)
        ends[corr] = (math.hypot(*w.true[:2]), w.min_clear, b.state)
    assert ends[True][2] == "DONE" and ends[True][0] < 1.5, ends      # 보정하면 한 바퀴 돌고 출발점 1.5m 안
    assert ends[False][2] != "DONE" or ends[False][0] > ends[True][0], ends
    assert ends[True][1] > 0.2


def test_car_missed_by_camera_found_by_lidar():
    site, w = world(empty=True)
    c = w.add_slot_car(0, 2, "77가7777"); c.invisible = True
    b, evs, t, right = run(site, w, T=200, until=lambda b, e: b.seg_i == 1)
    k = kinds(evs)
    assert "SLOT_CAR_LIDAR" in k
    assert "PLATE_UNREADABLE" in k or "PLATE_READ" in k          # 그 차 앞으로 가서 확인은 함
    assert sum(1 for e in evs if e["event"] == "SLOT_CAR_LIDAR") == 1   # 빈 칸은 차로 안 봄


def test_no_pose_does_not_crash():
    site, w = world(empty=True)
    b = PatrolBrain(site)
    assert b.step(None, None, [], 0.0)[0] == (0.0, 0.0, 0.0)
    b.command("start", 0)
    assert b.step(None, w.lidar(), [], 0.1)[0] == (0.0, 0.0, 0.0)


def test_clear_estop_needs_resume():
    site, w = world(empty=True)
    b = PatrolBrain(site); b.command("start", 0); b.command("estop"); b.command("clear_estop")
    assert b.step(tuple(w.odom), w.lidar(), [], 0.1)[0] == (0.0, 0.0, 0.0)
    b.command("resume")
    assert b.step(tuple(w.odom), w.lidar(), [], 0.2)[0] != (0.0, 0.0, 0.0)


def test_safety_filter_blocks_motion_toward_close_points():
    from parking_guard.patrol_logic import safety_filter
    car_side = np.c_[np.linspace(-1, 1, 30), np.full(30, -0.5)]        # 오른쪽 0.3m 옆에 차
    assert safety_filter((0.0, -0.15, 0.0), car_side, 0.35, 0.2)[0] == (0.0, 0.0, 0.0)   # 차 쪽 옆걸음 막음
    assert safety_filter((0.0, 0.15, 0.0), car_side, 0.35, 0.2)[0] == (0.0, 0.15, 0.0)   # 멀어지는 건 허용
    wall = np.c_[np.full(30, 0.75), np.linspace(-1, 1, 30)]            # 로봇 앞면에서 0.4m
    assert safety_filter((0.3, 0.0, 0.0), wall, 0.35, 0.2)[0][0] == 0.0
    assert safety_filter((-0.2, 0.0, 0.0), wall, 0.35, 0.2)[0][0] == -0.2


def test_never_closer_than_margin_whole_scenario():
    site, w = world(box=True, lane_car=True)
    b, evs, t, right = run(site, w)
    assert b.state == "DONE" and w.min_clear > 0.3, w.min_clear


MARKERS = [{"id": 1, "x": 17.6, "y": 0.3, "z": 0.45, "yaw": 180},     # B 너머, A 쪽을 봄 (① 끝에서 보임)
           {"id": 2, "x": 16.3, "y": 10.1, "z": 0.45, "yaw": 270},    # C 너머 (② 끝)
           {"id": 3, "x": -1.1, "y": 8.7, "z": 0.45, "yaw": 0},       # D 너머 (③ 끝)
           {"id": 4, "x": 0.2, "y": -1.1, "z": 0.45, "yaw": 90}]      # A 너머 (④ 끝)


def run_markers(site, w, brain, T=700, dt=0.1):
    evs, t, nxt = [], 0.0, 0.0
    brain.command("start", 0)
    while t < T:
        obs = []
        if t >= nxt:
            obs, nxt = w.camera(), t + 1.0
        for m in w.marker_obs(site):
            brain.marker_fix(m, t)
        cmd, ev = brain.step(tuple(w.odom), w.lidar(), obs, t)
        evs += ev
        w.move(cmd, dt); t += dt
        if brain.state == "DONE":
            break
    return evs


def test_markers_fix_drift_where_no_row():
    ends = {}
    for use in (False, True):
        site, w = world()
        if use:
            site.markers = {m["id"]: m for m in MARKERS}
        w.drift_yaw = 0.004                        # 줄 보정만으로는 못 버티는 정도
        b = PatrolBrain(site)
        run_markers(site, w, b)
        ends[use] = (math.hypot(*w.true[:2]), b.state, b.marker_n, w.min_clear)
    assert ends[True][1] == "DONE" and ends[True][2] > 20, ends
    assert ends[True][0] < 0.5 and ends[True][0] < ends[False][0], ends      # 마커 + 줄 보정이면 출발점 50cm 안
    assert ends[True][3] > 0.3


def test_marker_wrong_jump_ignored():
    site, w = world(empty=True)
    site.markers = {m["id"]: m for m in MARKERS}
    b = PatrolBrain(site)
    # 로봇이 (0,0)에 있는데 B 너머 마커가 바로 앞 1m 에 보인다고 함 → 15m 차이 → 무시
    assert not b.marker_fix({"id": 1, "bx": 1.0, "by": 0.0, "yaw": 0.0, "dist": 1.0, "raw": [0.0, 0.0, 0.0]})
    assert not b.marker_fix({"id": 99, "bx": 1.0, "by": 0.0, "yaw": 0.0, "dist": 1.0, "raw": [0.0, 0.0, 0.0]})
    assert np.allclose(b.corr, 0)


def test_simple_sheet_full_lap(tmp_path):
    """간단 측정(가로·세로·차와 거리 2.5m + 꼭짓점 기준 마커)만으로 한 바퀴"""
    import yaml
    from parking_guard.tools.site_from_sheet import build, read_markers
    sheet = tmp_path / "s.csv"
    sheet.write_text("항목,값\n가로,16.5\n세로,9.0\n차와_거리,2.5\n", encoding="utf-8")
    mk = tmp_path / "m.csv"
    mk.write_text("id,꼭짓점,끝쪽으로,안쪽으로,높이\n10,A,1.5,0,45\n11,B,1.5,0,45\n12,C,1.5,0,45\n13,D,1.5,0,45\n", encoding="utf-8")
    from parking_guard.tools.site_from_sheet import read_sheet
    cfg = build(read_sheet(str(sheet))); cfg["markers"] = read_markers(str(mk), cfg)
    out = tmp_path / "site.yaml"; out.write_text(yaml.safe_dump(cfg, allow_unicode=True), encoding="utf-8")
    site = Site.load(str(out)); w = SimWorld(site)
    for i in (0, 2, 3, 5):
        w.add_slot_car(0, i, PL[i])
    for i in range(3):
        w.add_slot_car(1, i, PL[6 + i])
    w.add_slot_car(2, 4, PL[9])
    w.drift_yaw = 0.003
    b = PatrolBrain(site)
    evs = run_markers(site, w, b)
    assert b.state == "DONE" and math.hypot(*w.true[:2]) < 0.5 and w.min_clear > 0.3
    assert sum(1 for e in evs if e["event"] == "PLATE_READ") >= 7


@pytest.mark.parametrize("e", [-0.3, 0.75, 1.2])
def test_real_site_16_5_by_1_51_with_aisle_car(tmp_path, e):
    """상상관 B2 실측(가로 16.5, 세로 1.51, 주차선에서 2.2m) + 통로 가운데쯤 불법주차 차"""
    import yaml
    from parking_guard.tools.site_from_sheet import build
    cfg = build({"가로": "16.5", "세로": "1.51", "주차선과_거리": "2.2"})
    from parking_guard.tools.site_from_sheet import marker_from_corner
    cfg["markers"] = [{"id": i, **marker_from_corner(cfg, c, 1.5, 0.0, 0.45)} for i, c in zip((10, 11, 12, 13), "ABCD")]
    out = tmp_path / "site.yaml"; out.write_text(yaml.safe_dump(cfg, allow_unicode=True), encoding="utf-8")
    site = Site.load(str(out)); w = SimWorld(site)
    for i in (0, 1, 3, 4, 5):
        w.add_slot_car(0, i, PL[i])
    for i in (0, 2, 3, 5):
        w.add_slot_car(2, i, PL[5 + i])
    w.add_lane_car(0, 8.0, e=e)
    for m in site.markers.values():                       # 마커는 박스에 붙여 세움 → 박스도 장애물로
        w.add_box(float(m["x"]), float(m["y"]), 0.4, 0.4)
    b = PatrolBrain(site)
    evs = run_markers(site, w, b, T=900)
    assert b.state == "DONE" and math.hypot(*w.true[:2]) < 0.3 and w.min_clear > 0.4
    assert "AVOID_LEFT" in kinds(evs) and "SAFETY_STOP" not in kinds(evs)
    assert b.marker_n > 50                                   # 통로 양 끝 마커 10~13 이 보정에 쓰임


def test_slot_check_reads_cars_and_skips_empty():
    """칸마다 돌아보기(2026-12-05): 차 위치 추정 없이 칸 가운데마다 서서 돌아봄 → 차 있는 칸은 읽고 빈 칸은 넘어감, 차 쪽으로 다가가지 않음"""
    site = Site.load(SITE); w = SimWorld(site)
    w.add_slot_car(0, 0, PL[0], pass_ok=False); w.add_slot_car(0, 2, PL[1], pass_ok=False)
    b = PatrolBrain(site, PatrolParams(slot_check=True)); b.command("start", 0)
    evs, t, nxt, far = [], 0.0, 0.0, 0.0
    while t < 600 and b.state != "DONE":
        obs = []
        if t >= nxt: obs, nxt = w.camera(), t + 1.0
        cmd, ev = b.step(tuple(w.odom), w.lidar(), obs, t); evs += ev
        if b.seg_i == 0: far = max(far, -b.seg.local(*w.true[:2])[1])       # 구간 ① 에서 차 쪽(오른쪽)으로 벗어난 최대 거리
        w.move(cmd, 0.1); t += 0.1
    assert b.state == "DONE"
    reads = {e["slot"]: e["plate"] for e in evs if e["event"] == "PLATE_READ"}
    n1 = len(site.segments[0].row.slots)
    assert reads == {site.segments[0].row.slots[0]["id"]: PL[0], site.segments[0].row.slots[2]["id"]: PL[1]}
    assert not any(e["event"] == "SLOT_CLEAR" and e["slot"] in reads for e in evs)
    assert any(e["event"] == "SLOT_CLEAR" for e in evs)          # 빈 칸 중 일부는 돌아보지 않고 지나감
    assert sum(1 for e in evs if e["event"] in ("SLOT_EMPTY", "SLOT_CLEAR")) == sum(len(sg.row.slots) for sg in site.segments if sg.row is not None and sg.plates) - 2
    assert far < 0.3 and n1 >= 3
