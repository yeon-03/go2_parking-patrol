"""순수 로직 단위 테스트 (ROS 없이):  python3 -m pytest test/ -q"""
import base64
import json
import math

import numpy as np

from parking_guard.geometry import (make_T, transform_points, project, estimate_vehicle_point,
                                    ground_point_from_bbox, point_in_polygon, ZoneFilter)
from parking_guard.lap_logic import aggregate_lap
from parking_guard.audio import synth_alarm, to_wav, wav_duration, build_audio_requests, API_START, API_BLOCK

K = [600, 0, 640, 0, 600, 360, 0, 0, 1]   # 1280x720, 초점거리 600px

# base_link 기준 카메라: 앞 0.3m, 높이 0.1m, 광학 프레임(z=앞, x=오른쪽, y=아래)
# 광학 축 -> base: x_b = z_c, y_b = -x_c, z_b = -y_c
R_base_from_cam = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=float)


def T_base_from_cam():
    T = np.eye(4); T[:3, :3] = R_base_from_cam; T[:3, 3] = [0.3, 0, 0.1]; return T


def test_transform_roundtrip():
    T = make_T((1, 2, 3), (0, 0, math.sin(0.4), math.cos(0.4)))
    p = transform_points(T, [[1, 0, 0]])[0]
    assert np.allclose(p, [1 + math.cos(0.8), 2 + math.sin(0.8), 3])


def test_project_center():
    u, v, z = project(np.array([[0, 0, 5.0]]), K)
    assert abs(u[0] - 640) < 1e-6 and abs(v[0] - 360) < 1e-6 and z[0] == 5


def _car_face_points(dist=4.0, lateral=0.0, n=200, seed=0):
    """base_link 앞 dist m 에 폭 1.8m 높이 0~1.4m 차 앞면 + 뒤쪽 벽(10m) 점"""
    rng = np.random.default_rng(seed)
    car = np.c_[np.full(n, dist) + rng.normal(0, 0.02, n), rng.uniform(-0.9, 0.9, n) + lateral,
                rng.uniform(-0.25, 1.15, n)]
    wall = np.c_[np.full(n, 10.0), rng.uniform(-4, 4, n), rng.uniform(-0.25, 2.0, n)]
    return np.r_[car, wall]


def test_estimate_vehicle_point_uses_near_face():
    pts_base = _car_face_points(4.0, 0.5)
    T_cam_from_base = np.linalg.inv(T_base_from_cam())
    pts_cam = transform_points(T_cam_from_base, pts_base)
    # 차가 화면에 차지하는 bbox 계산
    corners = transform_points(T_cam_from_base, [[4, 0.5 - 0.9, -0.25], [4, 0.5 + 0.9, 1.15]])
    u, v, _ = project(corners, K)
    bbox = [min(u), min(v), max(u), max(v)]
    p_cam, n = estimate_vehicle_point(pts_cam, K, bbox)
    p_base = transform_points(T_base_from_cam(), [p_cam])[0]
    assert n > 50
    assert abs(p_base[0] - 4.0) < 0.15 and abs(p_base[1] - 0.5) < 0.2      # 벽(10m)에 끌려가지 않음


def test_estimate_vehicle_point_too_few():
    p, n = estimate_vehicle_point(np.zeros((0, 3)), K, [0, 0, 100, 100])
    assert p is None and n == 0


def test_ground_point():
    # base_link 의 바닥이 z=-0.3 인 상황. 바닥 위 4m 앞 바퀴 접지점 -> 화면 아래쪽 픽셀
    T = T_base_from_cam()
    foot_cam = transform_points(np.linalg.inv(T), [[4.0, 0.0, -0.3]])
    u, v, _ = project(foot_cam, K)
    p = ground_point_from_bbox([u[0] - 50, v[0] - 100, u[0] + 50, v[0]], K, T, ground_z=-0.3)
    assert p is not None and np.allclose(p, [4.0, 0.0, -0.3], atol=1e-6)


def test_ground_point_above_horizon_is_none():
    assert ground_point_from_bbox([600, 100, 680, 200], K, T_base_from_cam(), ground_z=-0.3) is None


def test_zone_filter():
    zf = ZoneFilter({"aisles": [{"name": "통로", "polygon": [[0, 0], [20, 0], [20, 6], [0, 6]]}],
                     "exclude": [{"name": "빗금", "polygon": [[15, 0], [20, 0], [20, 6], [15, 6]]}]})
    assert zf.classify(5, 3) == (True, "통로")
    assert zf.classify(17, 3)[0] is False            # 제외 구역
    assert zf.classify(5, 8) == (False, "")           # 주차면(통로 밖)
    assert point_in_polygon(1, 1, [[0, 0], [2, 0], [1, 2]])


def test_aggregate_lap_merges_same_car():
    """같은 차를 4번 봄(한 번은 번호 오독, 한 번은 못 읽음) + 멀리 다른 차 1대"""
    obs = [{"x": 10.0, "y": 2.0, "plate": "경기37바4713", "plate_conf": 0.9, "valid": True, "image": "a.jpg"},
           {"x": 10.3, "y": 2.1, "plate": "경기37바4718", "plate_conf": 0.6, "valid": True, "image": "b.jpg"},
           {"x": 10.1, "y": 1.9, "plate": "경기37바4713", "plate_conf": 0.95, "valid": True, "image": "c.jpg"},
           {"x": 9.9, "y": 2.0, "plate": "", "plate_conf": 0.0, "valid": False, "image": "d.jpg"},
           {"x": 3.0, "y": 2.0, "plate": "", "plate_conf": 0.0, "valid": False, "image": "e.jpg"}]
    s = sorted(aggregate_lap(obs, radius=0.8), key=lambda s: s.x)
    assert len(s) == 2
    assert s[0].plate is None and abs(s[0].x - 3.0) < 1e-9
    assert s[1].plate == "경기37바4713" and s[1].image == "c.jpg"      # 오독(4718)은 다수결에서 짐


def test_aggregate_lap_same_plate_far_apart_merged():
    """보는 각도 때문에 위치 추정이 1.5m 흔들려도 같은 번호판이면 한 대"""
    obs = [{"x": 5.0, "y": 1.0, "plate": "12가3456", "plate_conf": 0.9, "valid": True},
           {"x": 6.5, "y": 1.0, "plate": "12가3456", "plate_conf": 0.8, "valid": True}]
    s = aggregate_lap(obs, radius=0.8)
    assert len(s) == 1 and s[0].plate == "12가3456"


def test_aggregate_lap_two_cars_different_plates():
    """반경 밖, 번호판 다름 -> 두 대"""
    obs = [{"x": 5.0, "y": 1.0, "plate": "12가3456", "plate_conf": 0.9, "valid": True},
           {"x": 7.0, "y": 1.0, "plate": "34나5678", "plate_conf": 0.9, "valid": True}]
    assert len(aggregate_lap(obs, radius=0.8)) == 2


def test_audio_requests():
    wav = to_wav(synth_alarm("bark", 2.0, sr=16000), sr=16000)
    assert abs(wav_duration(wav) - 2.0) < 0.01
    reqs = build_audio_requests(wav, chunk_size=4096)
    assert reqs[0] == (API_START, "")
    blocks = [json.loads(p) for a, p in reqs[1:]]
    assert all(a == API_BLOCK for a, _ in reqs[1:])
    assert blocks[-1]["current_block_index"] == blocks[-1]["total_block_number"] == len(blocks)
    assert base64.b64decode("".join(b["block_content"] for b in blocks)) == wav


# ---------- 남은 통로 폭 ----------
from parking_guard.geometry import aisle_axes, free_gap, grade_of, passage_width

AISLE = [[0, -3], [12, -3], [12, 3], [0, 3]]          # 폭 6m, x 방향 통로


def _scene(car_y0, car_y1, car_x=4.0):
    """양쪽 벽(y=±3) + 바닥 + 차 뒷면 점"""
    xs = np.arange(0, 12, 0.1)
    walls = [np.c_[xs, np.full_like(xs, w), np.full_like(xs, h)] for w in (-3.0, 3.0) for h in (0.5, 1.0, 1.5)]
    floor = np.c_[np.random.RandomState(0).uniform(0, 12, 300), np.random.RandomState(1).uniform(-3, 3, 300), np.zeros(300)]
    ys = np.arange(car_y0, car_y1 + 1e-9, 0.05)
    car = np.vstack([np.c_[np.full_like(ys, car_x), ys, np.full_like(ys, h)] for h in (0.4, 0.8, 1.2)])
    return np.vstack(walls + [floor, car]), car


def test_aisle_axes():
    o, u, v, (a, b) = aisle_axes(AISLE)
    assert abs(abs(u[0]) - 1) < 1e-9 and abs(b - a - 6.0) < 1e-9


def test_free_gap():
    w, seg = free_gap([(-3, -2.9), (-0.9, 0.9), (2.9, 3), (0.8, 1.0)], -3, 3)
    assert abs(w - 2.0) < 1e-9 and seg == (-2.9, -0.9)       # 겹친 구간(0.8~1.0)도 처리


def test_gap_car_in_middle_blocks():
    pts, car = _scene(-0.9, 0.9)
    w, seg, full = passage_width(pts, car, (4.0, 0.0), (0.0, 0.0), AISLE)
    assert abs(full - 6.0) < 1e-6 and 1.9 <= w <= 2.15            # 벽~차 사이 2.1m
    assert grade_of(w)[0] == "BLOCKED"


def test_gap_car_to_side_ok():
    pts, car = _scene(1.0, 2.85)
    w, _, _ = passage_width(pts, car, (4.0, 1.9), (0.0, -1.0), AISLE)
    assert 3.8 <= w <= 4.05 and grade_of(w)[0] == "OK"


def test_gap_side_view_assumes_car_width():
    # 로봇이 차 옆(y=-2)에서 봄 -> 차 옆면(y=0.5)만 얇게 보임 -> 0.5~2.35 를 차로 봄
    xs = np.arange(2.0, 6.5, 0.05)
    car = np.vstack([np.c_[xs, np.full_like(xs, 0.5), np.full_like(xs, h)] for h in (0.4, 0.8)])
    w, seg, _ = passage_width(car, car, (4.0, 0.5), (4.0, -2.0), AISLE)
    assert abs(w - 3.5) < 0.1 and grade_of(w)[0] == "OK"


def test_gap_no_lidar_walls_uses_polygon():
    # 벽이 안 보여도 통로 다각형 폭(6m) 안에서 계산
    ys = np.arange(-0.9, 0.9, 0.05); car = np.c_[np.full_like(ys, 4.0), ys, np.full_like(ys, 0.8)]
    w, _, _ = passage_width(car, car, (4.0, 0.0), None, AISLE)
    assert abs(w - 2.1) < 0.15


def test_grade_thresholds():
    assert grade_of(3.2)[0] == "OK" and grade_of(2.7)[0] == "NO_FIRE" and grade_of(1.0)[0] == "BLOCKED"
    assert grade_of(None)[0] is None


def test_gap_partly_aside_no_fire():
    pts, car = _scene(-0.3, 1.5)                    # 차 가운데 y=0.6 -> 벽~차 2.7m
    w, _, _ = passage_width(pts, car, (4.0, 0.6), (0.0, 0.0), AISLE)
    assert 2.6 <= w <= 2.8 and grade_of(w)[0] == "NO_FIRE"
