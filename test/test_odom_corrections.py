"""실측 오차 보정 시험: 거리 비율·방향 휨·회전 비율·큰 마커 오차 받아들이기·IMU 위치 합치기"""
import math
import os

import numpy as np

from parking_guard.patrol_logic import PatrolBrain, PatrolParams
from parking_guard.sim_world import SimWorld
from parking_guard.site import Site

SITE = os.path.join(os.path.dirname(__file__), "site_example.yaml")


def brain(**kw):
    site = Site.load(SITE)
    site.markers = {7: {"id": 7, "x": 20.0, "y": 0.0, "yaw": 180.0, "z": 0.45}}
    return site, PatrolBrain(site, PatrolParams(plates=False, **kw))


def walk(b, n, step=0.1, yaw=0.0):
    """odom 으로 x 방향 n*step m 걸은 것처럼 step 호출 (IDLE 이라 움직이진 않음 — 위치 계산만 봄)"""
    for i in range(n + 1):
        b.step((i * step, 0.0, yaw), np.zeros((0, 2)), [], i * 0.1)


def test_odom_scale_stretches_distance():
    _, b = brain(odom_scale=1.3)
    walk(b, 100)                                   # odom 10 m
    x, y, _ = b._est(b._raw)
    assert abs(x - 13.0) < 0.05 and abs(y) < 0.01


def test_yaw_per_m_turns_estimate():
    _, b = brain(yaw_per_m_deg=2.0)
    walk(b, 100)
    assert abs(math.degrees(b._est(b._raw)[2]) - 20.0) < 0.5


def test_turn_scale():
    _, b = brain(turn_scale=1.05)
    for i in range(91):
        b.step((0.0, 0.0, math.radians(i)), np.zeros((0, 2)), [], i * 0.1)
    assert abs(math.degrees(b._est(b._raw)[2]) - 94.5) < 0.3


def test_big_marker_error_accepted_after_long_walk_and_scale_learns():
    # 로봇이 odom 보다 30% 더 걸음: odom 12 m 일 때 실제 15.6 m → 마커(20 m)까지 실제 4.4 m
    _, b = brain()
    walk(b, 120)
    t = 12.1
    for k in range(3):
        ok = b.marker_fix({"id": 7, "bx": 4.4, "by": 0.0, "yaw": 0.0, "dist": 4.4 if k else 3.4, "raw": [12.0, 0.0, 0.0]}, t + 0.1 * k)
    # dist 3.4 이하만 씀 (marker_max_dist 3.5) → 첫 번째만 dist 3.4, 나머지는 4.4 로 버려짐 → 연속 2번 확인 위해 다시
    for k in range(3):
        ok = b.marker_fix({"id": 7, "bx": 4.4, "by": 0.0, "yaw": 0.0, "dist": 3.4, "raw": [12.0, 0.0, 0.0]}, t + 1 + 0.1 * k)
    assert ok, "3.6 m 오차지만 12 m 걸은 뒤라 받아들여야 함"
    assert b.scale > 1.05, f"거리 비율을 배워야 함 ({b.scale})"
    assert abs(b._est(b._raw)[0] - 15.6) < 1.0


def test_small_walk_big_jump_rejected():
    _, b = brain()
    walk(b, 10)                                    # 1 m 만 걸음
    for k in range(3):
        ok = b.marker_fix({"id": 7, "bx": 2.0, "by": 3.0, "yaw": 0.0, "dist": 3.0, "raw": [1.0, 0.0, 0.0]}, 2 + 0.1 * k)
    assert not ok


def test_imu_fuse_keeps_straight_line_when_odom_yaw_drifts():
    """odom 방향이 혼자 돌아도(실제는 직진) IMU 로 합친 위치는 직선을 유지해야 함"""
    from parking_guard.tools.stress_sim import ImuFuse
    site = Site.load(SITE); w = SimWorld(site)
    w.odom_yaw_rate = math.radians(6.0) / 60          # odom 만 1분에 6° 돎
    f = ImuFuse()
    for _ in range(300):                               # 30초, 0.3 m/s 직진 = 9 m
        f.update(w); w.move((0.3, 0.0, 0.0), 0.1)
    fx, fy, fyaw = f.update(w)
    assert abs(w.odom[1]) > 0.2, "odom 은 휘어야 정상 (시험 전제)"
    assert abs(fy) < 0.05 and abs(fx - 9.0) < 0.1 and abs(fyaw) < 0.01
