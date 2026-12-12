"""
lap_tracker 단위 테스트.  실행: python3 -m pytest test_lap_tracker.py -q   (pytest 없으면 python3 test_lap_tracker.py)
시간 단위는 초. 순찰 간격 30분, 확정 기준 30분.
"""
from parking_guard.lap_tracker import LapTracker, Sighting

M = 60


def kinds(chs):
    return [c.kind for c in chs]


def test_park_confirm_resolve():
    """기본 시나리오: 1회차 기록 -> 2회차 확정 -> 3회차 그대로 재알림 -> 4회차 해소"""
    tr = LapTracker(0.5, 30 * M)
    assert kinds(tr.update(1, 0, [Sighting(10, 2, "경기37바4713")])) == ["NEW"]
    c = tr.update(2, 30 * M, [Sighting(10.2, 2.1, "경기37바4713")])
    assert kinds(c) == ["CONFIRM"] and "경기37바4713" in c[0].message
    assert kinds(tr.update(3, 60 * M, [Sighting(10, 2, "경기37바4713")])) == ["STILL"]
    assert kinds(tr.update(4, 90 * M, [])) == ["RESOLVED"]
    assert tr.open_tracks() == []


def test_short_stop_cleared():
    """잠깐 정차: 1회차에만 있고 2회차에 없음 -> 해제, 알림 없음"""
    tr = LapTracker(0.5, 30 * M)
    tr.update(1, 0, [Sighting(5, 1, "12가3456")])
    assert kinds(tr.update(2, 30 * M, [])) == ["CLEARED"]


def test_replaced_same_spot():
    """같은 자리에 다른 차: 위치만 보면 확정됐을 상황 -> 번호판이 달라서 교체 + 새 기록"""
    tr = LapTracker(0.5, 30 * M)
    tr.update(1, 0, [Sighting(10, 2, "12가3456")])
    c = tr.update(2, 30 * M, [Sighting(10.1, 2, "34나5678")])
    assert kinds(c) == ["REPLACED", "NEW"]
    assert c[1].plate == "34나5678"


def test_moved_within_aisle_keeps_time():
    """같은 번호판이 통로 안에서 2m 옮김 -> 같은 차, 처음 본 시각부터 계속 셈 -> 확정"""
    tr = LapTracker(0.5, 30 * M)
    tr.update(1, 0, [Sighting(10, 2, "12가3456")])
    c = tr.update(2, 30 * M, [Sighting(12, 2, "12가3456")])
    assert kinds(c) == ["MOVED", "CONFIRM"]


def test_plate_unreadable_falls_back_to_position():
    """번호판을 한쪽 회차에서 못 읽음 -> 위치로 같은 차 판단, 읽힌 번호판은 채워 넣음"""
    tr = LapTracker(0.5, 30 * M)
    tr.update(1, 0, [Sighting(3, 1, None)])
    c = tr.update(2, 30 * M, [Sighting(3.2, 1, "56다7890")])
    assert kinds(c) == ["CONFIRM"] and c[0].plate == "56다7890"


def test_not_long_enough_waits():
    """순찰 간격이 짧아 확정 기준(30분)에 못 미침 -> 대기, 다음 회차에 확정"""
    tr = LapTracker(0.5, 30 * M)
    tr.update(1, 0, [Sighting(1, 1, "12가3456")])
    assert kinds(tr.update(2, 20 * M, [Sighting(1, 1, "12가3456")])) == ["WAIT"]
    assert kinds(tr.update(3, 40 * M, [Sighting(1, 1, "12가3456")])) == ["CONFIRM"]


def test_two_cars_independent():
    """두 대: 하나는 계속 있음(확정), 하나는 떠남(해제), 새 차 등장(기록)"""
    tr = LapTracker(0.5, 30 * M)
    tr.update(1, 0, [Sighting(1, 1, "12가3456"), Sighting(8, 1, "34나5678")])
    c = tr.update(2, 30 * M, [Sighting(1, 1, "12가3456"), Sighting(15, 1, "78라1234")])
    assert sorted(kinds(c)) == sorted(["CONFIRM", "CLEARED", "NEW"])


def test_far_away_without_plate_is_new_car():
    """번호판 없이 반경 밖 -> 다른 차로 봄 (이전 차 해제 + 새 기록)"""
    tr = LapTracker(0.5, 30 * M)
    tr.update(1, 0, [Sighting(1, 1, None)])
    assert sorted(kinds(tr.update(2, 30 * M, [Sighting(3, 1, None)]))) == ["CLEARED", "NEW"]


if __name__ == "__main__":
    import inspect, sys
    fails = 0
    for n, f in sorted(globals().items()):
        if n.startswith("test_") and inspect.isfunction(f):
            try:
                f(); print("PASS", n)
            except AssertionError as e:
                fails += 1; print("FAIL", n, e)
    sys.exit(1 if fails else 0)


# ---------- 남은 통로 폭 ----------
def test_gap_in_message_and_urgent_confirm():
    tr = LapTracker(match_radius=0.5, confirm_after=1800, urgent_confirm_after=300)
    ch = tr.update(1, 0, [Sighting(4.0, 0.0, "12가3456", 0.9, "", gap=2.1)])
    assert ch[0].kind == "NEW" and ch[0].grade == "BLOCKED" and "통행 불가" in ch[0].message
    ch = tr.update(2, 400, [Sighting(4.0, 0.0, "12가3456", 0.9, "", gap=2.1)])   # 6.7분: 긴급 기준(5분) 넘음
    assert ch[0].kind == "CONFIRM" and "긴급" in ch[0].message


def test_wide_gap_uses_normal_confirm():
    tr = LapTracker(match_radius=0.5, confirm_after=1800, urgent_confirm_after=300)
    tr.update(1, 0, [Sighting(4.0, 2.0, "12가3456", 0.9, "", gap=3.6)])
    ch = tr.update(2, 400, [Sighting(4.0, 2.0, "12가3456", 0.9, "", gap=3.6)])
    assert ch[0].kind == "WAIT" and ch[0].grade == "OK"


def test_no_gap_is_unknown():
    tr = LapTracker()
    ch = tr.update(1, 0, [Sighting(1.0, 1.0, None)])
    assert ch[0].grade is None and "남은 폭" not in ch[0].message
