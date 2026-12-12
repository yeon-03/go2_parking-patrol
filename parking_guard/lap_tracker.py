"""
lap_tracker.py — 순찰 회차별로 통로 점유 차량을 비교해 불법주차를 판정한다 (ROS 의존 없는 순수 로직)

한 회차(lap)가 끝날 때마다, 그 회차에 통로 감시구역 안에서 본 차량 목록을 update() 에 넣는다.
같은 차인지는 '위치(반경 match_radius)' 와 '번호판' 을 같이 본다.

  1회차에 처음 봄                        -> NEW        기록만 (위치·사진·시각·번호판)
  다음 회차에 같은 차가 같은 자리에 있음
      처음 본 지 confirm_after 이상 지남 -> CONFIRM    불법주차 확정 -> 경고음 + 대시보드 알림
      아직 시간이 안 됨                  -> WAIT       기록 유지
  확정된 차가 다음 회차에도 그대로       -> STILL      재알림
  같은 자리에 번호판이 다른 차           -> REPLACED   이전 차는 끝, 새 차는 NEW 로 다시 시작
  같은 번호판 차가 통로 안 다른 위치     -> MOVED      같은 차로 보고 위치만 갱신 (시간은 이어서 셈)
  기록만 된 차가 다음 회차에 없음        -> CLEARED    잠깐 정차였음, 해제
  확정된 차가 다음 회차에 없음           -> RESOLVED   조치 완료(해소)

번호판을 못 읽은 경우(plate=None)에는 위치만으로 판단한다. 한쪽만 읽혔으면 같은 차로 본다.

ROS2 노드에서 쓰는 예:
    tracker = LapTracker(match_radius=0.5, confirm_after=30*60)
    # 회차가 끝날 때
    changes = tracker.update(lap_no, now_sec, [Sighting(x, y, plate, conf, image_path), ...])
    for ch in changes:
        if ch.kind in ("CONFIRM", "STILL"): 경고음 + 대시보드 알림(ch.message)
"""
from dataclasses import dataclass, field
import math
from typing import List, Optional


@dataclass
class Sighting:
    """한 회차에서 통로 감시구역 안에서 본 차량 1대"""
    x: float                       # 지도 좌표 (m)
    y: float
    plate: Optional[str] = None    # 번호판 (못 읽었으면 None)
    plate_conf: float = 0.0
    image: str = ""                # 증거 사진 경로
    gap: Optional[float] = None    # 차 옆에 남은 통로 폭 (m), 모르면 None


@dataclass
class Track:
    id: int
    x: float
    y: float
    plate: Optional[str]
    first_seen: float
    last_seen: float
    status: str = "PENDING"        # PENDING(기록만) / CONFIRMED(확정) / CLOSED
    laps: List[int] = field(default_factory=list)
    images: List[str] = field(default_factory=list)
    gap: Optional[float] = None


@dataclass
class Change:
    kind: str                      # NEW / WAIT / CONFIRM / STILL / MOVED / REPLACED / CLEARED / RESOLVED
    track_id: int
    plate: Optional[str]
    x: float
    y: float
    minutes: float                 # 처음 본 뒤 지난 시간(분)
    message: str
    gap: Optional[float] = None    # 남은 통로 폭 (m)
    grade: Optional[str] = None    # OK / NO_FIRE / BLOCKED / None(모름)


def same_plate(a: Optional[str], b: Optional[str]) -> Optional[bool]:
    """둘 다 읽었으면 같은지 여부, 하나라도 못 읽었으면 None(모름)"""
    if not a or not b:
        return None
    return a == b


def _dist(t: Track, s: Sighting) -> float:
    return math.hypot(t.x - s.x, t.y - s.y)


def _name(plate: Optional[str]) -> str:
    return plate if plate else "번호판 미확인 차량"


GRADE_KO = {"OK": "여유", "NO_FIRE": "소방차 통과 불가", "BLOCKED": "통행 불가"}


class LapTracker:
    def __init__(self, match_radius: float = 0.5, confirm_after: float = 30 * 60,
                 fire_pass: float = 3.0, car_pass: float = 2.5,
                 urgent_confirm_after: Optional[float] = None, urgent_grades=("NO_FIRE", "BLOCKED")):
        """
        fire_pass / car_pass: 남은 폭 등급 기준 (m)
        urgent_confirm_after: 통로를 많이 막은 차(urgent_grades)는 이 시간만 지나도 확정 (None 이면 같은 기준)
        """
        self.r = match_radius
        self.confirm_after = confirm_after
        self.fire_pass, self.car_pass = fire_pass, car_pass
        self.urgent_after = urgent_confirm_after
        self.urgent_grades = set(urgent_grades)
        self.tracks: List[Track] = []
        self._next = 1

    def grade(self, gap: Optional[float]) -> Optional[str]:
        if gap is None:
            return None
        return "OK" if gap >= self.fire_pass else ("NO_FIRE" if gap >= self.car_pass else "BLOCKED")

    def _gap_text(self, t: Track) -> str:
        g = self.grade(t.gap)
        return f", 남은 폭 {t.gap:.1f}m({GRADE_KO[g]})" if g else ""

    def _limit(self, t: Track) -> float:
        if self.urgent_after is not None and self.grade(t.gap) in self.urgent_grades:
            return min(self.confirm_after, self.urgent_after)
        return self.confirm_after

    def _ch(self, kind, t: Track, mins, msg) -> Change:
        return Change(kind, t.id, t.plate, t.x, t.y, mins, msg, t.gap, self.grade(t.gap))

    def open_tracks(self) -> List[Track]:
        return [t for t in self.tracks if t.status != "CLOSED"]

    def _new(self, lap, now, s: Sighting) -> Change:
        t = Track(self._next, s.x, s.y, s.plate, now, now, "PENDING", [lap], [s.image] if s.image else [], s.gap)
        self._next += 1
        self.tracks.append(t)
        return self._ch("NEW", t, 0.0, f"[기록] {_name(t.plate)} 통로 점유 발견 ({t.x:.1f}, {t.y:.1f}){self._gap_text(t)}")

    def update(self, lap: int, now: float, sightings: List[Sighting]) -> List[Change]:
        changes: List[Change] = []
        left = list(range(len(sightings)))       # 아직 짝이 안 정해진 관측
        opened = self.open_tracks()

        # 1) 같은 번호판을 먼저 짝지음 (위치가 조금 달라도 같은 차)
        matched = {}
        for t in opened:
            if not t.plate:
                continue
            for i in left:
                if same_plate(t.plate, sightings[i].plate):
                    matched[t.id] = i; left.remove(i); break

        # 2) 남은 것은 위치로 짝지음 (가까운 순)
        pairs = sorted(((_dist(t, sightings[i]), t.id, i) for t in opened if t.id not in matched
                        for i in left), key=lambda p: p[0])
        used_t, used_i = set(), set()
        for d, tid, i in pairs:
            if d > self.r or tid in used_t or i in used_i:
                continue
            matched[tid] = i; used_t.add(tid); used_i.add(i)
        left = [i for i in left if i not in used_i]

        for t in opened:
            i = matched.get(t.id)
            if i is None:                                    # 이번 회차에 없음
                mins = (now - t.first_seen) / 60
                if t.status == "CONFIRMED":
                    changes.append(self._ch("RESOLVED", t, mins,
                                            f"[해소] {_name(t.plate)} 이동 확인, 통로 비워짐 ({mins:.0f}분 점유)"))
                else:
                    changes.append(self._ch("CLEARED", t, mins, f"[해제] {_name(t.plate)} 다음 순찰 때 없음 (잠깐 정차)"))
                t.status = "CLOSED"
                continue

            s = sightings[i]
            sp = same_plate(t.plate, s.plate)
            if sp is False:                                   # 같은 자리, 다른 차
                mins = (now - t.first_seen) / 60
                changes.append(self._ch("REPLACED", t, mins,
                                        f"[교체] 같은 자리에 다른 차량 ({_name(t.plate)} -> {_name(s.plate)})"))
                t.status = "CLOSED"
                left.append(i)                                # 새 차로 다시 시작
                continue

            moved = _dist(t, s) > self.r
            t.x, t.y, t.last_seen = s.x, s.y, now
            t.laps.append(lap)
            if s.image:
                t.images.append(s.image)
            if not t.plate and s.plate:
                t.plate = s.plate
            if s.gap is not None:
                t.gap = s.gap                                 # 최근 회차 폭으로 갱신 (옆 차가 빠지면 넓어짐)
            mins = (now - t.first_seen) / 60
            gt = self._gap_text(t)
            if moved:
                changes.append(self._ch("MOVED", t, mins,
                                        f"[이동] {_name(t.plate)} 통로 안에서 위치만 바뀜 ({t.x:.1f}, {t.y:.1f})"))
            if t.status == "CONFIRMED":
                changes.append(self._ch("STILL", t, mins, f"[재알림] {_name(t.plate)} {mins:.0f}분째 통로 점유{gt}"))
            elif now - t.first_seen >= self._limit(t):
                t.status = "CONFIRMED"
                urgent = self._limit(t) < self.confirm_after
                changes.append(self._ch("CONFIRM", t, mins,
                                        f"[확정{'·긴급' if urgent else ''}] {_name(t.plate)} {mins:.0f}분째 통로 점유{gt} -> 불법주차"))
            else:
                changes.append(self._ch("WAIT", t, mins, f"[대기] {_name(t.plate)} {mins:.0f}분째, 확정 기준 미달{gt}"))

        for i in sorted(left):
            changes.append(self._new(lap, now, sightings[i]))
        return changes
