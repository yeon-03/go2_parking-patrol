"""
lap_logic.py — 한 회차 동안 쌓인 관측을 차 단위로 묶기 (ROS 의존 없음)

순찰하면서 같은 차를 여러 번(여러 프레임, 여러 웨이포인트에서) 보게 된다.
회차가 끝나면 이 관측들을 '차 1대 = Sighting 1개' 로 묶어서 lap_tracker 에 넘긴다.

묶는 규칙
  1) 위치로 먼저 묶는다 (radius 안이면 같은 차). 한 회차 안에서 그렇게 가까이 차 두 대가 있을 수 없으므로
     -> 같은 차를 여러 장 찍다 한 장만 번호를 잘못 읽어도 차가 둘로 나뉘지 않음
  2) 위치는 떨어져 있어도(보는 각도에 따라 위치 추정이 흔들림) 확실히 읽은 번호판이 같으면,
     merge_dist 안에서는 같은 차로 합친다
  3) 묶음마다 차 위치 = 관측 위치 중앙값, 번호판 = 확실히 읽은(valid) 것들의 다수결(확신도 합)
"""
import math
import statistics

from .lap_tracker import Sighting
from .plate.plate_vote import vote_whole


def _center(g):
    return statistics.median(o["x"] for o in g), statistics.median(o["y"] for o in g)


def _plates(g):
    return {o["plate"] for o in g if o.get("valid") and o.get("plate")}


def aggregate_lap(observations, radius=0.8, merge_dist=3.0):
    """
    observations: [{"x","y","plate","plate_conf","valid","image"}, ...]  (통로 안 관측만)
    반환: [Sighting, ...]
    """
    groups = []
    # 1) 위치로 묶기 (확실한 번호판이 있는 관측부터 넣어 중심이 안정적이게)
    for o in sorted(observations, key=lambda o: (not o.get("valid"), -float(o.get("plate_conf", 0)))):
        best, bd = None, radius
        for g in groups:
            cx, cy = _center(g)
            d = math.hypot(cx - o["x"], cy - o["y"])
            if d <= bd:
                best, bd = g, d
        if best is None:
            groups.append([o])
        else:
            best.append(o)

    # 2) 같은 번호판인 묶음 합치기 (merge_dist 안)
    merged = True
    while merged:
        merged = False
        for i in range(len(groups)):
            for j in range(i + 1, len(groups)):
                a, b = groups[i], groups[j]
                if _plates(a) & _plates(b):
                    (ax, ay), (bx, by) = _center(a), _center(b)
                    if math.hypot(ax - bx, ay - by) <= merge_dist:
                        groups[i] = a + b; del groups[j]; merged = True
                        break
            if merged:
                break

    # 3) 묶음마다 Sighting
    out = []
    for g in groups:
        reads = [(o["plate"], float(o.get("plate_conf", 0.0))) for o in g if o.get("valid") and o.get("plate")]
        plate, _ = vote_whole(reads)
        conf = max((c for t, c in reads if t == plate), default=0.0)
        img_src = max(g, key=lambda o: (bool(o.get("valid")) and o.get("plate") == plate,
                                        float(o.get("plate_conf", 0.0))))
        cx, cy = _center(g)
        gaps = [float(o["gap_m"]) for o in g if o.get("gap_m") is not None]
        gap = statistics.median(gaps) if gaps else None
        out.append(Sighting(x=cx, y=cy, plate=plate or None, plate_conf=conf, image=img_src.get("image", ""), gap=gap))
    return out
