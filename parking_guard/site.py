"""
site.py — 현장 설정(site.yaml)을 읽어 순찰 경로·통로·주차칸·기둥을 만든다 (ROS 의존 없음)

좌표: 출발점 A = (0, 0), x = A→B 방향(첫 변 진행 방향), y = 왼쪽. 단위 m.
순찰은 반시계 A→B→C→D→A. 주차 차량은 진행 방향 오른쪽(네모 바깥), 회피 공간은 왼쪽(네모 안쪽).

site.yaml 예시는 config/site.yaml 참고. 줄자로 잰 숫자만 넣으면 된다.
"""
import math

import numpy as np
import yaml


def _poly_contains(poly, x, y):
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]; x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1 + 1e-12) + x1:
            inside = not inside
    return inside


def _intersect(p, d, q, e):
    """직선 p + t d 와 q + s e 의 교점"""
    den = d[0] * e[1] - d[1] * e[0]
    if abs(den) < 1e-9:
        return np.asarray(q, float)
    t = ((q[0] - p[0]) * e[1] - (q[1] - p[1]) * e[0]) / den
    return np.asarray(p, float) + t * np.asarray(d, float)


class Segment:
    def __init__(self, i, name, p0, p1, cfg):
        self.i, self.name = i, name
        self.p0, self.p1 = np.asarray(p0, float), np.asarray(p1, float)
        v = self.p1 - self.p0
        self.length = float(np.hypot(*v))
        self.dir = v / self.length
        self.right = np.array([self.dir[1], -self.dir[0]])     # 진행 방향 오른쪽 (네모 바깥)
        self.left = -self.right
        self.yaw = math.atan2(self.dir[1], self.dir[0])
        self.plates = bool(cfg.get("plates", True))            # 이 변에서 번호판 확인을 하는지
        self.speed = cfg.get("speed")                           # 이 변 걷기 속도 (없으면 기본)
        self.row = None

    def local(self, x, y):
        """(진행 거리 s, 왼쪽 거리 e)"""
        d = np.array([x, y]) - self.p0
        return float(d @ self.dir), float(d @ self.left)

    def world(self, s, e=0.0):
        return self.p0 + self.dir * s + self.left * e


class Row:
    """한 변의 오른쪽 주차줄. 주차선(통로 경계)은 경로선에서 offset 만큼 오른쪽"""

    def __init__(self, seg, cfg):
        self.seg = seg
        self.offset = float(cfg.get("offset", 2.0))          # 경로선 → 주차선 (m)
        self.depth = float(cfg.get("depth", 5.2))            # 주차칸 깊이
        self.slot_w = float(cfg.get("slot_width", 2.5))
        self.start = float(cfg.get("start", 0.0))            # 변 시작점에서 첫 칸 시작까지 (진행 방향)
        self.count = int(cfg.get("slots", 0))
        every = int(cfg.get("pillar_every", 0))               # 몇 칸마다 기둥
        psize = float(cfg.get("pillar_size", 0.7))
        self.front = -seg.right                               # 차 앞면이 보는 방향 (통로 쪽)
        self.slots, self.pillars = [], []
        gap = float(cfg.get("pillar_gap", 0.0))                # 기둥이 칸 사이에서 차지하는 폭 (0 = 예전처럼 폭 없이 선 위에 있음). 2026-12-11 새 지도: 기둥 0.6 m + 3칸 6.9 m = 7.5 m
        s = self.start
        for k in range(self.count):
            if every and k and k % every == 0:
                self.pillars.append(self._pillar(s + gap / 2, psize)); s += gap
            c = seg.world(s + self.slot_w / 2) + seg.right * (self.offset + self.depth / 2)
            self.slots.append({"id": f"{seg.name}-{k + 1}", "center": c, "s": s + self.slot_w / 2,
                               "polygon": self._rect(s, s + self.slot_w)})
            s += self.slot_w
        if every and self.count:
            self.pillars.insert(0, self._pillar(self.start - gap / 2, psize))
            self.pillars.append(self._pillar(s + gap / 2, psize))
        for p in cfg.get("pillars_extra", []) or []:
            self.pillars.append(self._pillar(float(p), psize))
        for p in cfg.get("pillars_skip", []) or []:      # 시작점 기준 거리로 빼기
            self.pillars = [q for q in self.pillars if abs(q["s"] - float(p)) > 0.3]
        self.end = s
        self.polygon = self._rect(self.start, self.end) if self.count else None

    def _rect(self, s0, s1):
        g = self.seg
        a = g.world(s0) + g.right * self.offset; b = g.world(s1) + g.right * self.offset
        return [a.tolist(), b.tolist(), (b + g.right * self.depth).tolist(), (a + g.right * self.depth).tolist()]

    def _pillar(self, s, size):
        c = self.seg.world(s) + self.seg.right * (self.offset + size / 2)
        h = size / 2
        return {"s": s, "center": c, "size": size,
                "polygon": [[c[0] - h, c[1] - h], [c[0] + h, c[1] - h], [c[0] + h, c[1] + h], [c[0] - h, c[1] + h]]}


class Site:
    def __init__(self, cfg):
        self.cfg = cfg
        self.frame = cfg.get("frame", "aisle")
        # ArUco 마커 {id: {id, x, y, z, yaw(도)}} — 없으면 빈 dict
        self.markers = {int(m["id"]): {**m, "id": int(m["id"])} for m in (cfg.get("markers") or [])}
        self.marker_size = float(cfg.get("marker_size", 0.16))   # 인쇄한 검은 네모 한 변 (m)
        names = ["A", "B", "C", "D"]
        C = cfg["corners"]
        self.corners = {n: np.asarray(C[n], float) for n in names}
        segcfg = {int(k): v for k, v in (cfg.get("segments") or {}).items()}
        self.segments = []
        for i in range(4):
            a, b = names[i], names[(i + 1) % 4]
            sc = segcfg.get(i + 1, {}) or {}
            seg = Segment(i, "①②③④"[i], self.corners[a], self.corners[b], sc)
            if sc.get("row"):
                seg.row = Row(seg, sc["row"])
            seg.open_margin = float(sc.get("open_margin", 3.0))
            self.segments.append(seg)
        # 통로 다각형: 변마다 오른쪽으로 (주차선까지 또는 open_margin) 밀어낸 선들의 교점
        lines = []
        for s in self.segments:
            off = s.row.offset if s.row else s.open_margin
            lines.append((s.p0 + s.right * off, s.dir))
        self.aisle = [(_intersect(*lines[i - 1], *lines[i])).tolist() for i in range(4)]
        self.pillars = [p for s in self.segments if s.row for p in s.row.pillars]
        self.pillars += [{"s": 0, "center": np.asarray(p[:2], float), "size": p[2] if len(p) > 2 else 0.7,
                          "polygon": None} for p in cfg.get("pillars", []) or []]
        for p in self.pillars:
            if p["polygon"] is None:
                c, h = p["center"], p["size"] / 2
                p["polygon"] = [[c[0] - h, c[1] - h], [c[0] + h, c[1] - h], [c[0] + h, c[1] + h], [c[0] - h, c[1] + h]]

    @classmethod
    def load(cls, path):
        with open(path, encoding="utf-8") as f:
            return cls(yaml.safe_load(f))

    # ---- 판정용 ----
    def zones(self):
        """geometry.ZoneFilter 형식"""
        slots = [{"name": f"{s.name} 주차줄", "polygon": s.row.polygon, "front": s.row.front.tolist(), "seg": s.i}
                 for s in self.segments if s.row and s.row.polygon]
        excl = [{"name": "기둥", "polygon": p["polygon"]} for p in self.pillars]
        excl += [{"name": z.get("name", "제외"), "polygon": z["polygon"]} for z in self.cfg.get("exclude", []) or []]
        return {"frame": self.frame, "aisles": [{"name": "통로", "polygon": self.aisle}], "slots": slots, "exclude": excl}

    def in_aisle(self, x, y):
        return _poly_contains(self.aisle, x, y)

    def in_pillar(self, x, y, margin=0.0):
        for p in self.pillars:
            c, h = p["center"], p["size"] / 2 + margin
            if abs(x - c[0]) <= h and abs(y - c[1]) <= h:
                return True
        return False

    def free_point(self, x, y, margin=0.3):
        """로봇이 서도 되는 곳: 통로 안, 기둥에서 margin 이상"""
        return self.in_aisle(x, y) and not self.in_pillar(x, y, margin)

    def slot_at(self, x, y):
        for s in self.segments:
            if not s.row:
                continue
            for sl in s.row.slots:
                if _poly_contains(sl["polygon"], x, y):
                    return s, sl
        return None, None

    def nearest_row(self, x, y, max_dist=1.5):
        """주차선 근처(통로 쪽 max_dist 안, 또는 주차칸 안)의 줄 → (seg, 주차선까지 거리)"""
        best = None
        for s in self.segments:
            if not s.row:
                continue
            ls, le = s.local(x, y)
            if not (s.row.start - 0.5 <= ls <= s.row.end + 0.5):
                continue
            d = -le - s.row.offset          # 주차선 바깥(+)=주차칸 쪽, 안쪽(-)=통로 쪽
            if -max_dist <= d <= s.row.depth and (best is None or abs(d) < abs(best[1])):
                best = (s, d)
        return best

    def to_dict(self):
        """대시보드 지도용"""
        return {"corners": {k: v.tolist() for k, v in self.corners.items()}, "aisle": self.aisle,
                "segments": [{"name": s.name, "p0": s.p0.tolist(), "p1": s.p1.tolist(), "plates": s.plates,
                              "slots": [{"id": sl["id"], "polygon": sl["polygon"]} for sl in (s.row.slots if s.row else [])]}
                             for s in self.segments],
                "pillars": [{"center": p["center"].tolist(), "size": p["size"]} for p in self.pillars],
                "markers": [{"id": m["id"], "x": float(m["x"]), "y": float(m["y"]), "yaw": float(m["yaw"])} for m in self.markers.values()]}


def vehicle_center(site, x, y, half_len=2.2, small=False):
    """
    LiDAR 가 재는 건 차의 '보이는 면'. 주차줄 근처면 차 앞면으로 보고 반 차 길이만큼 주차칸 쪽으로 밀어 중심을 구한다.
    오토바이·자전거(small)는 0.5m 만 민다. 반환: (cx, cy, 주차선 기준 돌출 m(+면 통로로 나옴) 또는 None, seg)
    """
    r = site.nearest_row(x, y)
    if r is None:
        return x, y, None, None
    seg, d = r
    push = 0.5 if small else half_len
    c = np.array([x, y]) + seg.right * push
    protrude = max(0.0, -d)          # 앞면이 주차선보다 통로 쪽으로 나온 거리
    return float(c[0]), float(c[1]), protrude, seg
