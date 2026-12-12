"""
geometry.py — 좌표 계산 (ROS 의존 없음)

카메라에서 찾은 차(bbox)를 지도 좌표로 바꾸는 데 쓰는 함수들.

  1) LiDAR 점들을 카메라 좌표계(광학 프레임: z=앞, x=오른쪽, y=아래)로 옮긴다
  2) 카메라 내부값 K 로 화면에 투영해서, 차 bbox 안에 떨어지는 점만 고른다
  3) 그중 가장 가까운 면(차 앞/뒤/옆면)의 점들을 모아 차 위치 하나로 만든다
  LiDAR 점이 모자라면: bbox 아래쪽 가운데(바퀴가 땅에 닿는 곳)를 지나는 시선이 바닥과 만나는 점을 쓴다
"""
import math

import numpy as np


# ---------------- 변환 ----------------
def quat_to_mat(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def make_T(t, q):
    """t=(x,y,z), q=(x,y,z,w) -> 4x4. 'source 좌표를 target 좌표로' 바꾸는 행렬 (tf2 lookup_transform(target, source) 와 같은 뜻)"""
    T = np.eye(4)
    T[:3, :3] = quat_to_mat(*q)
    T[:3, 3] = t
    return T


def transform_points(T, pts):
    pts = np.asarray(pts, dtype=np.float64).reshape(-1, 3)
    return pts @ T[:3, :3].T + T[:3, 3]


def yaw_of(T):
    return math.atan2(T[1, 0], T[0, 0])


# ---------------- 투영 ----------------
def project(pts_cam, K):
    """카메라 광학 프레임 점 -> (u, v, z). z<=0 은 카메라 뒤"""
    K = np.asarray(K, dtype=np.float64).reshape(3, 3)
    z = pts_cam[:, 2]
    zs = np.where(z > 1e-6, z, 1e-6)
    u = K[0, 0] * pts_cam[:, 0] / zs + K[0, 2]
    v = K[1, 1] * pts_cam[:, 1] / zs + K[1, 2]
    return u, v, z


def points_in_bbox(pts_cam, K, bbox, shrink=0.1, min_depth=0.3, max_depth=20.0):
    """bbox 안으로 투영되는 점의 인덱스. bbox 가장자리는 배경이 섞이니 shrink 만큼 안쪽만 씀"""
    x1, y1, x2, y2 = bbox
    dx, dy = (x2 - x1) * shrink, (y2 - y1) * shrink
    u, v, z = project(pts_cam, K)
    m = (z > min_depth) & (z < max_depth) & (u >= x1 + dx) & (u <= x2 - dx) & (v >= y1 + dy) & (v <= y2 - dy)
    return np.nonzero(m)[0]


def estimate_vehicle_point(pts_cam, K, bbox, min_points=8, slab=0.8, return_points=False, **kw):
    """
    bbox 안 LiDAR 점들 중 가장 가까운 면을 차 위치로.
      - 깊이 하위 15% 를 '가장 가까운 면' 시작으로 보고, 거기서 slab(m) 안쪽 점들의 중앙값
      - 차 앞에 사람·기둥이 일부 가려도 15% 기준이라 한두 점에 끌려가지 않음
    반환: (점(카메라 좌표, 3,), 쓴 점 개수)  점이 모자라면 (None, 개수)
          return_points=True 면 (점, 개수, 차 면의 점들) — 통로 폭 계산에 씀
    """
    idx = points_in_bbox(pts_cam, K, bbox, **kw)
    if len(idx) < min_points:
        return (None, len(idx), None) if return_points else (None, len(idx))
    sel = pts_cam[idx]
    d = sel[:, 2]
    near = np.percentile(d, 15)
    face = sel[(d >= near - 0.2) & (d <= near + slab)]
    if len(face) < max(3, min_points // 2):
        face = sel
    if return_points:
        return np.median(face, axis=0), len(idx), face
    return np.median(face, axis=0), len(idx)


def ground_point_from_bbox(bbox, K, T_target_from_cam, ground_z=0.0):
    """
    bbox 아래쪽 가운데 픽셀을 지나는 시선이 target 좌표계의 바닥(z=ground_z)과 만나는 점.
    target 은 바닥이 z=0 인 좌표계(map 또는 odom)를 넘길 것. 시선이 바닥을 향하지 않으면 None
    """
    K = np.asarray(K, dtype=np.float64).reshape(3, 3)
    x1, y1, x2, y2 = bbox
    u, v = (x1 + x2) / 2.0, y2
    d_cam = np.array([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], 1.0])
    R, o = T_target_from_cam[:3, :3], T_target_from_cam[:3, 3]
    d = R @ d_cam
    if d[2] >= -1e-6:
        return None
    s = (ground_z - o[2]) / d[2]
    if s <= 0:
        return None
    return o + s * d


# ---------------- 구역 ----------------
def point_in_polygon(x, y, poly):
    """다각형 [[x,y], ...] 안이면 True (ray casting)"""
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (y1 > y) != (y2 > y):
            xc = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            if x < xc:
                inside = not inside
    return inside


class ZoneFilter:
    """
    zones = {"frame": "aisle",
             "aisles":  [{"name": "통로A", "polygon": [[x,y], ...]}, ...],   # 감시할 통로 (여기 서 있으면 불법)
             "slots":   [{"name": "왼쪽 주차칸", "polygon": [...], "front": [0,-1]}, ...]
                         # 정상 주차 구역: 번호판 읽기·차 앞 물체 확인 대상. front(차 앞=통로 쪽 방향)는
                         # 생략하면 가장 가까운 통로 쪽으로 자동 계산
             "exclude": [{"name": "장애인석 빗금", "polygon": [...]}, ...]}  # 통로 안이라도 제외
    """

    def __init__(self, zones):
        self.frame = zones.get("frame", "map")
        self.aisles = zones.get("aisles", []) or []
        self.slots = zones.get("slots", []) or []
        self.exclude = zones.get("exclude", []) or []
        for z in self.slots:
            if "front" not in z and self.aisles:
                z["front"] = list(self._front_toward_aisle(z["polygon"]))

    def _front_toward_aisle(self, poly):
        c = np.mean(np.asarray(poly, float), axis=0)
        best = min(self.aisles, key=lambda a: np.hypot(*(np.mean(np.asarray(a["polygon"], float), axis=0) - c)))
        ca = np.mean(np.asarray(best["polygon"], float), axis=0)
        _, _, v, _ = aisle_axes(best["polygon"])
        sgn = 1.0 if float((ca - c) @ v) >= 0 else -1.0
        return float(sgn * v[0]), float(sgn * v[1])

    def kind(self, x, y):
        """('aisle'|'slot'|'excluded'|'', 구역 이름, 구역 dict)"""
        for z in self.exclude:
            if point_in_polygon(x, y, z["polygon"]):
                return "excluded", z.get("name", ""), z
        for z in self.aisles:
            if point_in_polygon(x, y, z["polygon"]):
                return "aisle", z.get("name", "aisle"), z
        for z in self.slots:
            if point_in_polygon(x, y, z["polygon"]):
                return "slot", z.get("name", "slot"), z
        return "", "", None

    def classify(self, x, y):
        """(통로 안인지, 구역 이름)"""
        for z in self.exclude:
            if point_in_polygon(x, y, z["polygon"]):
                return False, "제외:" + z.get("name", "")
        for z in self.aisles:
            if point_in_polygon(x, y, z["polygon"]):
                return True, z.get("name", "aisle")
        return False, ""

    def aisle(self, name):
        for z in self.aisles:
            if z.get("name", "aisle") == name:
                return z
        return None


# ---------------- 남은 통로 폭 ----------------
# 등급 기준 (params 로 바꿀 수 있음)
#   fire_pass 3.0m : 소방차 진입통로 유효 폭 3m 이상 (소방청 건축위원회 가이드라인, 국내 소방차 대부분 폭 3m 이하)
#   car_pass  2.5m : 주차장 차로 최소 너비 2.5m (주차장법 시행규칙 제11조, 소규모 부설주차장)
GRADES = (("OK", "여유"), ("NO_FIRE", "소방차 통과 불가"), ("BLOCKED", "통행 불가"))


def aisle_axes(polygon):
    """
    통로 다각형의 방향: 가장 긴 변을 통로 방향(u), 그 수직을 폭 방향(v)으로.
    반환: (원점(2,), u(2,), v(2,), (tmin, tmax))  t = 폭 방향 좌표
    """
    P = np.asarray(polygon, dtype=float)
    e = np.roll(P, -1, axis=0) - P
    k = int(np.argmax(np.hypot(e[:, 0], e[:, 1])))
    u = e[k] / (np.hypot(*e[k]) or 1.0)
    v = np.array([-u[1], u[0]])
    o = P[k]
    t = (P - o) @ v
    return o, u, v, (float(t.min()), float(t.max()))


def free_gap(intervals, lo, hi):
    """[lo, hi] 안에서 intervals(막힌 구간들)를 빼고 남은 가장 넓은 빈 구간 -> (폭, (a, b))"""
    iv = sorted((max(lo, a), min(hi, b)) for a, b in intervals if b > lo and a < hi)
    best, cur, seg = 0.0, lo, (lo, lo)
    for a, b in iv:
        if a - cur > best:
            best, seg = a - cur, (cur, a)
        cur = max(cur, b)
    if hi - cur > best:
        best, seg = hi - cur, (cur, hi)
    return best, seg


def passage_width(pts_map, car_pts_map, car_xy, robot_xy, polygon, slab=1.0, z_lo=0.15, z_hi=2.0,
                  ground_z=0.0, car_width=1.85, bin_size=0.05, min_bin_points=2, robot_clear=0.5):
    """
    차 옆에 남은 통로 폭(m). 차 위치를 지나는 통로 단면(통로 방향 ±slab)에서
      막힌 것 = 바닥·천장을 뺀 LiDAR 점(벽, 기둥, 다른 차) + 차 자체
      차 자체: 차에 찍힌 점들의 폭 방향 범위. 옆에서 봐서 얇게(1.2m 미만) 보이면
               안 보이는 뒤쪽이 있으니 로봇 반대쪽으로 car_width 만큼 막힌 것으로 봄
      통로 다각형 밖은 막힌 것으로 봄 (벽을 LiDAR 가 못 봐도 통로 폭을 넘지 않게)
    반환: (남은 가장 넓은 폭, (a, b) 폭 방향 구간, 통로 전체 폭)
    """
    o, u, v, (tmin, tmax) = aisle_axes(polygon)
    s_car = float((np.asarray(car_xy) - o) @ u)
    blocked = []

    P = np.asarray(pts_map, dtype=float).reshape(-1, 3)
    if len(P):
        s, t, z = (P[:, :2] - o) @ u, (P[:, :2] - o) @ v, P[:, 2] - ground_z
        m = (np.abs(s - s_car) <= slab) & (z >= z_lo) & (z <= z_hi)
        if robot_xy is not None:
            m &= np.hypot(P[:, 0] - robot_xy[0], P[:, 1] - robot_xy[1]) > robot_clear
        tt = t[m]
        if len(tt):
            b = np.floor(tt / bin_size).astype(int)
            ids, cnt = np.unique(b, return_counts=True)
            blocked += [(i * bin_size, (i + 1) * bin_size) for i, c in zip(ids, cnt) if c >= min_bin_points]

    C = np.asarray(car_pts_map, dtype=float).reshape(-1, 3) if car_pts_map is not None else np.zeros((0, 3))
    tc = (np.asarray(car_xy) - o) @ v
    if len(C):
        ct = (C[:, :2] - o) @ v
        a, b = float(np.percentile(ct, 5)), float(np.percentile(ct, 95))
    else:
        a = b = float(tc)
    if b - a < 1.2:                                  # 옆면만 보임 -> 로봇 반대쪽으로 차 폭만큼
        rt = float((np.asarray(robot_xy) - o) @ v) if robot_xy is not None else tmin
        if rt <= (a + b) / 2:
            b = a + car_width
        else:
            a = b - car_width
    blocked.append((a, b))
    w, seg = free_gap(blocked, tmin, tmax)
    return w, seg, tmax - tmin


def grade_of(width, fire_pass=3.0, car_pass=2.5):
    """남은 폭 -> (등급 코드, 한글)"""
    if width is None:
        return None, "폭 모름"
    if width >= fire_pass:
        return GRADES[0]
    if width >= car_pass:
        return GRADES[1]
    return GRADES[2]


# ---------------- 차 앞 물체 ----------------
def front_object(pts_map, face_pts_map, front, depth=1.5, margin=0.15, gap=0.1, z_lo=0.15, z_hi=1.8,
                 ground_z=0.0, robot_xy=None, robot_clear=0.6, min_points=8):
    """
    주차된 차 앞(번호판 쪽)에 놓인 물체 찾기.
      차 앞면 = 차에 찍힌 LiDAR 점(face_pts_map)을 front 방향으로 본 가장 바깥(90%)
      그 앞 gap ~ depth(m), 차 폭(앞면 점 좌우 범위 + margin) 안, 바닥·천장 뺀 높이의 점이 min_points 개 이상이면 물체
      로봇 자신(robot_xy 반경 robot_clear)은 뺌
    반환: None 또는 {"x","y","dist"(차 앞면에서 물체까지 m),"n"(점 개수),"width"(물체 폭 m)}
    """
    F = np.asarray(face_pts_map, float).reshape(-1, 3)
    P = np.asarray(pts_map, float).reshape(-1, 3)
    if len(F) < 3 or len(P) == 0:
        return None
    n = np.asarray(front, float); n = n / (np.hypot(*n) or 1.0)
    t_dir = np.array([-n[1], n[0]])
    o = F[:, :2].mean(axis=0)
    fs, ft = (F[:, :2] - o) @ n, (F[:, :2] - o) @ t_dir
    s0 = float(np.percentile(fs, 90))
    t0, t1 = float(np.percentile(ft, 5)) - margin, float(np.percentile(ft, 95)) + margin
    s, t, z = (P[:, :2] - o) @ n, (P[:, :2] - o) @ t_dir, P[:, 2] - ground_z
    m = (s > s0 + gap) & (s < s0 + depth) & (t >= t0) & (t <= t1) & (z >= z_lo) & (z <= z_hi)
    if robot_xy is not None:
        m &= np.hypot(P[:, 0] - robot_xy[0], P[:, 1] - robot_xy[1]) > robot_clear
    if int(m.sum()) < min_points:
        return None
    Q = P[m]
    c = np.median(Q[:, :2], axis=0)
    tq = t[m]
    return {"x": round(float(c[0]), 3), "y": round(float(c[1]), 3), "dist": round(float(np.median(s[m]) - s0), 3),
            "n": int(m.sum()), "width": round(float(np.percentile(tq, 95) - np.percentile(tq, 5)), 3)}
