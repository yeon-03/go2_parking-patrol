"""
sim_world.py — 순찰 두뇌 시험용 가짜 주차장 (ROS 의존 없음)

  로봇: 받은 속도(vx, vy, wz)대로 움직임 (원하면 오도메트리 오차 추가)
  LiDAR: 차·상자·기둥·벽 외곽선을 점으로 찍어 로봇 기준 좌표로 돌려줌 (가림은 무시)
  카메라 관측: 시야(±60°)·거리 안의 차를 vehicle_observer 형식 관측으로 돌려줌.
              번호판은 정면에 가깝고(각도) 가까울 때만 읽힘. 차 앞에 물체가 있으면 정면에선 안 읽힘
"""
import math

import numpy as np

from .patrol_logic import rot


def rect_pts(cx, cy, w, h, yaw=0.0, step=0.05):
    """중심, 폭(x), 높이(y), 회전 → 외곽선 점"""
    xs = np.arange(-w / 2, w / 2 + 1e-9, step); ys = np.arange(-h / 2, h / 2 + 1e-9, step)
    e = np.vstack([np.c_[xs, np.full_like(xs, -h / 2)], np.c_[xs, np.full_like(xs, h / 2)],
                   np.c_[np.full_like(ys, -w / 2), ys], np.c_[np.full_like(ys, w / 2), ys]])
    return e @ rot(yaw).T + np.array([cx, cy])


class SimCar:
    def __init__(self, face, front, plate, pass_ok=True, face_ok=True, length=4.4, width=1.85):
        self.face = np.asarray(face, float); self.front = np.asarray(front, float) / np.linalg.norm(front)
        self.plate, self.pass_ok, self.face_ok = plate, pass_ok, face_ok
        self.center = self.face - self.front * length / 2
        self.yaw = math.atan2(self.front[1], self.front[0])
        self.pts = rect_pts(*self.center, length, width, self.yaw)


class SimWorld:
    def __init__(self, site, pose=(0.0, 0.0, 0.0), seed=0):
        self.site = site
        self.true = np.array(pose, float)     # 실제 위치
        self.odom = np.array(pose, float)     # 로봇이 아는 위치
        self.cars, self.boxes, self.extra = [], [], []
        self.drift_yaw = 0.0                  # 1m 당 방향 오차 (rad)
        self.drift_scale = 0.0                # 거리 오차 비율
        self.odom_yaw_rate = 0.0              # 가만히 있어도 odom 방향이 도는 속도 (rad/s) — 실측: 45초에 2.6° 등
        self.imu_yaw_rate = 0.0               # IMU 방향이 혼자 도는 속도 (rad/s)
        self.imu_yaw = 0.0                    # IMU 가 생각하는 방향 (실제 회전 + 바이어스)
        self.turn_scale = 0.0                 # 실제 회전이 odom 이 아는 회전보다 더/덜 도는 비율
        self.marker_p = 1.0                   # 마커가 보이는 위치일 때 실제로 잡힐 확률 (흔들림·조명)
        self.marker_max_d = 3.5               # 마커 인식 최대 거리
        self.marker_occlude = False           # 차·상자에 가리면 안 보임
        self.walls = []
        self.moving = []                      # [(pts_fn(t))]
        self.t = 0.0
        self.rng = np.random.default_rng(seed)
        self.min_clear = math.inf
        self.min_clear_static = math.inf      # 서 있는 것(차·박스·기둥)만 — 사람이 로봇 쪽으로 걸어오는 건 빼고
        self.max_right = -math.inf            # 경로선 오른쪽으로 가장 많이 나간 거리 (회피 방향 확인)

    def add_slot_car(self, seg_i, k, plate, **kw):
        seg = self.site.segments[seg_i]; sl = seg.row.slots[k]
        face = seg.world(sl["s"]) + seg.right * (seg.row.offset + 0.1)
        c = SimCar(face, seg.row.front, plate, **kw); self.cars.append(c); return c

    def add_box(self, x, y, w=0.6, h=0.6):
        self.boxes.append((x, y, w, h)); return self.boxes[-1]

    def add_lane_car(self, seg_i, s, e=0.0, plate="99가9999"):
        seg = self.site.segments[seg_i]
        c = seg.world(s, e)
        car = SimCar(c + seg.dir * 2.2, seg.dir, plate, pass_ok=False, face_ok=False)
        car.readable_lane = True   # 진행 방향으로 서 있는 차
        car.lane = True; self.cars.append(car); return car

    def static_pts(self):
        key = (len(self.cars), len(self.boxes))
        if getattr(self, "_sp_key", None) != key:
            P = [c.pts for c in self.cars] + [rect_pts(x, y, w, h) for x, y, w, h in self.boxes]
            P += [rect_pts(*p["center"], p["size"], p["size"]) for p in self.site.pillars]
            self._sp = np.vstack(P) if P else np.zeros((0, 2)); self._sp_key = key
        return self._sp

    def all_pts(self):
        P = [c.pts for c in self.cars] + [rect_pts(x, y, w, h) for x, y, w, h in self.boxes]
        P += [rect_pts(*p["center"], p["size"], p["size"]) for p in self.site.pillars]
        P += self.walls + [f(self.t) for f in self.moving]
        return np.vstack(P) if P else np.zeros((0, 2))

    def lidar(self, max_r=6.0):
        P = self.all_pts()
        d = P - self.true[:2]
        P = P[np.hypot(d[:, 0], d[:, 1]) < max_r]
        loc = (P - self.true[:2]) @ rot(self.true[2])          # 실제 위치 기준 점들
        return loc + self.rng.normal(0, 0.01, loc.shape)

    def camera(self):
        out = []
        x, y, yaw = self.true
        for c in self.cars:
            if getattr(c, "invisible", False):          # 카메라가 못 잡는 차 (어두움·각도)
                continue
            d = c.face - self.true[:2]; dist = float(np.hypot(*d))
            bearing = math.atan2(d[1], d[0]) - yaw
            bearing = (bearing + math.pi) % (2 * math.pi) - math.pi
            if dist > 6.0 or abs(bearing) > math.radians(60):
                continue
            view = math.degrees(math.acos(np.clip(np.dot(-d / dist, c.front), -1, 1)))   # 번호판 정면에서 몇 도
            blocked = any(self._seg_hits_box(self.true[:2], c.face, b) for b in self.boxes)
            if getattr(c, "readable_lane", False):          # 통로 차: 뒤 번호판이 가까이서 보이면 읽힘
                readable = dist < 4.5 and not blocked
            else:
                readable = dist < 2.7 and (view < 18 and c.face_ok and not blocked or (view < 45 and c.pass_ok and not blocked))
            # 관측 위치는 로봇이 아는 좌표계(odom)로 — 실제와의 차이가 오도메트리 오차
            fo = self._to_odom(c.face)
            zone = "aisle" if getattr(c, "lane", False) else "slot"
            out.append({"kind": "vehicle", "cls": "car", "zone_kind": zone, "x": float(fo[0]), "y": float(fo[1]),
                        "plate": c.plate if readable else "", "plate_conf": 0.92 if readable else 0.0,
                        "valid": bool(readable), "reason": "ok" if readable else "unreadable"})
        return out

    def marker_obs(self, site, fov=40.0, max_d=3.5, noise=0.01):
        """보이는 마커 → patrol_logic.marker_fix 형식 (실제 위치로 계산, 약간의 잡음)"""
        out = []
        x, y, yaw = self.true
        for mk in site.markers.values():
            d = np.array([mk["x"] - x, mk["y"] - y]); dist = float(np.hypot(*d))
            b = (math.atan2(d[1], d[0]) - yaw + math.pi) % (2 * math.pi) - math.pi
            facing = math.cos(math.radians(mk["yaw"])) * -d[0] + math.sin(math.radians(mk["yaw"])) * -d[1]
            if dist > min(max_d, self.marker_max_d) or abs(b) > math.radians(fov) or facing < 0.5 * dist:
                continue                                       # 시야 밖, 너무 멂, 마커 뒷면·옆면
            if self.marker_p < 1.0 and self.rng.random() > self.marker_p:
                continue
            if self.marker_occlude and self._occluded(np.array([x, y]), np.array([mk["x"], mk["y"]])):
                continue
            loc = d @ rot(yaw)
            out.append({"nyaw": float(math.radians(mk["yaw"]) - yaw + self.rng.normal(0, 0.01)),
                        "id": mk["id"], "bx": float(loc[0] + self.rng.normal(0, noise)),
                        "by": float(loc[1] + self.rng.normal(0, noise)),
                        "yaw": float(yaw + self.rng.normal(0, 0.015)), "dist": dist, "raw": self.odom.tolist()})
        return out

    def _occluded(self, a, b):
        """a→b 시선이 차·상자·통로 차에 가리는지 (마커 자기 상자는 끝 30cm 라 빼고 봄)"""
        d = b - a; L = float(np.hypot(*d))
        if L < 0.5:
            return False
        P = self.static_pts()
        if not len(P):
            return False
        u = d / L; rel = P - a
        along = rel @ u; perp = np.abs(rel[:, 0] * u[1] - rel[:, 1] * u[0])
        return bool(np.any((along > 0.3) & (along < L - 0.35) & (perp < 0.08)))

    def _to_odom(self, p):
        """실제 좌표의 점 → 로봇이 아는 좌표 (현재 오차를 반영)"""
        loc = (np.asarray(p) - self.true[:2]) @ rot(self.true[2])
        return self.odom[:2] + rot(self.odom[2]) @ loc

    @staticmethod
    def _seg_hits_box(a, b, box):
        x, y, w, h = box
        for t in np.linspace(0.05, 0.95, 40):
            p = a + (b - a) * t
            if abs(p[0] - x) <= w / 2 and abs(p[1] - y) <= h / 2:
                return True
        return False

    def move(self, cmd, dt):
        vx, vy, wz = cmd
        self.t += dt
        for st in (self.true, self.odom):
            v = rot(st[2]) @ np.array([vx, vy])
            st[0] += v[0] * dt; st[1] += v[1] * dt; st[2] += wz * dt
        self.true[2] += wz * dt * self.turn_scale
        dist = math.hypot(vx, vy) * dt
        self.true[2] += self.drift_yaw * dist
        self.odom[2] += self.odom_yaw_rate * dt
        self.imu_yaw += wz * dt * (1 + self.turn_scale) + self.drift_yaw * dist + self.imu_yaw_rate * dt     # IMU 는 실제 회전(휨 포함)을 앎
        v = rot(self.true[2]) @ np.array([vx, vy]) * self.drift_scale * dt
        self.true[:2] += v
        # 충돌 여유 기록: 로봇 중심에서 가장 가까운 장애물 점
        P = self.all_pts()
        if len(P):
            loc = (P - self.true[:2]) @ rot(self.true[2])
            # 로봇 사각형(0.7 x 0.4) 밖으로 얼마나 떨어졌는지
            dx = np.maximum(np.abs(loc[:, 0]) - 0.35, 0); dy = np.maximum(np.abs(loc[:, 1]) - 0.2, 0)
            m = float(np.hypot(dx, dy).min())
            n_static = len(P) - sum(len(f(self.t)) for f in self.moving)
            if n_static > 0:
                self.min_clear_static = min(self.min_clear_static, float(np.hypot(dx[:n_static], dy[:n_static]).min()))
            if m < self.min_clear:
                self.min_clear = m; self.min_at = (round(self.t, 1), self.true.round(2).tolist())
