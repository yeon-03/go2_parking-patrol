#!/usr/bin/env python3
"""
patrol_node — 지도 없이 출발점 기준으로 주차장 네모를 반시계로 도는 순찰 (두뇌: patrol_logic.PatrolBrain)

입력
  TF aisle <- base_link       origin_node 가 출발점을 aisle 프레임으로 고정
  cloud_topic (기본 /go2/cloud_near)  LiDAR. 로봇 기준으로 바꿔 바닥·천장 빼고 2D 점으로
  /parking/observations       vehicle_observer (aisle 좌표의 차·사람)
  /parking/cmd (String)       start | pause | resume | home | stop | estop | clear_estop
출력
  cmd_topic (기본 /go2/key_cmd_vel)  Twist — go2_link --move 가 받아 drive_guard(속도 제한, 0.4초 끊기면 정지)를 거쳐 로봇으로
  /webrtc_req                 일어서기·내장 회피 끄기·정지 (go2_interfaces/WebRtcReq, api id 는 파라미터)
  /parking/patrol_state       JSON 상태 (대시보드)
  /parking/notice             JSON 이벤트 (PLATE_READ, PLATE_BLOCKED, PATH_BLOCKED, LAP_DONE ...)
  /patrol/event               {"event":"LAP_COMPLETE"} → lap_tracker 회차 끝
  /parking/sound              이벤트별 소리 요청 (alarm_node 가 재생)

안전
  - 비상정지·일시정지·연결 끊김(위치 TF / LiDAR 가 timeout 넘게 안 옴)이면 0 속도
  - 시작 전 점검: 위치·LiDAR 가 들어와야 start 를 받음 (대시보드 시작 버튼도 같은 조건으로 잠김)
  - 진짜 비상정지는 Go2 리모컨 (소프트웨어 정지는 보조)
"""
import json
import math
import os
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
import tf2_ros

from .geometry import transform_points, yaw_of
from .patrol_logic import PatrolBrain, PatrolParams
from .ros_util import cloud_to_xyz, tf_to_T
from .site import Site


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def drop_specks(P, r=0.15, span=0.19):
    """남은 흔적·반사 점 지우기: 위에서 봤을 때 반경 r 안의 점들이 위아래로 span(m) 이상 이어져 있지 않으면 버림.
    2026-12-11 실물: 아무것도 없는 통로에 높이 5~10 cm 짜리 얇은 점 띠(3~5개, 바닥에서 0.4~0.55 m)가 남아 회전·직진을 막음.
    차·사람 다리·상자(40 cm 이상)·세로 봉은 같은 자리에 3층(10 cm 간격) 이상 잡혀서 남음. span <= 0 이면 끔."""
    if span <= 0 or len(P) == 0:
        return P
    try:
        from scipy.spatial import cKDTree
        nb = cKDTree(P[:, :2]).query_ball_point(P[:, :2], r)
        keep = np.array([P[ix, 2].max() - P[ix, 2].min() >= span for ix in nb], bool)
    except Exception:
        keep = np.zeros(len(P), bool)
        for a in range(len(P)):
            z = P[np.hypot(P[:, 0] - P[a, 0], P[:, 1] - P[a, 1]) <= r, 2]; keep[a] = z.max() - z.min() >= span
    return P[keep]


class PatrolNode(Node):
    def __init__(self):
        super().__init__("patrol_node")
        P = self.declare_parameter
        P("site_file", ""); P("aisle_frame", "aisle"); P("base_frame", "base_link")
        # go2_link (팀 무선 연결) 기준 기본값: 명령은 /go2/key_cmd_vel (go2_link --move 일 때만 로봇에 감),
        # LiDAR 는 /go2/cloud_near (로봇 주변 2.2 m, /point_cloud2 는 수신 버퍼 때문에 끊김)
        P("speck_r", 0.15); P("speck_span", 0.19)      # 2026-12-11: 이 반경 안에 점(자기 포함)이 이만큼 안 되는 외톨이 점은 버림 (빈 자리에 남은 점 8개 때문에 회전이 막힘). speck_min 1 = 끔
        P("cmd_topic", "/go2/key_cmd_vel"); P("cloud_topic", "/go2/cloud_near"); P("rate", 10.0)
        # 방향값: tf = odom→base_link 그대로 / imu = imu_topic 의 방향으로 바꿔 씀 (go2_link 가 IMU 를 내보낼 때)
        P("yaw_source", "tf"); P("imu_topic", "/go2/imu")
        P("pose_timeout", 0.5); P("cloud_timeout", 1.5); P("cloud_slow_after", 0.4); P("resume_hold", 0.5)
        P("tf_max_age", 0.6)      # 위치(TF) 값이 이보다 오래된 것이면 끊긴 것으로 보고 정지 (0 이면 검사 안 함)
        # 바닥 높이: body = 로봇 몸통 높이 - body_height (광택 바닥 반사점 때문에 점으로 재면 틀림, 실측)
        P("ground_mode", "body"); P("body_height", 0.31); P("auto_ground", False); P("ground_z", 0.0)
        P("slot_z_min", 0.40); P("slot_z_max", 0.70); P("obstacle_z_min", 0.20); P("obstacle_z_max", 1.2)   # 0.14 → 0.20: 걸을 때 몸이 낮아져 바닥이 0.12 m 로 떠 보임 (2026-12-05 실측)
        P("max_vx", 0.5); P("max_vy", 0.3); P("max_wz", 1.0)          # go2_link drive_guard 제한과 같게
        # Go2 sport API (펌웨어마다 다를 수 있어 파라미터로)
        P("use_webrtc", False); P("sport_topic", "rt/api/sport/request")   # go2_interfaces 있을 때만 (지금 노트북엔 없음)
        P("api_standup", 1004); P("api_balance", 1002); P("api_stopmove", 1003)
        P("avoid_topic", "rt/api/obstacles_avoid/request"); P("api_avoid_switch", 1001)
        P("disable_builtin_avoid", True)
        P("auto_next_lap", False)
        P("registry_file", os.path.expanduser("~/parking_guard_logs/registered.json"))
        for k, v in vars(PatrolParams()).items():
            P("p_" + k, v)
        g = lambda n: self.get_parameter(n).value

        sf = g("site_file")
        if not sf or not os.path.exists(sf):
            raise SystemExit("site_file 이 없음 — config/site.yaml 경로를 주세요")
        self.site = Site.load(sf)
        pp = PatrolParams(**{k: type(v)(g("p_" + k)) for k, v in vars(PatrolParams()).items()})
        pp.auto_next_lap = bool(g("auto_next_lap"))
        self.brain = PatrolBrain(self.site, pp)
        self.aisle, self.base = g("aisle_frame"), g("base_frame")
        self.zlo, self.zhi = float(g("ground_z")) + float(g("obstacle_z_min")), float(g("ground_z")) + float(g("obstacle_z_max"))
        self.lim = (float(g("max_vx")), float(g("max_vy")), float(g("max_wz")))
        self.pose_to, self.cloud_to = float(g("pose_timeout")), float(g("cloud_timeout"))
        self.cloud_slow, self.resume_hold = float(g("cloud_slow_after")), float(g("resume_hold"))
        self.tf_max_age = float(g("tf_max_age"))
        self.lidar_stats = {"drops": 0, "max_gap": 0.0, "stops": 0}; self._fresh_since = 0.0

        self.tf_buf = tf2_ros.Buffer(); self.tf_l = tf2_ros.TransformListener(self.tf_buf, self)
        self._lock = threading.Lock()
        self._cloud = None; self._cloud_t = 0.0; self._obs = []; self._pose_t = 0.0; self._pose = None
        self._stood = False; self._last_state = None; self.health = {}
        q = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(PointCloud2, g("cloud_topic"), self._on_cloud, q)
        self.create_subscription(String, "/parking/observations", self._on_obs, 10)
        self.create_subscription(String, "/parking/cmd", self._on_cmd, 10)
        self.create_subscription(String, "/parking/marker_obs", self._on_marker, 10)
        self.cmd_pub = self.create_publisher(Twist, g("cmd_topic"), 10)
        self.yaw_src = g("yaw_source"); self._imu_yaw = None; self._imu_t = 0.0; self._yaw_off = None; self._fuse = None
        if self.yaw_src == "imu":
            from sensor_msgs.msg import Imu
            self.create_subscription(Imu, g("imu_topic"), self._on_imu, 50)
        self.state_pub = self.create_publisher(String, "/parking/patrol_state", 10)
        self.viz_pub = self.create_publisher(String, "/parking/viz_points", 2); self._viz = None; self._viz_t = 0.0
        self.notice_pub = self.create_publisher(String, "/parking/notice", 20)
        self.event_pub = self.create_publisher(String, "/patrol/event", 10)
        self.sound_pub = self.create_publisher(String, "/parking/sound", 10)
        self.rtc = None
        if g("use_webrtc"):
            try:
                from go2_interfaces.msg import WebRtcReq
                self.WebRtcReq = WebRtcReq
                self.rtc = self.create_publisher(WebRtcReq, "/webrtc_req", 10)
            except ImportError:
                self.get_logger().warn("go2_interfaces 없음 → 일어서기·내장 회피 끄기는 직접 하세요")
        # 등록 차량: 대시보드가 /parking/registry_cmd 로 추가·삭제, 목록은 /parking/registry 로 알림
        from rclpy.qos import DurabilityPolicy
        from .registry import Registry
        self.reg = Registry(g("registry_file"))
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.reg_pub = self.create_publisher(String, "/parking/registry", latched)
        self.create_subscription(String, "/parking/registry_cmd", self._on_reg_cmd, 10)
        self._pub_reg()
        self.dt = 1.0 / float(g("rate"))
        self.create_timer(self.dt, self._safe_tick)
        self.create_timer(1.0, self._publish_state)
        self.get_logger().info(f"patrol_node 준비 — 구간 {len(self.site.segments)}개, /parking/cmd 로 start")

    # ---------- 입력 ----------
    def _on_cloud(self, m):
        now = time.time()
        gap = now - self._cloud_t if self._cloud_t else 0.0
        if gap > self.cloud_slow:                       # 잠깐 끊겼다 돌아옴 → 기록 (대시보드에 표시)
            self.lidar_stats["drops"] += 1
            self.lidar_stats["max_gap"] = round(max(self.lidar_stats["max_gap"], gap), 2)
            self._fresh_since = now
        with self._lock:
            self._cloud = (m.header.frame_id, cloud_to_xyz(m)); self._cloud_t = now
        if not self._fresh_since:
            self._fresh_since = now

    def _on_obs(self, m):
        try:
            d = json.loads(m.data)
        except Exception:
            return
        with self._lock:
            self._obs += d.get("observations", [])

    def _on_marker(self, m):
        try:
            obs = json.loads(m.data)
        except Exception:
            return
        for o in obs:
            if self._fuse is not None and self._pose is not None:
                o["raw"] = list(self._pose)                  # IMU 로 합친 위치 기준으로 보정
            if self.brain.marker_fix(o, self._now()):
                self.health["marker"] = f"ID {o['id']} {o['dist']:.1f}m"

    def _on_cmd(self, m):
        c = m.data.strip().lower()
        now = self._now()
        if c == "start":
            ok, why = self.ready()
            if not ok:
                self._notice({"event": "START_REFUSED", "reason": why}); self.get_logger().warn(f"시작 거부: {why}")
                return
            self._startup()
        if c == "estop" and self.rtc is not None:
            self._rtc(self.get_parameter("sport_topic").value, int(self.get_parameter("api_stopmove").value))
        self.brain.command(c, now)
        self.get_logger().info(f"명령 {c} → {self.brain.state} / {self.brain.reason}")
        self._publish_state()

    def _pub_reg(self, err=""):
        self.reg_pub.publish(String(data=json.dumps({"plates": self.reg.plates, "error": err}, ensure_ascii=False)))

    def _on_reg_cmd(self, m):
        try:
            d = json.loads(m.data)
        except Exception:
            return
        op, err = d.get("op"), ""
        for p in d.get("plates", []):
            if op == "add":
                ok, e = self.reg.add(p); err = err or e
            elif op == "remove":
                self.reg.remove(p)
        if op == "clear":
            self.reg.clear()
        self.get_logger().info(f"등록 차량 {len(self.reg.plates)}대: {', '.join(self.reg.plates)}")
        self._pub_reg(err)

    def _registry_events(self, e):
        """번호판을 읽으면 등록 여부를 붙이고, 미등록이면 따로 알림 이벤트"""
        if e.get("event") != "PLATE_READ" or not e.get("plate") or not self.reg.enabled:
            return [e]
        st, match = self.reg.classify(e["plate"])
        e = {**e, "reg": st, "reg_match": match}
        if st == "registered":
            no = self._slot_no(e["slot"]) if e.get("slot") else 0
            e["sound"] = f"reg{no}" if no else "reg"      # 음성: (일번,) 등록된 차량입니다 — 2026-12-18: 미등록·빈자리와 같은 말투로 칸 번호를 붙임
        out = [e]
        if st == "unregistered" and self.reg.should_alert(e["plate"]):
            no = self._slot_no(e["slot"]) if e.get("slot") else 0          # 2026-12-18 사용자: "삼번, 미등록된 차량입니다" 처럼 칸 번호를 같이 말함
            out.append({"event": "UNREGISTERED", "plate": e["plate"], "x": e.get("x"), "y": e.get("y"), "slot": e.get("slot"), "slot_no": no,
                        "lap": e.get("lap"), "seg": e.get("seg"), "sound": f"unreg{no}" if no else "unreg"})
        elif st == "unregistered":
            # 2026-12-18 사용자: 2회차에 1번 칸 안내가 안 나옴 — 이미 알린 차라 알림은 다시 안 만들지만, 음성은 바퀴마다 말함
            no = self._slot_no(e["slot"]) if e.get("slot") else 0
            e["sound"] = f"unreg{no}" if no else "unreg"
        elif st == "check":
            out.append({"event": "PLATE_CHECK", "plate": e["plate"], "match": match, "x": e.get("x"), "y": e.get("y"),
                        "lap": e.get("lap"), "seg": e.get("seg"), "sound": "none"})
        return out

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def ready(self):
        """시작해도 되는지: 위치·LiDAR 가 살아 있어야 함"""
        t = time.time()
        if self._pose is None or t - self._pose_t > self.pose_to * 4:
            return False, f"위치(TF {self.aisle}<-{self.base}) 없음 — origin_node 확인"
        if t - self._cloud_t > self.cloud_to * 2:
            return False, "LiDAR 안 들어옴"
        return True, ""

    # ---------- Go2 ----------
    def _rtc(self, topic, api_id, param=""):
        if self.rtc is None:
            return
        m = self.WebRtcReq(); m.id = 0; m.topic = topic; m.api_id = int(api_id); m.parameter = param; m.priority = 0
        self.rtc.publish(m)

    def _startup(self):
        g = lambda n: self.get_parameter(n).value
        if self.rtc is None or self._stood:
            return
        st = g("sport_topic")
        self._rtc(st, g("api_standup")); time.sleep(1.5); self._rtc(st, g("api_balance")); time.sleep(0.5)
        if g("disable_builtin_avoid"):
            # 내장 회피가 켜져 있으면 왼쪽 회피 규칙과 충돌 (오른쪽으로 비켜 차에 붙을 수 있음)
            self._rtc(g("avoid_topic"), g("api_avoid_switch"), json.dumps({"enable": False}))
            self.health["builtin_avoid"] = "끔 요청 보냄 (앱에서 꺼졌는지 확인)"
        self._stood = True

    # ---------- 주기 ----------
    def _on_imu(self, m):
        q = m.orientation
        self._imu_yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)); self._imu_t = time.time()

    def _pose_now(self):
        try:
            tr = self.tf_buf.lookup_transform(self.aisle, self.base, rclpy.time.Time())
            T = tf_to_T(tr)
        except Exception:
            return None
        # TF 가 더 안 들어와도 lookup 은 마지막 값을 계속 돌려줌 → 그 값의 시각이 오래됐으면 '위치 끊김'
        st = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
        if st > 0 and self.tf_max_age > 0:
            tf_age = self._now() - st
            self.health["tf_age"] = round(tf_age, 2)
            if tf_age > self.tf_max_age:
                return None
        yaw = float(yaw_of(T))
        fresh = self.yaw_src == "imu" and self._imu_yaw is not None and time.time() - self._imu_t < 0.5
        if fresh or (self.yaw_src == "imu" and self._fuse is not None):
            if fresh:
                # 처음 한 번 tf 방향에 맞춰 두고, 그 뒤로는 IMU 방향 변화만 씀 (tf 방향이 가만히 있어도 도는 문제 때문)
                if self._yaw_off is None:
                    self._yaw_off = yaw - self._imu_yaw
                iyaw = math.atan2(math.sin(self._imu_yaw + self._yaw_off), math.cos(self._imu_yaw + self._yaw_off))
                self.health["yaw"] = "IMU"
            else:                                            # IMU 잠깐 끊김: 마지막 차이 유지하고 tf 방향 변화로 이어감
                iyaw = wrap_angle(yaw + self._fuse[5])
                self.health["yaw"] = "IMU 끊김 → tf 로 이어감"
            # 위치도 IMU 방향으로 다시 쌓음: tf 가 말하는 '몸 기준 이동량'만 가져와서 IMU 방향으로 돌려 더함
            # (tf 방향이 틀리면 tf 의 x,y 도 휘어서, 그대로 쓰면 로봇이 옆으로 밀렸다고 착각하고 진짜로 옆으로 감)
            tx, ty = float(T[0, 3]), float(T[1, 3])
            if self._fuse is None:
                self._fuse = [tx, ty, tx, ty, yaw, 0.0]      # 합친 x, y / 지난 tf x, y, 지난 tf 방향 / (IMU-tf) 방향 차
            fx, fy, px, py, pyaw, _ = self._fuse
            dx, dy = tx - px, ty - py
            lx = math.cos(pyaw) * dx + math.sin(pyaw) * dy; ly = -math.sin(pyaw) * dx + math.cos(pyaw) * dy
            prev = self._pose[2] if self._pose is not None else iyaw
            my = prev + 0.5 * wrap_angle(iyaw - prev)
            fx += math.cos(my) * lx - math.sin(my) * ly; fy += math.sin(my) * lx + math.cos(my) * ly
            self._fuse = [fx, fy, tx, ty, yaw, wrap_angle(iyaw - yaw)]
            self._pose = (fx, fy, iyaw); self._pose_t = time.time()
            return T
        if self.yaw_src == "imu":
            self.health["yaw"] = "IMU 없음 → tf"
        self._pose = (float(T[0, 3]), float(T[1, 3]), yaw); self._pose_t = time.time()
        return T

    def _points_base(self, T_ab):
        with self._lock:
            c = self._cloud
        if c is None or not len(c[1]):
            return np.zeros((0, 2))
        try:
            T_ac = tf_to_T(self.tf_buf.lookup_transform(self.aisle, c[0], rclpy.time.Time()))
        except Exception:
            return None                                     # 점 위치를 못 구함 = 앞을 못 보는 상태 (빈 점으로 넘기면 계속 걸음)
        P = transform_points(T_ac, c[1])
        self._viz = P                                       # 대시보드 3D 화면용 (걸러내기 전의 점 전부)
        if self.get_parameter("ground_mode").value == "body":
            gz = float(T_ab[2, 3]) - float(self.get_parameter("body_height").value)
            self.zlo = gz + float(self.get_parameter("obstacle_z_min").value)
            self.zhi = gz + float(self.get_parameter("obstacle_z_max").value)
            self.health["ground_z"] = round(gz, 2)
        elif self.get_parameter("auto_ground").value and self.brain.state in ("IDLE", "DONE"):
            # 멈춰 있을 때 로봇 주변 2m 바닥 점으로 바닥 높이 다시 잼 (odom 원점 높이가 펌웨어마다 달라서)
            near = P[np.hypot(P[:, 0] - T_ab[0, 3], P[:, 1] - T_ab[1, 3]) < 2.0]
            if len(near) > 200:
                gz = float(np.percentile(near[:, 2], 3))
                lo, hi = float(self.get_parameter("obstacle_z_min").value), float(self.get_parameter("obstacle_z_max").value)
                self.zlo, self.zhi = gz + lo, gz + hi
                self.health["ground_z"] = round(gz, 2)
        # 칸에 차가 있는지 볼 때 쓰는 점: 마커 받침대(높이 0.30 m)보다 위, 허리 높이 헛점(0.73~0.93 m)보다 아래만
        gz0 = self.zlo - float(self.get_parameter("obstacle_z_min").value)
        H = P[(P[:, 2] >= gz0 + float(self.get_parameter("slot_z_min").value)) & (P[:, 2] <= gz0 + float(self.get_parameter("slot_z_max").value))]
        self.brain.pts_high = transform_points(np.linalg.inv(T_ab), H)[:, :2] if len(H) else np.zeros((0, 2))
        P = P[(P[:, 2] >= self.zlo) & (P[:, 2] <= self.zhi)]          # 바닥·천장 빼기 (aisle 프레임 z)
        n0 = len(P); P = drop_specks(P, float(self.get_parameter("speck_r").value), float(self.get_parameter("speck_span").value))
        self.health["specks"] = int(n0 - len(P))
        B = transform_points(np.linalg.inv(T_ab), P)[:, :2]
        body = (np.abs(B[:, 0]) < 0.4) & (np.abs(B[:, 1]) < 0.25)     # 로봇 자기 몸
        return B[~body]

    def _safe_tick(self):
        """한 주기에서 예외가 나도 노드가 죽지 않게: 로봇 멈추고 기록만 (노드가 죽으면 마지막 속도로 잠깐 더 감)"""
        try:
            self._tick()
        except Exception as e:
            self.cmd_pub.publish(Twist())
            self.brain.paused = True
            self.get_logger().error(f"순찰 주기 오류 → 일시정지: {e!r}")
            self._notice({"event": "SOFTWARE_ERROR", "what": repr(e)[:200], "sound": "warn"})

    def _tick(self):
        now = self._now()
        T = self._pose_now()
        stale_pose = T is None or time.time() - self._pose_t > self.pose_to
        age = time.time() - self._cloud_t
        stale_cloud = age > self.cloud_to
        # 끊겼다 막 돌아온 직후엔 resume_hold 초 동안 데이터가 계속 오는지 보고 움직임 (멈췄다 갔다 반복 방지)
        if not stale_cloud and self.health.get("link") == "LiDAR 끊김" and time.time() - self._fresh_since < self.resume_hold:
            stale_cloud = True
        self.health["lidar"] = {**self.lidar_stats, "age": round(age, 2)}
        moving = self.brain.state not in ("IDLE", "DONE") and not self.brain.paused and not self.brain.estop
        pts = self._points_base(T) if T is not None else None
        tf_fail = T is not None and pts is None             # LiDAR 점을 통로 좌표로 못 바꿈 → 장애물을 못 보니 정지
        if not moving and (self.brain.paused or self.brain.estop) and time.time() < getattr(self, "_zero_until", 0) + 1:
            self.cmd_pub.publish(Twist())
        if moving and (stale_pose or stale_cloud or tf_fail):
            self.cmd_pub.publish(Twist())
            why = "위치 끊김" if stale_pose else ("LiDAR 끊김" if stale_cloud else "LiDAR 좌표 변환 실패")
            if self.health.get("link") != why:
                self.lidar_stats["stops"] += why == "LiDAR 끊김"
                self._notice({"event": "LINK_LOST", "what": why, "sound": "quiet" if why == "위치 끊김" else "warn"})      # 위치 끊김은 소리 없이 (2026-12-12 사용자: 잠깐씩 끊길 때마다 울려서 시끄러움). 화면에는 그대로 표시
            self.health["link"] = why; self.brain.reason = f"{why} — 정지"
            return
        if self.health.get("link"):
            self._notice({"event": "LINK_OK"}); self.health["link"] = ""
        with self._lock:
            obs, self._obs = self._obs, []
        if pts is None:
            pts = np.zeros((0, 2))
        cmd, events = self.brain.step(self._pose, pts, obs, now)
        lim = self.lim
        if age > self.cloud_slow:
            # LiDAR 가 잠깐 늦음 (cloud_slow_after ~ cloud_timeout 사이): 멈추진 않고 아주 천천히
            lim = (0.1, 0.05, 0.3)
            self.brain.reason = f"LiDAR 늦음 {age:.1f}초 — 천천히"
        vx, vy, wz = (float(np.clip(v, -l, l)) for v, l in zip(cmd, lim))
        tw = Twist(); tw.linear.x, tw.linear.y, tw.angular.z = vx, vy, wz
        if moving or any(cmd):
            self.cmd_pub.publish(tw); self._zero_until = time.time() + 1.0
        elif time.time() < getattr(self, "_zero_until", 0):
            self.cmd_pub.publish(Twist())          # 멈춘 직후 1초는 0 속도를 계속 보냄 (마지막 속도로 계속 가지 않게)
        for e in [x for ev in events for x in self._registry_events(ev)]:
            self._notice(e)
            if e["event"] == "LAP_DONE":
                self.event_pub.publish(String(data=json.dumps({"event": "LAP_COMPLETE", "lap": e["lap"]})))
        if self.brain.state != self._last_state:
            self._last_state = self.brain.state; self._publish_state()

    def _slot_no(self, sid):
        n = 0
        for g in self.brain.site.segments:
            for z in (g.row.slots if getattr(g, "row", None) else []):
                n += 1
                if z["id"] == sid:
                    return n
        return 0

    def _notice(self, e):
        e = dict(e); e.setdefault("stamp", time.time())
        if e.get("event") == "LAP_START":
            e.setdefault("sound", f"start{int(e.get('lap') or 1)}")      # 날짜·시각·회차를 말함 (alarm_node, 조각 파일이 없으면 기본 시작 음성)
        try:
            # 2026-12-11 사용자: 빈 칸은 "N번 비었습니다", 옆 칸도 같이 비었으면 "N번, M번 비었습니다" 한 번에 (칸 번호는 순찰 순서대로 1~12)
            ev = e.get("event"); pend = getattr(self, "_empty_pend", None)
            no = self._slot_no(e["slot"]) if ev in ("SLOT_EMPTY", "SLOT_CLEAR") and e.get("slot") else 0
            if no:
                e["slot_no"] = no
            if ev == "SLOT_CLEAR" and no and pend and no == pend[0] + 1 and no != 7:
                e.setdefault("sound", f"empty{pend[0]}_{no}"); self._empty_pend = None        # 방금 본 빈 칸 + 옆 칸
            else:
                if pend and ev not in ("SLOT_NEXT",):
                    self.sound_pub.publish(String(data=f"empty{pend[0]}")); self._empty_pend = None
                elif pend and ev == "SLOT_NEXT" and e.get("how") == "peek" and not e.get("clear"):
                    self.sound_pub.publish(String(data=f"empty{pend[0]}")); self._empty_pend = None   # 옆 칸에는 차가 보임
                if ev == "SLOT_EMPTY" and no:
                    self._empty_pend = (no, time.time()); e.setdefault("sound", "quiet")     # 옆 칸 결과를 잠깐 기다렸다가 말함
                elif ev == "SLOT_CLEAR" and no:
                    e.setdefault("sound", f"empty{no}")
        except Exception as ex:
            self.get_logger().warn(f"빈 칸 음성 처리 실패 (순찰에는 영향 없음): {ex!r}")
        self.notice_pub.publish(String(data=json.dumps(e, ensure_ascii=False)))
        self.sound_pub.publish(String(data=e.get("sound") or e["event"]))
        self.get_logger().info(f"[이벤트] {json.dumps(e, ensure_ascii=False)}")

    def _publish_state(self):
        pend = getattr(self, "_empty_pend", None)
        if pend and time.time() - pend[1] > 5.0:                # 옆 칸 결과가 안 오면 혼자 말함
            self._empty_pend = None; self.sound_pub.publish(String(data=f"empty{pend[0]}"))
        st = self.brain.status()
        ok, why = self.ready()
        # 2026-12-18 사용자: 화면의 로봇·LiDAR 위치가 실제와 안 맞음 — 보정 전 위치(odom 그대로)를 보내고 있었음 (실제 12.7 m 일 때 화면 10.6 m)
        #   → 순찰 두뇌가 쓰는 위치(거리비율 + 마커 보정)를 보냄. 보정 전 값은 pose_raw 로 남김
        raw = self._pose; est = getattr(self.brain, "_pose_est", None)
        if raw is None or est is None or abs(time.time() - self._pose_t) > 2.0:
            est = None
        st.update(pose=est or raw, pose_raw=raw, ready=ok, not_ready=why, health=self.health, stamp=time.time())
        self.state_pub.publish(String(data=json.dumps(st, ensure_ascii=False)))
        try:                                                    # 대시보드 3D 화면용 LiDAR 점 (0.5초마다, 최대 700개, cm 정수)
            V = self._viz
            if V is not None and len(V) and time.time() - self._viz_t > 0.5:
                self._viz_t = time.time(); V = V[:: max(1, len(V) // 700)]
                gz = self.zlo - float(self.get_parameter("obstacle_z_min").value)
                X, Y = V[:, 0], V[:, 1]
                if est is not None:                              # 점도 같은 보정 위치로 옮김: 보정 전 좌표 → 로봇 기준 → 보정된 좌표
                    c0, s0 = math.cos(raw[2]), math.sin(raw[2]); dx, dy = X - raw[0], Y - raw[1]
                    bx, by = c0 * dx + s0 * dy, -s0 * dx + c0 * dy
                    c1, s1 = math.cos(est[2]), math.sin(est[2])
                    X, Y = est[0] + c1 * bx - s1 * by, est[1] + s1 * bx + c1 * by
                Q = np.round(np.column_stack([X, Y, V[:, 2] - gz]) * 100).astype(int)
                self.viz_pub.publish(String(data=json.dumps({"t": self._viz_t, "pts": Q.reshape(-1).tolist()})))
        except Exception:
            pass


def main():
    rclpy.init()
    n = PatrolNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            n.cmd_pub.publish(Twist())
        except Exception:
            pass
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
