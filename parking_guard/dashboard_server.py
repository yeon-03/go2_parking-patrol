#!/usr/bin/env python3
"""
dashboard_server — 관제 화면 (브라우저로 http://<노트북 IP>:8080, 같은 와이파이의 폰에서도 열림)

ROS 토픽을 모아 /api/state 로 내주고, 버튼은 /api/cmd 로 받아 토픽으로 보냄. 추가 설치 없음 (표준 라이브러리 http.server)

  GET  /                 화면 (dashboard/index.html). ?demo=1 이면 예시 데이터 (로봇 없이 화면 확인)
  GET  /api/state        상태 JSON
  POST /api/cmd          {"cmd": "start|pause|resume|home|estop|clear_estop|stop|skip30|reset|set_origin|test_sound",
                          "id": 알림 id (ack|dispatch|false 일 때)}
  GET  /evidence/<파일>  증거 사진 (evidence_dir 안의 파일만)

점검 패널 (빨강이 하나라도 있으면 시작 버튼 잠김)
  카메라 fps · LiDAR Hz · 위치(TF) · 순찰 노드 연결 · 배터리(battery_topic 이 있으면) · 스피커(테스트 버튼으로 확인)
"""
import json
import math
import os
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import unquote, urlparse

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, PointCloud2
from std_msgs.msg import Empty, Float32, String

from .site import Site


class Rate:
    def __init__(self, win=3.0):
        self.t = deque(); self.win = win

    def tick(self):
        now = time.time(); self.t.append(now)
        while self.t and now - self.t[0] > self.win:
            self.t.popleft()

    def hz(self):
        now = time.time()
        while self.t and now - self.t[0] > self.win:
            self.t.popleft()
        return round(len(self.t) / self.win, 1)


class DashboardNode(Node):
    def __init__(self):
        super().__init__("dashboard_server")
        P = self.declare_parameter
        P("port", 8080); P("host", "127.0.0.1"); P("open_browser", True); P("open_camera", True); P("mail_file", "~/.parking_guard_mail"); P("mail_on", "still"); P("site_file", ""); P("web_dir", "")
        P("evidence_dir", os.path.expanduser("~/parking_guard_logs/evidence"))
        P("image_topic", "/camera/image_raw/compressed"); P("cloud_topic", "/go2/cloud_near"); P("battery_topic", "")
        P("cmd_topic", "/go2/key_cmd_vel"); P("access_key", "")
        P("camera_seen", True)       # False: 카메라가 어림한 차 위치(지도의 '미판독' 표시·판독 대수)를 화면에 안 씀. 칸 결과와 통로 장애물만 보여 줌 (2026-12-18 사용자)
        P("min_camera_fps", 3.0); P("min_lidar_hz", 3.0); P("min_battery", 25.0); P("robot_name", "Go2-01")
        g = lambda n: self.get_parameter(n).value
        self.g = g
        sf = g("site_file")
        self.site = Site.load(sf).to_dict() if sf and os.path.exists(sf) else None
        self.lock = threading.Lock()
        self.patrol = {}; self.patrol_t = 0.0; self.tracks = {}; self.origin = {}
        self.notices = deque(maxlen=300); self.changes = deque(maxlen=300); self.alerts = []
        self.reads = deque(maxlen=200); self.robot = None; self.seen = {}; self.slots = {}
        self.cam, self.lidar = Rate(), Rate(); self.battery = None; self.speaker = None
        self.started = time.time(); self.laps_done = []; self._aid = 0
        q = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        from sensor_msgs.msg import CompressedImage
        self.create_subscription(CompressedImage if g("image_topic").endswith("compressed") else Image,
                                 g("image_topic"), self._on_img, q)
        self.cam_jpg = None; self.viz = b'{"pts":[]}'; self.dbg_jpg = None; self.dbg_t = 0.0
        # 차·번호판 상자가 그려진 영상 (vehicle_observer 의 /parking/debug_image) → 카메라 창(/cam.html)에 보여 줌
        self.create_subscription(Image, "/parking/debug_image", self._on_dbg, 1)      # 큰 영상(약 3 MB)이라 best-effort 로는 조각이 빠져 안 들어옴 → reliable
        self.create_subscription(String, "/parking/viz_points", self._on_viz, 2)
        self.create_subscription(PointCloud2, g("cloud_topic"), lambda m: self.lidar.tick(), q)
        self.create_subscription(String, "/parking/patrol_state", self._on_patrol, 10)
        self.create_subscription(String, "/parking/notice", self._on_notice, 50)
        self.create_subscription(String, "/parking/changes", self._on_changes, 10)
        self.create_subscription(String, "/parking/tracks", lambda m: self._json(m, "tracks"), 10)
        self.create_subscription(String, "/parking/origin_state", lambda m: self._json(m, "origin"), 10)
        self.create_subscription(String, "/parking/observations", self._on_obs, 10)
        if g("battery_topic"):
            from sensor_msgs.msg import BatteryState
            self.create_subscription(BatteryState, g("battery_topic"), self._on_batt, 10)
        self.cmd_pub = self.create_publisher(String, "/parking/cmd", 10)
        from rclpy.qos import DurabilityPolicy
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.registry = {"plates": [], "error": ""}
        self.create_subscription(String, "/parking/registry", lambda m: self._json(m, "registry"), latched)
        self.reg_pub = self.create_publisher(String, "/parking/registry_cmd", 10)
        self.skip_pub = self.create_publisher(Float32, "/parking/time_skip", 10)
        self.reset_pub = self.create_publisher(Empty, "/parking/reset", 10)
        self.origin_pub = self.create_publisher(Empty, "/parking/set_origin", 10)
        self.test_pub = self.create_publisher(Empty, "/parking/test_alarm", 10)
        # 비상정지는 순찰 노드를 거치지 않고 여기서도 직접 멈춤 (순찰 노드가 죽어 있어도 멈추게)
        from geometry_msgs.msg import Twist
        self.Twist = Twist
        self.vel_pub = self.create_publisher(Twist, g("cmd_topic"), 10)
        P("api_stopmove", 1003); P("sport_topic", "rt/api/sport/request")
        try:
            from go2_interfaces.msg import WebRtcReq
            self.WebRtcReq = WebRtcReq; self.rtc = self.create_publisher(WebRtcReq, "/webrtc_req", 10)
        except ImportError:
            self.rtc = None
        self._stop_until = 0.0
        self.create_timer(0.05, self._stop_tick)

    # ---------- 토픽 ----------
    def _on_img(self, m):
        self.cam.tick()
        if hasattr(m, "format"):                               # 압축 영상(jpeg)만 화면에 보여 줌
            self.cam_jpg = bytes(m.data)

    def _on_dbg(self, m):
        now = time.time()
        if now - self.dbg_t < 0.12:                             # 초당 8장까지만
            return
        try:
            import cv2
            import numpy as np
            ch = 3 if m.encoding in ("bgr8", "rgb8") else (1 if m.encoding == "mono8" else 0)
            if not ch:
                return
            a = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.step // ch if ch == 1 else m.step // 3, ch)[:, :m.width]
            if m.encoding == "rgb8":
                a = a[:, :, ::-1]
            ok, j = cv2.imencode(".jpg", a, [cv2.IMWRITE_JPEG_QUALITY, 80])
            if ok:
                self.dbg_jpg, self.dbg_t = j.tobytes(), now
        except Exception:
            pass

    def frame(self):
        """카메라 창에 보여 줄 최신 사진: 인식 상자가 그려진 것이 2초 안에 왔으면 그것, 아니면 카메라 원본."""
        return self.dbg_jpg if self.dbg_jpg and time.time() - self.dbg_t < 2.0 else self.cam_jpg

    def _on_viz(self, m):
        self.viz = m.data.encode()

    def _json(self, m, attr):
        try:
            setattr(self, attr, json.loads(m.data))
        except Exception:
            pass

    def _on_batt(self, m):
        p = m.percentage
        self.battery = round(p * 100 if p <= 1.0 else p)

    def _on_patrol(self, m):
        try:
            d = json.loads(m.data)
        except Exception:
            return
        self.patrol, self.patrol_t = d, time.time()
        if d.get("pose"):
            self.robot = d["pose"]

    def _on_obs(self, m):
        try:
            d = json.loads(m.data)
        except Exception:
            return
        if d.get("robot") and time.time() - self.patrol_t > 2:
            self.robot = d["robot"]
        with self.lock:
            objs = [o for o in d.get("observations", []) if o.get("kind") == "object" or o.get("in_aisle")]
            if objs:
                self._objs = (time.time(), objs)          # 통로 장애물 알림에 YOLO 이름을 붙일 때 씀
            for o in d.get("observations", []):
                if o.get("kind", "vehicle") != "vehicle":
                    continue
                k = next((k for k, v in self.seen.items() if abs(v["x"] - o["x"]) < 1.6 and abs(v["y"] - o["y"]) < 1.6),
                         (round(o["x"], 1), round(o["y"], 1)))
                s = self.seen.setdefault(k, {"x": o["x"], "y": o["y"], "plate": "", "zone": o.get("zone_kind", ""),
                                             "front": False, "aisle": bool(o.get("in_aisle"))})
                if o.get("valid"):
                    s["plate"] = o["plate"]
                if o.get("image"):
                    s["image"] = o["image"]
                s["front"] = s["front"] or bool(o.get("front"))

    def _alert(self, kind, sev, title, plate, x, y, msg, image="", extra=None):
        self._aid += 1
        a = {"id": f"a{self._aid}", "kind": kind, "sev": sev, "title": title, "plate": plate or "", "x": x, "y": y,
             "msg": msg, "image": self._img(image), "t": time.strftime("%H:%M:%S"), "st": "new",
             "lap": self.patrol.get("lap"), "seg": self._seg_of(x, y), "log": [[time.strftime("%H:%M:%S"), msg]]}
        a.update(extra or {})
        if not a["image"]:      # 사진 없는 알림(번호판 가림 등)은 근처에서 찍힌 차 사진으로
            near = [v for v in self.seen.values() if v.get("image") and abs(v["x"] - x) < 2 and abs(v["y"] - y) < 2]
            if near:
                a["image"] = self._img(near[-1]["image"])
        # 같은 종류·같은 자리 알림은 하나로 합치고 기록만 늘림
        for b in self.alerts:
            if b["kind"] == kind and b["st"] == "new" and abs(b["x"] - x) < 1.0 and abs(b["y"] - y) < 1.0:
                b["log"].append([a["t"], msg]); b["t"] = a["t"]; b["msg"] = msg; return
        self.alerts.insert(0, a)
        del self.alerts[200:]

    def _seg_of(self, x, y):
        """위치에서 가장 가까운 구간 이름 (경로선 기준)"""
        if not self.site or (x == 0 and y == 0):
            return ""
        best = None
        for sg in self.site["segments"]:
            (ax, ay), (bx, by) = sg["p0"], sg["p1"]
            dx, dy = bx - ax, by - ay; L = (dx * dx + dy * dy) or 1.0
            t = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / L))
            d = ((ax + t * dx - x) ** 2 + (ay + t * dy - y) ** 2) ** 0.5
            if best is None or d < best[0]:
                best = (d, sg["name"])
        return best[1]

    def _obst_extra(self, x, y, cam=None):
        """통로 장애물 알림용: 지금 카메라 사진을 증거 폴더에 저장하고, 그 근처에서 YOLO 가 잡은 물체 이름을 돌려줌 (LiDAR 로 멈춤, 화면 표시는 카메라로)"""
        path, label = "", ""
        try:
            jpg = self._cam_frame() if hasattr(self, "_cam_frame") else (self.dbg_jpg or self.cam_jpg)
            if jpg:
                d = self.g("evidence_dir"); os.makedirs(d, exist_ok=True)
                path = os.path.join(d, time.strftime("%Y%m%d_%H%M%S") + "_obstacle.jpg")
                with open(path, "wb") as f:
                    f.write(jpg)
        except Exception:
            path = ""
        t, objs = getattr(self, "_objs", (0.0, []))
        if time.time() - t < 3.0:
            # 물체(상자는 주로 suitcase 로 잡힘)를 먼저, 없으면 통로에 있는 것으로 잡힌 차량. 사람은 맨 뒤 (옆에 서 있는 사람이 잡히기 쉬움)
            KO = {"suitcase": "적재물", "backpack": "적재물", "handbag": "적재물", "chair": "적재물", "bench": "적재물", "potted plant": "적재물",
                  "bottle": "적재물", "tv": "적재물", "car": "차량", "truck": "차량", "bus": "차량", "motorcycle": "차량", "person": "사람"}
            near = sorted(((1 if KO.get(str(o.get("cls") or "")) == "사람" else 0), 0 if o.get("kind") == "object" else 1,
                           abs(o.get("x", 0) - x) + abs(o.get("y", 0) - y), str(o.get("cls") or "")) for o in objs
                          if abs(o.get("x", 0) - x) + abs(o.get("y", 0) - y) < (3.0 if o.get("kind") == "object" else 1.5))
            if near:
                label = KO.get(near[0][3], "물체") + f" · YOLO {near[0][3]}"
            if cam:                                   # 순찰 프로그램이 멈추기 전 8초 동안 모은 이름이 있으면 그것을 씀 (한 장만 보는 것보다 안정적)
                label = KO.get(cam, "물체") + f" · YOLO {cam}"
        elif cam:
            label = {"suitcase": "적재물", "backpack": "적재물", "handbag": "적재물", "chair": "적재물", "bench": "적재물", "car": "차량", "truck": "차량", "bus": "차량"}.get(cam, "물체") + f" · YOLO {cam}"
        return path, label

    def _slot_near(self, x, y, seg_name=""):
        """장애물 자리에서 가장 가까운 주차 칸 번호 (순찰 순서 1~12). 길을 따라 잰 거리로 고름. 못 찾으면 0"""
        if not self.site:
            return 0
        best, n = None, 0
        for sg in self.site["segments"]:
            (ax, ay), (bx, by) = sg["p0"], sg["p1"]; dx, dy = bx - ax, by - ay; L = math.hypot(dx, dy) or 1.0
            for z in sg.get("slots") or []:
                n += 1
                if seg_name and sg["name"] != seg_name:
                    continue
                cx = sum(q[0] for q in z["polygon"]) / len(z["polygon"]); cy = sum(q[1] for q in z["polygon"]) / len(z["polygon"])
                d = abs(((cx - ax) * dx + (cy - ay) * dy) / L - ((x - ax) * dx + (y - ay) * dy) / L)      # 길 방향으로만 비교
                if best is None or d < best[0]:
                    best = (d, n)
        return best[1] if best and best[0] < 2.5 else 0

    def _mail_obstacle(self, kind, e, img_path, label):
        """2026-12-18 사용자: 다시 확인한 장애물을 사진과 함께 메일로 (mail_on: still=2회차 재확인 때만 / all=1회 발견 때도 / off). 따로 도는 스레드에서 보내고 결과를 알림 기록에 남김"""
        mode = str(self.g("mail_on") or "off")
        if mode == "off" or (mode == "still" and kind != "OBSTACLE_STILL"):
            return
        from . import mailer
        x, y = e.get("x", 0), e.get("y", 0); lap = int(e.get("lap") or 0)
        when = time.strftime("%Y-%m-%d %H:%M:%S")
        no = self._slot_near(x, y, e.get("seg", "")); where = f"{no}번 칸 앞" if no else f"{e.get('seg', '')} 구간"      # 2026-12-18 사용자: "몇 번 칸 앞" 으로 알림
        subject = f"[주차장 순찰] {where} 장애물 재확인" if kind == "OBSTACLE_STILL" else f"[주차장 순찰] {where} 통로 장애물 발견"
        still = kind == "OBSTACLE_STILL"
        title = f"{where} 장애물 재확인" if still else f"{where} 통로 장애물 발견"
        rows = [("시각", when), ("위치", f"{where} 통로 ({e.get('seg', '')} 구간)"),
                ("순찰 회차", f"{lap}회차" + (f" ({lap - 1}회차에도 같은 자리에서 확인)" if still else " (처음 확인)")),
                ("카메라 판단", label or "이름 못 붙임"),
                ("상태", "통로를 막고 있어 로봇이 피해 지나감"),
                ("요청", "현장 확인 후 치워 주세요" if still else "다음 순찰에도 있으면 다시 알립니다")]
        body = "\n".join([f"[주차장 순찰 알림] {title}", ""] + [f"- {k}: {v}" for k, v in rows]
                         + ["", "현장 사진을 첨부했습니다." if img_path else "사진은 저장하지 못했습니다.", "", "— Go2 주차장 순찰 로봇 (자동 발송)"])
        html = mailer.report_html(title, rows, "#c8102e" if still else "#b45309", has_photo=bool(img_path and os.path.exists(img_path)))

        def work():
            cfg, why = mailer.load(self.g("mail_file"))
            ok, msg = (False, why) if cfg is None else mailer.send(cfg, subject, body, img_path, html=html)
            line = ("메일 " + msg) if ok else ("메일 안 보냄 — " + msg)
            with self.lock:
                for a in self.alerts:
                    if a["kind"] == kind and abs(a["x"] - x) < 1.0 and abs(a["y"] - y) < 1.0:
                        a["log"].append([time.strftime("%H:%M:%S"), line]); a["mail"] = "ok" if ok else "fail"; break
            self.get_logger().info(line)
        threading.Thread(target=work, daemon=True).start()

    def _img(self, path):
        return ("/evidence/" + os.path.basename(path)) if path else ""

    def _on_notice(self, m):
        try:
            e = json.loads(m.data)
        except Exception:
            return
        with self.lock:
            self.notices.appendleft({**e, "t": time.strftime("%H:%M:%S")})
            k = e.get("event")
            if e.get("slot") and k in ("PLATE_READ", "PLATE_UNREADABLE", "SLOT_EMPTY", "SLOT_CLEAR"):      # 칸마다 돌아보기 결과 → 지도에 칸별로 표시
                self.slots[e["slot"]] = {"st": {"PLATE_READ": "read", "PLATE_UNREADABLE": "unread"}.get(k, "empty"), "plate": e.get("plate", ""),
                                         "reg": e.get("reg", ""), "looked": k != "SLOT_CLEAR", "lap": e.get("lap"), "t": time.strftime("%H:%M:%S")}
            if k == "PLATE_READ":
                self.reads.appendleft({"t": time.strftime("%H:%M:%S"), "lap": e.get("lap"), "seg": e.get("seg"),
                                       "plate": e.get("plate"), "how": e.get("how"), "votes": e.get("votes"),
                                       "x": e.get("x"), "y": e.get("y"), "res": "ok",
                                       "reg": e.get("reg"), "reg_match": e.get("reg_match")})
            elif k == "UNREGISTERED":
                self._alert(k, "amb", "미등록 차량", e.get("plate"), e.get("x", 0), e.get("y", 0),
                            f"{e.get('plate')} — 등록 목록에 없음")
            elif k == "PLATE_CHECK":
                self._alert(k, "blu", "번호 확인 필요", e.get("plate"), e.get("x", 0), e.get("y", 0),
                            f"{e.get('plate')} 로 읽힘 — 등록 번호 {e.get('match')} 와 한 글자 다름 (잘못 읽었을 수 있음)")
            elif k == "PLATE_BLOCKED":
                self.reads.appendleft({"t": time.strftime("%H:%M:%S"), "lap": e.get("lap"), "seg": e.get("seg"),
                                       "plate": "", "x": e.get("x"), "y": e.get("y"), "res": "blocked"})
                self._alert(k, "amb", "번호판 가림", "", e.get("x", 0), e.get("y", 0),
                            "차 앞 물체로 번호판 가림 — 비켜서 재시도도 실패")
            elif k in ("PLATE_UNREADABLE", "PLATE_TIMEOUT", "PLATE_SKIPPED", "PLATE_NO_ACCESS"):
                self.reads.appendleft({"t": time.strftime("%H:%M:%S"), "lap": e.get("lap"), "seg": e.get("seg"),
                                       "plate": "", "x": e.get("x"), "y": e.get("y"), "res": "fail"})
            elif k == "OBSTACLE_FOUND":            # 1회: 통로에서 피해 간 장애물 (지도 표시 + 알림, 음성 없음)
                img_, lab_ = self._obst_extra(e.get("x", 0), e.get("y", 0), e.get("cam"))
                self.obstacles = getattr(self, "obstacles", []) + [{"x": e.get("x", 0), "y": e.get("y", 0), "lap": e.get("lap"), "still": False, "cls": lab_.split(" · ")[0] if lab_ else ""}]
                self._alert(k, "amb", "통로 장애물 발견", "", e.get("x", 0), e.get("y", 0),
                            (f"{self._slot_near(e.get('x', 0), e.get('y', 0), e.get('seg', ''))}번 칸 앞 · " if self._slot_near(e.get('x', 0), e.get('y', 0), e.get('seg', '')) else "") + f"{e.get('seg', '')} 구간 — 장애물을 피해 지나감. 다음 순찰에도 있으면 경비실에 알림" + (f" (카메라: {lab_})" if lab_ else " (카메라: 물체 이름 못 붙임)"), image=img_)
                self._mail_obstacle(k, e, img_, lab_)
            elif k == "OBSTACLE_STILL":
                img_, lab_ = self._obst_extra(e.get("x", 0), e.get("y", 0), e.get("cam"))
                obs_ = getattr(self, "obstacles", [])
                o_ = next((o for o in obs_ if abs(o["x"] - e.get("x", 0)) < 2.0 and abs(o["y"] - e.get("y", 0)) < 2.0), None)
                if o_: o_.update(still=True, lap=e.get("lap"))
                else: self.obstacles = obs_ + [{"x": e.get("x", 0), "y": e.get("y", 0), "lap": e.get("lap"), "still": True}]
                self._alert(k, "red", "장애물 재확인 (이전 순찰과 같은 자리)", "", e.get("x", 0), e.get("y", 0),
                            (f"{self._slot_near(e.get('x', 0), e.get('y', 0), e.get('seg', ''))}번 칸 앞 · " if self._slot_near(e.get('x', 0), e.get('y', 0), e.get('seg', '')) else "") + f"{e.get('seg', '')} 구간 — {int(e.get('lap') or 0) - 1}회에 이어 {e.get('lap')}회에도 같은 자리에 적재물 또는 차량 — 확인 필요" + (f" (카메라: {lab_})" if lab_ else ""), image=img_)      # 2026-12-18: 사진이 빠져 있었음
                self._mail_obstacle(k, e, img_, lab_)
            elif k == "PATH_BLOCKED":
                self._alert(k, "amb", "경로 막힘", "", e.get("x", 0), e.get("y", 0), "왼쪽 회피 공간 없음 — 로봇 대기 중")
            elif k == "LINK_LOST":
                self._alert(k, "red", "연결 끊김", "", 0, 0, f"{e.get('what', '')} — 로봇 정지")
            elif k == "SOFTWARE_ERROR":
                self._alert(k, "red", "소프트웨어 오류", "", 0, 0, f"순찰 일시정지됨 — {e.get('what', '')}")
            elif k == "LINK_OK":
                for a in self.alerts:
                    if a["kind"] == "LINK_LOST" and a["st"] == "new":
                        a["st"] = "done"; a["log"].append([time.strftime("%H:%M:%S"), "연결 돌아옴 — 순찰 계속"])
            elif k == "LAP_DONE":
                self.laps_done.append(time.time())

    def _on_changes(self, m):
        try:
            d = json.loads(m.data)
        except Exception:
            return
        with self.lock:
            if d.get("reset"):
                self.alerts = []; self.reads.clear(); self.seen = {}; self.slots = {}; self.laps_done = []; self.obstacles = []
                return
            for c in d.get("changes", []):
                self.changes.appendleft({**c, "lap": d.get("lap"), "t": time.strftime("%H:%M:%S")})
                k = c["kind"]
                ex = {"minutes": c.get("minutes"), "gap": c.get("gap"), "grade": c.get("grade")}
                if k in ("CONFIRM", "STILL"):
                    self._alert("ILLEGAL", "red", "불법주차 확정", c.get("plate"), c["x"], c["y"], c["message"], c.get("image", ""), ex)
                elif k == "NEW":
                    self._alert("ILLEGAL_NEW", "amb", "통로 주차 기록", c.get("plate"), c["x"], c["y"], c["message"], c.get("image", ""), ex)
                elif k == "OBJECT_IN_FRONT":
                    self._alert("FRONT", "amb", "차 앞 물체 방치", c.get("plate"), c["x"], c["y"], c["message"], c.get("image", ""), ex)
                elif k in ("RESOLVED", "CLEARED", "FRONT_CLEARED"):
                    for a in self.alerts:
                        if a["st"] == "new" and abs(a["x"] - c["x"]) < 1.5 and abs(a["y"] - c["y"]) < 1.5:
                            a["st"] = "done"; a["log"].append([time.strftime("%H:%M:%S"), c["message"]])

    # ---------- 점검 ----------
    def checks(self):
        g = self.g
        link_age = time.time() - self.patrol_t
        ck = [
            {"k": "cam", "name": "카메라", "val": f"{self.cam.hz()} fps", "ok": self.cam.hz() >= float(g("min_camera_fps"))},
            {"k": "lidar", "name": "LiDAR", "val": f"{self.lidar.hz()} Hz" + self._drop_text(),
             "ok": self.lidar.hz() >= float(g("min_lidar_hz")),
             "warn": bool(((self.patrol.get("health") or {}).get("lidar") or {}).get("drops"))},
            {"k": "link", "name": "순찰 노드", "val": "연결" if link_age < 3 else "응답 없음", "ok": link_age < 3},
            {"k": "pose", "name": "위치(출발점 기준)", "val": "정상" if self.patrol.get("ready") else (self.patrol.get("not_ready") or "없음"),
             "ok": bool(self.patrol.get("ready"))},
        ]
        if g("battery_topic"):
            ck.append({"k": "batt", "name": "배터리", "val": "—" if self.battery is None else f"{self.battery}%",
                       "ok": self.battery is not None and self.battery >= float(g("min_battery"))})
        ck.append({"k": "spk", "name": "스피커", "val": "확인됨" if self.speaker else "테스트 필요", "ok": True, "warn": not self.speaker})
        mk = (self.patrol.get("markers") or {})
        if self.site and self.site.get("markers"):
            last = mk.get("arrival") or {}
            ck.append({"k": "marker", "name": "마커 보정", "val": f"{mk.get('n', 0)}회" +
                       (f" · ID {last.get('id')} 도착 때 오차 {last.get('err', 0) * 100:.0f}cm" if last else ""),
                       "ok": True, "warn": not mk.get("n")})
        if self.patrol.get("scale") is not None:
            yw = (self.patrol.get("health") or {}).get("yaw") or "tf"
            ck.append({"k": "odom", "name": "위치 보정", "val": f"방향 {yw} · 거리비율 {self.patrol['scale']:.2f} · 휨 {self.patrol.get('yaw_per_m', 0):+.2f}°/m",
                       "ok": True, "warn": "끊김" in yw or "없음" in yw})
        av = (self.patrol.get("health") or {}).get("builtin_avoid")
        if av:
            ck.append({"k": "avoid", "name": "내장 회피", "val": av, "ok": True, "warn": True})
        return ck

    def _drop_text(self):
        L = (self.patrol.get("health") or {}).get("lidar") or {}
        if not L.get("drops"):
            return ""
        return f" · 끊김 {L['drops']}회 (최대 {L['max_gap']:.1f}초, 멈춤 {L.get('stops', 0)}회)"

    def state(self):
        with self.lock:
            ck = self.checks()
            seen = list(self.seen.values()) if self.g("camera_seen") else []
            sl = [v for v in self.slots.values() if v.get("st") in ("read", "unread")]
            cars, nread = (len(sl), len([v for v in sl if v["st"] == "read"])) if self.slots else (
                len([s for s in seen if s["zone"] == "slot"]), len([s for s in seen if s["zone"] == "slot" and s["plate"]]))
            durs = [b - a for a, b in zip([self.started] + self.laps_done, self.laps_done)]
            return {"now": time.time(), "robot_name": self.g("robot_name"), "site": self.site, "robot": self.robot,
                    "patrol": self.patrol, "checks": ck, "can_start": all(c["ok"] for c in ck),
                    "alerts": self.alerts[:60], "reads": list(self.reads)[:12], "notices": list(self.notices)[:40],
                    "tracks": self.tracks, "origin": self.origin, "seen": seen, "slots": self.slots, "obstacles": getattr(self, "obstacles", []), "registry": self.registry,
                    "candidates": sorted({r["plate"] for r in self.reads if r.get("plate")} - set(self.registry.get("plates", []))),
                    "kpi": {"laps": len(self.laps_done), "cars": cars, "read": nread,
                            "open": len([a for a in self.alerts if a["st"] == "new"]),
                            "lap_avg": round(sum(durs) / len(durs)) if durs else None,
                            "skip_min": (self.tracks or {}).get("skip_min", 0)}}

    def _stop_tick(self):
        if time.time() < self._stop_until:
            self.vel_pub.publish(self.Twist())

    def hard_stop(self):
        self._stop_until = time.time() + 3.0                      # 3초 동안 0 속도를 20Hz 로
        self.vel_pub.publish(self.Twist())
        if self.rtc is not None:
            m = self.WebRtcReq(); m.id = 0; m.topic = self.g("sport_topic"); m.api_id = int(self.g("api_stopmove"))
            m.parameter = ""; m.priority = 1
            self.rtc.publish(m)

    def command(self, d):
        c = d.get("cmd", "")
        if c == "estop":
            self.hard_stop()
        if c in ("start", "pause", "resume", "home", "estop", "clear_estop", "stop"):
            if c == "start" and not self.state()["can_start"]:
                return False, "점검 항목에 빨간 것이 있어 시작할 수 없음"
            self.cmd_pub.publish(String(data=c))
        elif c == "skip30":
            self.skip_pub.publish(Float32(data=float(d.get("minutes", 30))))
        elif c == "reset":
            self.reset_pub.publish(Empty())
        elif c == "set_origin":
            self.origin_pub.publish(Empty())
        elif c in ("reg_add", "reg_remove", "reg_clear"):
            plates = [p for p in str(d.get("plate", "")).replace(",", " ").split() if p]
            self.reg_pub.publish(String(data=json.dumps({"op": c[4:], "plates": plates}, ensure_ascii=False)))
        elif c == "test_sound":
            self.test_pub.publish(Empty()); self.speaker = time.time()
        elif c in ("ack", "dispatch", "false"):
            with self.lock:
                for a in self.alerts:
                    if a["id"] == d.get("id"):
                        a["st"] = {"ack": "ok", "dispatch": "go", "false": "fp"}[c]
                        a["log"].append([time.strftime("%H:%M:%S"), {"ack": "확인 처리", "dispatch": "현장 출동 요청", "false": "오탐 처리"}[c]])
        else:
            return False, "알 수 없는 명령"
        self.get_logger().info(f"대시보드 명령: {c}")
        return True, ""


def make_handler(node, web_dir):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, body, ctype="application/json; charset=utf-8"):
            if isinstance(body, (dict, list)):
                body = json.dumps(body, ensure_ascii=False).encode()
            self.send_response(code); self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store"); self.send_header("Content-Length", str(len(body)))
            self.end_headers(); self.wfile.write(body)

        def do_GET(self):
            p = urlparse(self.path).path
            if p == "/api/state":
                return self._send(200, node.state())
            if p == "/api/viz":
                return self._send(200, node.viz)
            if p == "/api/cam.jpg":
                f = node.frame()
                return self._send(200, f, "image/jpeg") if f and len(f) > 100 else self._send(404, {"error": "없음"})
            if p == "/cam.mjpg":                                 # 카메라 창용 이어 보내기 (창을 닫으면 끝남)
                self.send_response(200); self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f"); self.send_header("Cache-Control", "no-store"); self.end_headers()
                last = None
                try:
                    for _ in range(36000):
                        f = node.frame()
                        if f and len(f) > 100 and f is not last:
                            last = f; self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(f)).encode() + b"\r\n\r\n" + f + b"\r\n")
                        time.sleep(0.1)
                except Exception:
                    pass
                return
            if p.startswith("/evidence/"):
                name = os.path.basename(unquote(p[len("/evidence/"):]))
                f = os.path.join(node.g("evidence_dir"), name)
                if name and os.path.isfile(f):
                    return self._send(200, open(f, "rb").read(), "image/jpeg")
                return self._send(404, {"error": "없음"})
            name = "index.html" if p in ("/", "") else os.path.basename(p)
            f = os.path.join(web_dir, name)
            if os.path.isfile(f):
                ct = {"html": "text/html; charset=utf-8", "js": "text/javascript", "css": "text/css", "jpg": "image/jpeg",
                      "png": "image/png", "svg": "image/svg+xml"}.get(name.rsplit(".", 1)[-1], "application/octet-stream")
                return self._send(200, open(f, "rb").read(), ct)
            self._send(404, {"error": "없음"})

        def do_POST(self):
            if urlparse(self.path).path != "/api/cmd":
                return self._send(404, {"error": "없음"})
            key = node.g("access_key")
            if key and self.headers.get("X-Key", "") != key and self.client_address[0] != "127.0.0.1":
                return self._send(403, {"ok": False, "error": "접속 키가 틀림 (주소 끝에 ?key=... 붙여서 열기)"})
            n = int(self.headers.get("Content-Length", 0) or 0)
            try:
                d = json.loads(self.rfile.read(n) or b"{}")
            except Exception:
                return self._send(400, {"ok": False, "error": "JSON 아님"})
            ok, err = node.command(d)
            self._send(200 if ok else 409, {"ok": ok, "error": err})
    return H


def main():
    rclpy.init()
    n = DashboardNode()
    web = n.g("web_dir")
    if not web:
        try:
            from ament_index_python.packages import get_package_share_directory
            web = os.path.join(get_package_share_directory("parking_guard"), "dashboard")
        except Exception:
            web = os.path.join(os.path.dirname(__file__), "..", "dashboard")
    srv = ThreadingHTTPServer((n.g("host"), int(n.g("port"))), make_handler(n, web))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    if n.g("host") != "127.0.0.1" and not n.g("access_key"):
        import secrets
        n.set_parameters([rclpy.parameter.Parameter("access_key", value=secrets.token_hex(3))])
    n.get_logger().info(f"관제 화면: http://localhost:{n.g('port')}" + (
        f"  /  폰: http://<노트북 IP>:{n.g('port')}/?key={n.g('access_key')}" if n.g("host") != "127.0.0.1" else
        "  (이 노트북에서만. 폰으로 보려면 host:=0.0.0.0)"))
    if n.g("open_browser"):
        # 실행하면 노트북 브라우저에 바로 띄움 (화면 없는 환경이면 조용히 넘어감)
        import webbrowser
        threading.Timer(1.5, lambda: webbrowser.open(f"http://localhost:{n.g('port')}")).start()
        if n.g("open_camera"):                                  # 카메라(인식 상자) 창도 따로 띄움
            threading.Timer(3.0, lambda: webbrowser.open_new(f"http://localhost:{n.g('port')}/cam.html")).start()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        srv.shutdown(); n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
