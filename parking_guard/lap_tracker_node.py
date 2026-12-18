#!/usr/bin/env python3
"""
lap_tracker_node — 회차가 끝날 때마다 통로 점유 차량을 이전 회차와 비교해 판정

입력
  /parking/observations (JSON)       vehicle_observer 출력. 통로 안(in_aisle) 관측만 모음
  회차 끝 신호 (셋 중 아무거나)
    /patrol/event 의 {"event": "LAP_COMPLETE"}   회사 patrol_node 에 한 줄 추가 (README 참고)
    /parking/lap_done (std_msgs/Empty)            수동/테스트:  ros2 topic pub --once /parking/lap_done std_msgs/msg/Empty
    lap_period_sec > 0 이면 그 주기마다 자동
출력
  /parking/changes (JSON)   {"lap": n, "stamp": 초, "changes": [{"kind","track_id","plate","x","y","minutes","message","image"}]}
  /parking/tracks  (JSON)   지금 열려 있는 건 목록 (대시보드용)
  /parking/markers (visualization_msgs/MarkerArray)  rviz 표시: 회색=기록, 빨강=확정
  ~/parking_guard_logs/changes.csv
  ~/parking_guard_logs/tracker_state.json   상태 저장 (노드가 죽었다 살아나도 이어서). /parking/reset 으로 초기화

추가 (지하주차장 시연)
  차 앞 물체: 주차칸 차 관측에 "front" 가 있으면 위치별로 회차를 셈. 2회차 연속이면 OBJECT_IN_FRONT
             (1회차는 FRONT_SEEN 기록만. 사람은 vehicle_observer 가 object 로 따로 내서 여기 안 들어옴)
  회차 요약: LAP_SUMMARY (주차칸 차 수, 번호판 읽은 수, 통로 점유 수, 앞 물체 수)
  시연용 시간 건너뛰기: /parking/time_skip (std_msgs/Float32, 분) → 판정 시계에 더함 ("30분 경과" 버튼)
"""
import csv
import json
import math
import os
import time
from dataclasses import asdict

import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty, Float32, String
from visualization_msgs.msg import Marker, MarkerArray

from .lap_logic import aggregate_lap
from .lap_tracker import LapTracker, Track


class LapTrackerNode(Node):
    def __init__(self):
        super().__init__("lap_tracker")
        P = self.declare_parameter
        P("match_radius", 0.5); P("group_radius", 0.8); P("confirm_after_sec", 1800.0)
        P("urgent_confirm_sec", 600.0); P("urgent_grades", ["NO_FIRE", "BLOCKED"])
        P("fire_pass_width", 3.0); P("car_pass_width", 2.5)
        P("lap_event_topic", "/patrol/event"); P("lap_event_name", "LAP_COMPLETE")
        P("lap_period_sec", 0.0); P("map_frame", "map")
        P("log_dir", os.path.expanduser("~/parking_guard_logs"))
        P("aisle_track", True)       # False: 통로 차량(불법주차) 기록을 안 함. 2026-12-18 실물: 멀리 있는 주차 차·사람 흔적이 통로 차로 35건 잘못 기록됨
        P("front_alert", True)       # False: '차 앞 물체' 알림을 안 냄. 2026-12-18 실물: 물체가 없는데 2건 알림
        g = lambda n: self.get_parameter(n).value
        self.group_radius = float(g("group_radius")); self.lap_event_name = g("lap_event_name")
        self.map_frame = g("map_frame")
        ua = float(g("urgent_confirm_sec"))
        self.tracker = LapTracker(float(g("match_radius")), float(g("confirm_after_sec")),
                                  float(g("fire_pass_width")), float(g("car_pass_width")),
                                  ua if ua > 0 else None, list(g("urgent_grades")))
        self.lap = 1; self.buf = []; self.slot_buf = []; self.skip = 0.0
        self.fronts = []            # [{"id","x","y","laps":[..],"plate","status"}]
        self.front_r = 0.8; self.front_laps = 2
        os.makedirs(g("log_dir"), exist_ok=True)
        self.csv_path = os.path.join(g("log_dir"), "changes.csv")
        self.state_path = os.path.join(g("log_dir"), "tracker_state.json")
        self._load()
        self.create_subscription(Float32, "/parking/time_skip", self._on_skip, 10)
        self.create_subscription(Empty, "/parking/reset", lambda m: self._reset(), 10)

        self.create_subscription(String, "/parking/observations", self._on_obs, 10)
        self.create_subscription(String, g("lap_event_topic"), self._on_event, 10)
        self.create_subscription(Empty, "/parking/lap_done", lambda m: self._end_lap("수동 신호"), 10)
        self.pub = self.create_publisher(String, "/parking/changes", 10)
        self.tracks_pub = self.create_publisher(String, "/parking/tracks", 10)
        self.mk_pub = self.create_publisher(MarkerArray, "/parking/markers", 10)
        if float(g("lap_period_sec")) > 0:
            self.create_timer(float(g("lap_period_sec")), lambda: self._end_lap("주기"))
        self.create_timer(1.0, self._publish_state)
        self.get_logger().info(f"lap_tracker 시작 (확정 기준 {float(g('confirm_after_sec')) / 60:.1f}분, "
                               f"같은 위치 반경 {float(g('match_radius'))}m) — {self.lap}회차 관측 모으는 중")

    def _on_obs(self, m):
        try:
            d = json.loads(m.data)
        except Exception:
            return
        obs = [o for o in d.get("observations", []) if o.get("kind", "vehicle") == "vehicle"]
        if self.get_parameter("aisle_track").value:
            self.buf += [o for o in obs if o.get("in_aisle")]
        self.slot_buf += [o for o in obs if o.get("zone_kind") == "slot"]

    def _on_event(self, m):
        try:
            ev = json.loads(m.data).get("event")
        except Exception:
            ev = m.data.strip()
        if ev == self.lap_event_name:
            self._end_lap("순찰 한 바퀴 완료")

    # ---------- 저장·초기화·시간 건너뛰기 ----------
    def _now(self):
        return time.time() + self.skip

    def _on_skip(self, m):
        self.skip += float(m.data) * 60
        self.get_logger().warn(f"[시연] 판정 시계 +{m.data:.0f}분 (누적 {self.skip / 60:.0f}분)")
        self._save(); self._publish_state()

    def _save(self):
        d = {"lap": self.lap, "skip": self.skip, "next": self.tracker._next, "fronts": self.fronts,
             "tracks": [asdict(t) for t in self.tracker.tracks if t.status != "CLOSED"]}
        tmp = self.state_path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(d, f, ensure_ascii=False)
        os.replace(tmp, self.state_path)

    def _load(self):
        if not os.path.exists(self.state_path):
            return
        try:
            d = json.load(open(self.state_path, encoding="utf-8"))
            self.lap, self.skip, self.fronts = d["lap"], d.get("skip", 0.0), d.get("fronts", [])
            self.tracker.tracks = [Track(**t) for t in d["tracks"]]; self.tracker._next = d["next"]
            self.get_logger().info(f"이전 상태 불러옴: {self.lap}회차, 열린 건 {len(self.tracker.tracks)}개 (초기화: /parking/reset)")
        except Exception as e:
            self.get_logger().warn(f"상태 파일 못 읽음, 새로 시작: {e}")

    def _reset(self):
        self.tracker.tracks = []; self.tracker._next = 1; self.fronts = []
        self.lap = 1; self.buf = []; self.slot_buf = []; self.skip = 0.0
        if os.path.exists(self.state_path):
            os.remove(self.state_path)
        self.get_logger().warn("상태 초기화 (1회차부터)")
        self.pub.publish(String(data=json.dumps({"lap": 0, "stamp": time.time(), "reset": True, "changes": []})))
        self._publish_state()

    def _front_update(self, now):
        """차 앞 물체: 같은 위치에 2회차 연속이면 OBJECT_IN_FRONT"""
        out = []
        seen = [o for o in self.slot_buf if o.get("front")]
        groups = []
        for o in seen:
            f = o["front"]
            for gp in groups:
                if math.hypot(gp["x"] - f["x"], gp["y"] - f["y"]) < self.front_r:
                    gp["n"] += 1; gp["plate"] = gp["plate"] or (o.get("plate") if o.get("valid") else None); break
            else:
                groups.append({"x": f["x"], "y": f["y"], "n": 1, "w": f.get("width"), "image": o.get("image", ""),
                               "plate": o.get("plate") if o.get("valid") else None})
        hit = set()
        for gp in groups:
            fr = next((f for f in self.fronts if math.hypot(f["x"] - gp["x"], f["y"] - gp["y"]) < self.front_r), None)
            if fr is None:
                fr = {"id": 1000 + len(self.fronts) + 1, "x": gp["x"], "y": gp["y"], "laps": [], "plate": gp["plate"],
                      "status": "SEEN", "first": now, "image": gp["image"], "width": gp["w"]}
                self.fronts.append(fr)
            fr["laps"].append(self.lap); hit.add(fr["id"]); fr["plate"] = fr["plate"] or gp["plate"]
            streak = len(fr["laps"]) >= self.front_laps and fr["laps"][-self.front_laps:] == list(
                range(self.lap - self.front_laps + 1, self.lap + 1))
            kind = "OBJECT_IN_FRONT" if streak else "FRONT_SEEN"
            if streak:
                fr["status"] = "CONFIRMED"
            who = f"{fr['plate']} 차" if fr["plate"] else "주차 차량"
            msg = (f"[차 앞 물체] {who} 앞에 물체 {len(fr['laps'])}회차 연속 — 확인 필요" if streak
                   else f"[기록] {who} 앞 물체 발견 (다음 회차에도 있으면 알림)")
            out.append({"kind": kind, "track_id": fr["id"], "plate": fr["plate"], "x": fr["x"], "y": fr["y"],
                        "minutes": round((now - fr["first"]) / 60, 1), "message": msg, "gap": None, "grade": None,
                        "image": fr.get("image", ""), "width": fr.get("width")})
        for fr in self.fronts:
            if fr["id"] not in hit and fr["status"] != "CLOSED":
                if fr["status"] == "CONFIRMED":
                    out.append({"kind": "FRONT_CLEARED", "track_id": fr["id"], "plate": fr["plate"], "x": fr["x"],
                                "y": fr["y"], "minutes": round((now - fr["first"]) / 60, 1),
                                "message": "[해소] 차 앞 물체 치워짐", "gap": None, "grade": None, "image": ""})
                fr["status"] = "CLOSED"
        self.fronts = [f for f in self.fronts if f["status"] != "CLOSED"]
        return out

    def _end_lap(self, why):
        now = self._now()
        sightings = aggregate_lap(self.buf, self.group_radius)
        changes = self.tracker.update(self.lap, now, sightings)
        out = []
        for c in changes:
            d = asdict(c)
            t = next((t for t in self.tracker.tracks if t.id == c.track_id), None)
            d["image"] = (t.images[-1] if t and t.images else "") if t else ""
            out.append(d)
        if self.get_parameter("front_alert").value:
            out += self._front_update(now)
        slots = aggregate_lap(self.slot_buf, self.group_radius)
        out.append({"kind": "LAP_SUMMARY", "track_id": 0, "plate": None, "x": 0.0, "y": 0.0, "minutes": 0.0,
                    "gap": None, "grade": None, "image": "",
                    "message": f"[{self.lap}회차] 주차 {len(slots)}대(번호판 {sum(1 for s in slots if s.plate)}) · "
                               f"통로 점유 {len(sightings)} · 차 앞 물체 {sum(1 for c in out if c['kind'] == 'OBJECT_IN_FRONT')}",
                    "slots": [{"x": s.x, "y": s.y, "plate": s.plate} for s in slots]})
        self.pub.publish(String(data=json.dumps({"lap": self.lap, "stamp": now, "changes": out}, ensure_ascii=False)))
        self.get_logger().info(f"[{self.lap}회차 끝: {why}] 관측 {len(self.buf)}개 -> 차 {len(sightings)}대 -> "
                               + (", ".join(c["message"] for c in out) or "변화 없음"))
        new = not os.path.exists(self.csv_path)
        with open(self.csv_path, "a", newline="", encoding="utf-8-sig") as f:
            w = csv.writer(f)
            if new:
                w.writerow(["시각", "회차", "판정", "건번호", "번호판", "x", "y", "분", "남은폭m", "등급", "메시지", "사진"])
            for d in out:
                w.writerow([time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(time.time())), self.lap, d["kind"],
                            d["track_id"], d["plate"] or "", round(d["x"], 2), round(d["y"], 2),
                            round(d["minutes"], 1), "" if d["gap"] is None else round(d["gap"], 2), d["grade"] or "",
                            d["message"], d["image"]])
        self.buf = []; self.slot_buf = []; self.lap += 1
        self._save()
        self._publish_state()

    def _publish_state(self):
        now = self._now()
        tracks = [{"id": t.id, "status": t.status, "plate": t.plate, "x": t.x, "y": t.y,
                   "minutes": round((now - t.first_seen) / 60, 1), "laps": t.laps,
                   "gap_m": t.gap, "grade": self.tracker.grade(t.gap)}
                  for t in self.tracker.open_tracks()]
        fronts = [{"id": f["id"], "status": f["status"], "plate": f["plate"], "x": f["x"], "y": f["y"],
                   "laps": len(f["laps"])} for f in self.fronts]
        self.tracks_pub.publish(String(data=json.dumps({"lap": self.lap, "skip_min": round(self.skip / 60), "tracks": tracks,
                                                        "fronts": fronts}, ensure_ascii=False)))
        arr = MarkerArray(); stamp = self.get_clock().now().to_msg()
        clr = Marker(); clr.action = Marker.DELETEALL; arr.markers.append(clr)
        for t in self.tracker.open_tracks():
            red = t.status == "CONFIRMED"
            gr = self.tracker.grade(t.gap)
            for k, typ in enumerate((Marker.CYLINDER, Marker.TEXT_VIEW_FACING)):
                m = Marker(); m.header.frame_id = self.map_frame; m.header.stamp = stamp
                m.ns = "parking"; m.id = t.id * 2 + k; m.type = typ; m.action = Marker.ADD
                m.pose.position.x, m.pose.position.y = float(t.x), float(t.y)
                m.pose.position.z = 0.4 if typ == Marker.CYLINDER else 1.4
                m.pose.orientation.w = 1.0
                m.scale.x = m.scale.y = 0.8 if typ == Marker.CYLINDER else 0.3
                m.scale.z = 0.8 if typ == Marker.CYLINDER else 0.3
                # 빨강=확정, 주황=기록이지만 통로를 많이 막음, 회색=기록
                m.color.r, m.color.g, m.color.b, m.color.a = ((1.0, 0.1, 0.1, 0.8) if red else
                                                              (1.0, 0.6, 0.0, 0.7) if gr in ("NO_FIRE", "BLOCKED") else
                                                              (0.6, 0.6, 0.6, 0.6))
                if typ == Marker.TEXT_VIEW_FACING:
                    m.color.a = 1.0
                    m.text = (f"{t.plate or '?'} {(now - t.first_seen) / 60:.0f}min {'CONFIRMED' if red else ''}"
                              + (f" gap {t.gap:.1f}m {gr}" if t.gap is not None else ""))
                arr.markers.append(m)
        self.mk_pub.publish(arr)


def main():
    rclpy.init()
    n = LapTrackerNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
