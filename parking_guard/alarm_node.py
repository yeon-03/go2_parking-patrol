#!/usr/bin/env python3
"""
alarm_node (event_manager) — 판정 결과를 받아 경고음 재생 + 대시보드 이벤트 발행

입력   /parking/changes (JSON, lap_tracker 출력)
       /parking/test_alarm (std_msgs/Empty)   스피커 테스트용
출력   /webrtc_req (go2_interfaces/WebRtcReq)  Go2 스피커 재생 (go2_ros2_sdk 가 로봇으로 전달)
       /patrol/event (JSON)                  회사 대시보드와 같은 토픽. event:
                                              ILLEGAL_PARKING(확정) / ILLEGAL_PARKING_STILL(재알림) / PARKING_RESOLVED(해소)
       /parking/evidence_image/compressed    이벤트 증거 사진 (jpeg). image 경로는 이 노트북 안 파일이라
                                              대시보드가 다른 PC 면 못 여니, 이 토픽으로도 같이 보냄
                                              header.frame_id = "track_<건번호>" 로 이벤트와 짝지음
       ~/parking_guard_logs/alerts.csv

경고음: 기본은 코드로 합성한 '멍멍' 소리 5초 (audio.py). sound_file 에 wav 경로를 주면 그 파일을 재생.
재생은 별도 스레드라 노드가 멈추지 않음. cooldown_sec 안에 또 오면 소리는 건너뛰고 이벤트만 보냄.

이벤트별 소리 (순찰 중)
  /parking/sound (String) 이벤트 이름 또는 소리 이름 → sound_map 으로 소리 고름 → 줄 세워 하나씩 재생
  소리 이름: bark(불법주차 확정) beep(다가오는 차) beep2(번호판 가림) warn(경로 막힘·끊김) chime(시작) done(한 바퀴)
             unreg(미등록 차량)
  sounds_dir/<소리 이름>.wav 가 있으면 그 파일, 없으면 합성음
  local_speaker: true 면 노트북 스피커로도 같이 재생 (aplay/paplay/ffplay 중 있는 것) — 로봇 스피커가 안 될 때 대비
  /parking/notice 의 PLATE_BLOCKED·PATH_BLOCKED·OBJECT_IN_FRONT 등은 /patrol/event 로도 전달 (회사 대시보드)
"""
import csv
import json
import os
import queue
import shutil
import subprocess
import tempfile
import threading
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Empty, String
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from .audio import AUDIO_TOPIC, API_STOP, TONES, build_audio_requests, synth_alarm, synth_tones, to_wav, wav_duration

EVENT_NAME = {"CONFIRM": "ILLEGAL_PARKING", "STILL": "ILLEGAL_PARKING_STILL", "RESOLVED": "PARKING_RESOLVED",
              "OBJECT_IN_FRONT": "OBJECT_IN_FRONT", "FRONT_CLEARED": "OBJECT_IN_FRONT_CLEARED", "LAP_SUMMARY": "LAP_SUMMARY"}
SOUND_MAP = {"CONFIRM": "bark", "STILL": "bark", "OBJECT_IN_FRONT": "beep2", "APPROACHING_VEHICLE": "beep",
             "PLATE_BLOCKED": "beep2", "PATH_BLOCKED": "warn", "AVOID_LEFT": "warn", "AVOID_RIGHT": "warn",      # 장애물을 피해 가기 시작할 때 경고음 (2026-12-12)
             "LINK_LOST": "warn", "SOFTWARE_ERROR": "warn", "START_REFUSED": "warn",
             "LAP_START": "chime", "LAP_DONE": "done", "UNREGISTERED": "unreg", "SLOT_EMPTY": "empty"}
# 음성 안내 (voice: true 일 때 노트북 스피커로, spd-say 사용). sounds_dir 에 <소리 이름>.wav 가 있으면 그 파일이 우선
VOICE = {"chime": "순찰을 시작합니다", "done": "순찰을 종료합니다", "unreg": "미등록된 차량입니다", "reg": "등록된 차량입니다",
         "unread": "번호판을 확인하지 못했습니다", "empty": "비어 있는 자리입니다",
         "lap": "일회 순찰을 마쳤습니다",                                    # 2026-12-18: 1회가 끝났을 때 (전에는 "순찰을 종료합니다" 가 1회 끝에도 나옴)
         "obst1": "장애물을 확인했습니다",                                   # 2026-12-18 사용자: 처음 본 통로 장애물 (1회차에도 말함)
         "obst": "이전 순찰의 장애물을 다시 확인했습니다. 경비실에 알림을 전송합니다"}      # 2026-12-18: 앞 바퀴에 피해 간 장애물이 같은 자리에 또 있을 때
_KO = ["", "일", "이", "삼", "사", "오", "육", "칠", "팔", "구", "십", "십일", "십이"]      # "3번"이라고 쓰면 "세 번"으로 읽음 → 글자로
VOICE.update({f"empty{k}": f"{_KO[k]}번, 빈자리입니다" for k in range(1, 13)})
VOICE.update({f"reg{k}": f"{_KO[k]}번, 등록된 차량입니다" for k in range(1, 13)})
VOICE.update({f"unreg{k}": f"{_KO[k]}번, 미등록된 차량입니다" for k in range(1, 13)})      # 2026-12-18 사용자: 미등록도 칸 번호를 같이 말함
VOICE.update({f"empty{k}_{k + 1}": f"{_KO[k]}번, {_KO[k + 1]}번, 빈자리입니다" for k in range(1, 12) if k != 6})      # 옆 칸까지 같이 비었을 때
FORWARD = {"UNREGISTERED", "PLATE_CHECK", "SOFTWARE_ERROR", "PLATE_BLOCKED", "PATH_BLOCKED", "PLATE_UNREADABLE", "PLATE_TIMEOUT", "LINK_LOST", "LAP_START", "LAP_DONE"}


class AlarmNode(Node):
    def __init__(self):
        super().__init__("parking_alarm")
        P = self.declare_parameter
        P("alert_kinds", ["CONFIRM", "STILL"]); P("event_kinds", ["CONFIRM", "STILL", "RESOLVED"])
        P("sound_file", ""); P("sound_kind", "bark"); P("seconds", 5.0); P("sample_rate", 44100)
        P("volume", 0.9); P("chunk_size", 16384); P("chunk_interval", 0.15); P("voice_gap", 1.0); P("cooldown_sec", 20.0)
        P("event_topic", "/patrol/event"); P("log_dir", os.path.expanduser("~/parking_guard_logs"))
        P("sounds_dir", ""); P("sound_map", ""); P("local_speaker", False); P("voice", False); P("robot_speaker_link", False); P("voice_lines", ""); P("voice_rate", -15); P("event_cooldown_sec", 3.0)
        P("lap_times", ["10:00", "10:30"])      # 회차별로 말할 시각 (1회, 2회, ...). 날짜는 그날 날짜. 없는 회차는 지금 시각을 30분 단위로
        g = lambda n: self.get_parameter(n).value
        self.alert_kinds = set(g("alert_kinds")); self.event_kinds = set(g("event_kinds"))
        self.chunk_size = int(g("chunk_size")); self.chunk_interval = float(g("chunk_interval"))
        self.cooldown = float(g("cooldown_sec")); self._last = 0.0; self._playing = threading.Lock()
        os.makedirs(g("log_dir"), exist_ok=True)
        self.csv_path = os.path.join(g("log_dir"), "alerts.csv")

        if g("sound_file"):
            self.wav = open(os.path.expanduser(g("sound_file")), "rb").read()
        else:
            sr = int(g("sample_rate"))
            self.wav = to_wav(synth_alarm(g("sound_kind"), float(g("seconds")), sr, float(g("volume"))), sr)
        self.duration = wav_duration(self.wav)
        self.sound_map = dict(SOUND_MAP)
        if g("sound_map"):
            self.sound_map.update(json.loads(g("sound_map")))
        self.sounds = {"bark": self.wav}
        sd = os.path.expanduser(g("sounds_dir") or "")
        for name in list(TONES) + ["bark"]:
            f = os.path.join(sd, name + ".wav") if sd else ""
            if f and os.path.exists(f):
                self.sounds[name] = open(f, "rb").read()
            elif name != "bark":
                self.sounds[name] = to_wav(synth_tones(name), 44100)
        self.file_sounds = {n for n in list(TONES) + list(VOICE) if sd and os.path.exists(os.path.join(sd, n + ".wav"))}
        for n in VOICE:
            f = os.path.join(sd, n + ".wav") if sd else ""
            self.sounds.setdefault(n, open(f, "rb").read() if f and os.path.exists(f) else to_wav(synth_tones("chime"), 44100))
        self.sounds.setdefault("lap", self.sounds["done"])                 # 여러 바퀴 도는 중간의 '한 바퀴 끝' (음성 없음)
        self.voice = dict(VOICE) if bool(g("voice")) and shutil.which("spd-say") else {}
        if g("voice_lines"):
            self.voice.update(json.loads(g("voice_lines"))) if self.voice else None
        self.local = bool(g("local_speaker")); self.player = next(
            (p for p in ("paplay", "aplay", "ffplay") if shutil.which(p)), None) if self.local else None
        self.ev_cool = float(g("event_cooldown_sec")); self._last_sound = {}
        # go2_link 로 로봇 스피커 재생 (go2_interfaces 없이): /go2/audio_req (String JSON) 로 보냄
        self.link_speaker = bool(g("robot_speaker_link"))
        self.aud_pub = self.create_publisher(String, "/go2/audio_req", QoSProfile(depth=300, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)) if self.link_speaker else None
        self.q = queue.Queue(maxsize=8)
        threading.Thread(target=self._queue_worker, daemon=True).start()

        try:
            from go2_interfaces.msg import WebRtcReq
            self.WebRtcReq = WebRtcReq
            self.rtc_pub = self.create_publisher(WebRtcReq, "/webrtc_req", 10)
        except ImportError:
            self.WebRtcReq = None
            self.get_logger().warn("go2_interfaces 가 없어 로봇 스피커 재생 불가 (로그/이벤트만). "
                                   "go2_ros2_sdk 워크스페이스를 source 했는지 확인")
        self.ev_pub = self.create_publisher(String, g("event_topic"), 10)
        self.img_pub = self.create_publisher(CompressedImage, "/parking/evidence_image/compressed", 10)
        self.create_subscription(String, "/parking/changes", self._on_changes, 10)
        self.create_subscription(Empty, "/parking/test_alarm", lambda m: self.play(force=True), 10)
        self.create_subscription(String, "/parking/sound", self._on_sound, 10)
        self.create_subscription(String, "/parking/notice", self._on_notice, 20)
        self.get_logger().info(f"parking_alarm 시작 (경고음 {self.duration:.1f}초, 알림 대상 {sorted(self.alert_kinds)})")

    def _on_changes(self, m):
        try:
            d = json.loads(m.data)
        except Exception:
            return
        alert = False
        for c in d.get("changes", []):
            k = c.get("kind")
            if k in self.event_kinds:
                ev = {"event": EVENT_NAME.get(k, k), "plate": c.get("plate"), "minutes": round(c.get("minutes", 0), 1),
                      "x": round(c.get("x", 0), 2), "y": round(c.get("y", 0), 2), "message": c.get("message"),
                      "image": c.get("image", ""), "lap": d.get("lap"), "track_id": c.get("track_id"),
                      "gap_m": c.get("gap"), "grade": c.get("grade")}
                self.ev_pub.publish(String(data=json.dumps(ev, ensure_ascii=False)))
                self._send_image(ev)
                self._log(ev)
                self.get_logger().info(f"이벤트: {c.get('message')}")
            alert |= k in self.alert_kinds
            if k in ("OBJECT_IN_FRONT",):
                self.say(k)
        if alert:
            self.play()

    # ---------- 이벤트별 짧은 소리 ----------
    def _on_sound(self, m):
        self.say(m.data.strip())

    def say(self, key):
        name = self.sound_map.get(key, key)
        if name.startswith("start") and name[5:].isdigit():            # "start2" = 2회 순찰 시작: 날짜·시각을 넣은 문장
            try:
                from .start_voice import build, sentence
                lt = list(self.get_parameter("lap_times").value or []); wav = build(self.get_parameter("sounds_dir").value, int(name[5:]), lt)
                if wav:
                    self.sounds[name] = wav; self.file_sounds.add(name); self.get_logger().info("시작 음성: " + sentence(int(name[5:]), lt))
            except Exception as e:
                self.get_logger().warn(f"시작 음성 만들기 실패 → 기본 음성으로: {e!r}")
            if name not in self.sounds:
                name = "chime"
        if name.startswith("reg") and name[3:].isdigit() and name not in self.file_sounds:
            name = "reg"
        if name.startswith("unreg") and name[5:].isdigit() and name not in self.file_sounds:
            name = "unreg"                       # 칸 번호 음성 파일이 없으면 번호 없이 말함
        if name not in self.sounds:
            return
        now = time.time()
        if now - self._last_sound.get(name, 0) < self.ev_cool:
            return                                             # 같은 소리 연달아 오면 한 번만
        self._last_sound[name] = now
        try:
            self.q.put_nowait(name)
        except queue.Full:
            pass

    def _queue_worker(self):
        while True:
            name = self.q.get()
            if name == "bark":
                self.play(force=True); continue
            if name in self.voice and name not in self.file_sounds:
                try:
                    subprocess.run(["spd-say", "-o", "espeak-ng", "-l", "ko", "-r", str(int(self.get_parameter("voice_rate").value)), "-w", self.voice[name]], timeout=15)
                    continue
                except Exception as e:
                    self.get_logger().warn(f"음성 안내 실패 → 신호음으로: {e!r}")
            wav = self.sounds[name]
            if self.WebRtcReq is not None or self.link_speaker:
                with self._playing:
                    for i, (api, p) in enumerate(build_audio_requests(wav, self.chunk_size)):
                        self._send(api, p); time.sleep(0.1 if i == 0 else self.chunk_interval)
                    # 2026-12-18 실물: "일번, 미등록…" 바로 뒤에 "이번, 빈자리…" 가 붙으면 말이 꼬이거나 빨라짐 → 한 문장이 끝난 뒤 voice_gap 초 쉬고 다음 문장
                    gap = max(0.0, float(self.get_parameter("voice_gap").value))
                    time.sleep(wav_duration(wav) + 0.3 + gap * 0.6); self._send(API_STOP, ""); time.sleep(gap * 0.4)
            self._local_play(wav)

    def _local_play(self, wav):
        if not self.player:
            return
        with tempfile.NamedTemporaryFile(suffix=".wav", delete=False) as f:
            f.write(wav)
        args = [self.player, f.name] if self.player != "ffplay" else ["ffplay", "-nodisp", "-autoexit", "-loglevel", "quiet", f.name]
        subprocess.Popen(args)

    def _on_notice(self, m):
        try:
            e = json.loads(m.data)
        except Exception:
            return
        if e.get("event") in FORWARD:
            self.ev_pub.publish(String(data=json.dumps(e, ensure_ascii=False)))
            if e["event"] in ("PLATE_BLOCKED", "PATH_BLOCKED"):
                self._log({"event": e["event"], "plate": e.get("plate"), "minutes": 0, "x": e.get("x", ""),
                           "y": e.get("y", ""), "gap_m": None, "grade": None, "message": e["event"], "image": ""})

    def _send_image(self, ev):
        path = ev.get("image") or ""
        if not path or not os.path.exists(path):
            return
        m = CompressedImage(); m.format = "jpeg"
        m.header.stamp = self.get_clock().now().to_msg(); m.header.frame_id = f"track_{ev.get('track_id')}"
        with open(path, "rb") as f:
            m.data = f.read()
        self.img_pub.publish(m)

    def _log(self, ev):
        new = not os.path.exists(self.csv_path)
        with open(self.csv_path, "a", newline="", encoding="utf-8-sig") as f:
            w = csv.writer(f)
            if new:
                w.writerow(["시각", "이벤트", "번호판", "분", "x", "y", "남은폭m", "등급", "메시지", "사진"])
            w.writerow([time.strftime("%Y-%m-%d %H:%M:%S"), ev["event"], ev["plate"] or "", ev["minutes"],
                        ev["x"], ev["y"], "" if ev["gap_m"] is None else round(ev["gap_m"], 2), ev["grade"] or "",
                        ev["message"], ev["image"]])

    def play(self, force=False):
        now = time.time()
        if not force and now - self._last < self.cooldown:
            self.get_logger().info("경고음 쿨다운 중 -> 소리 생략")
            return
        if self._playing.locked():
            self.get_logger().info("이미 재생 중 -> 생략")
            return
        self._last = now
        threading.Thread(target=self._play_worker, daemon=True).start()

    def _send(self, api_id, param):
        if self.WebRtcReq is None:
            if self.aud_pub is not None:
                self.aud_pub.publish(String(data=json.dumps({"api": int(api_id), "param": param})))
            return
        r = self.WebRtcReq(); r.api_id = api_id; r.priority = 0; r.parameter = param; r.topic = AUDIO_TOPIC
        self.rtc_pub.publish(r)

    def _play_worker(self):
        with self._playing:
            if self.WebRtcReq is None:
                self.get_logger().info(f"[소리 대신 로그] 경고음 {self.duration:.1f}초"); self._local_play(self.wav); return
            reqs = build_audio_requests(self.wav, self.chunk_size)
            self.get_logger().info(f"경고음 전송: 조각 {len(reqs) - 1}개, {self.duration:.1f}초")
            for i, (api, p) in enumerate(reqs):
                self._send(api, p)
                time.sleep(0.1 if i == 0 else self.chunk_interval)
            time.sleep(self.duration + 1.0)
            self._send(API_STOP, "")
            self.get_logger().info("경고음 재생 끝")
        self._local_play(self.wav)


def main():
    rclpy.init()
    n = AlarmNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
