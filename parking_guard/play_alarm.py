#!/usr/bin/env python3
"""
play_alarm — 경고음 한 번 재생 (스피커 테스트) / wav 파일로 저장

  ros2 run parking_guard play_alarm                     # 로봇 스피커로 '멍멍' 5초 (go2_ros2_sdk 가 켜져 있어야 함)
  ros2 run parking_guard play_alarm --kind siren --seconds 3
  ros2 run parking_guard play_alarm --file ~/bark.wav    # 가진 wav 파일 재생
  ros2 run parking_guard play_alarm --save alarm.wav     # 로봇 없이 파일로만 저장 (노트북에서 들어보기)
"""
import argparse
import sys
import time

from .audio import API_STOP, AUDIO_TOPIC, build_audio_requests, synth_alarm, to_wav, wav_duration


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--kind", default="bark", choices=["bark", "siren"])
    ap.add_argument("--seconds", type=float, default=5.0)
    ap.add_argument("--sr", type=int, default=44100)
    ap.add_argument("--volume", type=float, default=0.9)
    ap.add_argument("--file"); ap.add_argument("--save")
    ap.add_argument("--chunk_interval", type=float, default=0.15)
    a, ros_args = ap.parse_known_args()
    wav = open(a.file, "rb").read() if a.file else to_wav(synth_alarm(a.kind, a.seconds, a.sr, a.volume), a.sr)
    if a.save:
        open(a.save, "wb").write(wav); print(f"저장: {a.save} ({wav_duration(wav):.1f}초)"); return

    import rclpy
    from go2_interfaces.msg import WebRtcReq
    rclpy.init(args=[sys.argv[0]] + ros_args)
    node = rclpy.create_node("play_alarm")
    pub = node.create_publisher(WebRtcReq, "/webrtc_req", 10)
    time.sleep(1.0)                                   # 구독자(go2_driver) 연결 기다림
    dur = wav_duration(wav); reqs = build_audio_requests(wav)
    print(f"전송: 조각 {len(reqs) - 1}개, {dur:.1f}초")

    def send(api, p):
        r = WebRtcReq(); r.api_id = api; r.priority = 0; r.parameter = p; r.topic = AUDIO_TOPIC
        pub.publish(r)
    for i, (api, p) in enumerate(reqs):
        send(api, p); time.sleep(0.1 if i == 0 else a.chunk_interval)
    time.sleep(dur + 1.0)
    send(API_STOP, "")
    time.sleep(0.3)
    print("끝"); node.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    main()
