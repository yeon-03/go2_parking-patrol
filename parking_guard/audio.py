"""
audio.py — 경고음 만들기 + Go2 스피커로 보낼 요청 만들기 (ROS 의존 없음)

Go2 스피커 재생 (go2_ros2_sdk 의 tts_node 와 같은 방식, /webrtc_req 토픽, rt/api/audiohub/request):
  4001 시작 -> 4003 으로 WAV(base64)를 16KB 씩 나눠 보냄 -> 재생 시간만큼 기다림 -> 4002 종료

경고음은 저작권 문제가 없게 코드로 합성한다 (짖는 소리 흉내 / 사이렌).
실제 개 짖는 소리 파일(무료 라이선스)이 있으면 alarm_node 의 sound_file 파라미터로 바꿀 수 있다.
"""
import base64
import io
import json
import math
import wave

import numpy as np

API_START, API_STOP, API_BLOCK = 4001, 4002, 4003
AUDIO_TOPIC = "rt/api/audiohub/request"


def _env(n, attack, decay, sr):
    a = max(1, int(attack * sr))
    e = np.ones(n)
    e[:a] = np.linspace(0, 1, a)
    e[a:] = np.exp(-np.arange(n - a) / (decay * sr))
    return e


def synth_bark(sr=44100, seed=0):
    """'멍' 한 번 (~0.28초): 음높이가 빠르게 내려가는 배음 + 거친 잡음"""
    rng = np.random.default_rng(seed)
    n = int(0.28 * sr)
    t = np.arange(n) / sr
    f0 = 520 * np.exp(-t * 4.0) + 260
    ph = 2 * np.pi * np.cumsum(f0) / sr
    tone = sum((0.9 ** k) * np.sin(k * ph) for k in range(1, 7))
    noise = rng.standard_normal(n)
    noise = np.convolve(noise, np.ones(8) / 8, mode="same")       # 거친 저역 잡음
    x = (0.75 * tone / 3 + 0.35 * noise) * _env(n, 0.012, 0.07, sr)
    return x / (np.abs(x).max() + 1e-9)


def synth_alarm(kind="bark", seconds=5.0, sr=44100, volume=0.9):
    """
    kind="bark"  : '멍멍! ... 멍멍!' 패턴을 seconds 동안
    kind="siren" : 높낮이가 오르내리는 사이렌
    반환: int16 numpy 배열
    """
    n = int(seconds * sr)
    out = np.zeros(n)
    if kind == "siren":
        t = np.arange(n) / sr
        f = 750 + 350 * np.sin(2 * np.pi * 0.9 * t)
        out = np.sin(2 * np.pi * np.cumsum(f) / sr) * 0.8
    else:
        pattern = [0.0, 0.33, 1.05, 1.38]          # 멍멍 (쉼) 멍멍 , 1.8초 주기
        period, k = 1.8, 0
        start = 0.0
        while start < seconds:
            for off in pattern:
                i = int((start + off) * sr)
                b = synth_bark(sr, seed=k); k += 1
                j = min(n, i + len(b))
                if i < n:
                    out[i:j] += b[: j - i]
            start += period
        out = np.tanh(out * 1.2)
    fade = int(0.02 * sr)
    out[:fade] *= np.linspace(0, 1, fade); out[-fade:] *= np.linspace(1, 0, fade)
    return (np.clip(out * volume, -1, 1) * 32767).astype(np.int16)


# 이벤트별 짧은 소리 (음 높이 Hz, 길이 s, 쉼 s) — wav 파일이 없을 때 기본값
TONES = {
    "beep":   [(1200, 0.12, 0.08), (1200, 0.12, 0.0)],                       # 다가오는 차: 삑삑
    "beep2":  [(900, 0.15, 0.08), (1300, 0.25, 0.0)],                        # 번호판 가림: 낮-높
    "warn":   [(600, 0.3, 0.1), (600, 0.3, 0.1), (600, 0.3, 0.0)],           # 경로 막힘·연결 끊김
    "chime":  [(880, 0.15, 0.03), (1320, 0.3, 0.0)],                         # 판독 성공·시작
    "done":   [(660, 0.15, 0.03), (880, 0.15, 0.03), (1320, 0.35, 0.0)],     # 한 바퀴 끝
    "unreg":  [(700, 0.2, 0.05), (1000, 0.2, 0.05), (700, 0.2, 0.05), (1000, 0.3, 0.0)],  # 미등록 차량: 높낮이 반복
}


def synth_tones(name, sr=44100, volume=0.7):
    seq = TONES[name]
    parts = []
    for f, d, rest in seq:
        t = np.arange(int(d * sr)) / sr
        x = np.sin(2 * np.pi * f * t) * _env(len(t), 0.01, d / 3, sr)
        parts += [x, np.zeros(int(rest * sr))]
    x = np.concatenate(parts)
    return (np.clip(x * volume, -1, 1) * 32767).astype(np.int16)


def to_wav(samples, sr=44100):
    buf = io.BytesIO()
    with wave.open(buf, "wb") as w:
        w.setnchannels(1); w.setsampwidth(2); w.setframerate(sr)
        w.writeframes(np.asarray(samples, dtype=np.int16).tobytes())
    return buf.getvalue()


def wav_duration(wav_bytes):
    with wave.open(io.BytesIO(wav_bytes), "rb") as w:
        return w.getnframes() / float(w.getframerate())


def build_audio_requests(wav_bytes, chunk_size=16 * 1024):
    """
    스피커 재생에 필요한 요청 목록 [(api_id, parameter_str), ...]
    시작(4001) -> 블록들(4003) 만. 종료(4002)는 재생 시간만큼 기다린 뒤 따로 보냄
    """
    b64 = base64.b64encode(wav_bytes)
    chunks = [b64[i:i + chunk_size] for i in range(0, len(b64), chunk_size)]
    reqs = [(API_START, "")]
    for k, c in enumerate(chunks, 1):
        reqs.append((API_BLOCK, json.dumps({"current_block_index": k, "total_block_number": len(chunks),
                                            "block_content": c.decode()})))
    return reqs
