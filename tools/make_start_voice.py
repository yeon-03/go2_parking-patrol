#!/usr/bin/env python3
"""순찰 시작 음성 파일 만들기 (인터넷 필요, edge-tts + PyAV).

  python3 tools/make_start_voice.py                 # 조각 파일 전부 (날짜·시각·회차) → 인터넷 없이도 어느 날이든 말할 수 있음
  python3 tools/make_start_voice.py --days 10       # + 오늘부터 10일치 문장을 통째로 (조각을 잇는 것보다 자연스러움)
"""
import argparse, datetime, os, subprocess, sys, wave
from concurrent.futures import ThreadPoolExecutor
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from parking_guard import start_voice as sv

ap = argparse.ArgumentParser(); ap.add_argument("--out", default="~/parking_guard_logs/sounds/start"); ap.add_argument("--days", type=int, default=0)
ap.add_argument("--times", default="10:00,10:30"); ap.add_argument("--voice", default="ko-KR-SunHiNeural"); ap.add_argument("--force", action="store_true"); a = ap.parse_args()
OUT = os.path.expanduser(a.out); os.makedirs(OUT, exist_ok=True); TTS = os.path.expanduser("~/.local/bin/edge-tts")

def make(job):
    name, text = job; wavp = os.path.join(OUT, name + ".wav"); mp3 = os.path.join(OUT, name + ".mp3")
    if os.path.exists(wavp) and not a.force: return name, "있음"
    import av, numpy as np
    for _ in range(3):
        try:
            r = subprocess.run([TTS, "--voice", a.voice, "--rate=+0%", "--text", text, "--write-media", mp3], capture_output=True, timeout=30)
            if r.returncode == 0 and os.path.getsize(mp3) > 500: break
        except Exception: pass
    else: return name, "실패"
    c = av.open(mp3); rs = av.AudioResampler(format="s16", layout="mono", rate=44100); out = []
    for fr in c.decode(audio=0):
        for o in rs.resample(fr): out.append(o.to_ndarray().reshape(-1))
    for o in rs.resample(None): out.append(o.to_ndarray().reshape(-1))
    x = np.concatenate(out).astype(np.int16); nz = np.nonzero(np.abs(x) > 300)[0]; x = x[max(0, nz[0] - 1500): nz[-1] + 2500]
    with wave.open(wavp, "wb") as w: w.setnchannels(1); w.setsampwidth(2); w.setframerate(44100); w.writeframes(x.tobytes())
    os.remove(mp3); return name, "만듦"

jobs = [(f"m{m}", sv.month_text(m)) for m in range(1, 13)] + [(f"d{d}", sv.day_text(d)) for d in range(1, 32)]
jobs += [(f"t{h:02d}{m:02d}", sv.time_text(h, m) + ",") for h in range(24) for m in (0, 30)] + [(f"r{n}", sv.lap_text(n) + ".") for n in range(1, 10)]
lt = a.times.split(",")
for k in range(a.days):
    day = datetime.datetime.now() + datetime.timedelta(days=k)
    for lap in range(1, len(lt) + 1): jobs.append((sv.full_name(lap, lt, day)[:-4], sv.sentence(lap, lt, day)))
with ThreadPoolExecutor(6) as ex: res = list(ex.map(make, jobs))
print({k: sum(1 for _, v in res if v == k) for k in ("만듦", "있음", "실패")}, [n for n, v in res if v == "실패"][:10])
