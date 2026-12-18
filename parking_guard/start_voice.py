"""순찰 시작 음성: "십이월 십이일 열 시, 일회 순찰을 시작합니다."

날짜는 그날 날짜, 시각은 회차마다 정해 둔 값(lap_times). 숫자를 "10시"처럼 쓰면 엉뚱하게 읽어서 전부 글자로 씀.
음성 파일은 sounds_dir/start/ 에 조각으로 둠 (m1~m12, d1~d31, t0000~t2330, r1~r9). tools/make_start_voice.py 로 만듦.
그날 문장을 통째로 만든 파일(full_YYYYMMDD_HHMM_N.wav)이 있으면 그것을 먼저 씀 (더 자연스러움).
"""
import datetime
import io
import os
import wave

SINO = ["", "일", "이", "삼", "사", "오", "육", "칠", "팔", "구"]
HOUR = ["열두", "한", "두", "세", "네", "다섯", "여섯", "일곱", "여덟", "아홉", "열", "열한"]
MONTH = {6: "유월", 10: "시월"}


def sino(n):
    """1~99 → 한자어 수 (삼십일)."""
    t, o = divmod(int(n), 10)
    return ("" if t == 0 else ("십" if t == 1 else SINO[t] + "십")) + SINO[o]


def month_text(m): return MONTH.get(m, sino(m) + "월")
def day_text(d): return sino(d) + "일"
def lap_text(n): return f"{sino(n)}회 순찰을 시작합니다"


def time_text(hh, mm):
    s = ("오후 " if hh >= 12 else "") + HOUR[hh % 12] + " 시"
    return s + (f" {sino(mm)} 분" if mm else "")


def lap_time(lap, lap_times, now=None):
    """회차의 (시, 분). lap_times 에 정해 둔 값이 없으면 지금 시각을 30분 단위로 내림."""
    try:
        hh, mm = (int(v) for v in lap_times[lap - 1].split(":")); return hh % 24, mm % 60
    except Exception:
        now = now or datetime.datetime.now(); return now.hour, 30 if now.minute >= 30 else 0


def sentence(lap, lap_times, now=None):
    now = now or datetime.datetime.now(); hh, mm = lap_time(lap, lap_times, now)
    return f"{month_text(now.month)} {day_text(now.day)} {time_text(hh, mm)}, {lap_text(lap)}."


def full_name(lap, lap_times, now=None):
    now = now or datetime.datetime.now(); hh, mm = lap_time(lap, lap_times, now)
    return f"full_{now:%Y%m%d}_{hh:02d}{mm:02d}_{lap}.wav"


def parts(lap, lap_times, now=None):
    now = now or datetime.datetime.now(); hh, mm = lap_time(lap, lap_times, now)
    return [f"m{now.month}", f"d{now.day}", f"t{hh:02d}{mm:02d}", f"r{lap}"]


def build(sounds_dir, lap, lap_times, now=None, gap=0.10):
    """시작 음성 wav(bytes). 만들 수 없으면 None (부르는 쪽이 기본 시작 음성으로)."""
    d = os.path.join(os.path.expanduser(sounds_dir or ""), "start")
    f = os.path.join(d, full_name(lap, lap_times, now))
    if os.path.exists(f):
        return open(f, "rb").read()
    frames, fmt = [], None
    for i, n in enumerate(parts(lap, lap_times, now)):
        p = os.path.join(d, n + ".wav")
        if not os.path.exists(p):
            return None
        with wave.open(p, "rb") as w:
            k = (w.getnchannels(), w.getsampwidth(), w.getframerate())
            if fmt not in (None, k):
                return None
            fmt = k
            if i and i != 1:                                   # 월과 일 사이는 붙여서
                frames.append(b"\x00" * int(gap * k[2]) * k[0] * k[1])
            frames.append(w.readframes(w.getnframes()))
    b = io.BytesIO()
    with wave.open(b, "wb") as w:
        w.setnchannels(fmt[0]); w.setsampwidth(fmt[1]); w.setframerate(fmt[2]); w.writeframes(b"".join(frames))
    return b.getvalue()
