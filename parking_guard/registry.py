"""
registry.py — 등록 차량 목록과 판정 (ROS 의존 없음)

정기주차 주차장 기준: 등록된 번호판은 통과, 아니면 알림.
번호판을 한 글자 잘못 읽어 등록 차를 '미등록'으로 울리는 일을 막으려고 세 단계로 나눔

  registered    목록에 그대로 있음                      → 통과 (소리 없음)
  check         목록의 번호와 한 글자만 다름             → 확인 필요 (화면에만, 소리 없음)
  unregistered  목록과 두 글자 이상 다름                 → 미등록 알림 + 소리 (같은 차는 하루 한 번)
  (못 읽은 차는 여기 오지 않음 — 판독 불가/가림으로 따로 처리)
"""
import json
import os
import re
import time


def norm(plate):
    """공백·하이픈 빼기"""
    return re.sub(r"[\s\-]", "", plate or "")


def edit_distance(a, b):
    a, b = norm(a), norm(b)
    prev = list(range(len(b) + 1))
    for i, ca in enumerate(a, 1):
        cur = [i]
        for j, cb in enumerate(b, 1):
            cur.append(min(prev[j] + 1, cur[j - 1] + 1, prev[j - 1] + (ca != cb)))
        prev = cur
    return prev[-1]


PLATE_RE = re.compile(r"^\d{2,3}[가-힣]\d{4}$")


def valid_format(plate):
    return bool(PLATE_RE.match(norm(plate)))


class Registry:
    def __init__(self, path=None):
        self.path = path
        self.plates = []
        self.alerted = {}          # 번호판 -> 마지막 미등록 알림 시각
        if path and os.path.exists(path):
            try:
                self.plates = [norm(p) for p in json.load(open(path, encoding="utf-8")).get("plates", [])]
            except Exception:
                self.plates = []

    def save(self):
        if not self.path:
            return
        os.makedirs(os.path.dirname(self.path) or ".", exist_ok=True)
        tmp = self.path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump({"plates": self.plates}, f, ensure_ascii=False)
        os.replace(tmp, self.path)

    def add(self, plate):
        p = norm(plate)
        if not valid_format(p):
            return False, "번호판 형식이 아님 (예: 12가3456, 123가4567)"
        if p not in self.plates:
            self.plates.append(p); self.save()
        return True, ""

    def remove(self, plate):
        p = norm(plate)
        if p in self.plates:
            self.plates.remove(p); self.save()

    def clear(self):
        self.plates = []; self.alerted = {}; self.save()

    @property
    def enabled(self):
        return bool(self.plates)

    def classify(self, plate):
        """(상태, 가장 가까운 등록 번호)  상태: registered | check | unregistered"""
        p = norm(plate)
        if p in self.plates:
            return "registered", p
        best = min(self.plates, key=lambda q: edit_distance(p, q), default=None)
        if best is not None and edit_distance(p, best) == 1:
            return "check", best
        return "unregistered", best

    def should_alert(self, plate, now=None, every=24 * 3600):
        """같은 미등록 차는 하루 한 번만 소리"""
        now = time.time() if now is None else now
        p = norm(plate)
        if now - self.alerted.get(p, -1e12) < every:
            return False
        self.alerted[p] = now
        return True
