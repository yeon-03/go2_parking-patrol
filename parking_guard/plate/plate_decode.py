"""
plate_decode.py — 번호판 형식에 맞는 답만 고르는 디코딩 (CTC 빔서치 + 번호판 문법)

모델 출력에서 확률이 가장 높은 글자를 그냥 이어 붙이는(greedy) 대신,
아래 문법에 맞는 후보들 중 확률이 가장 높은 것을 고른다.

    [지역명]? 숫자 2~3개  한글 1자(번호판용 41자)  숫자 4개
    예) 12가3456, 123가4567, 경기37바5835

효과: '저'를 '거'로, '배'를 '버'로 읽는 것처럼 번호판에 쓰는 글자끼리 헷갈리는 건 못 막지만,
      번호판에 안 쓰는 글자(천, 찬, 노 대신 로 ...)나 글자 수가 틀리는 실수는 막는다.
"""
import math

import numpy as np

REGIONS = ["서울", "부산", "대구", "인천", "광주", "대전", "울산", "세종", "경기",
           "강원", "충북", "충남", "전북", "전남", "경북", "경남", "제주"]
PLATE_HANGUL = "가거고구나너노누다더도두라러로루마머모무바배버보부사서소수아어오우육자저조주하허호"
DIGITS = "0123456789"
NEG = -1e30


def _next_state(state, ch):
    """문법 상태 전이. 상태는 문자열로 표현. 받을 수 없는 글자면 None"""
    if state == "S":                       # 시작
        if ch in DIGITS:
            return "D1"
        for r in REGIONS:
            if ch == r[0]:
                return "R:" + r            # 지역명 첫 글자를 받음 -> 두 번째 글자 기다림
        return None
    if state.startswith("R:"):            # 지역명 두 번째 글자 (같은 첫 글자를 쓰는 지역이 여러 개)
        first = state[2]
        if any(r[0] == first and r[1] == ch for r in REGIONS):
            return "RD"
        return None
    if state == "RD":                      # 지역명 뒤에는 숫자
        return "D1" if ch in DIGITS else None
    if state in ("D1",):
        return "D2" if ch in DIGITS else None
    if state == "D2":
        if ch in DIGITS:
            return "D3"
        return "H" if ch in PLATE_HANGUL else None
    if state == "D3":
        return "H" if ch in PLATE_HANGUL else None
    if state == "H":
        return "E1" if ch in DIGITS else None
    if state in ("E1", "E2", "E3"):
        return "E" + str(int(state[1]) + 1) if ch in DIGITS else None
    return None                            # E4: 끝. 더 받지 않음


def _lse(a, b):
    if a < b:
        a, b = b, a
    return a if b <= NEG else a + math.log1p(math.exp(b - a))


def constrained_decode(logp, chars, beam=12, topk=8):
    """
    logp : (T, C) log 확률 (0 = blank)
    chars: 인덱스 -> 글자 리스트 (chars[0] 은 blank)
    반환 : (text, conf) — 문법에 맞는 답이 없으면 (None, 0.0)
    """
    allowed = [i for i, c in enumerate(chars) if i > 0 and (c in DIGITS or c in PLATE_HANGUL
                                                             or any(c in r for r in REGIONS))]
    allowed = np.array(allowed)
    # beams: prefix(tuple of idx) -> [p_blank, p_nonblank, state]
    beams = {(): [0.0, NEG, "S"]}
    for t in range(logp.shape[0]):
        row = logp[t]
        cand = allowed[np.argsort(row[allowed])[-topk:]]
        nb = {}

        def add(pref, pb, pnb, st):
            e = nb.get(pref)
            if e is None:
                nb[pref] = [pb, pnb, st]
            else:
                e[0] = _lse(e[0], pb); e[1] = _lse(e[1], pnb)

        for pref, (pb, pnb, st) in beams.items():
            tot = _lse(pb, pnb)
            add(pref, tot + row[0], NEG, st)                     # blank
            if pref:                                             # 같은 글자 반복(합쳐짐)
                add(pref, NEG, pnb + row[pref[-1]], st)
            for k in cand:
                k = int(k)
                ns = _next_state(st, chars[k])
                if ns is None:
                    continue
                if pref and k == pref[-1]:
                    add(pref + (k,), NEG, pb + row[k], ns)       # 반복 글자는 blank 뒤에서만 새 글자
                else:
                    add(pref + (k,), NEG, tot + row[k], ns)
        beams = dict(sorted(nb.items(), key=lambda kv: -_lse(kv[1][0], kv[1][1]))[:beam])
    best, bs = None, NEG
    for pref, (pb, pnb, st) in beams.items():
        s = _lse(pb, pnb)
        if st == "E4" and s > bs:
            best, bs = pref, s
    if best is None:
        return None, 0.0
    text = "".join(chars[k] for k in best)
    return text, float(math.exp(bs / max(1, len(text))))    # 글자당 평균 확률(기하평균)
