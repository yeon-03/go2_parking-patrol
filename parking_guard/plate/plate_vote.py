"""
plate_vote.py — 여러 장 읽은 결과를 합쳐서 번호 하나로 정하기

vote_whole(reads)  : 번호 전체가 같은 것끼리 투표 (확신도 합)
vote_chars(reads)  : 글자 자리별 투표. 10장이 매번 다른 한 글자씩 틀려도 최종 결과는 맞힐 수 있음
                     - 먼저 '모양'(지역명 유무, 앞 숫자 2/3자리)으로 다수결 -> 같은 모양끼리 자리별 투표
reads: [(text, conf), ...]  형식에 맞는 것만 넣을 것

반환: (번호, 지지율)  지지율 = 최종 번호와 완전히 같은 읽기의 비율 (0~1). 읽기가 없으면 ("", 0)
"""
import collections
import re

_PAT = re.compile(r"^(서울|부산|대구|인천|광주|대전|울산|세종|경기|강원|충북|충남|전북|전남|경북|경남|제주)?(\d{2,3})(.)(\d{4})$")


def _parts(t):
    m = _PAT.match(t)
    return None if not m else (m.group(1) or "", m.group(2), m.group(3), m.group(4))


def vote_whole(reads):
    if not reads:
        return "", 0.0
    s = collections.defaultdict(float)
    for t, c in reads:
        s[t] += max(c, 1e-3)
    best = max(s, key=s.get)
    return best, sum(1 for t, _ in reads if t == best) / len(reads)


def vote_chars(reads):
    reads = [(t, c, _parts(t)) for t, c in reads if _parts(t)]
    if not reads:
        return "", 0.0
    shape = collections.Counter((bool(p[0]), len(p[1])) for _, _, p in reads).most_common(1)[0][0]
    same = [(t, max(c, 1e-3)) for t, c, p in reads if (bool(p[0]), len(p[1])) == shape]
    L = len(same[0][0]) if not shape[0] else None
    # 지역명이 있으면 지역명은 통째로 투표, 나머지는 자리별
    if shape[0]:
        reg = collections.defaultdict(float)
        for t, c in same:
            reg[t[:2]] += c
        head = max(reg, key=reg.get); body = [(t[2:], c) for t, c in same]
    else:
        head = ""; body = same
    n = len(body[0][0])
    out = []
    for i in range(n):
        s = collections.defaultdict(float)
        for t, c in body:
            s[t[i]] += c
        out.append(max(s, key=s.get))
    final = head + "".join(out)
    return final, sum(1 for t, _ in same if t == final) / len(reads)
