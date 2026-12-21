#!/usr/bin/env python3

import sys, json, glob, os, collections
H = os.path.expanduser("~/map_sim/nav/logs/"); rows = []
for f in sorted(glob.glob(H + f"scn_b{sys.argv[1]}_*/score.json"), key=lambda p: int(p.split("_")[-1].split("/")[0])):
    r = json.load(open(f)); rows.append(r)
if not rows: print("결과 없음"); sys.exit()
tot = sum(int(r["칸 맞음"].split("/")[1]) for r in rows); ok = sum(int(r["칸 맞음"].split("/")[0]) for r in rows)
full = sum(1 for r in rows if r["안 간 칸"] == 0 and not r["틀린 칸"]); col = sum(1 for r in rows if r["충돌 의심"])
mx = [r["위치 오차 cm 평균/95%/최대"][2] for r in rows if r["위치 오차 cm 평균/95%/최대"]]; t = [r["한 바퀴 초"] for r in rows if r["한 바퀴 초"]]
print(f"상황 {len(rows)}개 | 완벽(12칸 다 맞음) {full} | 칸 판정 {ok}/{tot + sum(r['안 간 칸'] for r in rows)} | 충돌 의심 {col} | 위치 최대오차 중앙값 {sorted(mx)[len(mx)//2] if mx else '-'} cm, 최악 {max(mx) if mx else '-'} | 한 바퀴 중앙값 {sorted(t)[len(t)//2] if t else '-'} 초")
c = collections.Counter(x.split(":")[1].split("(")[0] + "←기대 " + x.split("기대 ")[1].rstrip(")") for r in rows for x in r["틀린 칸"]); print("틀린 유형:", dict(c))
for r in rows:
    if r["틀린 칸"] or r["안 간 칸"] or r["충돌 의심"]: print(" ", r["seed"], r["칸 맞음"], "안간", r["안 간 칸"], r["틀린 칸"], "최소거리", r["장애물과 최소 거리 cm(대략)"], "오차", r["위치 오차 cm 평균/95%/최대"])
