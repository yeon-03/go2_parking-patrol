#!/usr/bin/env python3

import os
import sys, json, math, socket, struct, re, numpy as np
H = os.path.expanduser("~") + "/map_sim/nav/"; Z = json.load(open(H + "zones_v2.json")); R = np.array(Z["site_to_map"]["R"]); t = np.array(Z["site_to_map"]["t"]); C = np.array(Z["site_to_map"]["site_center"])
tm = lambda q: (np.asarray(q, float) - C) @ R.T + t; ts = lambda p: (np.asarray(p, float) - t) @ R + C
AY = math.atan2(R[1, 0], R[0, 0])
def slots():
    out = []
    for s in Z["slots"]:
        c = ts(s["corners"]); lo = s["id"].startswith("아래")
        out.append(dict(id=s["id"], x0=c[:, 0].min(), x1=c[:, 0].max(), line=(c[:, 1].max() if lo else c[:, 1].min()), sgn=(-1 if lo else 1),
                        stop=((c[:, 0].min() + c[:, 0].max()) / 2, 0.0 if lo else 1.8)))
    return out
def make(seed):
    rng = np.random.default_rng(seed); boxes = []; info = []
    for s in slots():
        u = rng.random()
        if u < 0.25: info.append((s["id"], "빈칸")); continue
        L, W, Hh = rng.uniform(4.2, 4.9), rng.uniform(1.75, 1.95), rng.uniform(1.4, 1.9)
        out_ = rng.uniform(0.3, 0.9) if rng.random() < 0.15 else rng.uniform(-0.5, 0.0)
        yawj = math.radians(rng.normal(0, 4) if rng.random() < 0.8 else rng.uniform(-12, 12))
        cx = (s["x0"] + s["x1"]) / 2 + rng.uniform(-0.25, 0.25); cy = s["line"] - s["sgn"] * out_ + s["sgn"] * L / 2
        boxes.append(dict(kind="car", cx=cx, cy=cy, L=L, W=W, H=Hh, yaw=math.pi / 2 + yawj)); info.append((s["id"], f"차 튀어나옴 {out_:+.2f} m, 비뚤 {math.degrees(yawj):+.0f}°"))
    exp = {s["id"]: "확인" for s in slots()}
    for k in range(rng.integers(0, 3)):
        kind = "bike" if rng.random() < 0.6 else "cart"; L, W, Hh = (1.8, 0.6, 1.0) if kind == "bike" else (0.9, 0.6, 1.0)
        lo = rng.random() < 0.5; s = rng.choice([q for q in slots() if q["id"].startswith("아래" if lo else "위")])
        if rng.random() < 0.6: cx = s["stop"][0] + rng.uniform(-0.3, 0.3)
        else: cx = rng.uniform(1.0, 14.0)
        cy = (0.0 if lo else 1.8) + rng.uniform(-0.25, 0.25)
        boxes.append(dict(kind=kind, cx=cx, cy=cy, L=L, W=W, H=Hh, yaw=0.0)); info.append(("통로", f"{kind} ({cx:.1f}, {cy:.1f})"))
    for b in boxes:
        if b["kind"] == "car": continue
        for s in slots():
            dx = abs(s["stop"][0] - b["cx"]) - b["L"] / 2 - 0.37; dy = abs(s["stop"][1] - b["cy"]) - b["W"] / 2 - 0.175
            if max(dx, dy) < 0.25: exp[s["id"]] = "접근불가"
            elif max(dx, dy) < 0.6 and exp[s["id"]] == "확인": exp[s["id"]] = "둘다"
    return dict(seed=int(seed), boxes=boxes, info=info, expected=exp)
def send(sc):
    sk = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); sk.sendto(b"X", ("127.0.0.1", 47002))
    for b in sc["boxes"]:
        c = tm((b["cx"], b["cy"])); sk.sendto(b"R" + struct.pack("<6d", c[0], c[1], b["L"], b["W"], b["H"], AY + b["yaw"]), ("127.0.0.1", 47002))
def rect(cx, cy, L, W, yaw, n=8):
    u = np.linspace(-0.5, 0.5, n); g = np.array([(a * L, b * W) for a in u for b in u]); c, s = math.cos(yaw), math.sin(yaw)
    return g @ np.array([[c, s], [-s, c]]) + [cx, cy]
def score(sc, d):
    pt = open(d + "/patrol.out").read(); m = re.search(r"=== 칸 확인: (.*)", pt); got = dict(x.split(":") for x in m.group(1).split()) if m else {}
    exp = sc["expected"]; ok = [k for k in got if exp[k] == "둘다" or got[k] == exp[k]]; bad = [f"{k}:{got[k]}(기대 {exp[k]})" for k in got if k not in ok]
    D = np.genfromtxt(d + "/loc.csv", delimiter=",", names=True); e = D["err_cm"][np.isfinite(D["err_cm"])]
    P = ts(np.stack([D["true_x"], D["true_y"]], 1)); Y = D["true_yaw"] - AY; clr = 99.0
    for b in sc["boxes"]:
        bp = rect(b["cx"], b["cy"], b["L"], b["W"], b["yaw"], 12)
        near = np.where(np.hypot(P[:, 0] - b["cx"], P[:, 1] - b["cy"]) < b["L"] / 2 + 1.5)[0]
        for i in near[::2]:
            rp = rect(P[i, 0], P[i, 1], 0.74, 0.35, Y[i], 6); clr = min(clr, float(np.min(np.linalg.norm(rp[:, None] - bp[None], axis=2))))
    tmx = re.search(r"=== 끝: (\d+)초", pt)
    return {"seed": sc["seed"], "칸 맞음": f"{len(ok)}/{len(got)}", "틀린 칸": bad, "안 간 칸": 12 - len(got) if got else 12, "한 바퀴 초": int(tmx.group(1)) if tmx else None,
            "위치 오차 cm 평균/95%/최대": [round(float(e.mean()), 1), round(float(np.percentile(e, 95)), 1), round(float(e.max()), 1)] if len(e) else None,
            "장애물과 최소 거리 cm(대략)": round(clr * 100), "충돌 의심": clr < 0.03}
if __name__ == "__main__":
    if sys.argv[1] == "make": sc = make(int(sys.argv[2])); json.dump(sc, open(sys.argv[3], "w"), ensure_ascii=False, indent=1); [print(" ", *i) for i in sc["info"]]; print("  기대:", sc["expected"])
    elif sys.argv[1] == "send": send(json.load(open(sys.argv[2])))
    elif sys.argv[1] == "score": r = score(json.load(open(sys.argv[2])), sys.argv[3]); json.dump(r, open(sys.argv[3] + "/score.json", "w"), ensure_ascii=False, indent=1); print(json.dumps(r, ensure_ascii=False))
