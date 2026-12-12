#!/usr/bin/env python3
"""
site_from_sheet — 줄자 측정시트(docs/측정시트.csv) → config/site.yaml + 미리보기 그림(svg)

  ros2 run parking_guard site_from_sheet 측정시트.csv site.yaml
  (또는 python3 -m parking_guard.tools.site_from_sheet 측정시트.csv site.yaml)
  → site.yaml 과 site_preview.svg 를 만듦. svg 를 브라우저로 열어 칸·기둥 위치가 현장과 같은지 확인
"""
import csv
import os
import sys

import yaml


def read_sheet(path):
    with open(path, encoding="utf-8-sig") as f:
        return {r[0].strip(): r[1].strip() for r in csv.reader(f) if len(r) >= 2 and r[0] and r[0] != "항목"}


def marker_from_corner(cfg, corner, outward, inward, z):
    """
    간단 방식: 마커를 꼭짓점 근처 '통로 끝'에 붙임
      outward: 꼭짓점에서 긴 변을 따라 통로 끝 쪽(네모 바깥)으로 몇 m
      inward : 긴 변과 직각으로 네모 안쪽으로 몇 m (바깥쪽이면 -)
      방향은 자동: 통로 안쪽(로봇이 걸어오는 쪽)을 봄
    긴 변 끝에서 걸어오는 로봇 카메라 정면에 보이게 하려는 배치
    """
    import math
    C = {k: (float(v[0]), float(v[1])) for k, v in cfg["corners"].items()}
    ab = (C["B"][0] - C["A"][0], C["B"][1] - C["A"][1]); bc = (C["C"][0] - C["B"][0], C["C"][1] - C["B"][1])
    long_ = ab if math.hypot(*ab) >= math.hypot(*bc) else bc
    L = math.hypot(*long_) or 1.0; ux, uy = long_[0] / L, long_[1] / L
    cx = sum(p[0] for p in C.values()) / 4; cy = sum(p[1] for p in C.values()) / 4
    px, py = C[corner]
    sgn = 1.0 if (px - cx) * ux + (py - cy) * uy > 0 else -1.0          # 이 꼭짓점 쪽 통로 끝 방향
    ox, oy = sgn * ux, sgn * uy
    nx, ny = -oy, ox                                                    # 옆 방향
    if (cx - px) * nx + (cy - py) * ny < 0:
        nx, ny = -nx, -ny                                               # 네모 안쪽으로
    x = px + ox * outward + nx * inward
    y = py + oy * outward + ny * inward
    yaw = (math.degrees(math.atan2(-oy, -ox))) % 360                    # 통로 안쪽을 봄
    return {"x": round(x, 3), "y": round(y, 3), "z": z, "yaw": round(yaw, 1)}


def read_markers(path, cfg=None):
    """docs/마커위치.csv → [{id, x, y, z, yaw}]
    간단 방식 칸(꼭짓점, 앞으로, 왼쪽으로) 이 있으면 그걸로 계산, 아니면 x, y, 바라보는방향. 빈 줄은 건너뜀"""
    out = []
    with open(path, encoding="utf-8-sig") as f:
        for r in csv.DictReader(f):
            if cfg is not None and (r.get("꼭짓점") or "").strip() and (r.get("끝쪽으로") or "").strip():
                z = float(r.get("높이") or 45)
                if z > 3:
                    z /= 100.0                      # cm 로 적었으면 m 로
                out.append({"id": int(r["id"]), **marker_from_corner(cfg, r["꼭짓점"].strip().upper(), float(r["끝쪽으로"]),
                                                                      float(r.get("안쪽으로") or 0), z)})
                continue
            if not (r.get("x") or "").strip() or not (r.get("y") or "").strip() or not (r.get("바라보는방향") or "").strip():
                continue
            out.append({"id": int(r["id"]), "x": float(r["x"]), "y": float(r["y"]),
                        "z": float(r.get("높이") or 0.45), "yaw": float(r["바라보는방향"])})
    return out


def build_simple(d):
    """
    간단 측정시트: 가로(A→B), 세로(B→C), 차와 거리(기본 2.5) 만 재면 됨
    칸·기둥 위치는 안 잼 → ①②③ 전체를 '주차줄'로 보고, 차가 있는지는 로봇이 LiDAR·카메라로 그때그때 확인
    """
    f = lambda k, v=0.0: float(d.get(k, v) or v)
    w, h = f("가로"), f("세로")
    off = f("주차선과_거리", f("차와_거리", 2.5))       # 꼭짓점 스티커 ↔ 주차선(칸 끝 선)
    cfg = {"frame": "aisle", "corners": {"A": [0.0, 0.0], "B": [w, 0.0], "C": [w, h], "D": [0.0, h]},
           "segments": {}, "pillars": [], "exclude": []}
    for i, L in ((1, w), (2, h), (3, w), (4, h)):
        if L < 4.0 or i == 4:
            # 짧은 변(통로 끝에서 건너가는 구간)이나 ④ 는 번호판 확인 안 함
            cfg["segments"][i] = {"plates": False, "open_margin": min(3.0, off)}
            continue
        n = max(1, int((L - 1.0) // 2.5))
        cfg["segments"][i] = {"plates": True, "row": {"offset": off, "depth": 5.2, "slot_width": 2.5,
                                                      "start": round((L - n * 2.5) / 2, 2), "slots": n, "pillar_every": 0}}
    return cfg


def build(d):
    if "가로" in d:
        return build_simple(d)
    f = lambda k, v=0.0: float(d.get(k, v) or v)
    ab, bc = f("AB_길이"), f("BC_길이")
    cfg = {"frame": "aisle", "corners": {"A": [0.0, 0.0], "B": [ab, 0.0], "C": [ab, bc], "D": [ab - f("CD_길이", ab), bc]},
           "segments": {}, "pillars": [], "exclude": []}
    row = {"offset": f("경로선_주차선_거리", 1.8), "depth": f("주차칸_깊이", 5.2), "slot_width": f("주차칸_폭", 2.5),
           "pillar_every": int(f("기둥_간격_칸수", 3)), "pillar_size": f("기둥_크기", 0.6)}
    skips = {}
    for tok in (d.get("없는_기둥") or "").replace(" ", "").split(";"):
        if ":" in tok:
            a, b = tok.split(":"); skips.setdefault(int(a), []).append(int(b))
    for i in (1, 2, 3, 4):
        n = int(f(f"{i}_칸수"))
        if n > 0:
            r = dict(row, start=f(f"{i}_첫칸_시작"), slots=n)
            if i in skips:          # 번째 → 시작점 기준 거리 (기둥: 첫 칸 시작, N칸마다, 마지막 칸 끝)
                end = r["start"] + n * r["slot_width"]
                r["pillars_skip"] = [min(r["start"] + k * r["pillar_every"] * r["slot_width"], end) for k in skips[i]]
            cfg["segments"][i] = {"plates": True, "row": r}
        else:
            cfg["segments"][i] = {"plates": False, "open_margin": 3.0}
    return cfg


def preview_svg(site, path):
    pts = [p for s in site.segments if s.row for sl in s.row.slots for p in sl["polygon"]] + list(site.aisle)
    xs, ys = [p[0] for p in pts], [-p[1] for p in pts]
    x0, y0, w, h = min(xs) - 1, min(ys) - 1, max(xs) - min(xs) + 2, max(ys) - min(ys) + 2
    P = lambda poly: " ".join(f"{p[0]:.2f},{-p[1]:.2f}" for p in poly)
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="{x0} {y0} {w} {h}" width="{w * 40:.0f}" height="{h * 40:.0f}" '
           f'font-family="sans-serif"><rect x="{x0}" y="{y0}" width="{w}" height="{h}" fill="#f4f6f8"/>',
           f'<polygon points="{P(site.aisle)}" fill="#e3ecf8" stroke="#9db" stroke-width=".05"/>']
    for s in site.segments:
        if s.row:
            for sl in s.row.slots:
                c = [sum(p[0] for p in sl["polygon"]) / 4, -sum(p[1] for p in sl["polygon"]) / 4]
                out.append(f'<polygon points="{P(sl["polygon"])}" fill="#fff" stroke="#555" stroke-width=".06"/>'
                           f'<text x="{c[0]:.2f}" y="{c[1]:.2f}" font-size=".5" text-anchor="middle">{sl["id"]}</text>')
    for p in site.pillars:
        out.append(f'<polygon points="{P(p["polygon"])}" fill="#777"/>')
    C = site.corners
    out.append(f'<polyline points="{P([C[k] for k in "ABCDA"])}" fill="none" stroke="#1a5fd0" stroke-width=".08" stroke-dasharray=".4 .25"/>')
    for k in "ABCD":
        out.append(f'<circle cx="{C[k][0]}" cy="{-C[k][1]}" r=".4" fill="#fff" stroke="#1a5fd0" stroke-width=".08"/>'
                   f'<text x="{C[k][0]}" y="{-C[k][1] + .18}" font-size=".45" text-anchor="middle" fill="#1a5fd0">{k}</text>')
    for m in site.markers.values():
        import math
        x, y, yw = float(m["x"]), -float(m["y"]), math.radians(float(m["yaw"]))
        out.append(f'<rect x="{x - .25}" y="{y - .25}" width=".5" height=".5" fill="#111"/>'
                   f'<line x1="{x}" y1="{y}" x2="{x + .9 * math.cos(yw)}" y2="{y - .9 * math.sin(yw)}" stroke="#d22" stroke-width=".08"/>'
                   f'<text x="{x}" y="{y - .4}" font-size=".45" text-anchor="middle" fill="#d22">M{m["id"]}</text>')
    out.append("</svg>")
    open(path, "w", encoding="utf-8").write("\n".join(out))


def main(argv=None):
    a = (argv or sys.argv)[1:]
    a = [x for x in a if not x.startswith("--ros-args")]
    if len(a) < 2:
        print(__doc__); return 1
    cfg = build(read_sheet(a[0]))
    d = os.path.dirname(os.path.abspath(a[0]))
    mk = next((os.path.join(d, n) for n in ("마커위치_간단.csv", "마커위치.csv") if os.path.exists(os.path.join(d, n))), None)
    if mk:
        cfg["marker_size"] = float(read_sheet(a[0]).get("마커_한변", 0.16) or 0.16)
        cfg["markers"] = read_markers(mk, cfg)
    head = "# site_from_sheet 로 만든 파일 (측정시트: %s). 좌표: 출발점 A=(0,0), x=A→B, y=왼쪽\n" % os.path.basename(a[0])
    with open(a[1], "w", encoding="utf-8") as f:
        f.write(head + yaml.safe_dump(cfg, allow_unicode=True, sort_keys=False))
    from ..site import Site
    site = Site.load(a[1])
    svg = os.path.splitext(a[1])[0] + "_preview.svg"
    preview_svg(site, svg)
    print(f"저장: {a[1]}\n미리보기: {svg}  (칸 {sum(len(s.row.slots) for s in site.segments if s.row)}개, "
          f"기둥 {len(site.pillars)}개, 마커 {len(site.markers)}개 — 빨간 선이 마커가 보는 방향)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
