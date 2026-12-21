#!/usr/bin/env python3

import os
import sys, json, math, numpy as np, yaml
from PIL import Image
MAP, OUT = sys.argv[1], sys.argv[2]; RIGHT = float(sys.argv[3]) if len(sys.argv) > 3 else 0.4
Z = json.load(open(os.path.expanduser("~") + "/map_sim/nav/zones_v2.json")); R = np.array(Z["site_to_map"]["R"]); t = np.array(Z["site_to_map"]["t"]); C0 = np.array(Z["site_to_map"]["site_center"])
Y = yaml.safe_load(open(MAP + ".yaml")); res = Y["resolution"]; o = np.array(Y["origin"][:2]); img = np.array(Image.open(MAP + ".png"))
H = img.shape[0]

REFUGE = [(7.5, -1.35, -1), (7.5, 1.8 + 1.35, +1)]
def wall(x0, y0, x1, y1):
    for s in np.linspace(0, 1, int(max(abs(x1 - x0), abs(y1 - y0)) / (res / 2)) + 2):
        for d in (-res, 0, res):
            q = np.array([x0 + (x1 - x0) * s, y0 + (y1 - y0) * s]); q = q + ([0, d] if abs(y1 - y0) < 1e-6 else [d, 0])
            p = (q - C0) @ R.T + t; i, j = ((p - o) / res).astype(int)
            if 0 <= i < img.shape[1] and 0 <= j < H: img[H - 1 - j, i] = 0
for yl, sg in ((-RIGHT, -1), (1.8 + RIGHT, +1)):
    gaps = sorted([rx for rx, ry, d in REFUGE if d == sg]); xs = -1.0
    for rx in gaps: wall(xs, yl, rx - 0.6, yl); xs = rx + 0.6
    wall(xs, yl, 16.0, yl)
for rx, ry, d in REFUGE:
    yl = -RIGHT if d < 0 else 1.8 + RIGHT; yb = ry + d * 0.55
    wall(rx - 0.6, yl, rx - 0.6, yb); wall(rx + 0.6, yl, rx + 0.6, yb); wall(rx - 0.6, yb, rx + 0.6, yb)
Image.fromarray(img).save(OUT + ".png"); Y["image"] = OUT.split("/")[-1] + ".png"; yaml.safe_dump(Y, open(OUT + ".yaml", "w"))
print(f"{OUT}.yaml: 걷는 줄 오른쪽 {RIGHT} m 에 금지선, 대피 칸 {len(REFUGE)}곳"); json.dump([[rx, ry] for rx, ry, d in REFUGE], open(OUT + "_refuge.json", "w"))
