#!/usr/bin/env python3

import os
import json, shutil, numpy as np, yaml
from PIL import Image
H = os.path.expanduser("~") + "/map_sim/nav/"; Z = json.load(open(H + "zones_v2.json")); R = np.array(Z["site_to_map"]["R"]); t = np.array(Z["site_to_map"]["t"]); C = np.array(Z["site_to_map"]["site_center"])
ts = lambda p: (np.asarray(p) - t) @ R + C
def in_slots(A):
    x, y = A[:, 0], A[:, 1]; m = np.zeros(len(A), bool)
    for s in Z["slots"]:
        c = ts(s["corners"]); x0, x1 = c[:, 0].min() + 0.05, c[:, 0].max() - 0.05; ylo, yhi = c[:, 1].min(), c[:, 1].max()
        if s["id"].startswith("아래"): m |= (x > x0) & (x < x1) & (y > ylo + 0.25) & (y < yhi + 0.3)
        else: m |= (x > x0) & (x < x1) & (y > ylo - 0.3) & (y < yhi - 0.25)
    return m
V = np.load(H + "garage_v2_vox.npy"); ctr = np.stack([(V[:, 0] + V[:, 1]) / 2, (V[:, 2] + V[:, 3]) / 2], 1)
rm = in_slots(ts(ctr)) & (V[:, 5] < 2.3); np.save(H + "garage_v2_vox_empty.npy", V[~rm]); print(f"Isaac 빈 주차장: 상자 {len(V)} → {(~rm).sum()} (차 {rm.sum()}개 지움)")
for src, dst in (("garage_v2", "garage_v2s"), ("garage_v2_high", "garage_v2s_high")):
    Y = yaml.safe_load(open(H + src + ".yaml")); img = np.array(Image.open(H + Y["image"])); h, w = img.shape; res = Y["resolution"]; o = np.array(Y["origin"][:2])
    jj, ii = np.mgrid[:h, :w]; P = np.stack([o[0] + (ii.ravel() + 0.5) * res, o[1] + (h - 1 - jj.ravel() + 0.5) * res], 1)
    m = in_slots(ts(P)).reshape(h, w); n0 = (img < 128).sum(); img[m & (img < 128)] = 254
    Image.fromarray(img).save(H + dst + ".png"); Y["image"] = dst + ".png"; yaml.safe_dump(Y, open(H + dst + ".yaml", "w")); print(f"{dst}: 점유 {n0} → {(img < 128).sum()}")
shutil.copy(H + "garage_v2_start.json", H + "garage_v2s_start.json")
