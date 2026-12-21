#!/usr/bin/env python3

import sys, numpy as np, yaml
from scipy.spatial import cKDTree
from PIL import Image
D, OUT = sys.argv[1], sys.argv[2]
P = np.loadtxt(f"{D}/export/map_poses.txt", comments="#"); T = P[:, 1:3]
W = np.load(f"{D}/export/map_points.npy"); d, _ = cKDTree(T).query(W[:, :2]); W = W[d > 0.45]
W = W[(W[:, 2] > 0.15) & (W[:, 2] < 2.7)]
v, cnt = np.unique(np.floor(W / 0.1).astype(int), axis=0, return_counts=True); v = v[cnt >= 2]
order = np.lexsort((v[:, 2], v[:, 1], v[:, 0])); v = v[order]; boxes = []; i = 0
while i < len(v):
    j = i
    while j + 1 < len(v) and v[j + 1, 0] == v[i, 0] and v[j + 1, 1] == v[i, 1] and v[j + 1, 2] == v[j, 2] + 1: j += 1
    boxes.append((v[i, 0] * 0.1, v[i, 0] * 0.1 + 0.1, v[i, 1] * 0.1, v[i, 1] * 0.1 + 0.1, v[i, 2] * 0.1, v[j, 2] * 0.1 + 0.1)); i = j + 1
np.save(OUT + "_vox.npy", np.array(boxes, np.float32)); print(f"Isaac 상자 {len(boxes)}개 → {OUT}_vox.npy")
Y = yaml.safe_load(open(OUT + ".yaml")); res = Y["resolution"]; o = np.array(Y["origin"][:2]); img0 = np.array(Image.open(OUT + ".png"))
H = np.zeros(img0.shape[::-1], int); X = W[(W[:, 2] > 1.6) & (W[:, 2] < 2.5), :2]; ij = ((X - o) / res).astype(int)
k = (ij >= 0).all(1) & (ij[:, 0] < H.shape[0]) & (ij[:, 1] < H.shape[1]); np.add.at(H, (ij[k, 0], ij[k, 1]), 1)
img = np.where(H.T >= 2, 0, 254).astype(np.uint8)[::-1]; Image.fromarray(img).save(OUT + "_high.png")
Y["image"] = OUT.split("/")[-1] + "_high.png"; yaml.safe_dump(Y, open(OUT + "_high.yaml", "w")); print(f"위쪽 구조물 지도 {OUT}_high.yaml: 점유 칸 {(img == 0).sum()}")
