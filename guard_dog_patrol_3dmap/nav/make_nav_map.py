#!/usr/bin/env python3

import sys, json, numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as R
from PIL import Image
D = sys.argv[1]; OUT = sys.argv[2]
P = np.loadtxt(f"{D}/export/map_poses.txt", comments="#"); P = P[np.argsort(P[:, 8])]; T = P[:, 1:3]
W = np.load(f"{D}/export/map_points.npy"); d, _ = cKDTree(T).query(W[:, :2]); W = W[d > 0.45]
m = (W[:, 2] > 0.2) & (W[:, 2] < 1.2); X = W[m, :2]; res = 0.05
x0, y0 = X.min(0) - 2.0; ij = ((X - [x0, y0]) / res).astype(int); H = np.zeros(ij.max(0) + 40, int); np.add.at(H, (ij[:, 0], ij[:, 1]), 1)
img = np.where(H.T >= 2, 0, 254).astype(np.uint8)[::-1]
Image.fromarray(img).save(f"{OUT}.png")
open(f"{OUT}.yaml", "w").write(f"image: {OUT.split('/')[-1]}.png\nmode: trinary\nresolution: {res}\norigin: [{x0:.3f}, {y0:.3f}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")
yaw0 = R.from_quat(P[0, 4:8]).as_euler("xyz")[2]
json.dump({"x": float(P[0, 1]), "y": float(P[0, 2]), "yaw": float(yaw0)}, open(f"{OUT}_start.json", "w"))
print(f"2D 지도 {img.shape[1]}x{img.shape[0]} 칸, 장애물 칸 {(img == 0).sum()}, 시작 ({P[0,1]:.2f}, {P[0,2]:.2f}, {np.degrees(yaw0):.0f}°)")
