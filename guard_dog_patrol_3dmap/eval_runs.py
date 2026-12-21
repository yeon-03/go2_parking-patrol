#!/usr/bin/env python3

import sys, os, numpy as np
def load(d):
    out = []
    if os.path.exists(f"{d}/dump/traj_lidar.txt"):
        out.append(("GLIM(루프 보정 후)", np.loadtxt(f"{d}/dump/traj_lidar.txt"), "pl"))
    if os.path.exists(f"{d}/dump/odom_lidar.txt"):
        out.append(("GLIM(오도메트리만)", np.loadtxt(f"{d}/dump/odom_lidar.txt"), "pl"))
    name = os.path.basename(d.rstrip("/"))
    if os.path.exists(f"{d}/est_pl.npy"):
        out.append(("Point-LIO", np.load(f"{d}/est_pl.npy"), "pl"))
    if os.path.exists(f"{d}/est.npy"):
        out.append(("Point-LIO" if "pointlio" in name else "RTAB-Map", np.load(f"{d}/est.npy"),
                    "pl" if "pointlio" in name else "pb"))
    return out
def umeyama(A, B):
    ma, mb = A.mean(0), B.mean(0); H = (A - ma).T @ (B - mb); U, S, Vt = np.linalg.svd(H)
    D = np.eye(3); D[2, 2] = np.sign(np.linalg.det(Vt.T @ U.T)); R = Vt.T @ D @ U.T; return R, mb - R @ ma
T = np.load(sys.argv[1]); tt = T["t"]
print(f"{'결과':22s} {'방법':20s} {'평균오차':>8s} {'최대오차':>8s} {'끝-처음 어긋남':>12s}  {'점수':>5s}")
for d in sys.argv[2:]:
    for label, E, ref in load(d):
        if len(E) < 10:
            print(f"{os.path.basename(d):22s} {label:20s}  결과 없음 ({len(E)}개)"); continue
        E = E[(E[:, 0] >= tt[0]) & (E[:, 0] <= tt[-1])]
        P = np.stack([np.interp(E[:, 0], tt, T[ref][:, k]) for k in range(3)], 1)
        R, t = umeyama(E[:, 1:4], P); A = E[:, 1:4] @ R.T + t; e = np.linalg.norm(A - P, axis=1)
        cover = (E[-1, 0] - E[0, 0]) / (tt[-1] - tt[0])
        loop = np.linalg.norm((E[-1, 1:4] - E[0, 1:4]) - (P[-1] - P[0]))
        print(f"{os.path.basename(d):22s} {label:20s} {np.sqrt((e**2).mean()):7.2f}m {e.max():7.2f}m {loop:11.2f}m  {'끝까지' if cover > 0.95 else f'{cover*100:.0f}%만'}")
