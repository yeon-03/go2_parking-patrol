#!/usr/bin/env python3

import argparse, math
import numpy as np
from scipy.spatial import cKDTree

PIL = 0.6; SLOT_W = 2.2; SLOT_D = 5.2

def world(cars, rng):
    boxes = []
    for x in (0.0, 7.5, 15.0):
        boxes += [(x, -2.0 - PIL / 2, PIL, PIL), (x, 5.6 + PIL / 2, PIL, PIL)]
    slots = []
    for x0 in (0.3, 8.1):
        for k in range(3):
            cx = x0 + SLOT_W * (k + 0.5)
            slots += [(cx, -2.0, -1), (cx, 5.6, +1)]
    n = {"full": len(slots), "half": len(slots) // 2, "none": 0}[cars]
    for i in rng.choice(len(slots), n, replace=False):
        cx, y0, s = slots[i]
        boxes.append((cx + rng.uniform(-0.15, 0.15), y0 + s * (0.6 + 2.4), 1.85, 4.8))
    return boxes

def segs(boxes):
    S = []
    for cx, cy, w, h in boxes:
        x0, x1, y0, y1 = cx - w / 2, cx + w / 2, cy - h / 2, cy + h / 2
        S += [(x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)]
    return np.array(S)

def scan(pose, S, mode, rng, nray=720):

    x, y, th = pose
    a = np.linspace(-math.pi, math.pi, nray, endpoint=False) + rng.uniform(0, 2 * math.pi / nray)
    d = np.stack([np.cos(a + th), np.sin(a + th)], 1)
    p = S[:, :2]; e = S[:, 2:] - p; o = np.array([x, y])
    den = d[:, 0:1] * e[None, :, 1] - d[:, 1:2] * e[None, :, 0]
    w = p[None] - o
    with np.errstate(divide="ignore", invalid="ignore"):
        t = (w[..., 0] * e[None, :, 1] - w[..., 1] * e[None, :, 0]) / den
        u = (w[..., 0] * d[:, 1:2] - w[..., 1] * d[:, 0:1]) / den
    t = np.where((t > 0.05) & (u >= 0) & (u <= 1), t, np.inf).min(1)
    if mode == "wifi6.4":
        P = o + d * t[:, None]
        ok = np.isfinite(t) & (np.abs(P[:, 0] - x) < 3.2) & (np.abs(P[:, 1] - y) < 3.2)
    else:
        ok = np.isfinite(t) & (t < float(mode[1:]))
    t = t[ok] + rng.normal(0, 0.02, ok.sum()); ab = a[ok]
    return np.stack([t * np.cos(ab), t * np.sin(ab)], 1)

def path(dt=0.2, v=0.3, w=0.5):
    P = [(0.0, 0.0, 0.0)]
    def walk(L):
        x, y, th = P[-1]; n = int(L / v / dt)
        for i in range(1, n + 1):
            P.append((x + math.cos(th) * L * i / n, y + math.sin(th) * L * i / n, th))
    def turn(ang):
        x, y, th = P[-1]; n = max(1, int(abs(ang) / w / dt))
        for i in range(1, n + 1):
            P.append((x, y, th + ang * i / n))
    walk(15); turn(-math.pi / 2); turn(math.pi); walk(3.6); turn(math.pi / 2)
    walk(15); turn(-math.pi / 2); turn(math.pi); walk(3.6); turn(math.pi / 2)
    return np.array(P)

def compose(p, d):
    c, s = math.cos(p[2]), math.sin(p[2])
    return np.array([p[0] + c * d[0] - s * d[1], p[1] + s * d[0] + c * d[1], p[2] + d[2]])

def rel(a, b):
    c, s = math.cos(a[2]), math.sin(a[2]); dx, dy = b[0] - a[0], b[1] - a[1]
    return np.array([c * dx + s * dy, -s * dx + c * dy, wrap(b[2] - a[2])])

def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi

def tf(pose, B):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return B @ np.array([[c, s], [-s, c]]) + pose[:2]

def normals(M, tree, k=8):
    _, idx = tree.query(M, k=min(k, len(M)))
    Q = M[idx] - M[idx].mean(1, keepdims=True)
    C = np.einsum("nki,nkj->nij", Q, Q)
    w, v = np.linalg.eigh(C)
    return v[:, :, 0], w[:, 1] / (w[:, 0] + 1e-9)

def icp(pose, B, M, tree, N, it=15):

    pose = pose.copy(); H = None; nin = 0
    for k in range(it):
        W = tf(pose, B); d, j = tree.query(W)
        ok = d < (0.5 if k < 5 else 0.2); nin = int(ok.sum())
        if nin < 15:
            return pose, nin, 0.0
        n = N[j[ok]]; r = np.einsum("ij,ij->i", W[ok] - M[j[ok]], n)
        q = W[ok] - pose[:2]
        J = np.stack([n[:, 0], n[:, 1], q[:, 0] * n[:, 1] - q[:, 1] * n[:, 0]], 1)
        H = J.T @ J + np.diag([1e-6, 1e-6, 1e-6]); dx = -np.linalg.solve(H, J.T @ r)
        pose += dx
        if np.abs(dx).max() < 1e-4:
            break
    ev = np.linalg.eigvalsh(H[:2, :2]) / max(nin, 1) if H is not None else [0]
    return pose, nin, float(ev[0])

def run(mode, cars, seed, drift_scale=0.03, yaw_bias=math.radians(3) / 15):
    rng = np.random.default_rng(seed)
    S = segs(world(cars, np.random.default_rng(100 + seed)))
    T = path(); odo = [T[0].copy()]
    for i in range(1, len(T)):
        d = rel(T[i - 1], T[i]); L = math.hypot(d[0], d[1])
        dn = np.array([d[0] * (1 - drift_scale), d[1], d[2] * 1.02 + yaw_bias * L]) + rng.normal(0, [0.003, 0.003, 0.002])
        odo.append(compose(odo[-1], dn))
    odo = np.array(odo)
    est = [T[0].copy()]; Mpts = tf(T[0], scan(T[0], S, mode, rng)); weak = []; lost = 0
    for i in range(1, len(T)):
        guess = compose(est[-1], rel(odo[i - 1], odo[i]))
        B = scan(T[i], S, mode, rng)
        if i % 2 or len(B) < 15 or len(Mpts) < 30:
            est.append(guess); continue
        tree = cKDTree(Mpts); N, lin = normals(Mpts, tree)
        p, nin, ev = icp(guess, B, Mpts, tree, N)
        if nin < 15 or ev < 0.02 or np.linalg.norm(p[:2] - guess[:2]) > 0.3:
            lost += 1; weak.append(i); est.append(guess); continue
        est.append(p)
        W = tf(p, B); dd, _ = tree.query(W); new = W[dd > 0.05]
        if len(new):
            Mpts = np.vstack([Mpts, new])
    est = np.array(est)
    err = np.linalg.norm(est[:, :2] - T[:, :2], axis=1); oerr = np.linalg.norm(odo[:, :2] - T[:, :2], axis=1)
    return dict(T=T, est=est, odo=odo, err=err, oerr=oerr, weak=weak, n=len(T) // 2, lost=lost, S=S, M=Mpts)

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cars", default="half"); ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--modes", default="wifi6.4,r5,r10,r20"); ap.add_argument("--plot", default="")
    a = ap.parse_args(); out = {}
    print(f"차: {a.cars}  (경로 A→B→C→D→A, 약 37 m, 오도메트리는 일부러 틀어지게)")
    print(f"{'센서':8s} {'끝 위치오차':>10s} {'최대오차':>8s} {'평균오차':>8s} | {'오도메트리만 끝':>14s} | 못 맞춘 비율")
    for m in a.modes.split(","):
        r = run(m, a.cars, a.seed); out[m] = r
        print(f"{m:8s} {r['err'][-1]:9.2f}m {r['err'].max():7.2f}m {r['err'].mean():7.2f}m | {r['oerr'][-1]:13.2f}m | {r['lost'] / r['n'] * 100:5.0f}%")
    if a.plot:
        import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
        fig, ax = plt.subplots(1, len(out), figsize=(5 * len(out), 5.5))
        for k, (m, r) in zip(ax, out.items()):
            for s in r["S"]:
                k.plot([s[0], s[2]], [s[1], s[3]], color="0.6", lw=0.8)
            k.plot(r["M"][:, 0], r["M"][:, 1], ".", ms=0.6, color="tab:green")
            k.plot(r["T"][:, 0], r["T"][:, 1], "k-", lw=1.5, label="true")
            k.plot(r["odo"][:, 0], r["odo"][:, 1], "r--", lw=1, label="odom only")
            k.plot(r["est"][:, 0], r["est"][:, 1], "b-", lw=1, label="lidar+odom")
            if r["weak"]:
                W = r["T"][r["weak"]]; k.plot(W[:, 0], W[:, 1], "x", color="orange", ms=4, label="lidar failed")
            k.set_title(f"{m}: end err {r['err'][-1]:.2f} m"); k.set_aspect("equal"); k.set_xlim(-3, 18); k.set_ylim(-9, 12)
        ax[0].legend(loc="upper left", fontsize=7); fig.tight_layout(); fig.savefig(a.plot, dpi=110)
        print("그림:", a.plot)

if __name__ == "__main__":
    main()
