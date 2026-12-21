#!/usr/bin/env python3

import math
import numpy as np
from scipy.ndimage import gaussian_filter1d

LIDAR_XYZ = np.array([0.28945, 0.0, -0.046825]); LIDAR_PITCH = 2.8782
BODY_H = 0.31; PIL = 0.6; SLOT_W = 2.2; G = 9.81
T0 = 1_800_000_000.0

def rot_rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])

R_MOUNT = rot_rpy(0, LIDAR_PITCH, 0)

def quat_from_R(R):
    w = math.sqrt(max(0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return x, y, z, w

def world(cars, ceil, beams, seed):
    rng = np.random.default_rng(seed); B = []; dark = []
    def box(cx, cy, w, h, z0, z1, dk=False):
        B.append((cx - w / 2, cx + w / 2, cy - h / 2, cy + h / 2, z0, z1)); dark.append(dk)
    for x in (0.0, 7.5, 15.0):
        for y in (-2.0 - PIL / 2, 5.6 + PIL / 2):
            box(x, y, PIL, PIL, 0, ceil)
    slots = [(x0 + SLOT_W * (k + 0.5), y0, s) for x0 in (0.3, 8.1) for k in range(3) for y0, s in ((-2.0, -1), (5.6, 1))]
    n = {"full": 12, "half": 6, "none": 0}[cars]
    for i in rng.choice(12, n, replace=False):
        cx, y0, s = slots[i]
        box(cx + rng.uniform(-0.15, 0.15), y0 + s * 3.0, 1.85, 4.8, 0, rng.uniform(1.45, 1.75), dk=bool(rng.random() < 0.4))
    if beams:
        for y in (-2.3, 5.9):
            box(7.5, y, 15.6, 0.4, ceil - 0.5, ceil)
        for x in (0.0, 7.5, 15.0):
            box(x, 1.8, 0.4, 8.2, ceil - 0.5, ceil)
    return np.array(B, float), np.array(dark)

def raycast(o, d, B, ceil):

    o = np.broadcast_to(o, d.shape)
    with np.errstate(divide="ignore", invalid="ignore"):
        inv = 1.0 / d
        t1 = (B[None, :, [0, 2, 4]] - o[:, None, :]) * inv[:, None, :]
        t2 = (B[None, :, [1, 3, 5]] - o[:, None, :]) * inv[:, None, :]
        tn = np.nanmax(np.minimum(t1, t2), 2); tf = np.nanmin(np.maximum(t1, t2), 2)
        tb = np.where((tf >= tn) & (tf > 0) & (tn > 0), tn, np.inf)
        k = tb.argmin(1); t = tb[np.arange(len(d)), k]
        tfl = np.where(d[:, 2] < 0, -o[:, 2] / d[:, 2], np.inf); tce = np.where(d[:, 2] > 0, (ceil - o[:, 2]) / d[:, 2], np.inf)
    hit = np.where(np.isfinite(t), k, -3)
    m = tfl < t; t = np.where(m, tfl, t); hit = np.where(m, -1, hit)
    m = tce < t; t = np.where(m, tce, t); hit = np.where(m, -2, hit)
    return t, hit

def trajectory(v=0.3, w=0.5, hz=200, sway=2.0, seed=0):
    dt = 1.0 / hz; P = [(0.0, 0.0, 0.0)] * int(3 * hz)
    def walk(L):
        x, y, th = P[-1]; n = int(L / v * hz)
        P.extend((x + math.cos(th) * L * i / n, y + math.sin(th) * L * i / n, th) for i in range(1, n + 1))
    def turn(a):
        x, y, th = P[-1]; n = max(1, int(abs(a) / w * hz))
        P.extend((x, y, th + a * i / n) for i in range(1, n + 1))
    def stay(s):
        P.extend([P[-1]] * int(s * hz))
    walk(15); stay(1); turn(-math.pi / 2); stay(1); turn(math.pi); stay(1); walk(3.6); stay(1); turn(math.pi / 2); stay(1)
    walk(15); stay(1); turn(-math.pi / 2); stay(1); turn(math.pi); stay(1); walk(3.6); stay(1); turn(math.pi / 2); stay(3)
    P = np.array(P); S = np.stack([gaussian_filter1d(P[:, k], 0.25 * hz, mode="nearest") for k in range(3)], 1)
    t = np.arange(len(S)) * dt
    sp = np.hypot(np.gradient(S[:, 0], dt), np.gradient(S[:, 1], dt)); wz = np.abs(np.gradient(S[:, 2], dt))
    act = np.clip(np.maximum(sp / v, wz / w), 0, 1)
    rng = np.random.default_rng(seed); f = 1.9
    amp = math.radians(sway) * (0.15 + 0.85 * act) * (1 + 0.5 * (wz > 0.1 * w))
    roll = amp * np.sin(2 * math.pi * f * t) + gaussian_filter1d(rng.normal(0, math.radians(0.6), len(t)), 10)
    pitch = 0.8 * amp * np.sin(2 * math.pi * f * t + 1.1) + gaussian_filter1d(rng.normal(0, math.radians(0.6), len(t)), 10)
    z = BODY_H + 0.012 * act * np.sin(2 * math.pi * 2 * f * t)
    return t, S, roll, pitch, z

def body_R(roll, pitch, yaw):
    return rot_rpy(roll, pitch, yaw)
