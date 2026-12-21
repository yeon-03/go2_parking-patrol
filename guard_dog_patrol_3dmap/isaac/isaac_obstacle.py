#!/usr/bin/env python3

import os
import sys, json, socket, struct, numpy as np
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); DST = ("127.0.0.1", 47002)
if sys.argv[1] == "clear": s.sendto(b"X", DST); sys.exit()
x0, x1, y0, y1 = map(float, sys.argv[2:6]); h = float(sys.argv[6]) if len(sys.argv) > 6 else 1.0
Z = json.load(open(os.path.expanduser("~") + "/map_sim/nav/zones_v2.json")); R = np.array(Z["site_to_map"]["R"]); t = np.array(Z["site_to_map"]["t"]); C0 = np.array(Z["site_to_map"]["site_center"])

for xs in np.arange(x0, x1, 0.2):
    for ys in np.arange(y0, y1, 0.2):
        c = (np.array([xs + 0.1, ys + 0.1]) - C0) @ R.T + t
        s.sendto(b"O" + struct.pack("<5d", c[0] - 0.11, c[0] + 0.11, c[1] - 0.11, c[1] + 0.11, h), DST)
print(f"장애물 x {x0}~{x1}, y {y0}~{y1} (통로 좌표) 보냄")
