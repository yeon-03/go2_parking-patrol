#!/usr/bin/env python3

import argparse, threading, time, tkinter as tk
import numpy as np, cv2, rclpy
from PIL import Image, ImageTk
from unitree_api.msg import Request, Response
ap = argparse.ArgumentParser(); ap.add_argument("--hz", type=float, default=10); ap.add_argument("--width", type=int, default=960); a = ap.parse_args()
rclpy.init(); n = rclpy.create_node("cam_view_wired"); latest = {"img": None, "n": 0, "t0": time.time()}; pend = {"t": 0.0}
def on_resp(m):
    if m.header.identity.api_id != 1001 or m.header.status.code != 0: return
    img = cv2.imdecode(np.frombuffer(bytes(m.binary), np.uint8), cv2.IMREAD_COLOR)
    if img is not None: latest["img"] = img; latest["n"] += 1
    pend["t"] = 0.0
n.create_subscription(Response, "/api/videohub/response", on_resp, 10)
pub = n.create_publisher(Request, "/api/videohub/request", 10)
def loop():
    while rclpy.ok():
        now = time.time()
        if now - pend.get("last", 0) >= 1.0 / a.hz and (pend["t"] == 0.0 or now - pend["t"] > 0.5):
            pend["last"] = now
            r = Request(); r.header.identity.id = int(now * 1000) % 2147483647; r.header.identity.api_id = 1001; pub.publish(r); pend["t"] = now
        rclpy.spin_once(n, timeout_sec=0.01)
threading.Thread(target=loop, daemon=True).start()
root = tk.Tk(); root.title("Go2 앞 카메라 (유선)"); lab = tk.Label(root, bg="black"); lab.pack(fill="both", expand=True)
info = tk.Label(root, text="카메라 기다리는 중…", font=("NanumGothic", 12)); info.pack(fill="x")
root.bind("<Escape>", lambda e: root.destroy())
def ui():
    img = latest["img"]
    if img is not None:
        w = max(320, lab.winfo_width() if lab.winfo_width() > 50 else a.width); h = int(img.shape[0] * w / img.shape[1])
        tkimg = ImageTk.PhotoImage(Image.fromarray(cv2.cvtColor(cv2.resize(img, (w, h)), cv2.COLOR_BGR2RGB))); lab.configure(image=tkimg); lab.image = tkimg
        el = time.time() - latest["t0"]
        if el > 2: info.configure(text=f"{latest['n']/el:.1f} 장/초   {img.shape[1]}x{img.shape[0]}"); latest["n"] = 0; latest["t0"] = time.time()
    root.after(50, ui)
root.geometry(f"{a.width}x{int(a.width*9/16)+30}"); ui(); root.mainloop(); rclpy.shutdown()
