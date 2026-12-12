"""로봇 카메라 창 + 번호판 인식 표시 (받기만 함, 로봇에 명령 안 보냄):  python3 test/plate_view.py     끝: 창에서 q 또는 Esc
   초록 = 읽음(번호·확신도·폭 px), 빨강 = 못 읽음(이유), 파랑 = 차"""
import sys, os, time, threading, subprocess
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, ROOT + "/parking_guard/plate")
import numpy as np, cv2, rclpy
from PIL import Image, ImageDraw, ImageFont
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CompressedImage
from plate_pipeline import PlatePipeline
def font(size):
    try:
        p = subprocess.run(["fc-match", "-f", "%{file}", "Noto Sans CJK KR"], capture_output=True, text=True).stdout.strip()
        return ImageFont.truetype(p, size)
    except Exception:
        return ImageFont.load_default()
def main():
    pp = PlatePipeline(); rclpy.init(); n = rclpy.create_node("plate_view"); F = font(26); Fs = font(18)
    q = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1); box = {"img": None, "t": 0.0, "res": [], "dt": 0.0}
    def on_img(m): box["img"] = cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_COLOR); box["t"] = time.time()
    n.create_subscription(CompressedImage, "/camera/image_raw/compressed", on_img, q)
    threading.Thread(target=lambda: rclpy.spin(n), daemon=True).start()
    def work():
        while rclpy.ok():
            img = box["img"]
            if img is None: time.sleep(0.05); continue
            t = time.time()
            try: box["res"] = pp(cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
            except Exception as e: box["res"] = []; print("인식 오류:", e)
            box["dt"] = time.time() - t
    threading.Thread(target=work, daemon=True).start()
    cv2.namedWindow("Go2 camera - plates", cv2.WINDOW_NORMAL); cv2.resizeWindow("Go2 camera - plates", 1280, 720)
    while True:
        img = box["img"]
        if img is None:
            img = np.zeros((720, 1280, 3), np.uint8); cv2.putText(img, "waiting for camera...", (40, 80), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (255, 255, 255), 2)
        pil = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB)); d = ImageDraw.Draw(pil); W, H = pil.size
        d.line([(W // 2, 0), (W // 2, H)], fill=(255, 255, 255), width=1)
        for r in box["res"]:
            cb, pb = r.get("car_box"), r.get("plate_box")
            if cb is not None: d.rectangle([cb[0], cb[1], cb[2], cb[3]], outline=(70, 150, 255), width=2)
            if pb is None: continue
            ok = bool(r.get("valid")); col = (60, 220, 90) if ok else (255, 70, 70)
            d.rectangle([pb[0], pb[1], pb[2], pb[3]], outline=col, width=3)
            txt = "%s  %.2f  %dpx" % (r.get("text") or "", r.get("conf") or 0, pb[2] - pb[0]) if ok else "못 읽음 (%s) %dpx" % ({"too_small": "너무 작음", "unreadable": "글자 불확실"}.get(r.get("reason"), r.get("reason") or "?"), pb[2] - pb[0])
            y = max(0, pb[1] - 34); d.rectangle([pb[0], y, pb[0] + 13 * len(txt) + 30, y + 32], fill=(0, 0, 0)); d.text((pb[0] + 6, y + 1), txt, font=F, fill=col)
        age = time.time() - box["t"]
        d.rectangle([0, H - 30, W, H], fill=(0, 0, 0)); d.text((8, H - 27), "영상 %.1f초 전 | 인식 한 번에 %.2f초 | 번호판 폭 80px 이상이어야 읽음 | 끝: q" % (age, box["dt"]), font=Fs, fill=(255, 255, 255) if age < 1.5 else (255, 80, 80))
        cv2.imshow("Go2 camera - plates", cv2.cvtColor(np.array(pil), cv2.COLOR_RGB2BGR))
        k = cv2.waitKey(60) & 0xFF
        if k in (27, ord("q")) or cv2.getWindowProperty("Go2 camera - plates", cv2.WND_PROP_VISIBLE) < 1: break
    cv2.destroyAllWindows(); os._exit(0)
if __name__ == "__main__":
    main()
