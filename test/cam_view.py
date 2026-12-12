"""로봇 카메라 + ArUco 마커 표시 창 (받기만 함):  python3 test/cam_view.py   끝: q
   테두리·번호 = 이 창이 직접 찾은 마커 (순찰에 쓰는 10~13 은 초록, 그 밖의 번호는 빨강)
   아래 줄 = 순찰 프로그램의 marker_node 가 실제로 쓴 값 (번호, 거리, 좌우)
   화면에 그린 그대로를 2초마다 ~/parking_guard_logs/cam_view_last.jpg 로 저장 (창이 제대로 그리는지 확인용)"""
import os, time, json, threading, numpy as np, cv2, rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String

USED = {10, 11, 12, 13}
SAVE = os.path.expanduser("~/parking_guard_logs/cam_view_last.jpg")
det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), cv2.aruco.DetectorParameters())
rclpy.init(); n = rclpy.create_node("cam_view"); B = {"img": None, "t": 0.0, "obs": [], "to": 0.0, "saved": 0.0, "yolo": None, "ty": 0.0, "veh": [], "tv": 0.0}


def on(m):
    B["img"] = cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_COLOR); B["t"] = time.time()


def on_obs(m):
    try:
        B["obs"] = json.loads(m.data); B["to"] = time.time()
    except Exception:
        pass


n.create_subscription(CompressedImage, "/camera/image_raw/compressed", on,
                      QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1))
n.create_subscription(String, "/parking/marker_obs", on_obs, 10)


def on_yolo(m):                      # vehicle_observer 가 그린 차·번호판 박스 영상 (약 1초에 한 장)
    try:
        B["yolo"] = cv2.cvtColor(np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3), cv2.COLOR_RGB2BGR); B["ty"] = time.time()
    except Exception:
        pass


def on_veh(m):
    try:
        B["veh"] = json.loads(m.data).get("observations", []); B["tv"] = time.time()
    except Exception:
        pass


n.create_subscription(Image, "/parking/debug_image", on_yolo, 2)
n.create_subscription(String, "/parking/observations", on_veh, 10)
try:
    from PIL import Image as PI, ImageDraw, ImageFont
    import subprocess
    FONT = ImageFont.truetype(subprocess.run(["fc-match", "-f", "%{file}", ":lang=ko"], capture_output=True, text=True).stdout.strip(), 34)
except Exception:
    FONT = None


def put_ko(img, txt, x, y, col):
    if FONT is None:
        cv2.putText(img, txt.encode("ascii", "replace").decode(), (x, y + 30), cv2.FONT_HERSHEY_SIMPLEX, 1.0, col, 2); return img
    im = PI.fromarray(img); ImageDraw.Draw(im).text((x, y), txt, font=FONT, fill=col); return np.array(im)
threading.Thread(target=lambda: rclpy.spin(n), daemon=True).start()
cv2.namedWindow("Go2 camera", cv2.WINDOW_NORMAL); cv2.resizeWindow("Go2 camera", 960, 540)
while True:
    img = B["img"].copy() if B["img"] is not None else np.zeros((720, 1280, 3), np.uint8); age = time.time() - B["t"]
    if B["img"] is not None:
        cs, ids, _ = det.detectMarkers(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
        for c, i in zip(cs, [] if ids is None else ids.flatten()):
            col = (60, 220, 60) if int(i) in USED else (60, 60, 255); p = c.reshape(-1, 2).astype(np.int32)
            cv2.polylines(img, [p], True, col, 5)
            x, y = int(p[:, 0].min()), max(34, int(p[:, 1].min()) - 12)
            cv2.rectangle(img, (x - 4, y - 30), (x + 110, y + 8), (0, 0, 0), -1)
            cv2.putText(img, "ID %d" % i, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 1.0, col, 3)
    H, W = img.shape[:2]; cv2.rectangle(img, (0, H - 40), (W, H), (0, 0, 0), -1)
    fresh = time.time() - B["to"] < 1.0
    txt = "patrol sees: " + ("  ".join("ID%d %.1fm side%+.2f" % (o["id"], o.get("dist", 0), o.get("by", 0)) for o in B["obs"]) if fresh else "no marker")
    cv2.putText(img, txt, (12, H - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (60, 220, 60) if fresh else (255, 255, 255), 2)
    if B["yolo"] is not None and time.time() - B["ty"] < 3.0:        # 오른쪽 위: YOLO 가 본 화면 (차 = 하늘색/빨강, 번호판 = 초록)
        sm = cv2.resize(B["yolo"], (640, 360)); img[0:360, W - 640:W] = sm
        cv2.rectangle(img, (W - 640, 0), (W - 1, 360), (0, 220, 255), 3)
        cv2.rectangle(img, (W - 640, 360), (W, 410), (0, 0, 0), -1)
        veh = [o for o in B["veh"] if o.get("kind") == "vehicle"] if time.time() - B["tv"] < 3.0 else []
        pl = [o["plate"] for o in veh if o.get("plate")]
        img = put_ko(img, "YOLO 차 %d대  번호판: %s" % (len(veh), " ".join(pl) if pl else "-"), W - 630, 366, (60, 220, 60) if pl else (255, 255, 255))
    if age > 1.5:
        cv2.putText(img, "no image %.0fs" % min(age, 999), (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)
    cv2.imshow("Go2 camera", img)
    if time.time() - B["saved"] > 2.0:
        B["saved"] = time.time(); cv2.imwrite(SAVE, img)
    if (cv2.waitKey(80) & 0xFF) in (27, ord("q")) or cv2.getWindowProperty("Go2 camera", cv2.WND_PROP_VISIBLE) < 1:
        break
cv2.destroyAllWindows(); os._exit(0)
