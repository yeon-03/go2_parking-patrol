"""받기만 하는 기록기: 차 인식 화면(/parking/debug_image)을 1초에 한 장 jpg 로, 마커 원본(/parking/marker_raw)을 txt 로 저장.
   사용: python3 tools/rec_debug.py <저장 폴더>      (로봇으로는 아무것도 안 보냄)"""
import os, sys, time
import cv2, numpy as np, rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

out = sys.argv[1]; os.makedirs(out, exist_ok=True)
rclpy.init(); n = Node("rec_debug"); last = [0.0]; f = open(os.path.join(out, "marker_raw.txt"), "a")


def on_img(m):
    t = time.time()
    if t - last[0] < 1.0:
        return
    last[0] = t
    ch = 3 if m.encoding in ("bgr8", "rgb8") else 1
    a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step // ch if ch == 1 else m.step // 3, ch)[:, :m.width]
    if m.encoding == "rgb8":
        a = a[:, :, ::-1]
    cv2.imwrite(os.path.join(out, "%.1f.jpg" % t), a, [cv2.IMWRITE_JPEG_QUALITY, 80])


def on_mk(m):
    f.write("%.2f %s\n" % (time.time(), m.data)); f.flush()


n.create_subscription(Image, "/parking/debug_image", on_img, 2)
n.create_subscription(String, "/parking/marker_raw", on_mk, 10)
try:
    rclpy.spin(n)
except KeyboardInterrupt:
    pass
