"""번호판이 어느 거리·각도까지 읽히는지 기록 (받기만 함):  python3 test/plate_log.py [초=180] [기록.csv]
   사람이 컨트롤러로 로봇을 옮기는 동안 장면마다: 번호판 폭·높이 px, 읽힘 여부, odom 위치·방향"""
import sys, os, time, math, csv
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, ROOT + "/parking_guard/plate")
import numpy as np, cv2, rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CompressedImage
from nav_msgs.msg import Odometry
from plate_pipeline import PlatePipeline
def main():
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 180.0; out = sys.argv[2] if len(sys.argv) > 2 else "plate_log.csv"
    pp = PlatePipeline(); rclpy.init(); n = rclpy.create_node("plate_log")
    q = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1); box = {"img": None, "od": None}
    def on_img(m): box["img"] = cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_COLOR)
    def on_od(m):
        p, o = m.pose.pose.position, m.pose.pose.orientation
        box["od"] = (p.x, p.y, math.atan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y * o.y + o.z * o.z)))
    n.create_subscription(CompressedImage, "/camera/image_raw/compressed", on_img, q); n.create_subscription(Odometry, "/utlidar/robot_odom", on_od, q)
    f = open(out, "w", newline=""); wr = csv.writer(f); wr.writerow(["t", "ox", "oy", "oyaw_deg", "cx", "w", "h", "valid", "text", "conf", "reason"]); t0 = time.time(); k = 0
    while time.time() - t0 < secs:
        rclpy.spin_once(n, timeout_sec=0.2)
        if box["img"] is None: continue
        img, box["img"] = box["img"], None; od = box["od"] or (float("nan"),) * 3
        for r in pp(cv2.cvtColor(img, cv2.COLOR_BGR2RGB)):
            pb = r.get("plate_box")
            if pb is None: continue
            wr.writerow(["%.1f" % (time.time() - t0), "%.3f" % od[0], "%.3f" % od[1], "%.1f" % math.degrees(od[2]), "%.0f" % ((pb[0] + pb[2]) / 2), "%.0f" % (pb[2] - pb[0]), "%.0f" % (pb[3] - pb[1]),
                         int(bool(r.get("valid"))), r.get("text") or "", "%.2f" % (r.get("conf") or 0), r.get("reason") or ""]); k += 1
        f.flush()
    print("기록 %d줄 → %s" % (k, out)); n.destroy_node(); rclpy.shutdown()
if __name__ == "__main__":
    main()
