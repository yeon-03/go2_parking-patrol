"""로봇 카메라로 번호판이 읽히는지 보기 (받기만 함, 로봇에 명령 안 보냄):  python3 test/plate_peek.py [초=6] [저장.jpg]
   차·번호판 위치(화면 좌우 각도), 번호판 폭 px, 읽힌 글자, 그리고 정면 LiDAR 점까지 거리"""
import sys, os, time, math, collections
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, ROOT + "/parking_guard/plate")
import numpy as np, cv2, rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CompressedImage, PointCloud2
from sensor_msgs_py import point_cloud2 as pc2
from plate_pipeline import PlatePipeline
HFOV = 79.0
def main():
    secs = float(sys.argv[1]) if len(sys.argv) > 1 else 6.0; save = sys.argv[2] if len(sys.argv) > 2 else None
    pp = PlatePipeline(); rclpy.init(); n = rclpy.create_node("plate_peek")
    q = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1); box = {"img": None, "n": 0, "cloud": None, "frame": ""}
    def on_img(m): box["img"] = cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_COLOR); box["n"] += 1
    def on_cloud(m): box["cloud"] = np.array([[p[0], p[1], p[2]] for p in pc2.read_points(m, field_names=("x", "y", "z"), skip_nans=True)], float).reshape(-1, 3); box["frame"] = m.header.frame_id
    n.create_subscription(CompressedImage, "/camera/image_raw/compressed", on_img, q); n.create_subscription(PointCloud2, "/go2/cloud_near", on_cloud, q)
    t0 = time.time(); used = 0; reads = collections.Counter(); widths = []; cars = []; last = None; fails = collections.Counter()
    while time.time() - t0 < secs:
        rclpy.spin_once(n, timeout_sec=0.2)
        if box["img"] is None: continue
        img, box["img"] = box["img"], None; used += 1; last = img.copy(); H, W = img.shape[:2]; f = (W / 2) / math.tan(math.radians(HFOV / 2))
        for r in pp(cv2.cvtColor(img, cv2.COLOR_BGR2RGB)):
            cb, pb = r.get("car_box"), r.get("plate_box")
            if cb is not None: cars.append((math.degrees(math.atan(((cb[0] + cb[2]) / 2 - W / 2) / f)), cb[2] - cb[0]))
            if pb is None: continue
            ang = math.degrees(math.atan(((pb[0] + pb[2]) / 2 - W / 2) / f)); widths.append((round(ang / 5) * 5, pb[2] - pb[0]))
            if r.get("valid"): reads[(round(ang / 5) * 5, r["text"])] += 1
            else: fails[(round(ang / 5) * 5, r.get("reason") or "?")] += 1
            cv2.rectangle(last, (int(pb[0]), int(pb[1])), (int(pb[2]), int(pb[3])), (0, 255, 0) if r.get("valid") else (0, 0, 255), 2)
    print("영상 %d장 받음, %d장 읽어 봄, 크기 %s" % (box["n"], used, None if last is None else "%dx%d" % (last.shape[1], last.shape[0])))
    by = collections.defaultdict(list)
    for a, w in widths: by[a].append(w)
    for a in sorted(by):
        ok = {k[1]: v for k, v in reads.items() if k[0] == a}; ng = {k[1]: v for k, v in fails.items() if k[0] == a}
        print("  번호판 @화면 %+d°: 폭 %d px (%d번 잡힘) | 읽음 %s | 실패 %s" % (a, np.median(by[a]), len(by[a]), ok or "-", ng or "-"))
    if not by: print("  번호판을 한 번도 못 찾음. 차는 %d번 잡힘 %s" % (len(cars), sorted({round(c[0] / 10) * 10 for c in cars})))
    c = box["cloud"]
    if c is None: print("  LiDAR: 못 받음")
    else: print("  LiDAR: 점 %d개, 좌표계 %s, 원점에서 가장 먼 점 %.2f m" % (len(c), box["frame"], np.hypot(c[:, 0], c[:, 1]).max() if len(c) else 0))
    if save and last is not None: cv2.imwrite(save, last); print("  저장:", save)
    n.destroy_node(); rclpy.shutdown()
if __name__ == "__main__":
    main()
