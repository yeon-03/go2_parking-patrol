"""로봇 앞 통로에 LiDAR 가 보는 점을 기록 (받기만 함):  python3 test/cloud_log.py [초=90] [기록.csv]
   한 줄 = 한 시점의 높이 띠 하나: t, odom x y yaw, 띠(높이 m), 점 수, 가장 가까운 앞 거리, 좌우 범위"""
import sys, math, time, csv, numpy as np, rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry
from sensor_msgs_py import point_cloud2 as pc2
secs = float(sys.argv[1]) if len(sys.argv) > 1 else 90.0; out = sys.argv[2] if len(sys.argv) > 2 else "cloud_log.csv"
rclpy.init(); n = rclpy.create_node("cloud_log"); q = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=1); B = {}
n.create_subscription(PointCloud2, "/go2/cloud_near", lambda m: B.__setitem__("c", m), q); n.create_subscription(Odometry, "/utlidar/robot_odom", lambda m: B.__setitem__("o", m), q)
f = open(out, "w", newline=""); w = csv.writer(f); w.writerow(["t", "ox", "oy", "oyaw_deg", "oz", "band", "n", "near", "ymin", "ymax"]); t0 = time.time()
while time.time() - t0 < secs:
    rclpy.spin_once(n, timeout_sec=0.2)
    if "c" not in B or "o" not in B: continue
    c = B.pop("c"); o = B["o"].pose.pose; yaw = math.atan2(2 * (o.orientation.w * o.orientation.z + o.orientation.x * o.orientation.y), 1 - 2 * (o.orientation.y ** 2 + o.orientation.z ** 2))
    P = np.array([[p[0], p[1], p[2]] for p in pc2.read_points(c, field_names=("x", "y", "z"), skip_nans=True)], float).reshape(-1, 3)
    if not len(P): continue
    d = P[:, :2] - [o.position.x, o.position.y]; cs, sn = math.cos(-yaw), math.sin(-yaw); bx = cs * d[:, 0] - sn * d[:, 1]; by = sn * d[:, 0] + cs * d[:, 1]; h = P[:, 2] - (o.position.z - 0.31)
    m = (bx > 0.2) & (bx < 2.2) & (abs(by) < 0.6); base = ["%.1f" % (time.time() - t0), "%.3f" % o.position.x, "%.3f" % o.position.y, "%.1f" % math.degrees(yaw), "%.3f" % o.position.z]
    any_ = False
    for lo in (0.2, 0.4, 0.6, 0.8, 1.0):
        k = m & (h >= lo) & (h < lo + 0.2)
        if k.sum(): w.writerow(base + [lo, int(k.sum()), "%.2f" % bx[k].min(), "%.2f" % by[k].min(), "%.2f" % by[k].max()]); any_ = True
    if not any_: w.writerow(base + ["", 0, "", "", ""])
    f.flush()
n.destroy_node(); rclpy.shutdown()
