#!/usr/bin/env python3

import os, sys, json, math, socket, struct, time, threading, csv, numpy as np, rclpy
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from geometry_msgs.msg import PoseStamped
from unitree_api.msg import Request
if "cyclone_local" not in os.environ.get("CYCLONEDDS_URI", ""): sys.exit("가상 로봇 중계는 노트북 안(cyclone_local.xml)에서만 실행")
SCALE = float(os.environ.get("ODOM_SCALE", "0.83")); LOG = sys.argv[1] if len(sys.argv) > 1 else "/dev/null"
rclpy.init(); n = rclpy.create_node("isaac_relay")
p_cloud = n.create_publisher(PointCloud2, "/utlidar/cloud", qos_profile_sensor_data); p_odom = n.create_publisher(Odometry, "/utlidar/robot_odom", qos_profile_sensor_data)
p_true = n.create_publisher(PoseStamped, "/sim/true_pose", 10)
S = {"tgt": [0.0, 0.0, 0.0], "t_tgt": 0.0, "v": [0.0, 0.0, 0.0], "prev": None, "odom": [0.0, 0.0, 0.0], "moves": 0, "stops": 0}
def on_req(m):
    a = m.header.identity.api_id
    if a == 1008:
        d = json.loads(m.parameter); v = [float(d.get("x", 0)), float(d.get("y", 0)), float(d.get("z", 0))]
        if abs(v[0]) < 0.15 and abs(v[1]) < 0.15 and abs(v[2]) < 0.2: v = [0.0, 0.0, 0.0]
        S["tgt"] = v; S["t_tgt"] = time.time(); S["moves"] += 1
    elif a == 1003: S["tgt"] = [0.0, 0.0, 0.0]; S["stops"] += 1
n.create_subscription(Request, "/api/sport/request", on_req, 10)
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); sock.bind(("127.0.0.1", 47001)); sock.settimeout(0.5)
to_isaac = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
FIELDS = [PointField(name=k, offset=o, datatype=7, count=1) for k, o in (("x", 0), ("y", 4), ("z", 8), ("intensity", 16))] +\
         [PointField(name="ring", offset=20, datatype=4, count=1), PointField(name="time", offset=24, datatype=7, count=1)]
def ctrl():
    while rclpy.ok():
        if time.time() - S["t_tgt"] > 1.0: S["tgt"] = [0.0, 0.0, 0.0]
        a = 0.02 / 0.3; S["v"] = [v + a * (t - v) for v, t in zip(S["v"], S["tgt"])]
        to_isaac.sendto(struct.pack("<ddd", *S["v"]), ("127.0.0.1", 47002)); time.sleep(0.02)
threading.Thread(target=ctrl, daemon=True).start(); threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()
LF = open(LOG, "w"); lw = csv.writer(LF); lw.writerow(["t", "true_x", "true_y", "true_yaw", "odom_x", "odom_y", "odom_yaw"]); last_log = 0.0
print("isaac_relay 시작 — Isaac 기다리는 중", flush=True); got = False
while rclpy.ok():
    try: d, _ = sock.recvfrom(70000)
    except socket.timeout: continue
    if not got: print("Isaac 연결됨", flush=True); got = True
    stamp = n.get_clock().now().to_msg()
    if d[:1] == b"P":
        t, x, y, yaw = struct.unpack("<dddd", d[1:33])
        if S["prev"] is not None:
            px, py, pyaw = S["prev"]; c, s = math.cos(pyaw), math.sin(pyaw); dx, dy = x - px, y - py
            bx, by = c * dx + s * dy, -s * dx + c * dy; dyaw = (yaw - pyaw + math.pi) % (2 * math.pi) - math.pi
            o = S["odom"]; oc, os_ = math.cos(o[2]), math.sin(o[2])
            o[0] += SCALE * (oc * bx - os_ * by); o[1] += SCALE * (os_ * bx + oc * by); o[2] += dyaw
        S["prev"] = (x, y, yaw); o = S["odom"]
        m = Odometry(); m.header.stamp = stamp; m.header.frame_id = "odom"; m.child_frame_id = "base_link"
        m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z = o[0], o[1], 0.32
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(o[2] / 2), math.cos(o[2] / 2); p_odom.publish(m)
        tp = PoseStamped(); tp.header.stamp = stamp; tp.header.frame_id = "map"; tp.pose.position.x, tp.pose.position.y = x, y
        tp.pose.orientation.z, tp.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2); p_true.publish(tp)
        if t - last_log > 0.2: lw.writerow([f"{t:.2f}", f"{x:.3f}", f"{y:.3f}", f"{yaw:.4f}", f"{o[0]:.3f}", f"{o[1]:.3f}", f"{o[2]:.4f}"]); last_log = t; LF.flush()
    elif d[:1] == b"C":
        t, x, y, yaw, k = struct.unpack("<ddddI", d[1:37]); P = np.frombuffer(d[37:37 + 12 * k], np.float32).reshape(-1, 3)
        buf = np.zeros(len(P), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("_p", "<f4"), ("i", "<f4"), ("r", "<u2"), ("_q", "<u2"), ("t", "<f4"), ("_r", "<f4")])
        buf["x"], buf["y"], buf["z"] = P[:, 0], P[:, 1], P[:, 2]; buf["i"] = 100; buf["r"] = 1; buf["t"] = np.linspace(0, 0.062, len(P))
        m = PointCloud2(); m.header.stamp = stamp; m.header.frame_id = "utlidar_lidar"; m.height = 1; m.width = len(P)
        m.fields = FIELDS; m.is_bigendian = False; m.point_step = 32; m.row_step = 32 * len(P); m.is_dense = True; m.data = buf.tobytes(); p_cloud.publish(m)
