#!/usr/bin/env python3

import os, sys, json, math, subprocess, time, numpy as np, rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import Float32
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from scipy.ndimage import distance_transform_edt
from tf2_ros import Buffer, TransformListener
from scipy.spatial.transform import Rotation as Rot
SIM = "--sim" in sys.argv; START = json.load(open(sys.argv[1])); NAV = sys.argv[2]; LOG = sys.argv[3]
rclpy.init(); n = rclpy.create_node("amcl_gate", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=SIM)])

S = {"cov": None, "dist": None, "info": None, "match": 0.0, "ok_since": None, "nav": False, "sent": 0, "log": open(LOG, "w")}
S["log"].write("t,x,y,yaw_deg,std_xy,std_yaw_deg,match\n")
pub = n.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
def send_init():
    m = PoseWithCovarianceStamped(); m.header.frame_id = "map"; m.header.stamp = n.get_clock().now().to_msg()
    m.pose.pose.position.x, m.pose.pose.position.y = START["x"], START["y"]
    m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(START["yaw"] / 2), math.cos(START["yaw"] / 2)
    c = [0.0] * 36; c[0] = c[7] = 0.25 ** 2; c[35] = math.radians(10) ** 2; m.pose.covariance = c; pub.publish(m)
def on_map(m):
    g = np.array(m.data).reshape(m.info.height, m.info.width); S["dist"] = distance_transform_edt(g != 100) * m.info.resolution; S["info"] = m.info
def on_pose(m):
    c = m.pose.covariance; p = m.pose.pose; yaw = 2 * math.atan2(p.orientation.z, p.orientation.w)
    sxy = math.sqrt(max(c[0], c[7])); syaw = math.degrees(math.sqrt(c[35])); S["cov"] = (p.position.x, p.position.y, yaw, sxy, syaw)
qm = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
n.create_subscription(OccupancyGrid, "/map", on_map, qm); n.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", on_pose, 10)
n.create_subscription(Float32, "/loc/match", lambda m: S.__setitem__("match", m.data), 10)
last = 0.0
while rclpy.ok():
    rclpy.spin_once(n, timeout_sec=0.1); now = time.time()
    if not os.environ.get("GLOBAL") and S["sent"] < 3 and S["dist"] is not None and now - last > 2.0: send_init(); S["sent"] += 1; last = now; print("시작 위치를 AMCL 에 보냄", flush=True)
    if not S["nav"] and (S["sent"] >= 1 or os.environ.get("GLOBAL")) and S["dist"] is not None:
        print(">>> Nav2 시작 (로봇 명령은 go2_cmd_bridge 에서 g 를 눌러야 나감)", flush=True); subprocess.Popen(["bash", NAV]); S["nav"] = True
    if S["cov"] and now - S.get("pr", 0) > 1.0:
        x, y, yaw, sxy, syaw = S["cov"]; S["pr"] = now; good = sxy < 0.25 and syaw < 8 and S["match"] > 0.7
        S["log"].write(f"{n.get_clock().now().nanoseconds*1e-9:.2f},{x:.3f},{y:.3f},{math.degrees(yaw):.1f},{sxy:.3f},{syaw:.2f},{S['match']:.2f}\n"); S["log"].flush()
        S["ok_since"] = (S["ok_since"] or now) if good else None
        st = ("위치 좋음" if good else "위치 불안정 — 조금 움직이거나 2D Pose Estimate") + (" | Nav2 켜짐" if S["nav"] else "")
        print(f"AMCL 위치 ({x:6.2f},{y:6.2f}) {math.degrees(yaw):6.1f}° | 흩어짐 {sxy*100:4.1f} cm, {syaw:4.1f}° | 지도 일치 {S['match']*100:3.0f}% | {st}", flush=True)
        if not S["nav"] and S["ok_since"] and now - S["ok_since"] >= 5:
            pass
