#!/usr/bin/env python3

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from unitree_go.msg import LowState
NAMES = [f"{l}_{j}_joint" for l in ("FR", "FL", "RR", "RL") for j in ("hip", "thigh", "calf")]
rclpy.init(); n = rclpy.create_node("go2_joint_states"); pub = n.create_publisher(JointState, "/joint_states", 10); last = [0.0]
def cb(m):
    now = n.get_clock().now()
    if now.nanoseconds * 1e-9 - last[0] < 0.033: return
    last[0] = now.nanoseconds * 1e-9
    js = JointState(); js.header.stamp = now.to_msg(); js.name = NAMES; js.position = [float(m.motor_state[i].q) for i in range(12)]; pub.publish(js)
n.create_subscription(LowState, "/lowstate", cb, qos_profile_sensor_data); rclpy.spin(n)
