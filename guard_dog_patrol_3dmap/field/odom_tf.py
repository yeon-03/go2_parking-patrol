#!/usr/bin/env python3

import rclpy
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
rclpy.init(); n = rclpy.create_node("odom_tf"); br = TransformBroadcaster(n)
def cb(m):
    t = TransformStamped(); t.header = m.header; t.header.frame_id = "odom"; t.child_frame_id = "base_link"
    p = m.pose.pose.position; t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = p.x, p.y, p.z
    t.transform.rotation = m.pose.pose.orientation; br.sendTransform(t)
n.create_subscription(Odometry, "/utlidar/robot_odom", cb, qos_profile_sensor_data); rclpy.spin(n)
