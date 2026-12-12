#!/usr/bin/env python3
"""
estop_key — 노트북 키보드 비상정지 (화면 안 봐도 됨)

  ros2 run parking_guard estop_key
  아무 키나 누르면 → 비상정지 (/parking/cmd estop + 명령 토픽(기본 /go2/key_cmd_vel)에 0 을 3초 + Go2 StopMove)
  r → 정지 해제 (해제해도 바로 안 움직임. 대시보드에서 '순찰 재개'를 눌러야 감)   q → 끝
진짜 마지막 수단은 Go2 리모컨. 이건 보조
"""
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import String


def main():
    rclpy.init()
    n = rclpy.create_node("estop_key")
    cmd = n.create_publisher(String, "/parking/cmd", 10)
    n.declare_parameter("api_stopmove", 1003); n.declare_parameter("cmd_topic", "/go2/key_cmd_vel")
    vel = n.create_publisher(Twist, n.get_parameter("cmd_topic").value, 10)
    try:
        from go2_interfaces.msg import WebRtcReq
        rtc = n.create_publisher(WebRtcReq, "/webrtc_req", 10)
    except ImportError:
        WebRtcReq = rtc = None
    print("아무 키 = 비상정지 / r = 해제 / q = 끝")
    old = termios.tcgetattr(sys.stdin)
    stop_until = 0.0
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            if select.select([sys.stdin], [], [], 0.05)[0]:
                k = sys.stdin.read(1)
                if k == "q":
                    break
                if k == "r":
                    cmd.publish(String(data="clear_estop")); print("해제 (대시보드에서 순찰 재개)")
                    continue
                cmd.publish(String(data="estop")); stop_until = time.time() + 3.0
                if rtc is not None:
                    m = WebRtcReq(); m.topic = "rt/api/sport/request"; m.api_id = int(n.get_parameter("api_stopmove").value)
                    m.parameter = ""; m.priority = 1; rtc.publish(m)
                print("■ 비상정지")
            if time.time() < stop_until:
                vel.publish(Twist())
            rclpy.spin_once(n, timeout_sec=0)
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        rclpy.shutdown()
