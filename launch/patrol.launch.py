"""
지하주차장 순찰 (지도 없이, 출발점 기준) — 노트북에서 실행. go2_ros2_sdk 는 따로 먼저 켜 둠

  ros2 launch parking_guard patrol.launch.py                    실제 로봇
  ros2 launch parking_guard patrol.launch.py sim:=true          로봇 없이 가짜 주차장 (전체 흐름 확인)
  ros2 launch parking_guard patrol.launch.py plates:=false      순찰만 (네모 돌기·정지·회피·마커 보정, 번호판 끔)
  인자: site:=/경로/site.yaml  params:=/경로/params.yaml  record:=true (rosbag 자동 저장)
        confirm_after_sec:=1800 (불법주차 확정 기준, 시연은 대시보드 '30분 경과' 버튼)

  관제 화면: http://<노트북 IP>:8080   (같은 와이파이의 폰에서도)
"""
import os
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory("parking_guard")
    site, params, sim = LaunchConfiguration("site"), LaunchConfiguration("params"), LaunchConfiguration("sim")
    logs = os.path.expanduser("~/parking_guard_logs")
    bag = os.path.join(logs, "bags", time.strftime("patrol_%Y%m%d_%H%M%S"))
    sim_origin = os.path.join(logs, "origin_sim.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("site", default_value=os.path.join(share, "config", "site.yaml")),
        DeclareLaunchArgument("params", default_value=os.path.join(share, "config", "params.yaml")),
        DeclareLaunchArgument("sim", default_value="false"),
        DeclareLaunchArgument("record", default_value="false"),
        DeclareLaunchArgument("confirm_after_sec", default_value="1800.0"),
        DeclareLaunchArgument("observer", default_value="true"),     # false 면 카메라 인식 끔 (주행만 시험)
        DeclareLaunchArgument("plates", default_value="true"),       # false 면 순찰만 (번호판 보러 가지 않음, 차 인식도 끔)
        DeclareLaunchArgument("yaw_source", default_value="tf"),     # imu: go2_link 가 /go2/imu 를 낼 때 (docs/go2_link_IMU추가.md)

        Node(package="parking_guard", executable="sim_world", name="sim_world", output="screen",
             condition=IfCondition(sim), parameters=[{"site_file": site}]),
        Node(package="parking_guard", executable="origin_node", name="origin_node", output="screen",
             parameters=[params, {"state_file": PythonExpression(["'", sim_origin, "' if '", sim, "' == 'true' else '",
                                                                  os.path.join(logs, "origin.yaml"), "'"])}]),
        Node(package="parking_guard", executable="vehicle_observer", name="vehicle_observer", output="screen",
             condition=IfCondition(PythonExpression(["'", sim, "' != 'true' and '", LaunchConfiguration("observer"), "' == 'true' and '",
                                                     LaunchConfiguration("plates"), "' == 'true'"])),
             parameters=[params, {"site_file": site}]),
        Node(package="parking_guard", executable="marker_node", name="marker_node", output="screen",
             condition=UnlessCondition(sim), parameters=[params, {"site_file": site}]),
        Node(package="parking_guard", executable="patrol_node", name="patrol_node", output="screen",
             parameters=[params, {"site_file": site, "use_webrtc": PythonExpression(["'", sim, "' != 'true'"]),
                                  "p_plates": PythonExpression(["'", LaunchConfiguration("plates"), "' == 'true'"]),
                                  "yaw_source": LaunchConfiguration("yaw_source")}]),
        Node(package="parking_guard", executable="lap_tracker", name="lap_tracker", output="screen",
             parameters=[params, {"confirm_after_sec": ParameterValue(LaunchConfiguration("confirm_after_sec"), value_type=float),
                                  "log_dir": PythonExpression(["'", os.path.join(logs, "sim"), "' if '", sim, "' == 'true' else '", logs, "'"])}]),
        Node(package="parking_guard", executable="alarm", name="parking_alarm", output="screen", parameters=[params]),
        Node(package="parking_guard", executable="dashboard_server", name="dashboard_server", output="screen",
             parameters=[params, {"site_file": site}]),
        ExecuteProcess(condition=IfCondition(LaunchConfiguration("record")), output="screen",
                       cmd=["ros2", "bag", "record", "-o", bag, "/parking/observations", "/parking/notice",
                            "/parking/patrol_state", "/parking/changes", "/parking/tracks", "/go2/key_cmd_vel", "/tf", "/tf_static",
                            "/go2/cloud_near", "/utlidar/robot_odom", "/go2/imu", "/camera/camera_info", "/parking/marker_raw",
                            "/parking/marker_obs", "/parking/debug_image"]),
    ])
