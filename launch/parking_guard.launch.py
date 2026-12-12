"""
ros2 launch parking_guard parking_guard.launch.py [zones:=/경로/zones.yaml] [params:=/경로/params.yaml] [fake:=true]
  fake:=true  -> 로봇 대신 fake_scene 으로 가짜 카메라/LiDAR/TF (image_file 인자로 사진 지정, car_y 로 차 가로 위치)
  confirm_after_sec / urgent_confirm_sec -> 확정 기준 / 통로를 많이 막았을 때 확정 기준 (시연 때 짧게)
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory("parking_guard")
    zones = LaunchConfiguration("zones"); params = LaunchConfiguration("params")
    return LaunchDescription([
        DeclareLaunchArgument("zones", default_value=os.path.join(share, "config", "zones.yaml")),
        DeclareLaunchArgument("params", default_value=os.path.join(share, "config", "params.yaml")),
        DeclareLaunchArgument("fake", default_value="false"),
        DeclareLaunchArgument("image_file", default_value=""),
        DeclareLaunchArgument("confirm_after_sec", default_value="1800.0"),
        DeclareLaunchArgument("urgent_confirm_sec", default_value="600.0"),
        DeclareLaunchArgument("car_y", default_value="0.0"),            # fake 모드: 차 가로 위치
        Node(package="parking_guard", executable="fake_scene", name="fake_scene", output="screen",
             condition=IfCondition(LaunchConfiguration("fake")),
             parameters=[{"image_file": LaunchConfiguration("image_file"),
                          "car_y": ParameterValue(LaunchConfiguration("car_y"), value_type=float)}]),
        Node(package="parking_guard", executable="vehicle_observer", name="vehicle_observer", output="screen",
             parameters=[params, {"zones_file": zones}]),
        Node(package="parking_guard", executable="lap_tracker", name="lap_tracker", output="screen",
             parameters=[params, {"confirm_after_sec": ParameterValue(LaunchConfiguration("confirm_after_sec"), value_type=float),
                                  "urgent_confirm_sec": ParameterValue(LaunchConfiguration("urgent_confirm_sec"), value_type=float)}]),
        Node(package="parking_guard", executable="alarm", name="parking_alarm", output="screen",
             parameters=[params]),
    ])
