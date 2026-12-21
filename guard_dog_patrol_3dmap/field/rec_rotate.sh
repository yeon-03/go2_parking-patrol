#!/bin/bash
SEC=${1:-120}; OUT=~/map_sim/field/rot_$(date +%m%d_%H%M%S)
source ~/unitree_ros2/setup.sh >/dev/null 2>&1
echo "녹화 시작 → $OUT ($SEC 초)"
timeout --foreground -s INT $SEC ros2 bag record -o $OUT /utlidar/cloud /utlidar/imu /utlidar/robot_odom /sportmodestate </dev/null >/dev/null 2>&1
sleep 2; echo "녹화 끝: $OUT"; ros2 bag info $OUT 2>/dev/null | grep -E "Duration|Topic:"
