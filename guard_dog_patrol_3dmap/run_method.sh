#!/bin/bash
BAG=$(realpath "$1"); M=$2; NAME=$3; JUNK=$4; HERE=$(cd "$(dirname "$0")" && pwd); OUT=$HERE/results2/$NAME; rm -rf "$OUT"; mkdir -p "$OUT"
source /opt/ros/humble/setup.bash; source ~/ext_src/pl_ws/install/setup.bash
export ROS_DOMAIN_ID=${DOMAIN:-90} ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp PYTHONNOUSERSITE=1
T=$HERE/tools; PIDS=()
bg() { "$@" >> "$OUT/nodes.log" 2>&1 & PIDS+=($!); }
static_tf() { bg ros2 run tf2_ros static_transform_publisher --x 0.28945 --z -0.046825 --pitch 2.8782 --frame-id base_link --child-frame-id utlidar_lidar --ros-args -p use_sim_time:=true; }
JF=""; [ "$JUNK" = junk ] && JF="--junk"
case $M in
  glim)
    CFG=$HERE/glim_cfg; if [ "$JUNK" = junk ]; then CFG=$HERE/glim_cfg_junk; fi; [ -n "$GLIMCFG" ] && CFG=$HERE/$GLIMCFG
    ( source ~/ext_src/glim_ws/install/setup.bash; export LD_LIBRARY_PATH=$HOME/ext_install/lib:$LD_LIBRARY_PATH
      ros2 run glim_ros glim_rosbag "$BAG" --ros-args -p config_path:=$CFG -p dump_path:=$OUT/dump -p auto_quit:=true ) > "$OUT/nodes.log" 2>&1
    echo "끝: $OUT"; exit 0 ;;
  pointlio)
    bg ros2 run point_lio pointlio_mapping --ros-args --params-file $HERE/pointlio_sim.yaml
    bg python3 $T/pose_recorder.py $OUT/est.npy --odom /aft_mapped_to_init
    TOPICS="/utlidar/cloud /utlidar/imu" ;;
  rtab)
    static_tf
    bg python3 $T/struct_filter.py --parent odom $JF
    bg ros2 launch $HERE/rtabmap_bag.launch.py db:=$OUT/map.db odom_frame:=odom
    bg python3 $T/pose_recorder.py $OUT/est.npy --tf map base_link
    TOPICS="/utlidar/cloud /utlidar/imu /utlidar/robot_odom /tf" ;;
  combo)
    static_tf
    bg ros2 run point_lio pointlio_mapping --ros-args --params-file $HERE/pointlio_sim.yaml
    bg python3 $T/pl_to_tf.py
    bg python3 $T/struct_filter.py --parent pl_odom --zoff 0.31 $JF
    bg ros2 launch $HERE/rtabmap_bag.launch.py db:=$OUT/map.db odom_frame:=pl_odom
    bg python3 $T/pose_recorder.py $OUT/est.npy --tf map base_link
    bg python3 $T/pose_recorder.py $OUT/est_pl.npy --odom /aft_mapped_to_init
    TOPICS="/utlidar/cloud /utlidar/imu" ;;
esac
sleep 4
ros2 bag play "$BAG" --clock 100 --topics $TOPICS > "$OUT/play.log" 2>&1
sleep 4
for p in "${PIDS[@]}"; do pkill -INT -P $p 2>/dev/null; kill -INT $p 2>/dev/null; done; sleep 4
for p in "${PIDS[@]}"; do pkill -KILL -P $p 2>/dev/null; kill -KILL $p 2>/dev/null; done; wait 2>/dev/null
echo "끝: $OUT"
