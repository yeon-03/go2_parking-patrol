#!/bin/bash
OUT=$HOME/map_sim/field/res/map3d_$(date +%m%d_%H%M%S); mkdir -p $OUT
source ~/unitree_ros2/setup.sh >/dev/null; export PYTHONNOUSERSITE=1
read X Y Z QX QY QZ QW < $HOME/map_sim/field/lidar_tf.txt; PIDS=()
bg() { "$@" >> $OUT/nodes.log 2>&1 & PIDS+=($!); }
bg ros2 run tf2_ros static_transform_publisher --x $X --y $Y --z $Z --qx $QX --qy $QY --qz $QZ --qw $QW --frame-id base_link --child-frame-id utlidar_lidar
bg python3 $HOME/map_sim/field/odom_tf.py
bg ros2 run robot_state_publisher robot_state_publisher --ros-args --params-file $HOME/map_sim/field/go2_rsp.yaml
bg python3 $HOME/map_sim/field/joint_states_live.py
bg python3 $HOME/map_sim/tools/struct_filter.py --parent odom --junk --live --min-range 0.65
bg ros2 launch $HOME/map_sim/rtabmap_bag.launch.py db:=$OUT/map.db odom_frame:=odom sim:=false
[ -z "$NORVIZ" ] && bg rviz2 -d $HOME/map_sim/field/map3d_live.rviz
[ -z "$NOCAM" ] && bg python3 $HOME/map_sim/field/cam_view_wired.py
timeout --foreground -s INT 3600 ros2 bag record -o $OUT/bag /utlidar/cloud /utlidar/imu /utlidar/robot_odom /sportmodestate </dev/null >/dev/null 2>&1 & PR=$!
stop() { kill -INT $PR 2>/dev/null; for p in "${PIDS[@]}"; do pkill -INT -P $p; kill -INT $p; done 2>/dev/null; sleep 4
         for p in "${PIDS[@]}"; do pkill -KILL -P $p; kill -KILL $p; done 2>/dev/null; wait $PR 2>/dev/null; echo "저장: $OUT (map.db, bag)"; exit; }
trap stop INT TERM
echo "3D 지도 실시간 시작 (받기만). RViz 창에서 지도 확인. 끝내려면 이 터미널에서 Ctrl+C"
while true; do sleep 5; n=$(grep -c "rtabmap (" $OUT/nodes.log 2>/dev/null); echo "  $(date +%T) 지도 갱신 ${n}회"; done
