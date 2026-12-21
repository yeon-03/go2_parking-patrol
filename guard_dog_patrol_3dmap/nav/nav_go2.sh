#!/bin/bash
H=$HOME/map_sim/nav; MAP=${MAP:-$H/garage_v2}; BAG=""; ISAAC=""; [ "$1" = "--bag" ] && BAG=$(realpath "$2"); [ "$1" = "--isaac" ] && ISAAC=1
LOG=$H/logs/$(date +%m%d_%H%M%S); mkdir -p $LOG
source /opt/ros/humble/setup.bash; source ~/unitree_ros2/cyclonedds_ws/install/setup.bash
if [ -n "$BAG" ]; then export ROS_DOMAIN_ID=161 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$H/cyclone_local.xml; unset ROS_LOCALHOST_ONLY; S=true; SIMF=--sim
elif [ -n "$ISAAC" ]; then export ROS_DOMAIN_ID=161 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$H/cyclone_local.xml; unset ROS_LOCALHOST_ONLY; S=false; SIMF=""
else source ~/unitree_ros2/setup.sh >/dev/null; S=false; SIMF=""; fi
export SIMT=$S; PIDS=()
bg() { "$@" >> $LOG/nodes.log 2>&1 & PIDS+=($!); }
NAVPAT="nav2_go2.yaml|lifecycle_manager_nav|nav2_up.sh|isaac_go2_live|isaac_relay"
stop() { echo; echo "종료 중..."; pkill -INT -f "$NAVPAT"; for p in "${PIDS[@]}"; do pkill -INT -P $p 2>/dev/null; kill -INT $p 2>/dev/null; done; sleep 3
         pkill -KILL -f "$NAVPAT"; for p in "${PIDS[@]}"; do pkill -KILL -P $p 2>/dev/null; kill -KILL $p 2>/dev/null; done; echo "기록: $LOG"; exit 0; }
trap stop INT TERM
if [ -n "$ISAAC" ]; then
  bg python3 $HOME/map_sim/isaac/isaac_relay.py $LOG/true_vs_odom.csv
  ( $HOME/map_sim/isaac/run_isaac.sh $HOME/map_sim/isaac/isaac_go2_live.py --map $MAP ${VOX:+--vox $VOX} > $LOG/isaac.log 2>&1 ) & PIDS+=($!)
  echo "Isaac 가상 Go2 준비 중 (1~2분)..."; for i in $(seq 150); do grep -q ISAAC_LIVE_READY $LOG/isaac.log 2>/dev/null && break; sleep 2; done
  grep -E "장면|READY" $LOG/isaac.log
fi
bg python3 $H/go2_loc_bridge.py $SIMF
bg ros2 run nav2_map_server map_server --ros-args --params-file $H/amcl_go2.yaml -p yaml_filename:=$MAP.yaml -p use_sim_time:=$S
bg ros2 run nav2_amcl amcl --ros-args --params-file $H/amcl_go2.yaml -p use_sim_time:=$S
NAVMAP=${MAP}_nav.yaml; [ -f $NAVMAP ] || NAVMAP=$MAP.yaml
bg ros2 run nav2_map_server map_server --ros-args -r __node:=nav_map_server -r map:=nav_map -p yaml_filename:=$NAVMAP -p frame_id:=map -p use_sim_time:=$S
bg python3 $H/patrol_obstacles.py $MAP $SIMF
bg python3 $H/map_match.py $MAP $SIMF ${GLOBAL:+--global}
bg ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args -r __node:=lifecycle_manager_loc -p use_sim_time:=$S -p autostart:=true -p node_names:="['map_server','nav_map_server','amcl']"
bg ros2 run robot_state_publisher robot_state_publisher --ros-args --params-file $HOME/map_sim/field/go2_rsp.yaml -p use_sim_time:=$S
[ -z "$BAG" ] && bg python3 $HOME/map_sim/field/joint_states_live.py
[ -z "$NORVIZ" ] && bg rviz2 -d $H/nav_go2.rviz --ros-args -p use_sim_time:=$S
python3 -u $H/amcl_gate.py ${MAP}_start.json $H/nav2_up.sh $LOG/amcl.csv $SIMF 2>>$LOG/nodes.log & PIDS+=($!)
if [ -n "$BAG" ]; then sleep 8; ros2 bag play $BAG --clock ${CLOCKHZ:-100} --topics /utlidar/cloud /utlidar/robot_odom ${RATE:+--rate $RATE} > $LOG/play.log 2>&1; echo "녹화 재생 끝"; [ -n "$AUTOSTOP" ] && stop; fi
wait
