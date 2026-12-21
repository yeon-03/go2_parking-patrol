#!/bin/bash
H=$HOME/map_sim/nav; S=${SIMT:-false}
ros2 run nav2_controller controller_server --ros-args --params-file $H/nav2_go2.yaml -p use_sim_time:=$S -r cmd_vel:=/nav/cmd_vel &
ros2 run nav2_planner planner_server --ros-args --params-file $H/nav2_go2.yaml -p use_sim_time:=$S &
ros2 run nav2_behaviors behavior_server --ros-args --params-file $H/nav2_go2.yaml -p use_sim_time:=$S -r cmd_vel:=/nav/cmd_vel &
ros2 run nav2_bt_navigator bt_navigator --ros-args --params-file $H/nav2_go2.yaml -p use_sim_time:=$S &
ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args -r __node:=lifecycle_manager_nav -p use_sim_time:=$S -p autostart:=true -p node_names:="['controller_server','planner_server','behavior_server','bt_navigator']" &
wait
