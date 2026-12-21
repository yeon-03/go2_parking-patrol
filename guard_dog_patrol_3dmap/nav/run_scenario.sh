#!/bin/bash
H=$HOME/map_sim/nav; SEED=$1; NM=${2:-s$1}; OUT=$H/logs/scn_$NM; mkdir -p $OUT; export DISPLAY=${DISPLAY:-:1}
python3 $H/scenario.py make $SEED $OUT/scenario.json > $OUT/scenario.txt
( MAP=$H/${LOCMAP:-garage_v2s} GLOBAL=1 VOX=$H/garage_v2_vox_empty.npy NORVIZ=1 timeout 1500 $H/nav_go2.sh --isaac > $OUT/launch.out 2>&1 ) &
for i in $(seq 150); do grep -q "READY" $OUT/launch.out 2>/dev/null && break; sleep 3; done
python3 $H/scenario.py send $OUT/scenario.json
for i in $(seq 150); do grep -q "Nav2 시작" $OUT/launch.out 2>/dev/null && break; sleep 3; done
L=$(ls -td $H/logs/[0-9][0-9][0-9][0-9]_[0-9][0-9][0-9][0-9][0-9][0-9]/ | head -1); echo "$L" > $OUT/session_dir
for i in $(seq 60); do grep -q "자동 찾기" $L/nodes.log && break; sleep 2; done; grep -E "자동 찾기|애매" $L/nodes.log | head -2 > $OUT/global.txt
python3 $H/scenario.py send $OUT/scenario.json; sleep 3
source /opt/ros/humble/setup.bash; source ~/unitree_ros2/cyclonedds_ws/install/setup.bash
python3 -u $H/sim_eval.py $OUT/loc.csv > $OUT/eval.out 2>&1 & EV=$!
timeout 1300 python3 -u $H/go2_cmd_bridge.py --go --isaac --auto < /dev/null > $OUT/bridge.out 2>&1 & BR=$!
sleep 2; timeout 900 python3 -u $H/patrol_lap.py --isaac --hold 3 > $OUT/patrol.out 2>&1
kill -INT $EV $BR 2>/dev/null; sleep 2
python3 $H/scenario.py score $OUT/scenario.json $OUT
bash $HOME/map_sim/nav/tools/stop_sim161.sh > /dev/null 2>&1
