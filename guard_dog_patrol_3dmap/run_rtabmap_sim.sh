#!/bin/bash
NAME=${1:?이름}; MODE=${2:-odom}; shift 2
HERE=$(cd "$(dirname "$0")" && pwd); OUT=$HERE/results; mkdir -p "$OUT"
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=${DOMAIN:-78} ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 launch "$HERE/rtabmap_sim.launch.py" mode:=$MODE db:=$OUT/$NAME.db $LARGS > "$OUT/$NAME.rtabmap.log" 2>&1 &
LP=$!
python3 -u "$HERE/rtabmap_garage_sim.py" --out "$OUT/$NAME" "$@" 2>&1 | tee "$OUT/$NAME.sim.log"
kill -INT $LP 2>/dev/null; sleep 3; pkill -INT -P $LP 2>/dev/null; wait $LP 2>/dev/null
python3 -c "
import sqlite3,sys; c=sqlite3.connect('$OUT/$NAME.db')
k=dict(c.execute('select type,count(*) from Link group by type').fetchall()); n=c.execute('select count(*) from Node').fetchone()[0]
print(f'지도 노드 {n}개, 근처 맞춤(루프) {k.get(2,0)//2}개, 전역 루프 {k.get(1,0)//2}개, 중력 {k.get(9,0)//2}')" 2>&1 | tee -a "$OUT/$NAME.sim.log"
