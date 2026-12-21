#!/bin/bash
H=$HOME/map_sim/nav; NM=${1:-t}; OUT=$H/logs/test_$NM; mkdir -p $OUT; SP=$OUT
export DISPLAY=${DISPLAY:-:1}
( GLOBAL=1 VOX=$H/garage_v2_vox.npy ${NORVIZ:+NORVIZ=1} timeout 1500 $H/nav_go2.sh --isaac > $SP/launch.out 2>&1 ) &
for i in $(seq 150); do grep -q "Nav2 시작" $SP/launch.out 2>/dev/null && break; sleep 3; done
L=$(ls -td $H/logs/1212_*/ | head -1); echo "$L" > $SP/session_dir
for i in $(seq 60); do grep -q "자동 찾기" $L/nodes.log && break; sleep 2; done; grep -E "자동 찾기|애매" $L/nodes.log | head -2 | tee $SP/global.txt
python3 $HOME/map_sim/isaac/isaac_obstacle.py add 4.6 6.4 -0.3 0.3 1.0 > /dev/null
python3 $HOME/map_sim/isaac/isaac_obstacle.py add 10.0 12.5 0.9 2.7 1.5 > /dev/null
sleep 3
source /opt/ros/humble/setup.bash; source ~/unitree_ros2/cyclonedds_ws/install/setup.bash
python3 -u $H/sim_eval.py $SP/loc.csv ${POPUP:---popup 2.6 0.0} ${MOVER:+--mover} > $SP/eval.out 2>&1 & EV=$!
timeout 1300 python3 -u $H/go2_cmd_bridge.py --go --isaac --auto < /dev/null > $SP/bridge.out 2>&1 & BR=$!
sleep 2; timeout 1200 python3 -u $H/patrol_lap.py --isaac --hold 3 > $SP/patrol.out 2>&1
kill -INT $EV $BR 2>/dev/null; sleep 2
python3 - $SP $L <<'PY'
import sys, csv, json, glob, numpy as np, re
SP, L = sys.argv[1], sys.argv[2]
exp = {"아래3": "접근불가", "위2": "접근불가"}
pt = open(SP + "/patrol.out").read(); m = re.search(r"=== 칸 확인: (.*)", pt); got = dict(x.split(":") for x in m.group(1).split()) if m else {}
ok = sum(1 for k, v in got.items() if v == exp.get(k, "확인")); bad = [f"{k}:{v}" for k, v in got.items() if v != exp.get(k, "확인")]
D = np.genfromtxt(SP + "/loc.csv", delimiter=",", names=True); e = D["err_cm"]; e = e[np.isfinite(e)]
br = open(SP + "/bridge.out").read().replace("\r", "\n"); stops = re.findall(r"정지: ([^\n(]*)", br)
from collections import Counter; sc = Counter(s.strip() for s in stops)
tm = re.search(r"=== 끝: (\d+)초", pt); ev = open(SP + "/eval.out").read()
mm = [float(x) for x in re.findall(r"스캔 매칭 평균 ([\d.]+) ms", open(L + "/nodes.log").read())]; ob = [float(x) for x in re.findall(r"장애물 감지 평균 ([\d.]+) ms", open(L + "/nodes.log").read())]
R = {"칸 판정 맞음": f"{ok}/{len(got)}", "틀린 칸": bad, "한 바퀴 초": int(tm.group(1)) if tm else None,
     "위치 오차 cm (평균/95%/최대)": [round(float(e.mean()), 1), round(float(np.percentile(e, 95)), 1), round(float(e.max()), 1)],
     "위치 오차 30cm 넘은 시간 비율 %": round(float((e > 30).mean() * 100), 1), "다리 정지 이유": dict(sc),
     "사람 장애물": re.findall(r"\[시험\] (.*)", ev), "스캔 매칭 ms": round(float(np.mean(mm)), 1) if mm else None, "장애물 감지 ms": round(float(np.mean(ob)), 1) if ob else None}
json.dump(R, open(SP + "/score.json", "w"), ensure_ascii=False, indent=1); print(json.dumps(R, ensure_ascii=False, indent=1))
PY
bash $H/tools/stop_sim161.sh > /dev/null; pkill -f "sim_eval.py" 2>/dev/null; echo "시험 끝: $OUT"
