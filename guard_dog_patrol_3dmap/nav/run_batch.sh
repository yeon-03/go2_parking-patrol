#!/bin/bash
H=$HOME/map_sim/nav; S=$1; END=$(( $(date +%s) + $2 )); B=$H/logs/batch_$3; mkdir -p $B
while [ $(date +%s) -lt $END ]; do
  bash $HOME/map_sim/nav/tools/stop_sim161.sh > /dev/null 2>&1; sleep 3
  ./run_scenario.sh $S b$3_$S > $B/run_$S.out 2>&1
  bash $HOME/map_sim/nav/tools/stop_sim161.sh > /dev/null 2>&1; sleep 5
  echo "$S $(cat $H/logs/scn_b$3_$S/score.json 2>/dev/null | tr -d '\n')" >> $B/summary.txt; S=$((S+1))
done
echo BATCH_DONE >> $B/summary.txt
