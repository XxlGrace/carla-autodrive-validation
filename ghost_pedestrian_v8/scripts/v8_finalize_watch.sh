#!/bin/bash
set -uo pipefail
W=/home/lab2439/Work/XXL
R=$W/repo/carla-autodrive-validation/ghost_pedestrian_v8
while screen -ls 2>/dev/null | grep -qE 'v8d[012]'; do sleep 30; done
sleep 5
cp $W/v8_runs/state/vad_orig.py $W/code/bench2drive/scenario_runner/srunner/scenarios/ghost_pedestrian_v12.py
cp $W/v8_runs/state/lead_orig.py $W/code/lead/3rd_party/leaderboard/standard/scenario_runner/srunner/scenarios/ghost_pedestrian_v12.py
sha256sum $W/code/bench2drive/scenario_runner/srunner/scenarios/ghost_pedestrian_v12.py $W/code/lead/3rd_party/leaderboard/standard/scenario_runner/srunner/scenarios/ghost_pedestrian_v12.py > $R/results/scenario_sha_after_main.txt
echo "v8 main D workers done and scenario restored $(date -Is)" > $W/v8_runs/state/finalize_main.log
touch $R/results/V8_MAIN_DONE
