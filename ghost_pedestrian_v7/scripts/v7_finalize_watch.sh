#!/bin/bash
set -uo pipefail
W=/home/lab2439/Work/XXL
R=$W/repo/carla-autodrive-validation/ghost_pedestrian_v7
while screen -ls 2>/dev/null | grep -qE 'v7w[012]'; do sleep 30; done
sleep 5
cp $W/v7_runs/state/vad_orig.py $W/code/bench2drive/scenario_runner/srunner/scenarios/ghost_pedestrian_v12.py
cp $W/v7_runs/state/lead_orig.py $W/code/lead/3rd_party/leaderboard/standard/scenario_runner/srunner/scenarios/ghost_pedestrian_v12.py
sha256sum $W/code/bench2drive/scenario_runner/srunner/scenarios/ghost_pedestrian_v12.py $W/code/lead/3rd_party/leaderboard/standard/scenario_runner/srunner/scenarios/ghost_pedestrian_v12.py > $R/results/scenario_sha_after.txt
echo "v7 workers done and scenario restored $(date -Is)" > $W/v7_runs/state/finalize.log
touch $R/results/V7_RUNS_DONE
