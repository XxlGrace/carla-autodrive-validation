#!/bin/bash
set -uo pipefail
W=/home/lab2439/Work/XXL
R=$W/repo/carla-autodrive-validation/ghost_pedestrian_v6night
PY=$W/envs/vad/vad-b2d-310/bin/python
PID=${1:-}
if [ -n "$PID" ]; then
  while kill -0 "$PID" 2>/dev/null; do sleep 30; done
fi
sleep 5
cd "$R" || exit 1
mkdir -p results/figures
echo "finalize start $(date -Is)" > results/finalize.log
cp "$W/v6night_runs/run_ledger.csv" results/run_ledger.csv
cp "$W/v6night_runs/progress.csv" results/progress.csv
cp "$W/v6night_runs/next.csv" results/next.csv
cp "$W/v6night_runs/decisions.csv" results/decisions_raw.csv
cp "$W/v6night_runs/snapshots/progress_first15.csv" results/progress_first15.csv
cp "$W/v6night_runs/state/experiment_state.json" results/experiment_state.json
cp "$W/v6night_runs/state/scenario_restore.json" results/scenario_restore.json
sha256sum $W/code/bench2drive/scenario_runner/srunner/scenarios/ghost_pedestrian_v12.py $W/code/lead/3rd_party/leaderboard/standard/scenario_runner/srunner/scenarios/ghost_pedestrian_v12.py > results/scenario_sha_after.txt 2>&1
$PY scripts/offline_geo.py > results/offline_geo.log 2>&1
echo "offline_geo rc=$? $(date -Is)" >> results/finalize.log
$PY scripts/analysis.py > results/analysis.log 2>&1
echo "analysis rc=$? $(date -Is)" >> results/finalize.log
cp "$W/v6night_runs/run_ledger.csv" results/run_ledger.csv
cp "$W/v6night_runs/progress.csv" results/progress.csv
cp "$W/v6night_runs/next.csv" results/next.csv
$PY scripts/figures.py > results/figures.log 2>&1
echo "figures rc=$? $(date -Is)" >> results/finalize.log
$PY scripts/report.py > results/report.log 2>&1
echo "report rc=$? $(date -Is)" >> results/finalize.log
# raw archive (preserve everything; zstd if available else tar.gz)
if command -v zstd >/dev/null 2>&1; then
  tar -I 'zstd -T8 -3' -cf "$W/v6night_raw_2026-12-20.tar.zst" -C "$W" v6night_runs 2> results/archive.log
else
  tar -czf "$W/v6night_raw_2026-12-20.tar.gz" -C "$W" v6night_runs 2> results/archive.log
fi
echo "archive rc=$? $(date -Is)" >> results/finalize.log
ls -la "$W"/v6night_raw_2026-12-20.* >> results/finalize.log 2>&1
touch results/PIPELINE_DONE
echo "finalize done $(date -Is)" >> results/finalize.log
