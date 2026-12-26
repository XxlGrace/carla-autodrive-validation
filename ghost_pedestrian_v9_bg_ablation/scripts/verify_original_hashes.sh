#!/bin/bash
set -euo pipefail
W=/home/lab2439/Work/XXL
OUT=$W/v9_runs/state/orig_hashes_after.sha256
: > "$OUT"
cd "$W"
find repo/carla-autodrive-validation/ghost_pedestrian_v7 repo/carla-autodrive-validation/ghost_pedestrian_v8 repo/carla-autodrive-validation/docs repo/carla-autodrive-validation/paper_figures -type f -print0 | sort -z | xargs -0 sha256sum >> "$OUT"
find code/bench2drive/leaderboard code/bench2drive/scenario_runner/srunner -type f -name "*.py" -print0 | sort -z | xargs -0 sha256sum >> "$OUT"
find code/lead/src code/lead/3rd_party/leaderboard/standard -type f -name "*.py" -print0 | sort -z | xargs -0 sha256sum >> "$OUT"
find v7_runs/runs v8_runs/runs -type f \( -name "summary.json" -o -name "run_meta.json" \) -print0 | sort -z | xargs -0 sha256sum >> "$OUT"
sort -u "$OUT" -o "$OUT"
# compare before/after; before may contain a duplicated block from its first find expression
sort -u $W/v9_runs/state/orig_hashes_before.sha256 -o $W/v9_runs/state/orig_hashes_before.sha256
if diff -u $W/v9_runs/state/orig_hashes_before.sha256 "$OUT" > $W/v9_runs/state/orig_hashes_diff.txt; then
  echo "ORIGINAL_FILES_UNCHANGED" | tee $W/v9_runs/state/orig_hash_check.txt
else
  echo "ORIGINAL_FILES_CHANGED" | tee $W/v9_runs/state/orig_hash_check.txt
  head -40 $W/v9_runs/state/orig_hashes_diff.txt
  exit 1
fi
