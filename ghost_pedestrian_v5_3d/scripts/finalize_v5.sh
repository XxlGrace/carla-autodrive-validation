#!/bin/bash
set -e
B=/home/lab2439/Work/XXL/repo/carla-autodrive-validation/ghost_pedestrian_v5_3d
cd "$B"
P=/home/lab2439/Work/XXL/envs/vad/vad-b2d-310/bin/python
python3 scripts/collect_v5.py --manifest configs/v5all.csv --out results/v5all_raw.csv
python3 - <<'PY'
import csv
rows=list(csv.DictReader(open("results/v5all_raw.csv")))
print("collected",len(rows),"no_summary",
      sum(1 for r in rows if r.get("invalid_reason")=="no_summary"))
with open("results/v5all_runs.csv","w",newline="") as fh:
    w=csv.DictWriter(fh,fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
print("valid",sum(1 for r in rows if r["valid"]=="1"))
PY
python3 scripts/split_sets.py
python3 scripts/build_v5_db.py > results/build_v5.log 2>&1
tail -4 results/build_v5.log
PATH=$PATH:/home/lab2439/Work/XXL/envs/vad/vad-b2d-310/bin $P scripts/v5_analysis.py > results/analysis_v5.log 2>&1
tail -6 results/analysis_v5.log
$P scripts/v5_figs.py > results/figs_v5.log 2>&1
tail -3 results/figs_v5.log
$P scripts/v5_tables.py
echo FINALIZE_OK
