#!/bin/bash
set -e
B=/home/lab2439/Work/XXL/repo/carla-autodrive-validation/ghost_pedestrian_v5c
cd "$B"
P=/home/lab2439/Work/XXL/envs/vad/vad-b2d-310/bin/python
python3 scripts/collect_v5c.py --manifest configs/v5c_full.csv --out results/all_v5c_raw.csv
python3 - <<'PY'
import csv
rows=list(csv.DictReader(open("results/all_v5c_raw.csv")))
print("collected",len(rows),"no_summary",
      sum(1 for r in rows if r.get("invalid_reason")=="no_summary"))
with open("results/all_v5c_runs.csv","w",newline="") as fh:
    w=csv.DictWriter(fh,fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
print("valid",sum(1 for r in rows if r["valid"]=="1"))
PY
python3 scripts/build_v5c_db.py > results/build_v5c.log 2>&1
tail -3 results/build_v5c.log
python3 scripts/split_sets_v5c.py
python3 scripts/v5c_analysis.py > results/analysis_v5c.log 2>&1
tail -12 results/analysis_v5c.log
$P scripts/v5c_figs.py > results/figs_v5c.log 2>&1
tail -6 results/figs_v5c.log
python3 scripts/v5c_tables.py
if [ -f scripts/v5c_report.py ]; then
  $P scripts/v5c_report.py
fi
if [ -f scripts/v5c_summary_doc.py ]; then
  $P scripts/v5c_summary_doc.py
fi
echo FINALIZE_OK
