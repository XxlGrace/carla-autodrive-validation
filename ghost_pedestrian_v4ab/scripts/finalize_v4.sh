#!/bin/bash
set -e
B=/home/lab2439/Work/XXL/repo/carla-autodrive-validation/ghost_pedestrian_v4ab
cd "$B"
P=/home/lab2439/Work/XXL/envs/vad/vad-b2d-310/bin/python
python3 scripts/collect_v4.py --manifest configs/v4all.csv --out results/v4all_raw.csv
python3 scripts/collect_v4.py --manifest configs/v4c.csv --out results/v4c_raw.csv
python3 - <<'PY'
import csv
rows=[]
for p in ("results/v4all_raw.csv","results/v4c_raw.csv"):
    rows+=list(csv.DictReader(open(p)))
print("collected",len(rows),"no_summary",
      sum(1 for r in rows if r.get("invalid_reason")=="no_summary"))
with open("results/v4all_runs.csv","w",newline="") as fh:
    w=csv.DictWriter(fh,fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
print("valid",sum(1 for r in rows if r["valid"]=="1"))
PY
python3 scripts/build_v4_db.py > results/build_v4.log 2>&1
tail -3 results/build_v4.log
python3 scripts/revision_v4.py > results/revision_v4.log 2>&1
tail -2 results/revision_v4.log
$P scripts/v4_analysis.py > results/analysis_v4.log 2>&1
tail -5 results/analysis_v4.log
$P scripts/v4_tables.py
python3 scripts/audit_v4.py > results/audit_v4.txt 2>&1
head -6 results/audit_v4.txt
python3 scripts/v4_stats.py > results/v4_stats.txt 2>&1 || true
echo FINALIZE_OK
