#!/bin/bash
P=/home/lab2439/Work/XXL/repo/carla-autodrive-validation/ghost_pedestrian_v2
PY=/home/lab2439/Work/XXL/envs/vad/vad-b2d-310/bin/python
$PY $P/scripts/collect_v2.py --manifest /tmp/v2b_vad.csv --out /tmp/v2b_vad_runs.csv >/dev/null
python3 - <<PY
import csv
files=["$P/results/runs.csv","/tmp/v2b_lead_runs.csv","/tmp/v2b_vad_runs.csv"]
rows=[]
for f in files: rows+=list(csv.DictReader(open(f)))
import os
os.makedirs("$P/results/v2b", exist_ok=True)
w=csv.DictWriter(open("$P/results/v2b/runs.csv","w",newline=""),fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
print("combined",len(rows))
PY
mkdir -p $P/results/v2b/figures
$PY $P/scripts/analyze_v2.py --runs $P/results/v2b/runs.csv --figdir $P/results/v2b/figures
$PY $P/scripts/final_overlap.py $P/results/v2b/runs.csv | tee $P/results/v2b/overlap.txt
cp $P/results/v2b/figures/v2_summary.csv $P/results/v2b/summary.csv
