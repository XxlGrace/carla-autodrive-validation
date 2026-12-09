#!/bin/bash
set -e
B=/home/lab2439/Work/XXL/repo/carla-autodrive-validation/ghost_pedestrian_v3c
P=/home/lab2439/Work/XXL/envs/vad/vad-b2d-310/bin/python
cd "$B"
mkdir -p results/figures
python3 scripts/collect_v3c.py --manifest configs/c13.csv --out results/runs_c13.csv
python3 scripts/collect_v3c.py --manifest configs/c2.csv --out results/runs_c2.csv
python3 - <<'PY'
import csv
rows = []
for p in ("results/runs_c13.csv", "results/runs_c2.csv"):
    try:
        rows += list(csv.DictReader(open(p)))
    except FileNotFoundError:
        pass
seen, out = set(), []
for r in rows:
    if r.get("invalid_reason") == "no_summary":
        continue
    if r["out_dir"] in seen:
        continue
    seen.add(r["out_dir"]); out.append(r)
if out:
    with open("results/runs.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(out[0].keys()))
        w.writeheader(); w.writerows(out)
print("formal runs", len(out), "from", len(rows))
PY
python3 scripts/build_v3c_db.py
python3 scripts/extract_features.py
$P scripts/v3c_analysis.py --cells results/all_2d_cells.csv \
  --runs results/all_compatible_runs.csv --figdir results/figures \
  --outdir results --tag v3c
$P scripts/v3c_features.py --features results/behaviour_features.csv \
  --timing results/event_timing.csv --runs results/all_compatible_runs.csv \
  --figdir results/figures --outdir results --tag v3c
D4FILE=results/d4_runs.csv
if [ -f configs/d4.csv ]; then
  python3 scripts/collect_v3c.py --manifest configs/d4.csv --out results/d4_runs.csv
fi
if [ -f configs/d4b.csv ]; then
  python3 scripts/collect_v3c.py --manifest configs/d4b.csv --out results/d4b_runs.csv
  python3 - <<'PY2'
import csv, os
rows = []
for p in ("results/d4_runs.csv", "results/d4b_runs.csv"):
    if os.path.exists(p):
        rows += [r for r in csv.DictReader(open(p))
                 if r.get("valid") == "1"]
if rows:
    seen, out = set(), []
    for r in rows:
        if r["out_dir"] in seen:
            continue
        seen.add(r["out_dir"]); out.append(r)
    with open("results/d4_all_runs.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(out[0].keys()))
        w.writeheader(); w.writerows(out)
    print("d4 all", len(out))
PY2
  if [ -f results/d4_all_runs.csv ]; then D4FILE=results/d4_all_runs.csv; fi
fi
if [ -f results/d4_runs.csv ]; then
  $P scripts/v3c_features.py --features results/behaviour_features.csv \
    --timing results/event_timing.csv --runs results/all_compatible_runs.csv \
    --d4 "$D4FILE" --figdir results/figures --outdir results \
    --tag v3c
fi
python3 scripts/v3c_tables.py
python3 scripts/v3c_d_stats.py >/dev/null
echo "finalize done"
