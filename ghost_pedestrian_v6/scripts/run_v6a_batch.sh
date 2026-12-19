#!/bin/bash
MAN=${1:?usage}
N=${2:-3}
STAGGER=${3:-30}
TAG=${4:-a}
P0=${5:-0}
W=/home/lab2439/Work/XXL
S=$W/repo/carla-autodrive-validation/ghost_pedestrian_v6/scripts
RUN=$W/repo/carla-autodrive-validation/ghost_pedestrian_v4ab/scripts/run_v4.py
mkdir -p "$W/v6a_runs/logs"
python3 - "$MAN" "$W" "$N" "$TAG" <<'PY'
import csv, sys
man, root, n, tag = sys.argv[1], sys.argv[2], int(sys.argv[3]), sys.argv[4]
rows = list(csv.DictReader(open(man)))
for k in range(n):
    p = "%s/v6a_runs/logs/shard_%s%d.csv" % (root, tag, k)
    with open(p, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        for i, r in enumerate(rows):
            if i % n == k:
                w.writerow(r)
    print(p, sum(1 for i in range(len(rows)) if i % n == k))
PY
for k in $(seq 0 $((N-1))); do
  port=$((2500 + P0 + 10*k))
  tm=$((9900 + P0 + 10*k))
  screen -dmS "v6a${TAG}$k" bash -lc \
    "/home/lab2439/Work/XXL/envs/vad/vad-b2d-310/bin/python $RUN \
     --manifest $W/v6a_runs/logs/shard_${TAG}$k.csv \
     --port $port --tm-port $tm --timeout 1200 \
     > $W/v6a_runs/logs/${TAG}$k.log 2>&1"
  echo "started v6a${TAG}$k on port $port"
  [ "$k" -lt $((N-1)) ] && sleep "$STAGGER"
done
