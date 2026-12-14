MAN=${1:?usage}
N=${2:-3}
STAGGER=${3:-45}
TAG=${4:-w}
P0=${5:-0}
W=/home/lab2439/Work/XXL
S=$W/repo/carla-autodrive-validation/ghost_pedestrian_v5_3d/scripts
mkdir -p "$W/v5_3d_runs/logs"
python3 - "$MAN" "$W" "$N" "$TAG" <<'PY'
import csv, sys
man, root, n, tag = sys.argv[1], sys.argv[2], int(sys.argv[3]), sys.argv[4]
rows = list(csv.DictReader(open(man)))
for k in range(n):
    p = "%s/v5_3d_runs/logs/shard_%s%d.csv" % (root, tag, k)
    with open(p, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        for i, r in enumerate(rows):
            if i % n == k:
                w.writerow(r)
    print(p, sum(1 for i in range(len(rows)) if i % n == k))
PY
for k in $(seq 0 $((N-1))); do
  port=$((2300 + P0 + 10*k))
  tm=$((9700 + P0 + 10*k))
  screen -dmS "v5${TAG}$k" bash -lc \
    "/home/lab2439/Work/XXL/envs/vad/vad-b2d-310/bin/python $S/run_v5.py \
     --manifest $W/v5_3d_runs/logs/shard_${TAG}$k.csv \
     --port $port --tm-port $tm \
     > $W/v5_3d_runs/logs/${TAG}$k.log 2>&1"
  echo "started v5${TAG}$k on port $port"
  [ "$k" -lt $((N-1)) ] && sleep "$STAGGER"
done
