MAN=${1:?usage}
N=${2:-2}
STAGGER=${3:-45}
W=/home/lab2439/Work/XXL
S=$W/repo/carla-autodrive-validation/ghost_pedestrian_v4ab/scripts
mkdir -p "$W/v4ab_runs/logs"
python3 - "$MAN" "$W" "$N" <<'PY'
import csv, sys
man, root, n = sys.argv[1], sys.argv[2], int(sys.argv[3])
rows = list(csv.DictReader(open(man)))
for k in range(n):
    p = "%s/v4ab_runs/logs/shardc%d.csv" % (root, k)
    with open(p, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        for i, r in enumerate(rows):
            if i % n == k:
                w.writerow(r)
    print(p, sum(1 for i in range(len(rows)) if i % n == k))
PY
for k in $(seq 0 $((N-1))); do
  screen -dmS "v4cw$k" bash -lc \
    "/home/lab2439/Work/XXL/envs/vad/vad-b2d-310/bin/python $S/run_v4.py \
     --manifest $W/v4ab_runs/logs/shardc$k.csv \
     --port $((2100 + 10*k)) --tm-port $((9300 + 10*k)) \
     > $W/v4ab_runs/logs/wc$k.log 2>&1"
  echo "started v4cw$k on port $((2100 + 10*k))"
  [ "$k" -lt $((N-1)) ] && sleep "$STAGGER"
done
