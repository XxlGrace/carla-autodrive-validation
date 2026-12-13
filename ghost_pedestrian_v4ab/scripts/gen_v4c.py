#!/usr/bin/env python3
"""V4-C confirmation: 10 fragile 5-run cells x 15 fresh seeds."""
import csv
import os
import sys

sys.path.insert(0, "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/"
                   "ghost_pedestrian_v4ab/scripts")
import gen_v4 as G

ROOT = "/home/lab2439/Work/XXL/v4ab_runs"
CELLS = [
    ("lead", 7.5, 0.0, 3.0), ("lead", 7.5, 0.0, 1.0),
    ("vad", 7.5, 0.5, 1.0), ("vad", 7.5, 0.5, 3.0),
    ("vad", 7.5, 1.5, 1.5), ("vad", 7.5, 1.5, 3.0),
    ("vad", 8.0, 1.0, 1.0), ("vad", 8.0, 1.0, 3.0),
    ("vad", 5.5, 0.0, 1.0), ("vad", 5.5, 0.0, 1.5),
]
REPS = 15
SEED0 = 600


def main():
    routes = ROOT + "/routes"
    runs = ROOT + "/runs"
    rows = []
    seq = 0
    for model, v, dt, vp in CELLS:
        for k in range(REPS):
            seed = SEED0 + seq
            seq += 1
            rows.append(G.row_for(model, v, dt, vp, seed, k, "v4c",
                                  routes, runs))
    out = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/" \
          "ghost_pedestrian_v4ab/configs/v4c.csv"
    with open(out, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print("v4c: %d rows -> %s" % (len(rows), out))


if __name__ == "__main__":
    main()
