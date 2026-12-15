#!/usr/bin/env python3
"""C3-C: extend v_e=8 VAD cells to Δt=+2.5 (doc: extend only if +2.25 still high)."""
import csv, sys
sys.path.insert(0, "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/"
                   "ghost_pedestrian_v4ab/scripts")
sys.path.insert(0, "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/"
                   "ghost_pedestrian_v5c/scripts")
import gen_v5c as G5

CELLS = [("vad", 8.0, 2.0, 2.5), ("vad", 8.0, 2.5, 2.5),
         ("vad", 8.0, 3.0, 2.5)]


def main():
    have = G5.current_counts()
    G5.SEED0 = 4000
    rows, seq = G5.build_rows(CELLS, have, 0, "c3c", target=5)
    G5.write("c3c", rows)
    print("c3c new", len(rows))
    for r in rows:
        print(" ", r["run_id"], r["seed"])
    # merge into v5c_full
    full = list(csv.DictReader(open(G5.OUT + "/v5c_full.csv")))
    full = [r for r in full if not r["run_id"].startswith("v5c_c3c_")] + rows
    G5.write("v5c_full", full)
    for m in ("vad", "lead"):
        rs = [r for r in full if r["model"] == m]
        G5.write("v5c_" + m, rs)
    print("full", len(full))


if __name__ == "__main__":
    main()
