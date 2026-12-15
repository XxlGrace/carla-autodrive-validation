#!/usr/bin/env python3
"""C5 model-comparison top-ups and C4C connection-edge midpoints."""
import sys

sys.path.insert(0, "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/"
                   "ghost_pedestrian_v4ab/scripts")
sys.path.insert(0, "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/"
                   "ghost_pedestrian_v5c/scripts")
import gen_v5c as G5

C5 = [
    ("lead", 6.0, 1.5, -1.0), ("lead", 7.5, 1.5, -1.0),
    ("vad", 7.0, 1.5, 1.0), ("vad", 8.0, 1.5, 1.5),
    ("lead", 7.5, 1.5, 0.5), ("vad", 7.5, 1.5, 0.5),
    ("lead", 7.5, 1.5, 0.0), ("vad", 7.5, 1.5, 0.0),
    ("lead", 6.0, 2.5, -0.5), ("vad", 6.0, 2.5, -0.5),
    ("lead", 7.5, 3.0, 1.0), ("vad", 7.5, 3.0, 1.0),
]
C4C = [
    ("vad", 6.0, 1.25, 0.5), ("vad", 6.5, 1.75, 1.0),
    ("vad", 7.5, 2.25, 1.0),
    ("lead", 6.0, 2.25, -1.0), ("lead", 7.0, 2.75, -0.5),
    ("lead", 7.75, 3.0, 0.0),
]


def main():
    have = G5.current_counts()
    G5.SEED0 = 3000
    seq = 0
    tg = {(m, round(v, 3), round(vp, 2), round(dt, 3)): 20
          for m, v, vp, dt in dict.fromkeys(C5)}
    rows, seq = G5.build_rows(list(tg), have, seq, "c5",
                              target=lambda k: 20)
    G5.write("c5", rows)
    print("C5 cells", len(tg), "new", len(rows))
    for k in sorted(tg):
        got = sum(1 for r in rows
                  if (r["model"], round(float(r["v_target"]), 3),
                      round(float(r["vp"]), 2),
                      round(float(r["delta_t_target"]), 3)) == k)
        print("  ", k, "have", have.get(k, 0), "new", got)
    G5.SEED0 = 3000 + seq
    rows4, seq = G5.build_rows(C4C, have, seq, "c4c", target=5)
    G5.write("c4c", rows4)
    print("C4C midpoints", len(C4C), "new", len(rows4))
    # combined all manifest
    import csv
    allrows = []
    for name in ("c1", "c2", "c3a", "c3b", "c4a", "c4b", "c5", "c4c"):
        allrows += list(csv.DictReader(open(G5.OUT + "/" + name + ".csv")))
    G5.write("v5c_full", allrows)
    print("FULL", len(allrows), "seeds",
          min(int(r["seed"]) for r in allrows), max(int(r["seed"]) for r in allrows))


if __name__ == "__main__":
    main()
