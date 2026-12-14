#!/usr/bin/env python3
"""V5 markdown tables."""
import csv
import json
import os
from collections import Counter

OUT = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/" \
      "ghost_pedestrian_v5_3d/results"


def md(h, rows):
    s = ["| " + " | ".join(h) + " |",
         "|" + "|".join("---" for _ in h) + "|"]
    for r in rows:
        s.append("| " + " | ".join(str(x) for x in r) + " |")
    return "\n".join(s)


def tab(path, cols=None):
    rows = list(csv.DictReader(open(os.path.join(OUT, path))))
    cols = cols or list(rows[0].keys())
    return md(cols, [[r[c] for c in cols] for r in rows]), rows


L = ["# V5 tables", ""]
cells = list(csv.DictReader(open(OUT + "/all_3d_cells.csv")))
runs = list(csv.DictReader(open(OUT + "/all_3d_runs.csv")))
L.append("## Database")
s = []
for m in ("lead", "vad"):
    cc = [c for c in cells if c["model"] == m]
    s.append([m, sum(1 for c in cc if int(c["n_valid"]) > 0),
              sum(1 for c in cc if c["class20"] == "high"),
              sum(1 for c in cc if c["class20"] == "uncertain"),
              sum(1 for c in cc if c["class20"] == "low"),
              sum(1 for c in cc if c["class20"] == "untested"),
              sum(1 for c in cc if c["feasible"] == "0")])
L.append(md(["model", "tested", "high20", "uncertain", "low", "untested",
             "infeasible"], s))
L.append("")
L.append("runs %d, valid %d, grid valid %d, pedestrian collisions %d"
         % (len(runs), sum(1 for r in runs if r["valid"] == "1"),
            sum(1 for r in runs if r["valid"] == "1" and r["grid"] == "1"),
            sum(1 for r in runs if r["valid"] == "1"
                and r.get("collision_pedestrian") == "1")))
L.append("")
t, _ = tab("danger_windows.csv")
L.append("## Danger windows (Δt* and high intervals)")
L.append(t)
L.append("")
t, _ = tab("slice_analysis.csv")
L.append("## Slice summary")
L.append(t)
L.append("")
t, _ = tab("coverage_comparison.csv")
L.append("## Low-dimensional coverage")
L.append(t)
L.append("")
t, _ = tab("overlap_cells.csv", ["v_e", "vp", "dt", "lead_n", "lead_rate",
                                 "vad_n", "vad_rate", "D"])
L.append("## Common cells (both models tested)")
L.append(t)
L.append("")
L.append("## Connectivity")
L.append("```")
L.append(open(OUT + "/components_3d.txt").read().strip())
L.append("```")
L.append("")
L.append("## Overlap summary")
L.append("```")
L.append(open(OUT + "/overlap_3d.txt").read().strip())
L.append("```")
open(OUT + "/v5_tables.md", "w").write("\n".join(L) + "\n")
print("wrote", OUT + "/v5_tables.md")
