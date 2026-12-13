#!/usr/bin/env python3
"""V4-A/B markdown tables."""
import csv
import os

R = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/ghost_pedestrian_v4ab/results"


def md(h, rows):
    s = ["| " + " | ".join(h) + " |",
         "|" + "|".join("---" for _ in h) + "|"]
    for r in rows:
        s.append("| " + " | ".join(str(x) for x in r) + " |")
    return "\n".join(s)


def tab(path, cols, h):
    rows = []
    for r in csv.DictReader(open(os.path.join(R, path))):
        rows.append([r[c] for c in cols])
    return md(h, rows)


L = ["# V4 tables\n"]
L.append("## V4-A: v_e=7.5, vp x dt\n")
L.append(tab("v4_a_cells.csv",
             ["model", "vp", "dt", "n", "k", "rate", "class20",
              "q_go", "contact", "pred"],
             ["model", "vp", "dt", "n", "k", "rate", "class20",
              "P(go)", "contact", "pred"]))
L.append("")
L.append("## V4-B: dt=0, v_e x vp\n")
L.append(tab("v4_b_cells.csv",
             ["model", "v", "vp", "n", "k", "rate", "class20",
              "q_go", "contact", "pred"],
             ["model", "v_e", "vp", "n", "k", "rate", "class20",
              "P(go)", "contact", "pred"]))
L.append("")
L.append("## V4-B+1: VAD, dt=+1, v_e x vp\n")
L.append(tab("v4_add_cells.csv",
             ["v", "vp", "n", "k", "rate", "class20",
              "q_go", "contact", "pred"],
             ["v_e", "vp", "n", "k", "rate", "class20",
              "P(go)", "contact", "pred"]))
open(R + "/v4_tables.md", "w").write("\n".join(L) + "\n")
print("wrote", R + "/v4_tables.md")
