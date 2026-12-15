#!/usr/bin/env python3
"""Generate every V5-C table from CSV (no manual transcription)."""
import csv
import os
from collections import Counter

OUT = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/" \
      "ghost_pedestrian_v5c/results"


def md(h, rows):
    s = ["| " + " | ".join(h) + " |",
         "|" + "|".join("---" for _ in h) + "|"]
    for r in rows:
        s.append("| " + " | ".join("" if x is None else str(x) for x in r) + " |")
    return "\n".join(s)


def load(name):
    p = os.path.join(OUT, name)
    return list(csv.DictReader(open(p))) if os.path.exists(p) else []


L = ["# V5-C tables (auto-generated from CSV)", ""]

c1 = load("c1_completed.csv")
L += ["## C1 completed cells", ""]
if c1:
    L.append(md(["model", "v_e", "v_p", "dt", "n", "k", "rate", "Wilson lo",
                 "Wilson hi", "class20"],
                [[r["model"], r["v"], r["vp"], r["dt"], r["n"], r["k"],
                  r["rate"], r["lo"], r["hi"], r["class20"]] for r in c1]))
L.append("")

c2 = load("c2_cells.csv")
L += ["## C2 offset-grid cells", ""]
if c2:
    cnt = Counter((r["model"], r["label"]) for r in c2)
    L.append(md(["model", "label", "cells"],
                [[m, lab, cnt[(m, lab)]] for (m, lab) in sorted(cnt)]))
    L.append("")
    sp = [r for r in c2 if r["label"] in ("isolated_high_zero_corners",
                                          "isolated_high_weak_corners",
                                          "hole")]
    L.append(md(["model", "v_e", "v_p", "dt", "k/n", "rate", "corners tested",
                 "corner collisions", "corner high", "label"],
                [[r["model"], r["v"], r["vp"], r["dt"],
                  "%s/%s" % (r["k"], r["n"]), r["rate"], r["corner_tested"],
                  r["corner_coll"], r["corner_high"], r["label"]] for r in sp]))
L.append("")

c3 = load("c3_danger.csv")
L += ["## C3 VAD danger phase and windows", ""]
if c3:
    L.append(md(["v_e", "v_p", "n_dt", "argmax dt", "p_max", "peak high",
                 "boundary", "shifted vs base", "empirical window",
                 "emp width (s)", "Wilson window", "Wilson width (s)"],
                [[r["v_e"], r["vp"], r["n_dt"], r["argmax_dt"], r["p_max"],
                  r["peak_high"], r["boundary"], r["shifted"], r["emp_window"],
                  r["emp_width"], r["wilson_window"], r["wilson_width"]]
                 for r in c3]))
L.append("")
ext = load("c3_extension.csv")
L += ["## C3-B extension table (VAD k/n)", ""]
if ext:
    cols = [k for k in ext[0].keys()]
    L.append(md(cols, [[r[c] for c in cols] for r in ext]))
L.append("")

c4a = load("c4a_grid.csv")
L += ["## C4A LEAD local grid", ""]
if c4a:
    L.append(md(["v_e", "v_p", "dt", "feasible", "n", "k", "rate", "class20"],
                [[r["v_e"], r["vp"], r["dt"], r["feasible"], r["n"], r["k"],
                  r["rate"], r["class20"]] for r in c4a]))
    L.append("")
    p = os.path.join(OUT, "c4a_connectivity.txt")
    if os.path.exists(p):
        L += ["```", open(p).read().strip(), "```", ""]

c4b = load("c4b_cells.csv")
L += ["## C4B connection-path top-ups (LEAD)", ""]
if c4b:
    L.append(md(["v_e", "v_p", "dt", "n", "k", "rate", "Wilson lo", "hi",
                 "class20"],
                [[r["v"], r["vp"], r["dt"], r["n"], r["k"], r["rate"],
                  r["lo"], r["hi"], r["class20"]] for r in c4b]))
L.append("")
c4c = load("c4c_cells.csv")
L += ["## C4C connection-edge midpoints", ""]
if c4c:
    L.append(md(["model", "v_e", "v_p", "dt", "n", "k", "rate", "class20"],
                [[r["model"], r["v"], r["vp"], r["dt"], r["n"], r["k"],
                  r["rate"], r["class20"]] for r in c4c]))
L.append("")

c5 = load("c5_cells.csv")
L += ["## C5 model comparison", ""]
if c5:
    L.append(md(["v_e", "v_p", "dt", "LEAD k/n", "LEAD rate", "LEAD class",
                 "VAD k/n", "VAD rate", "VAD class"],
                [["%s" % r["v_e"], "%s" % r["vp"], "%s" % r["dt"],
                  "%s/%s" % (r["lead_k"], r["lead_n"]), r["lead_rate"],
                  r["lead_class20"],
                  "%s/%s" % (r["vad_k"], r["vad_n"]), r["vad_rate"],
                  r["vad_class20"]] for r in c5]))
L.append("")
p = os.path.join(OUT, "overlap_v5c.txt")
if os.path.exists(p):
    L += ["## Updated base-grid model overlap", "", "```",
          open(p).read().strip(), "```", ""]
p = os.path.join(OUT, "connectivity_base_v5c.txt")
if os.path.exists(p):
    L += ["## Updated base-grid connectivity", "", "```",
          open(p).read().strip(), "```", ""]

cov = load("resolution_coverage.csv")
L += ["## Resolution coverage", ""]
if cov:
    L.append(md(["reference", "design", "n ref", "covered", "R"],
                [[r["reference"], r["design"], r["n_ref"], r["covered"], r["R"]]
                 for r in cov]))
L.append("")
yld = load("refinement_yields.csv")
L += ["## Refinement stage yields", ""]
if yld:
    cols = list(yld[0].keys())
    L.append(md(cols, [[r[c] for c in cols] for r in yld]))
L.append("")

ext_rows = load("protocol_audit_v5c.csv")
L += ["## V5-C audit", ""]
if ext_rows:
    v = [r for r in ext_rows if r["valid"] == "1"]
    inv = Counter(r["invalid_reason"] for r in ext_rows if r["valid"] != "1")
    L.append("runs %d, valid %d, invalid %s"
             % (len(ext_rows), len(v), dict(inv)))
    L.append("")
open(os.path.join(OUT, "v5c_tables.md"), "w").write("\n".join(L) + "\n")
print("wrote v5c_tables.md", len(L), "lines")
