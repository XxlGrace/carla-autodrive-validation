#!/usr/bin/env python3
"""Generate V6 markdown tables from CSV/JSON."""
import csv
import json
import os

R = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/" \
    "ghost_pedestrian_v6/results"


def md(h, rows):
    s = ["| " + " | ".join(str(x) for x in h) + " |",
         "|" + "|".join("---" for _ in h) + "|"]
    for r in rows:
        s.append("| " + " | ".join("" if x is None else str(x) for x in r) + " |")
    return "\n".join(s)


def load(name):
    p = os.path.join(R, name)
    return list(csv.DictReader(open(p))) if os.path.exists(p) else []


L = ["# V6 tables (auto-generated)", ""]
L += ["## V6-A unit tests", "", "```",
      open(os.path.join(R, "unit_tests.txt")).read().strip(), "```", ""]
v = load("v6a_per_run.csv")
L += ["## V6-A validation per run", ""]
if v:
    L.append(md(["run_id", "model", "v", "vp", "dt", "n_frames", "col",
                 "ref_min_ttc", "off_min_ttc", "err", "first_lt1_ref",
                 "first_lt1_off", "ref_fail", "off_fail", "yaw_mae",
                 "yaw_max"],
                [[r["run_id"], r["model"], r["v"], r["vp"], r["dt"],
                  r["n_frames"], r["collision"], r["ref_min_ttc"],
                  r["off_min_ttc"], r["min_ttc_abs_err"], r["first_lt1_ref"],
                  r["first_lt1_off"], r["ref_failure"], r["off_failure"],
                  r["yaw_mae_deg"], r["yaw_max_deg"]] for r in v]))
L.append("")
t = load("class_transitions_base.csv")
L += ["## Base-grid class transitions at 20% (collision -> failure)", ""]
if t:
    L.append(md(["collision class", "failure class", "cells"],
                [[r["col_class20"], r["fail_class20"], r["cells"]] for r in t]))
L.append("")
for f, title in (("overlap_table_v6.csv", "Model overlap table"),
                 ("nearmiss_by_dt.csv", "Near-miss by Δt"),
                 ("nearmiss_by_vp.csv", "Near-miss by v_p"),
                 ("nearmiss_by_ve.csv", "Near-miss by v_e"),
                 ("c3_danger_v6.csv", "VAD danger windows under failure"),
                 ("c4b_v6.csv", "C4-B top-ups under failure"),
                 ("c4c_v6.csv", "C4-C midpoints under failure"),
                 ("c5_v6.csv", "C5 configs under failure"),
                 ("ledger_placeholder.csv", "")):
    rows = load(f)
    if not rows:
        continue
    L += ["## " + title, ""]
    L.append(md(list(rows[0].keys()), [[r[c] for c in rows[0].keys()] for r in rows]))
    L.append("")
for f, title in (("E1_dt.csv", "E1 Δt scan"), ("E2_vp.csv", "E2 v_p scan"),
                 ("E3_ve.csv", "E3 v_e scan"), ("lead_ridge_v6.csv", "LEAD ridge"),
                 ("vad_scan_v6.csv", "VAD scan")):
    rows = load(f)
    if not rows:
        continue
    L += ["## " + title, ""]
    L.append(md(list(rows[0].keys()), [[r[c] for c in rows[0].keys()] for r in rows]))
    L.append("")
for f, title in (("connectivity_v6.txt", "Connectivity"),
                 ("overlap_v6.txt", "Overlap text")):
    p = os.path.join(R, f)
    if os.path.exists(p):
        L += ["## " + title, "", "```", open(p).read().strip(), "```", ""]
open(os.path.join(R, "v6_tables.md"), "w").write("\n".join(L) + "\n")
print("wrote v6_tables.md")
