#!/usr/bin/env python3
"""V4 integrity audit: coverage, validity, XML, handover speed."""
import csv
import json
import os
import re
import statistics as st
from collections import Counter, defaultdict

B = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/ghost_pedestrian_v4ab"
R = B + "/results"
ROOT = "/home/lab2439/Work/XXL/v4ab_runs"


def f(x, d=None):
    try:
        return float(x)
    except Exception:
        return d


man = list(csv.DictReader(open(B + "/configs/v4all.csv"))) + \
      list(csv.DictReader(open(B + "/configs/v4c.csv")))
runs = list(csv.DictReader(open(R + "/v4all_runs.csv")))
print("manifest", len(man), "rows", len(runs))
print("valid", sum(1 for r in runs if r["valid"] == "1"))
print("invalid", Counter(r["invalid_reason"] for r in runs
                         if r["valid"] != "1"))
print("unique out_dir", len({r["out_dir"] for r in runs}))

# every manifest run has a summary
miss = [r["run_id"] for r in man
        if not os.path.exists(os.path.join(r["out_dir"], "summary.json"))]
print("missing summaries", len(miss), miss[:5])

# XML audit
bad = Counter()
hand = defaultdict(list)
v_at = defaultdict(list)
for r in runs:
    rp = r["out_dir"].replace("/runs/", "/routes/") + ".xml"
    t = open(rp).read()
    for pat, key in ((r'vref="([^"]+)"', "v"), (r'delta_t="([^"]+)"', "dt"),
                     (r'walker_speed="([^"]+)"', "vp"),
                     (r'tp="([^"]+)"', "tp")):
        m = re.search(pat, t)
        if not m:
            bad[key + "_missing"] += 1
            continue
        if key == "vp":
            if abs(float(m.group(1)) - float(r["vp"])) > 5e-3:
                bad["vp"] += 1
        elif key == "tp":
            if abs(float(m.group(1)) - float(r["tp"])) > 5e-3:
                bad["tp"] += 1
        elif key == "v":
            if abs(float(m.group(1)) - float(r["v_target"])) > 5e-4:
                bad["v"] += 1
        else:
            if abs(float(m.group(1)) - float(r["delta_t_target"])) > 5e-4:
                bad["dt"] += 1
    if r["valid"] == "1":
        hv = f(r.get("v_at_handover"))
        if hv is not None:
            hand[round(f(r["v_target"]), 3)].append(hv)
        va = f(r.get("v_at_p"))
        if va is not None:
            v_at[round(f(r["v_target"]), 3)].append(va)
print("xml mismatches", dict(bad))
for v in sorted(hand):
    xs = hand[v]
    print("handover v=%.2f n=%d mean=%.4f sd=%.4f min=%.3f max=%.3f" %
          (v, len(xs), st.mean(xs),
           st.pstdev(xs) if len(xs) > 1 else 0, min(xs), max(xs)))
for v in sorted(v_at):
    xs = v_at[v]
    print("v_at_p  v=%.2f n=%d mean=%.3f sd=%.4f" %
          (v, len(xs), st.mean(xs), st.pstdev(xs) if len(xs) > 1 else 0))

# cell coverage
cells = defaultdict(int)
for r in runs:
    if r["valid"] != "1":
        continue
    cells[(r["model"], round(f(r["v_target"]), 3),
           round(f(r["delta_t_target"]), 3), round(f(r["vp"]), 2))] += 1
print("cells", len(cells), "sizes", Counter(cells.values()))
print("termination", Counter(r["termination_reason"] for r in runs
                             if r["valid"] == "1"))
print("ped collisions", sum(1 for r in runs if r["valid"] == "1"
                            and r.get("collision_pedestrian") == "1"))
