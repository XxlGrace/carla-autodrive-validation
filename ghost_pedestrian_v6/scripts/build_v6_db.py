#!/usr/bin/env python3
"""V6-B: merge TTC reconstruction into the formal database and build cells."""
import csv
import json
import math
import os
from collections import Counter

BASE = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
V6 = BASE + "/ghost_pedestrian_v6/results"
SRC = BASE + "/ghost_pedestrian_v5c/results/all_runs.csv"
TTC = V6 + "/ttc_runs.csv"
OUT = V6
OFF0 = {1.0: 0.4, 1.25: 0.85, 1.5: 1.15, 1.75: 1.4, 2.0: 1.55,
        2.25: 1.65, 2.5: 1.75, 2.75: 1.85, 3.0: 1.9}
VE = [5.5, 6.0, 6.5, 7.0, 7.5, 8.0]
VP = [1.0, 1.5, 2.0, 2.5, 3.0]
DT = [-1.0, -0.5, 0.0, 0.5, 1.0, 1.5]


def f(x, d=None):
    try:
        return float(x)
    except Exception:
        return d


def wilson(k, n, z=1.96):
    if n <= 0:
        return float("nan"), float("nan")
    p = k / float(n)
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return max(0.0, c - h), min(1.0, c + h)


def cls(lo, hi, tau):
    if math.isnan(lo):
        return "untested"
    if lo >= tau:
        return "high"
    if hi < tau:
        return "low"
    return "uncertain"


def main():
    runs = list(csv.DictReader(open(SRC)))
    ttc = {r["out_dir"]: r for r in csv.DictReader(open(TTC))}
    merged = []
    missing_ttc = 0
    coll_mismatch = 0
    for r in runs:
        t = ttc.get(r.get("out_dir"))
        if t is None:
            t = {}
        coll_src = str(r.get("collision_pedestrian")) in ("1", "True")
        if t and str(t.get("collision")) != str(int(coll_src)):
            coll_mismatch += 1
        if t is None:
            missing_ttc += 1
            t = {}
        nr = dict(r)
        for k in ("min_ttc_s", "min_ttc_time_s", "first_ttc_lt_1_s",
                  "duration_ttc_lt_1_s", "safety_margin_s", "min_clearance_m",
                  "n_frames_window", "window_start", "window_end",
                  "heading_fallback_frames", "walker_heading_fallback_frames",
                  "ttc_quality", "near_miss", "failure"):
            nr[k] = t.get(k, "")
        mt = f(t.get("min_ttc_s"))
        nm = (not coll_src) and (mt is not None) and (mt < 1.0)
        nr["collision"] = int(coll_src)
        nr["near_miss"] = int(nm)
        nr["failure"] = int(coll_src or nm)
        if str(r.get("valid")) == "1" and t.get("failure") == "":
            nr["ttc_quality"] = nr.get("ttc_quality") or "missing_ttc"
        merged.append(nr)
    keys = []
    for r in merged:
        for k in r:
            if k not in keys:
                keys.append(k)
    with open(os.path.join(OUT, "all_runs_v6.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=keys)
        w.writeheader()
        w.writerows(merged)
    print("merged runs", len(merged), "missing ttc", missing_ttc,
          "ttc-collision mismatch", coll_mismatch)
    valid = [r for r in merged if str(r.get("valid")) == "1"]
    print("valid", len(valid),
          "collision", sum(1 for r in valid if str(r.get("collision")) in ("1", "True")),
          "near_miss", sum(1 for r in valid if str(r.get("near_miss")) == "1"),
          "failure", sum(1 for r in valid if str(r.get("failure")) == "1"),
          "quality", Counter(r.get("ttc_quality") for r in valid))
    # cells: all resolutions
    groups = {}
    for r in valid:
        v = f(r.get("v_target"))
        vp = f(r.get("vp"))
        dt = f(r.get("delta_t_target"))
        if v is None or vp is None or dt is None:
            continue
        k = (r["model"], round(v, 4), round(vp, 2), round(dt, 3))
        groups.setdefault(k, []).append(r)
    cells = []
    for k, rs in sorted(groups.items()):
        m, v, vp, dt = k
        n = len(rs)
        kc = sum(1 for r in rs if str(r.get("collision")) in ("1", "True"))
        kn = sum(1 for r in rs if str(r.get("near_miss")) == "1")
        kf = sum(1 for r in rs if str(r.get("failure")) == "1")
        lc, hc = wilson(kc, n)
        lf, hf = wilson(kf, n)
        ln, hn = wilson(kn, n)
        feas = (dt >= -OFF0[round(vp, 2)] - 1e-9) if round(vp, 2) in OFF0 else ""
        cells.append({
            "model": m, "v": "%.4f" % v, "vp": "%.2f" % vp,
            "dt": "%+.3f" % dt, "on_base_grid": int(round(v, 3) in VE
                                                   and round(vp, 2) in VP
                                                   and round(dt, 3) in DT),
            "feasible": int(feas) if feas != "" else "",
            "n_valid": n, "k_collision": kc, "k_near_miss": kn,
            "k_failure": kf,
            "p_collision": "%.4f" % (kc / n), "p_near_miss": "%.4f" % (kn / n),
            "p_failure": "%.4f" % (kf / n),
            "col_lo": "%.4f" % lc, "col_hi": "%.4f" % hc,
            "fail_lo": "%.4f" % lf, "fail_hi": "%.4f" % hf,
            "nm_lo": "%.4f" % ln, "nm_hi": "%.4f" % hn,
            "col_class20": cls(lc, hc, 0.2), "col_class50": cls(lc, hc, 0.5),
            "col_class80": cls(lc, hc, 0.8),
            "fail_class20": cls(lf, hf, 0.2), "fail_class50": cls(lf, hf, 0.5),
            "fail_class80": cls(lf, hf, 0.8),
            "sources": "|".join(sorted({str(r.get("source_experiment", ""))
                                        for r in rs})),
        })
    with open(os.path.join(OUT, "all_cells_v6.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(cells[0].keys()))
        w.writeheader()
        w.writerows(cells)
    base = [c for c in cells if c["on_base_grid"] == 1]
    print("cells", len(cells), "base cells", len(base),
          "base fail_high20", sum(1 for c in base if c["fail_class20"] == "high"),
          "base col_high20", sum(1 for c in base if c["col_class20"] == "high"))
    json.dump({
        "runs": len(merged), "valid": len(valid),
        "collision": sum(1 for r in valid if str(r.get("collision")) in ("1", "True")),
        "near_miss": sum(1 for r in valid if str(r.get("near_miss")) == "1"),
        "failure": sum(1 for r in valid if str(r.get("failure")) == "1"),
        "quality": dict(Counter(r.get("ttc_quality") for r in valid)),
        "cells": len(cells), "base_cells": len(base),
    }, open(os.path.join(OUT, "v6b_summary.json"), "w"), indent=1)


if __name__ == "__main__":
    main()
