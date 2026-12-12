#!/usr/bin/env python3
"""V3-D revision audits: P5 geometry, P6 parameters, P7 statistics, P8 records."""
import csv
import json
import math
import os
import statistics as st

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle
import numpy as np

BASE = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
C = BASE + "/ghost_pedestrian_v3c/results"
D = BASE + "/ghost_pedestrian_v3d/results"
FIG = D + "/figures"
EGO_L, EGO_W, PED_R = 4.90, 1.95, 0.35


def f(x, d=None):
    try:
        return float(x)
    except Exception:
        return d


def trace(r):
    p = os.path.join(r["out_dir"], "trace.jsonl")
    out = []
    if not os.path.exists(p):
        return out
    for line in open(p):
        try:
            out.append(json.loads(line))
        except Exception:
            pass
    return out


def yaw_at(tr, i, fallback):
    j = min(len(tr) - 1, i + 4)
    k = max(0, i - 4)
    dx = f(tr[j].get("ego_x"), 0) - f(tr[k].get("ego_x"), 0)
    dy = f(tr[j].get("ego_y"), 0) - f(tr[k].get("ego_y"), 0)
    if abs(dx) + abs(dy) < 1e-4:
        return fallback
    return math.atan2(dy, dx)


def oriented_clearance(tr, d):
    th = d.get("t_handover_s")
    g = d.get("geometry") or {}
    yaw0 = math.radians(g.get("crossing_yaw", 0.0))
    best = None
    for i in range(len(tr)):
        if tr[i].get("t", 0) < (th or 0):
            continue
        ex, ey = f(tr[i].get("ego_x")), f(tr[i].get("ego_y"))
        wx, wy = f(tr[i].get("walker_x")), f(tr[i].get("walker_y"))
        if None in (ex, ey, wx, wy):
            continue
        yaw = yaw_at(tr, i, yaw0)
        cs, sn = math.cos(yaw), math.sin(yaw)
        dx, dy = wx - ex, wy - ey
        lx = dx * cs + dy * sn
        ly = -dx * sn + dy * cs
        qx = max(abs(lx) - EGO_L / 2.0, 0.0)
        qy = max(abs(ly) - EGO_W / 2.0, 0.0)
        clr = math.hypot(qx, qy) - PED_R
        if best is None or clr < best[0]:
            best = (clr, tr[i].get("t", 0) - (th or 0), ex, ey, wx, wy,
                    yaw, lx, ly)
    return best


def main():
    runs = list(csv.DictReader(open(os.path.join(D, "all_v3d_runs.csv"))))
    rev = list(csv.DictReader(open(os.path.join(D, "revision_runs.csv"))))
    out = {}
    lines = []

    # P8 records
    valid = [r for r in rev if r["valid"] == "1"]
    p8 = {"n": len(rev), "valid": len(valid),
          "no_summary": sum(1 for r in valid if r.get("has_summary") != "1"),
          "no_trace": sum(1 for r in valid if r.get("has_trace") != "1"),
          "not_final": sum(1 for r in valid if r.get("summary_final") != "1"),
          "no_geometry": sum(1 for r in valid if r.get("summary_geom") != "1"),
          "no_model_control": sum(1 for r in valid
                                  if int(r.get("model_controls") or 0) == 0),
          "no_applied_control": sum(1 for r in valid
                                    if int(r.get("applied_controls") or 0) == 0),
          "no_pose": sum(1 for r in valid if int(r.get("pose_ok") or 0) == 0),
          "nonmonotonic": sum(1 for r in valid
                              if r.get("trace_monotonic") == "0"),
          "th_not_in_trace": sum(1 for r in valid
                                 if r.get("th_in_trace") == "0"),
          "collision_not_in_trace": sum(
              1 for r in valid if r.get("collision_in_trace") == "0")}
    out["P8"] = p8
    lines.append("P8 " + json.dumps(p8))

    # P6 handover / XML audit
    p6 = {"n": len(runs), "xml_mismatch": sum(
        1 for r in runs if str(r.get("xml_mismatch")) == "1")}
    grp = {}
    for r in runs:
        if r["valid"] != "1":
            continue
        v = f(r.get("v_target")); va = f(r.get("v_at_handover"))
        if v is None or va is None:
            continue
        grp.setdefault(round(v, 4), []).append(va)
    p6["speeds"] = {}
    for v in sorted(grp):
        xs = grp[v]
        p6["speeds"]["%.4f" % v] = {
            "n": len(xs), "mean": round(float(np.mean(xs)), 4),
            "sd": round(float(np.std(xs, ddof=1)), 4) if len(xs) > 1 else 0,
            "min": round(min(xs), 4), "max": round(max(xs), 4)}
    out["P6"] = p6
    lines.append("P6 runs=%d xml_mismatch=%d" % (p6["n"], p6["xml_mismatch"]))
    # E3-B-like adjacent target overlaps
    targets = [7.5, 7.5625, 7.625, 7.6875]
    for a, b in zip(targets, targets[1:]):
        ga = grp.get(a) or grp.get(round(a, 3))
        gb = grp.get(b) or grp.get(round(b, 3))
        if ga and gb:
            ma, sa = np.mean(ga), np.std(ga, ddof=1) if len(ga) > 1 else 0
            mb, sb = np.mean(gb), np.std(gb, ddof=1) if len(gb) > 1 else 0
            lines.append("P6 pair %.4f/%.4f means %.4f/%.4f sd %.4f/%.4f"
                         % (a, b, ma, mb, sa, sb))

    # P5 safe box overlaps: oriented audit
    feat = {r["run_id"] + "|" + r["config_key"]: r for r in
            csv.DictReader(open(os.path.join(C, "behaviour_features.csv")))}
    bykey = {r["run_id"] + "|" + r.get("config_key", ""): r for r in runs}
    safe = []
    for k, fr in feat.items():
        if fr.get("outcome") != "safe_pass":
            continue
        clr = f(fr.get("min_box_clearance_m"))
        if clr is None or clr > 0:
            continue
        rr = bykey.get(k)
        if not rr:
            continue
        safe.append((k, fr, rr))
    p5 = {"n_safe_overlap": len(safe)}
    vals = []
    samples = []
    for k, fr, rr in safe:
        d = {}
        sp = os.path.join(rr["out_dir"], "summary.json")
        if os.path.exists(sp):
            try:
                d = json.load(open(sp))
            except Exception:
                d = {}
        tr = trace(rr)
        b = oriented_clearance(tr, d) if tr else None
        if b:
            vals.append(b[0])
            samples.append((b, k, rr))
    p5["oriented_n"] = len(vals)
    p5["oriented_min"] = round(min(vals), 3) if vals else None
    p5["oriented_median"] = round(float(np.median(vals)), 3) if vals else None
    p5["oriented_le0"] = sum(1 for x in vals if x <= 0)
    p5["oriented_le_m02"] = sum(1 for x in vals if x <= -0.2)
    out["P5"] = p5
    lines.append("P5 " + json.dumps(p5))
    # sample figure: 6 deepest
    samples.sort(key=lambda x: x[0][0])
    fig, axes = plt.subplots(2, 3, figsize=(12, 7))
    for ax, (b, k, rr) in zip(axes.flat, samples[:6]):
        clr, tr_s, ex, ey, wx, wy, yaw, lx, ly = b
        ax.add_patch(Rectangle((-EGO_L / 2, -EGO_W / 2), EGO_L, EGO_W,
                               fill=False, ec="#1f77b4", lw=1.4))
        ax.add_patch(Circle((lx, ly), PED_R, fill=False, ec="#d62728",
                            lw=1.4))
        ax.plot([lx], [ly], "o", c="#d62728", ms=3)
        ax.set_xlim(-5, 5); ax.set_ylim(-5, 5)
        ax.set_aspect("equal")
        ax.set_title("%s\nt_rel=%.2f clr=%.2f" % (
            rr["model"], tr_s, clr), fontsize=7)
        ax.grid(alpha=.2)
        ax.set_xlabel("ego longitudinal (m)")
        ax.set_ylabel("lateral (m)")
    fig.suptitle("P5 sample: oriented ego box vs walker at closest approach",
                 fontsize=9)
    fig.tight_layout()
    fig.savefig(FIG + "/v3d_p5_geometry.png", dpi=170)
    plt.close(fig)

    # P7 statistics
    d4 = []
    p = os.path.join(C, "v3c_d4_cells.csv")
    if os.path.exists(p):
        d4 = list(csv.DictReader(open(p)))
    p7 = {"formal_runs": len(runs),
          "formal_valid": sum(1 for r in runs if r["valid"] == "1"),
          "diagnostic_d4": 50, "diagnostic_d4b": 10,
          "d4_cells": len(d4)}
    out["P7"] = p7
    lines.append("P7 " + json.dumps(p7))
    with open(os.path.join(D, "audits_v3d.txt"), "w") as fh:
        fh.write("\n".join(lines) + "\n")
    json.dump(out, open(os.path.join(D, "audits_v3d.json"), "w"), indent=2)
    print("\n".join(lines))


if __name__ == "__main__":
    main()
