#!/usr/bin/env python3
"""V2-C final data: collect the 60 runs, merge V2-A/B/C, audit the missing P
times, and write the per-axis summary with the shared-config rule."""
import csv
import json
import math
import os
import subprocess
import sys

BASE = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/" \
       "ghost_pedestrian_v2"
PY = "/home/lab2439/Work/XXL/envs/vad/vad-b2d-310/bin/python"
OUT = os.path.join(BASE, "results/v2c")
os.makedirs(OUT, exist_ok=True)


def fnum(x, d=None):
    try:
        return float(x)
    except Exception:
        return d


def wilson(k, n, z=1.96):
    if n <= 0:
        return (float("nan"), float("nan"))
    p = k / float(n)
    dd = 1 + z * z / n
    c = (p + z * z / (2 * n)) / dd
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / dd
    return max(0.0, c - h), min(1.0, c + h)


# ---------------------------------------------------------------- collect C
subprocess.run([PY, os.path.join(BASE, "scripts/collect_v2.py"),
                "--manifest", "/tmp/v2c_lead.csv",
                "--out", os.path.join(OUT, "runs.csv")], check=True)
c = list(csv.DictReader(open(os.path.join(OUT, "runs.csv"))))
b = list(csv.DictReader(open(os.path.join(BASE, "results/v2b/runs.csv"))))
rows = b + c
for r in rows:
    v = fnum(r.get("v_target"), 0.0)
    dt = fnum(r.get("delta_t_target"), 0.0)
    vp = fnum(r.get("vp"), 0.0)
    r["t_approach"] = "3.0"
    r["protocol"] = "v1.2_scheme_d_b130736"
    r["config_key"] = "%s|v=%.3f|dt=%+.3f|vp=%.3f|T=3.000" % (
        r["model"], v, dt, vp)
fields = list(rows[0].keys())
with open(os.path.join(OUT, "merged_runs.csv"), "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=fields)
    w.writeheader()
    w.writerows(rows)
print("merged", len(rows), "C", len(c))

# ------------------------------------------------------- missing-P audit
audit = []
for r in rows:
    if r.get("valid") != "1" or r.get("p_actual") not in ("", None):
        continue
    term = r.get("termination_reason", "")
    try:
        d = json.load(open(os.path.join(r["out_dir"], "summary.json")))
    except Exception:
        d = {}
    rel = fnum(d.get("release_actual_s"), fnum(r.get("release_actual")))
    clr = fnum(d.get("ego_cleared_time_s"),
               fnum(r.get("ego_cleared_time_s")))
    plan = fnum(d.get("p_plan_s"), fnum(r.get("p_plan")))
    if term == "early_clear":
        cls = "early_clear"
    elif clr is not None and rel is not None and clr < rel:
        cls = "cleared_before_release"
    elif clr is not None and plan is not None and clr < plan:
        cls = "cleared_before_P"
    elif clr is not None and plan is not None:
        cls = "cleared_at_plan_no_P"
    elif term == "scenario_timeout":
        cls = "timeout_no_P"
    else:
        cls = "other"
    audit.append({"run_id": r["run_id"], "model": r["model"],
                  "v": r.get("v_target"), "dt": r.get("delta_t_target"),
                  "vp": r.get("vp"), "outcome": term,
                  "release_s": rel, "ego_cleared_s": clr,
                  "p_plan_s": plan, "class": cls})
with open(os.path.join(OUT, "p_missing_audit.csv"), "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=list(audit[0].keys()))
    w.writeheader()
    w.writerows(audit)
from collections import Counter
print("P missing", len(audit), Counter(a["class"] for a in audit))

# ----------------------------------------------------------- axis summary
axes = []
for r in rows:
    v = fnum(r.get("v_target"))
    dt = fnum(r.get("delta_t_target"))
    vp = fnum(r.get("vp"))
    if v is None or dt is None or vp is None:
        continue
    if abs(v - 7.5) < 1e-6 and abs(vp - 1.5) < 1e-6:
        axes.append(("e1", dt, r))
    if abs(v - 7.5) < 1e-6 and abs(dt) < 1e-6:
        axes.append(("e2", vp, r))
    if abs(dt + 1.0) < 1e-6 and abs(vp - 1.5) < 1e-6:
        axes.append(("e3", v, r))

groups = {}
for ax, x, r in axes:
    groups.setdefault((ax, r["model"], round(x, 3)), []).append(r)
out = []
for (ax, m, x), rs in sorted(groups.items()):
    n_all = len(rs)
    val = [r for r in rs if r["valid"] == "1"]
    n = len(val)
    kp = sum(1 for r in val if r["collision_pedestrian"] == "1")
    ka = sum(1 for r in val if r["collision_any"] == "1")
    kf = sum(1 for r in val
             if r["termination_reason"] not in ("safe_pass", "early_clear"))
    lo, hi = wilson(kp, n)
    out.append({"axis": ax, "model": m, "x": "%.3f" % x,
                "n_total": n_all, "n_valid": n,
                "k_ped": kp, "k_any": ka, "k_fail": kf,
                "rate_ped": "%.4f" % (kp / n) if n else "",
                "wilson_lo": "%.4f" % lo if n else "",
                "wilson_hi": "%.4f" % hi if n else "",
                "rate_any": "%.4f" % (ka / n) if n else "",
                "rate_fail": "%.4f" % (kf / n) if n else ""})
with open(os.path.join(OUT, "summary.csv"), "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=list(out[0].keys()))
    w.writeheader()
    w.writerows(out)
print("summary rows", len(out))
for key in ("e1", "e2", "e3"):
    print("==", key)
    for r in out:
        if r["axis"] == key and r["model"] == "lead":
            print("  %s n=%s/%s k=%s rate=%s CI=[%s,%s]" % (
                r["x"], r["n_valid"], r["n_total"], r["k_ped"],
                r["rate_ped"], r["wilson_lo"], r["wilson_hi"]))
