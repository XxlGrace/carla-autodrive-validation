#!/usr/bin/env python3
"""V3 grid summary: merge the new 2-D runs with the exact V2-C cells."""
import argparse
import csv
import math
import os

VS = (5.5, 6.0, 6.5, 7.0, 7.5, 8.0)
DTS = (-1.0, -0.5, 0.0, 0.5, 1.0, 1.5)


def f(x, d=None):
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


def cls(lo, hi, tau):
    if math.isnan(lo):
        return "undefined"
    if lo >= tau:
        return "high"
    if hi < tau:
        return "low"
    return "uncertain"


ap = argparse.ArgumentParser()
ap.add_argument("--new", required=True)         # results/v3/runs.csv
ap.add_argument("--existing", required=True)    # v2c/merged_runs.csv
ap.add_argument("--outdir", required=True)
a = ap.parse_args()
os.makedirs(a.outdir, exist_ok=True)
new = list(csv.DictReader(open(a.new)))
old = list(csv.DictReader(open(a.existing)))
keep = []
for r in old:
    v = f(r.get("v_target")); dt = f(r.get("delta_t_target"))
    vp = f(r.get("vp"))
    if v is None or dt is None or vp is None:
        continue
    if any(abs(v - x) < 1e-6 for x in VS) and any(abs(dt - x) < 1e-6
                                                  for x in DTS) \
            and abs(vp - 1.5) < 1e-6:
        keep.append(r)
new_rows = []
for r in new:
    v = f(r.get("v_target")); dt = f(r.get("delta_t_target"))
    vp = f(r.get("vp"))
    if any(abs(v - x) < 1e-6 for x in VS) and any(abs(dt - x) < 1e-6
                                                  for x in DTS) \
            and abs(vp - 1.5) < 1e-6:
        new_rows.append(r)
allrows = keep + new_rows
fields = list(allrows[0].keys())
with open(os.path.join(a.outdir, "grid_runs.csv"), "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=fields)
    w.writeheader()
    w.writerows(allrows)
print("existing cell rows", len(keep), "new", len(new_rows),
      "total", len(allrows))

out = []
for m in ("lead", "vad"):
    for v in VS:
        for dt in DTS:
            rs = [r for r in allrows if r["model"] == m
                  and abs(f(r.get("v_target")) - v) < 1e-6
                  and abs(f(r.get("delta_t_target")) - dt) < 1e-6]
            val = [r for r in rs if r["valid"] == "1"]
            n = len(val)
            kp = sum(1 for r in val if r["collision_pedestrian"] == "1")
            ka = sum(1 for r in val if r["collision_any"] == "1")
            kf = sum(1 for r in val
                     if r["termination_reason"] not in ("safe_pass",
                                                        "early_clear"))
            lo, hi = wilson(kp, n)
            src = ("none" if not rs else
                   ("new" if not any(r in old for r in rs) else
                    ("existing" if not any(r in new_rows for r in rs)
                     else "mixed")))
            out.append({
                "model": m, "v": "%.3f" % v, "dt": "%+.3f" % dt,
                "n_total": len(rs), "n_valid": n, "k_ped": kp,
                "k_any": ka, "k_fail": kf,
                "rate_ped": "%.4f" % (kp / n) if n else "",
                "rate_any": "%.4f" % (ka / n) if n else "",
                "rate_fail": "%.4f" % (kf / n) if n else "",
                "lo_ped": "" if n == 0 else "%.4f" % lo,
                "hi_ped": "" if n == 0 else "%.4f" % hi,
                "class20": cls(lo, hi, 0.2) if n else "undefined",
                "class50": cls(lo, hi, 0.5) if n else "undefined",
                "class80": cls(lo, hi, 0.8) if n else "undefined",
                "source": src})
with open(os.path.join(a.outdir, "grid.csv"), "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=list(out[0].keys()))
    w.writeheader()
    w.writerows(out)
print("cells", len(out))
for r in out:
    if r["model"] == "lead" and r["dt"] in ("+0.000", "-1.000"):
        print("  v=%s dt=%s n=%s k=%s rate=%s %s" % (
            r["v"], r["dt"], r["n_valid"], r["k_ped"], r["rate_ped"],
            r["class20"]))
