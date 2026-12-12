#!/usr/bin/env python3
"""V3-D database: V3-C (1560) + E3 runs, unified keys, cells, audits."""
import csv
import math
import os
import re
from collections import Counter

BASE = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
V3C = BASE + "/ghost_pedestrian_v3c/results/all_compatible_runs.csv"
V3D = BASE + "/ghost_pedestrian_v3d/results"
E3 = V3D + "/e3all_runs.csv"
OUT = V3D


def f(x, d=None):
    try:
        return float(x)
    except Exception:
        return d


def wilson(k, n, z=1.96):
    if n <= 0:
        return float("nan"), float("nan")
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


def xml_params(out_dir):
    p = out_dir.replace("/runs/", "/routes/") + ".xml"
    if not os.path.exists(p):
        return None, None
    try:
        t = open(p).read()
    except Exception:
        return None, None
    a = re.search(r'vref="([^"]+)"', t)
    b = re.search(r'delta_t="([^"]+)"', t)
    try:
        return (float(a.group(1)) if a else None,
                float(b.group(1)) if b else None)
    except Exception:
        return None, None


rows = []
seen = set()
for src, path in (("v3c", V3C), ("e3", E3)):
    if not os.path.exists(path):
        continue
    for r in csv.DictReader(open(path)):
        od = r.get("out_dir", "")
        if not od or od in seen:
            continue
        seen.add(od)
        v = f(r.get("v_target")); dt = f(r.get("delta_t_target"))
        vp = f(r.get("vp"))
        if v is None or dt is None or vp is None:
            continue
        if not r.get("source"):
            rid = r.get("run_id", "")
            r["source"] = rid.split("_")[0] if rid else src
        if src == "e3":
            r["source"] = r.get("source") or "e3"
        av, ad = xml_params(od)
        r["v_xml"] = "" if av is None else "%.4f" % av
        r["dt_xml"] = "" if ad is None else "%+.3f" % ad
        r["xml_mismatch"] = int(
            (av is not None and abs(av - v) > 5e-4)
            or (ad is not None and abs(ad - dt) > 5e-4))
        if r.get("valid") not in ("0", "1"):
            r["valid"] = "0"
        rows.append(r)

keys = []
for r in rows:
    for k in r:
        if k not in keys:
            keys.append(k)
with open(os.path.join(OUT, "all_v3d_runs.csv"), "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=keys)
    w.writeheader(); w.writerows(rows)
print("runs", len(rows), Counter(r["source"] for r in rows),
      "valid", sum(1 for r in rows if r["valid"] == "1"))

groups = {}
for r in rows:
    k = (r["model"], round(f(r["v_target"]), 4),
         round(f(r["delta_t_target"]), 3), round(f(r["vp"]), 3))
    groups.setdefault(k, []).append(r)
cells = []
for (m, v, dt, vp), rs in sorted(groups.items()):
    val = [r for r in rs if r["valid"] == "1"]
    n = len(val)
    kp = sum(1 for r in val if r["collision_pedestrian"] == "1")
    ka = sum(1 for r in val if r["collision_any"] == "1")
    kf = sum(1 for r in val
             if r["termination_reason"] not in ("safe_pass", "early_clear"))
    lo, hi = wilson(kp, n)
    space = ("ve_dt" if abs(vp - 1.5) < 1e-9 else
             ("vp_dt" if abs(v - 7.5) < 1e-9 else "ve_vp"))
    cells.append({
        "model": m, "v": "%.4f" % v, "dt": "%+.3f" % dt,
        "vp": "%.3f" % vp, "space": space,
        "n_total": len(rs), "n_valid": n,
        "n_xml_mismatch": sum(1 for r in rs
                              if str(r.get("xml_mismatch")) == "1"),
        "k_ped": kp, "k_any": ka, "k_fail": kf,
        "rate_ped": "%.4f" % (kp / n) if n else "",
        "rate_any": "%.4f" % (ka / n) if n else "",
        "rate_fail": "%.4f" % (kf / n) if n else "",
        "lo_ped": "" if n == 0 else "%.4f" % lo,
        "hi_ped": "" if n == 0 else "%.4f" % hi,
        "class20": cls(lo, hi, 0.2), "class50": cls(lo, hi, 0.5),
        "class80": cls(lo, hi, 0.8),
        "sources": "|".join(sorted({r["source"] for r in rs})),
    })
with open(os.path.join(OUT, "all_v3d_cells.csv"), "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=list(cells[0].keys()))
    w.writeheader(); w.writerows(cells)
print("cells", len(cells))

audit = []
for (m, v, dt, vp), rs in sorted(groups.items()):
    audit.append({
        "model": m, "v": "%.4f" % v, "dt": "%+.3f" % dt, "vp": "%.3f" % vp,
        "n_total": len(rs),
        "n_valid": sum(1 for r in rs if r["valid"] == "1"),
        "sources": "|".join(sorted({r["source"] for r in rs})),
        "run_ids": "|".join(sorted(r["run_id"] for r in rs)),
        "invalid_reasons": "|".join(sorted(
            r["invalid_reason"] for r in rs if r["valid"] != "1")),
        "n_xml_mismatch": sum(1 for r in rs
                              if str(r.get("xml_mismatch")) == "1"),
    })
with open(os.path.join(OUT, "config_audit_v3d.csv"), "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=list(audit[0].keys()))
    w.writeheader(); w.writerows(audit)

with open(os.path.join(OUT, "all_v3d_scatter.csv"), "w", newline="") as fh:
    cols = ["source", "model", "run_id", "v_target", "delta_t_target",
            "vp", "valid", "collision_pedestrian", "collision_any",
            "termination_reason", "out_dir"]
    w = csv.DictWriter(fh, fieldnames=cols)
    w.writeheader()
    for r in rows:
        w.writerow({k: r.get(k, "") for k in cols})
print("scatter", len(rows), "xml_mismatch",
      sum(1 for r in rows if str(r.get("xml_mismatch")) == "1"))
