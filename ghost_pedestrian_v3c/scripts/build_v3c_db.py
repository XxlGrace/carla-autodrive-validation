#!/usr/bin/env python3
"""P0: unify V2-C + V3-A + V3-B runs into the V3-C database.

Identity of a run is its out_dir (run_id is reused between LEAD and VAD).
Outputs (results/v3c/):
  all_compatible_runs.csv  one row per real run, source-tagged
  all_2d_cells.csv         every physical config with n/k/Wilson/class
  config_audit.csv         per-config sources, counts, invalid reasons
  stats.txt                observed/high sets and Jaccard (base 2-D grid)
"""
import csv
import math
import os
from collections import Counter

BASE = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
OUT = BASE + "/ghost_pedestrian_v3c/results"
os.makedirs(OUT, exist_ok=True)

FILES = [
    ("v2c", BASE + "/ghost_pedestrian_v2/results/v2c/merged_runs.csv"),
    ("v3a", BASE + "/ghost_pedestrian_v3/results/v3/runs.csv"),
    ("v3b", BASE + "/ghost_pedestrian_v3/results/v3b/runs.csv"),
    ("v3c", BASE + "/ghost_pedestrian_v3c/results/runs.csv"),
]
import re


def route_xml(out_dir):
    d = out_dir.replace("/runs/", "/routes/")
    return d + ".xml"


def xml_params(out_dir):
    p = route_xml(out_dir)
    if not os.path.exists(p):
        return None, None
    try:
        txt = open(p).read()
    except Exception:
        return None, None
    v = re.search(r'vref="([^"]+)"', txt)
    d = re.search(r'delta_t="([^"]+)"', txt)
    try:
        return (float(v.group(1)) if v else None,
                float(d.group(1)) if d else None)
    except Exception:
        return None, None
VS = (5.5, 6.0, 6.5, 7.0, 7.5, 8.0)
DTS = (-1.0, -0.5, 0.0, 0.5, 1.0, 1.5)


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


rows = []
seen = set()
keys = []
for src, path in FILES:
    if not os.path.exists(path):
        continue
    for r in csv.DictReader(open(path)):
        od = r.get("out_dir", "")
        if not od or od in seen:
            continue
        seen.add(od)
        v = f(r.get("v_target"))
        dt = f(r.get("delta_t_target"))
        vp = f(r.get("vp"))
        if v is None or dt is None or vp is None:
            continue
        key = ("v1.2_scheme_d_b130736|%s|v=%.3f|dt=%+.3f|vp=%.3f|T=%.3f"
               % (r["model"], v, dt, vp, 3.0))
        r["source"] = src
        r["config_key"] = key
        r["t_approach"] = "3.0"
        av, ad = xml_params(od)
        r["v_xml"] = "" if av is None else "%.3f" % av
        r["dt_xml"] = "" if ad is None else "%+.3f" % ad
        r["xml_mismatch"] = int(
            (av is not None and abs(av - v) > 5e-4)
            or (ad is not None and abs(ad - dt) > 5e-4))
        if r.get("valid") not in ("0", "1"):
            r["valid"] = "0"
        for k in r:
            if k not in keys:
                keys.append(k)
        rows.append(r)

with open(os.path.join(OUT, "all_compatible_runs.csv"), "w",
          newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=keys)
    w.writeheader()
    w.writerows(rows)
print("runs", len(rows), Counter(r["source"] for r in rows),
      "valid", sum(1 for r in rows if r["valid"] == "1"))
print("models", Counter((r["source"], r["model"]) for r in rows))
print("t_approach", Counter(r["t_approach"] for r in rows))

# cells
groups = {}
for r in rows:
    v = f(r["v_target"]); dt = f(r["delta_t_target"]); vp = f(r["vp"])
    gk = (r["model"], round(v, 3), round(dt, 3), round(vp, 3))
    groups.setdefault(gk, []).append(r)
cells = []
for (m, v, dt, vp), rs in sorted(groups.items()):
    val = [r for r in rs if r["valid"] == "1"]
    n = len(val)
    kp = sum(1 for r in val if r["collision_pedestrian"] == "1")
    ka = sum(1 for r in val if r["collision_any"] == "1")
    kf = sum(1 for r in val
             if r["termination_reason"] not in ("safe_pass", "early_clear"))
    lo, hi = wilson(kp, n)
    space = ("ve_dt" if abs(vp - 1.5) < 1e-6 else
             ("vp_dt" if abs(v - 7.5) < 1e-6 else "ve_vp"))
    cells.append({
        "model": m, "v": "%.3f" % v, "dt": "%+.3f" % dt,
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
with open(os.path.join(OUT, "all_2d_cells.csv"), "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=list(cells[0].keys()))
    w.writeheader()
    w.writerows(cells)
print("cells", len(cells))

with open(os.path.join(OUT, "all_2d_scatter.csv"), "w", newline="") as fh:
    cols = ["source", "model", "run_id", "v_target", "delta_t_target",
            "vp", "valid", "collision_pedestrian", "collision_any",
            "termination_reason", "outcome", "config_key"]
    w = csv.DictWriter(fh, fieldnames=cols)
    w.writeheader()
    for r in rows:
        w.writerow({k: (r.get("termination_reason") if k == "outcome"
                        else r.get(k, "")) for k in cols})
print("scatter", len(rows), "xml_mismatch",
      sum(1 for r in rows if str(r.get("xml_mismatch")) == "1"),
      "xml_missing", sum(1 for r in rows if r.get("v_xml") == ""))

audit = []
for (m, v, dt, vp), rs in sorted(groups.items()):
    audit.append({
        "model": m, "v": "%.3f" % v, "dt": "%+.3f" % dt, "vp": "%.3f" % vp,
        "n_total": len(rs),
        "n_valid": sum(1 for r in rs if r["valid"] == "1"),
        "sources": "|".join(sorted({r["source"] for r in rs})),
        "run_ids": "|".join(sorted(r["run_id"] for r in rs)),
        "invalid_reasons": "|".join(sorted(
            r["invalid_reason"] for r in rs if r["valid"] != "1")),
    })
with open(os.path.join(OUT, "config_audit.csv"), "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=list(audit[0].keys()))
    w.writeheader()
    w.writerows(audit)

# base-grid observed/high Jaccard
def sets_of(level):
    out = {}
    for m in ("lead", "vad"):
        s = set()
        for c in cells:
            if c["model"] != m or abs(f(c["vp"]) - 1.5) > 1e-6:
                continue
            if not any(abs(f(c["v"]) - v) < 1e-6 for v in VS):
                continue
            if not any(abs(f(c["dt"]) - d) < 1e-6 for d in DTS):
                continue
            if int(c["n_valid"]) == 0:
                continue
            if level == "observed" and int(c["k_any"]) > 0:
                s.add((f(c["v"]), f(c["dt"])))
            ck = {"high20": "class20", "high50": "class50",
                  "high80": "class80"}.get(level)
            if ck is not None and c[ck] == "high":
                s.add((f(c["v"]), f(c["dt"])))
        out[m] = s
    return out


lines = []
for level in ("observed", "high20", "high50", "high80"):
    s = sets_of(level)
    inter = s["lead"] & s["vad"]
    union = s["lead"] | s["vad"]
    j = (float("nan") if not union else len(inter) / float(len(union)))
    lines.append("%s: LEAD=%d VAD=%d inter=%d union=%d J=%s"
                 % (level, len(s["lead"]), len(s["vad"]), len(inter),
                    len(union), "undefined" if math.isnan(j) else "%.4f" % j))
with open(os.path.join(OUT, "stats.txt"), "w") as fh:
    fh.write("\n".join(lines) + "\n")
print("\n".join(lines))
