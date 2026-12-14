#!/usr/bin/env python3
"""V5-0: unified 3-D database, feasibility mask, cells, audit."""
import csv
import math
import os
import re
from collections import Counter, defaultdict

BASE = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
V4 = BASE + "/ghost_pedestrian_v4ab/results/all_v4_runs.csv"
V5 = BASE + "/ghost_pedestrian_v5_3d/results/v5all_runs.csv"
OUT = BASE + "/ghost_pedestrian_v5_3d/results"
OFF0 = {1.0: 0.4, 1.5: 1.15, 2.0: 1.55, 2.5: 1.75, 3.0: 1.9}
VE = [5.5, 6.0, 6.5, 7.0, 7.5, 8.0]
VP = [1.0, 1.5, 2.0, 2.5, 3.0]
DT = [-1.0, -0.5, 0.0, 0.5, 1.0, 1.5]
T_APPROACH = 3.0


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


def xml_speed(out_dir):
    p = out_dir.replace("/runs/", "/routes/") + ".xml"
    try:
        t = open(p).read()
        m = re.search(r'walker_speed="([^"]+)"', t)
        return float(m.group(1)) if m else None
    except Exception:
        return None


def xml_params(out_dir):
    p = out_dir.replace("/runs/", "/routes/") + ".xml"
    try:
        t = open(p).read()
        a = re.search(r'vref="([^"]+)"', t)
        b = re.search(r'delta_t="([^"]+)"', t)
        return (float(a.group(1)) if a else None,
                float(b.group(1)) if b else None)
    except Exception:
        return None, None


rows = []
seen = set()
for path in (V4, V5):
    if not os.path.exists(path):
        continue
    for r in csv.DictReader(open(path)):
        od = r.get("out_dir", "")
        if not od or od in seen:
            continue
        seen.add(od)
        v, dt, vp = f(r.get("v_target")), f(r.get("delta_t_target")), f(r.get("vp"))
        if v is None or dt is None or vp is None:
            continue
        src = r.get("source") or r.get("run_id", "").split("_")[0]
        r["source_experiment"] = src
        r["v_ego_target"] = "%.3f" % v
        va = f(r.get("v_at_handover"))
        r["v_ego_actual"] = "" if va is None else "%.4f" % va
        r["v_ped_target"] = "%.2f" % vp
        vpa = xml_speed(od)
        r["v_ped_actual"] = "" if vpa is None else "%.4f" % vpa
        r["delta_t_target"] = "%+.3f" % dt
        ra, th, tp = f(r.get("release_actual")), f(r.get("t_handover")), f(r.get("tp"))
        if ra is not None and th is not None and tp is not None:
            r["delta_t_realized"] = "%+.4f" % (ra - th - (T_APPROACH - tp))
        else:
            r["delta_t_realized"] = ""
        ta = f(r.get("t_approach_actual"))
        r["T_approach"] = "" if ta is None else "%.4f" % ta
        xv, xd = xml_params(od)
        r["v_ego_xml"] = "" if xv is None else "%.4f" % xv
        r["delta_t_xml"] = "" if xd is None else "%+.3f" % xd
        r["xml_mismatch"] = int((xv is not None and abs(xv - v) > 5e-4)
                                or (xd is not None and abs(xd - dt) > 5e-4))
        r["grid"] = int(round(v, 3) in VE and round(vp, 2) in VP
                        and round(dt, 3) in DT)
        r["trace_path"] = os.path.join(od, "trace.jsonl")
        if r.get("valid") not in ("0", "1"):
            r["valid"] = "0"
        rows.append(r)

keys = []
for r in rows:
    for k in r:
        if k not in keys:
            keys.append(k)
with open(OUT + "/all_3d_runs.csv", "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=keys)
    w.writeheader()
    w.writerows(rows)
print("runs", len(rows), "valid", sum(1 for r in rows if r["valid"] == "1"),
      Counter(r["source_experiment"] for r in rows))

# feasibility mask and cells
groups = defaultdict(list)
for r in rows:
    if r["valid"] != "1" or r["grid"] != 1:
        continue
    k = (r["model"], round(f(r["v_target"]), 3), round(f(r["vp"]), 2),
         round(f(r["delta_t_target"]), 3))
    groups[k].append(r)

cells = []
for m in ("lead", "vad"):
    for vp in VP:
        for dt in DT:
            for v in VE:
                feas = dt >= -OFF0[round(vp, 2)] - 1e-9
                rs = groups.get((m, v, vp, dt), [])
                n = len(rs)
                k = sum(1 for r in rs if r.get("collision_pedestrian") == "1")
                lo, hi = wilson(k, n)
                cells.append({
                    "model": m, "v": "%.3f" % v, "vp": "%.2f" % vp,
                    "dt": "%+.3f" % dt, "feasible": int(feas),
                    "infeasible_reason": "" if feas else "release_before_handover",
                    "n_valid": n, "k_ped": k,
                    "rate_ped": "" if n == 0 else "%.4f" % (k / n),
                    "lo": "" if n == 0 else "%.4f" % lo,
                    "hi": "" if n == 0 else "%.4f" % hi,
                    "class20": cls(lo, hi, 0.2), "class50": cls(lo, hi, 0.5),
                    "class80": cls(lo, hi, 0.8),
                    "sources": "|".join(sorted({r["source_experiment"] for r in rs})),
                })
fields = list(cells[0].keys())
for name, rs in (("all_3d_cells.csv", cells),
                 ("feasibility_mask.csv", cells)):
    with open(os.path.join(OUT, name), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=fields)
        w.writeheader()
        w.writerows(rs)
print("cells", len(cells), "tested", sum(1 for c in cells if c["n_valid"]),
      "high20", sum(1 for c in cells if c["class20"] == "high"))
print("infeasible", sum(1 for c in cells if not c["feasible"]))
print("size dist", Counter(c["n_valid"] for c in cells))
