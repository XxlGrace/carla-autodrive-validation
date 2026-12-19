#!/usr/bin/env python3
"""V6-B: rebuild all core results under collision / near-miss (TTC<1s) failure."""
import csv
import json
import math
import os
from collections import Counter, defaultdict

import numpy as np

BASE = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
V6 = BASE + "/ghost_pedestrian_v6/results"
OFF0 = {1.0: 0.4, 1.25: 0.85, 1.5: 1.15, 1.75: 1.4, 2.0: 1.55,
        2.25: 1.65, 2.5: 1.75, 2.75: 1.85, 3.0: 1.9}
VE = [5.5, 6.0, 6.5, 7.0, 7.5, 8.0]
VP = [1.0, 1.5, 2.0, 2.5, 3.0]
DT = [-1.0, -0.5, 0.0, 0.5, 1.0, 1.5]
TAUS = (0.2, 0.5, 0.8)
RULES = [("collision", None), ("ttc<0.5", 0.5), ("ttc<1.0", 1.0),
         ("ttc<1.5", 1.5)]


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


def write_csv(name, rows):
    if not rows:
        return
    with open(os.path.join(V6, name), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)


def write_json(name, obj):
    json.dump(obj, open(os.path.join(V6, name), "w"), indent=1, default=str)


def md_table(h, rows):
    s = ["| " + " | ".join(str(x) for x in h) + " |",
         "|" + "|".join("---" for _ in h) + "|"]
    for r in rows:
        s.append("| " + " | ".join("" if x is None else str(x) for x in r) + " |")
    return "\n".join(s)


CELLS = list(csv.DictReader(open(V6 + "/all_cells_v6.csv")))
CELL = {}
for c in CELLS:
    k = (c["model"], round(f(c["v"]), 3), round(f(c["vp"]), 2),
         round(f(c["dt"]), 3))
    CELL[k] = c
RUNS = [r for r in csv.DictReader(open(V6 + "/all_runs_v6.csv"))
        if str(r.get("valid")) == "1"]
RUN_CELL = defaultdict(list)
for r in RUNS:
    v, vp, dt = f(r.get("v_target")), f(r.get("vp")), f(r.get("delta_t_target"))
    if None in (v, vp, dt):
        continue
    RUN_CELL[(r["model"], round(v, 3), round(vp, 2), round(dt, 3))].append(r)


def cell_of(m, v, vp, dt):
    return CELL.get((m, round(v, 3), round(vp, 2), round(dt, 3)))


def outcome(r, tau, kind="ttc"):
    coll = str(r.get("collision")) in ("1", "True")
    if kind == "collision":
        return int(coll)
    if coll:
        return 1
    mt = f(r.get("min_ttc_s"))
    return int(mt is not None and mt < tau)


def rule_cell_stats(tau, kind="ttc", thresh=0.2):
    out = {}
    for k, rs in RUN_CELL.items():
        n = len(rs)
        kk = sum(outcome(r, tau, kind) for r in rs)
        lo, hi = wilson(kk, n)
        out[k] = {"n": n, "k": kk, "rate": kk / n, "lo": lo, "hi": hi,
                  "cls": cls(lo, hi, thresh)}
    return out


# ---------------- summary ----------------
def base_stats():
    base = [c for c in CELLS if c["on_base_grid"] == "1"]
    out = {"cells": len(base)}
    for m in ("lead", "vad"):
        cc = [c for c in base if c["model"] == m]
        out[m] = {
            "cells": len(cc),
            "collision": {
                "high20": sum(1 for c in cc if c["col_class20"] == "high"),
                "high50": sum(1 for c in cc if c["col_class50"] == "high"),
                "high80": sum(1 for c in cc if c["col_class80"] == "high"),
            },
            "failure": {
                "high20": sum(1 for c in cc if c["fail_class20"] == "high"),
                "high50": sum(1 for c in cc if c["fail_class50"] == "high"),
                "high80": sum(1 for c in cc if c["fail_class80"] == "high"),
            },
        }
    return out


valid_n = len(RUNS)
col_n = sum(1 for r in RUNS if str(r.get("collision")) in ("1", "True"))
nm_n = sum(1 for r in RUNS if str(r.get("near_miss")) == "1")
fail_n = sum(1 for r in RUNS if str(r.get("failure")) == "1")
summary = {
    "runs_total": len(list(csv.DictReader(open(V6 + "/all_runs_v6.csv")))),
    "valid": valid_n,
    "collision": col_n, "near_miss": nm_n, "failure": fail_n,
    "p_col": col_n / valid_n, "p_nm": nm_n / valid_n,
    "p_fail": fail_n / valid_n,
    "by_model": {},
    "quality": dict(Counter(r.get("ttc_quality") for r in RUNS)),
    "base": base_stats(),
}
for m in ("lead", "vad"):
    rr = [r for r in RUNS if r["model"] == m]
    c = sum(1 for r in rr if str(r.get("collision")) in ("1", "True"))
    nm = sum(1 for r in rr if str(r.get("near_miss")) == "1")
    fa = sum(1 for r in rr if str(r.get("failure")) == "1")
    summary["by_model"][m] = {"valid": len(rr), "collision": c,
                              "near_miss": nm, "failure": fa,
                              "p_col": c / len(rr), "p_nm": nm / len(rr),
                              "p_fail": fa / len(rr)}
ttcs = [f(r.get("min_ttc_s")) for r in RUNS if f(r.get("min_ttc_s")) is not None]
summary["min_ttc_finite_runs"] = len(ttcs)
write_json("v6b_summary.json", summary)
print("summary failure", fail_n, "collision", col_n, "near_miss", nm_n)

# ---------------- base cell transitions ----------------
base_rows = []
for c in CELLS:
    if c["on_base_grid"] != "1":
        continue
    base_rows.append(c)
write_csv("base_cells_v6.csv", base_rows)
trans = Counter()
for c in base_rows:
    trans[(c["col_class20"], c["fail_class20"])] += 1
trans_rows = [{"col_class20": k[0], "fail_class20": k[1], "cells": v}
              for k, v in sorted(trans.items())]
write_csv("class_transitions_base.csv", trans_rows)
low_to_high = [c for c in base_rows
               if c["col_class20"] != "high" and c["fail_class20"] == "high"]
low_to_high.sort(key=lambda c: -f(c["p_failure"]))
write_csv("low_to_high_base.csv", low_to_high)
# per model counts of transitions
trans_model = Counter((c["model"], c["col_class20"], c["fail_class20"])
                      for c in base_rows)
print("low->high", len(low_to_high), Counter(c["model"] for c in low_to_high))

# ---------------- near-miss distribution ----------------
nm_rows = [c for c in base_rows if int(c["k_near_miss"]) > 0]
nm_top = sorted(nm_rows, key=lambda c: (-int(c["k_near_miss"]),
                                        -f(c["p_near_miss"])))[:30]
write_csv("near_miss_top_cells.csv", nm_top)
for key, name, vals in (("dt", "nearmiss_by_dt.csv", DT),
                        ("vp", "nearmiss_by_vp.csv", VP),
                        ("v", "nearmiss_by_ve.csv", VE)):
    rows = []
    for val in vals:
        cc = [c for c in base_rows
              if abs(f(c[key]) - val) < 1e-9]
        n = sum(int(c["n_valid"]) for c in cc)
        kn = sum(int(c["k_near_miss"]) for c in cc)
        kc = sum(int(c["k_collision"]) for c in cc)
        rows.append({key: val, "n": n, "k_collision": kc,
                     "k_near_miss": kn,
                     "p_collision": "%.3f" % (kc / n if n else 0),
                     "p_near_miss": "%.3f" % (kn / n if n else 0),
                     "near_miss_share_of_failure": "%.3f" % (kn / (kc + kn) if (kc + kn) else 0)})
    write_csv(name, rows)

# ---------------- 1-D curves ----------------
def line_cells(fixed, keys, values):
    rows = []
    for val in values:
        coords = dict(fixed)
        coords[keys] = val
        for m in ("lead", "vad"):
            c = cell_of(m, coords["v"], coords["vp"], coords["dt"])
            if not c or int(c["n_valid"]) == 0:
                continue
            rows.append({
                "model": m, "v_e": c["v"], "v_p": c["vp"], "dt": c["dt"],
                "n": c["n_valid"], "k_col": c["k_collision"],
                "p_col": c["p_collision"], "col_lo": c["col_lo"],
                "col_hi": c["col_hi"], "col_class20": c["col_class20"],
                "k_nm": c["k_near_miss"], "k_fail": c["k_failure"],
                "p_fail": c["p_failure"], "fail_lo": c["fail_lo"],
                "fail_hi": c["fail_hi"], "fail_class20": c["fail_class20"],
            })
    return rows


dt_grid = sorted({round(f(c["dt"]), 3) for c in CELLS
                  if c["model"] == "lead" and abs(f(c["v"]) - 7.5) < 1e-9
                  and abs(f(c["vp"]) - 1.5) < 1e-9})
vp_grid = sorted({round(f(c["vp"]), 2) for c in CELLS
                  if abs(f(c["v"]) - 7.5) < 1e-9
                  and abs(f(c["dt"])) < 1e-9})
ve_grid = sorted({round(f(c["v"]), 3) for c in CELLS
                  if abs(f(c["vp"]) - 1.5) < 1e-9
                  and abs(f(c["dt"]) + 1.0) < 1e-9})
write_csv("E1_dt.csv", line_cells({"v": 7.5, "vp": 1.5}, "dt", dt_grid))
write_csv("E2_vp.csv", line_cells({"v": 7.5, "dt": 0.0}, "vp", vp_grid))
write_csv("E3_ve.csv", line_cells({"vp": 1.5, "dt": -1.0}, "v", ve_grid))
print("1D grids", len(dt_grid), len(vp_grid), len(ve_grid))

# ---------------- 2-D planes ----------------
def plane(axis, fixed_val, name):
    rows = []
    for c in CELLS:
        ok = False
        if axis == "vp":
            ok = (abs(f(c["vp"]) - fixed_val) < 1e-9)
        elif axis == "v":
            ok = (abs(f(c["v"]) - fixed_val) < 1e-9)
        else:
            ok = (abs(f(c["dt"]) - fixed_val) < 1e-9)
        if not ok or int(c["n_valid"]) == 0:
            continue
        rows.append({"model": c["model"], "v_e": c["v"], "v_p": c["vp"],
                     "dt": c["dt"], "n": c["n_valid"],
                     "k_col": c["k_collision"], "p_col": c["p_collision"],
                     "col_class20": c["col_class20"],
                     "k_nm": c["k_near_miss"], "k_fail": c["k_failure"],
                     "p_fail": c["p_failure"],
                     "fail_class20": c["fail_class20"]})
    write_csv(name, rows)
    summ = {}
    for m in ("lead", "vad"):
        rr = [r for r in rows if r["model"] == m]
        hc = {r["v_e"] + "|" + r["v_p"] + "|" + r["dt"] for r in rr
              if r["col_class20"] == "high"}
        hf = {r["v_e"] + "|" + r["v_p"] + "|" + r["dt"] for r in rr
              if r["fail_class20"] == "high"}
        summ[m] = {"cells": len(rr), "high20_col": len(hc),
                   "high20_fail": len(hf),
                   "jaccard_col_fail": (len(hc & hf) / len(hc | hf)
                                        if (hc | hf) else None),
                   "new_high": len(hf - hc),
                   "lost_high": len(hc - hf)}
    return summ


planes = {
    "v3_vp1.5": plane("vp", 1.5, "plane_v3_vp1p5.csv"),
    "v4a_v7.5": plane("v", 7.5, "plane_v4a_v7p5.csv"),
    "v4b_dt0": plane("dt", 0.0, "plane_v4b_dt0.csv"),
}
summary["planes"] = planes
print("planes", json.dumps(planes, indent=1))

# ---------------- connectivity (base grid) ----------------
NEIGH = {
    "6": [(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)],
    "18": [(a, b, c) for a in (-1, 0, 1) for b in (-1, 0, 1) for c in (-1, 0, 1)
           if 0 < abs(a) + abs(b) + abs(c) <= 2],
    "26": [(a, b, c) for a in (-1, 0, 1) for b in (-1, 0, 1) for c in (-1, 0, 1)
           if (a, b, c) != (0, 0, 0)],
}


def comps(nodes, neigh):
    left = set(nodes)
    out = []
    while left:
        seed = left.pop()
        comp = {seed}
        stack = [seed]
        while stack:
            a = stack.pop()
            for d in neigh:
                b = (a[0] + d[0], a[1] + d[1], a[2] + d[2])
                if b in left:
                    left.remove(b)
                    comp.add(b)
                    stack.append(b)
        out.append(comp)
    return out


def base_index(k):
    return (VE.index(round(k[1], 3)), VP.index(round(k[2], 2)),
            DT.index(round(k[3], 3)))


lines = ["# V6 connectivity on base grid: collision vs failure (collision or TTC<1s)",
         "", "Confirmed high: Wilson lower >= tau; potential: upper >= tau.",
         "A=(6.0,1.5,-1.0), B=(7.5,1.5,-1.0).", ""]
conn_records = []
base_maps = {}
for m in ("lead", "vad"):
    for metric, pref in (("collision", "col"), ("failure", "fail")):
        for tau in TAUS:
            nodes = set()
            pot = set()
            for c in base_rows:
                if c["model"] != m:
                    continue
                lo = f(c[pref + "_lo"])
                hi = f(c[pref + "_hi"])
                idx = base_index((m, f(c["v"]), f(c["vp"]), f(c["dt"])))
                if lo >= tau:
                    nodes.add(idx)
                if hi >= tau:
                    pot.add(idx)
            for rule in ("6", "18", "26"):
                for lab, ns in (("confirmed", nodes), ("potential", pot)):
                    cc = comps(ns, NEIGH[rule])
                    sizes = sorted((len(x) for x in cc), reverse=True)
                    ia = base_index((m, 6.0, 1.5, -1.0))
                    ib = base_index((m, 7.5, 1.5, -1.0))
                    a_in, b_in = ia in ns, ib in ns
                    same = "-"
                    if a_in and b_in:
                        same = "same" if any(ia in x and ib in x for x in cc) else "diff"
                    lines.append("%s %-9s tau=%.1f rule=%s %-9s nodes=%3d comps=%2d "
                                 "sizes=%s A=%s B=%s AB=%s"
                                 % (m, metric, tau, rule, lab, len(ns), len(cc),
                                    ",".join(str(s) for s in sizes[:8]),
                                    "in" if a_in else "out",
                                    "in" if b_in else "out", same))
                    conn_records.append({"model": m, "metric": metric, "tau": tau,
                                         "rule": rule, "set": lab,
                                         "nodes": len(ns), "comps": len(cc),
                                         "sizes": ",".join(str(s) for s in sizes),
                                         "AB": same})
            lines.append("")
open(V6 + "/connectivity_v6.txt", "w").write("\n".join(lines) + "\n")
write_csv("connectivity_v6.csv", conn_records)
print("connectivity written")

# ---------------- VAD danger ridge under new failure ----------------
c3_pairs = [(ve, vp) for ve in (5.5, 6.0, 6.5, 7.0) for vp in (1.0, 1.5, 3.0)] + \
           [(ve, vp) for ve in (7.5, 8.0) for vp in (1.0, 1.5, 2.0, 2.5, 3.0)]
C3_DTS = [-1.0, -0.75, -0.5, -0.25, 0.0, 0.25, 0.5, 0.75, 1.0, 1.25,
          1.5, 1.75, 2.0, 2.25, 2.5]
c3v6 = []
for v, vp in sorted(set(c3_pairs)):
    dts = []
    for dt in C3_DTS:
        c = cell_of("vad", v, vp, dt)
        if c and int(c["n_valid"]) > 0:
            dts.append(dt)
    rows = {dt: cell_of("vad", v, vp, dt) for dt in dts}
    pf = {dt: f(rows[dt]["p_failure"]) for dt in dts}
    pc = {dt: f(rows[dt]["p_collision"]) for dt in dts}
    mx = max(pf.values())
    ties = [dt for dt in dts if abs(pf[dt] - mx) < 1e-9]
    base_dts = [dt for dt in dts if dt in DT]
    bmx = max(pc[dt] for dt in base_dts) if base_dts else 0.0
    bties = [dt for dt in base_dts if abs(pc[dt] - bmx) < 1e-9] if base_dts else []

    def ivs(sel):
        out = []
        for dt in sel:
            if out and dt - out[-1][1] <= 0.25 + 1e-9:
                out[-1][1] = dt
            else:
                out.append([dt, dt])
        return out

    step = 0.25 if len(dts) > 1 and min(b - a for a, b in zip(dts, dts[1:])) < 0.4 else 0.5
    emp = ivs([dt for dt in dts if pf[dt] >= 0.2])
    wil = ivs([dt for dt in dts if f(rows[dt]["fail_lo"]) >= 0.2])
    empc = ivs([dt for dt in dts if pc[dt] >= 0.2])
    wilc = ivs([dt for dt in dts if f(rows[dt]["col_lo"]) >= 0.2])
    c3v6.append({
        "v_e": "%.1f" % v, "v_p": "%.1f" % vp, "n_dt": len(dts),
        "dt_step": "%.2f" % step,
        "argmax_dt_fail": " ".join("%+g" % x for x in ties),
        "p_max_fail": "%.3f" % mx,
        "peak_high_fail": int(f(rows[ties[0]]["fail_lo"]) >= 0.2),
        "tie_count": len(ties),
        "boundary": int(min(dts) in ties or max(dts) in ties),
        "emp_window_fail": " ".join("[%+g,%+g]" % (a, b) for a, b in emp),
        "emp_width_fail": "%.2f" % sum((b - a) + step for a, b in emp),
        "wilson_window_fail": " ".join("[%+g,%+g]" % (a, b) for a, b in wil),
        "wilson_width_fail": "%.2f" % sum((b - a) + step for a, b in wil),
        "argmax_dt_col": " ".join("%+g" % x for x in bties),
        "p_max_col": "%.3f" % bmx,
        "peak_high_col": int(f(rows[bties[0]]["col_lo"]) >= 0.2),
        "emp_window_col": " ".join("[%+g,%+g]" % (a, b) for a, b in empc),
        "wilson_window_col": " ".join("[%+g,%+g]" % (a, b) for a, b in wilc),
        "ridge_shift": int(set(ties) != set(bties)),
    })
write_csv("c3_danger_v6.csv", c3v6)
print("c3 pairs", len(c3v6))

# extension table under failure k/n
ext = []
for v in (7.5, 8.0):
    for vp in VP:
        row = {"v_e": "%.1f" % v, "vp": "%.2f" % vp}
        for dt in (1.0, 1.25, 1.5, 1.75, 2.0, 2.25, 2.5):
            c = cell_of("vad", v, vp, dt)
            row["dt%+g" % dt] = ("%d/%d" % (int(c["k_failure"]), int(c["n_valid"]))
                                 if c and int(c["n_valid"]) else "-")
        ext.append(row)
write_csv("c3_extension_v6.csv", ext)

# ---------------- V5-C local structures under new failure ----------------
c4a = []
for v in (7.375, 7.5, 7.625, 7.75):
    for vp in (1.25, 1.5, 1.75):
        for dt in (-1.0, -0.875, -0.75):
            feas = dt >= -OFF0[round(vp, 2)] - 1e-9
            c = cell_of("lead", v, vp, dt)
            c4a.append({"v_e": "%.3f" % v, "v_p": "%.2f" % vp,
                        "dt": "%+.3f" % dt, "feasible": int(feas),
                        "n": c["n_valid"] if c else 0,
                        "k_col": c["k_collision"] if c else "",
                        "p_col": c["p_collision"] if c else "",
                        "col_class20": c["col_class20"] if c else "untested",
                        "k_nm": c["k_near_miss"] if c else "",
                        "k_fail": c["k_failure"] if c else "",
                        "p_fail": c["p_failure"] if c else "",
                        "fail_class20": c["fail_class20"] if c else "untested"})
write_csv("c4a_local_v6.csv", c4a)
c4b_cells = [("lead", 7.0, 1.5, -0.5), ("lead", 7.0, 2.0, -0.5),
             ("lead", 8.0, 1.5, -0.5), ("lead", 7.5, 1.5, -0.5),
             ("lead", 7.5, 2.0, -1.0), ("lead", 7.5, 2.0, -0.5)]
c4b = []
for m, v, vp, dt in c4b_cells:
    c = cell_of(m, v, vp, dt)
    c4b.append({"v_e": v, "v_p": vp, "dt": dt,
                "n": c["n_valid"], "k_col": c["k_collision"],
                "p_col": c["p_collision"], "col_class20": c["col_class20"],
                "k_nm": c["k_near_miss"], "k_fail": c["k_failure"],
                "p_fail": c["p_failure"], "fail_lo": c["fail_lo"],
                "fail_hi": c["fail_hi"], "fail_class20": c["fail_class20"]})
write_csv("c4b_v6.csv", c4b)
c4c_cells = [("vad", 6.0, 1.25, 0.5), ("vad", 6.5, 1.75, 1.0),
             ("vad", 7.5, 2.25, 1.0), ("lead", 6.0, 2.25, -1.0),
             ("lead", 7.0, 2.75, -0.5), ("lead", 7.75, 3.0, 0.0)]
c4c = []
for m, v, vp, dt in c4c_cells:
    c = cell_of(m, v, vp, dt)
    c4c.append({"model": m, "v_e": v, "v_p": vp, "dt": dt,
                "n": c["n_valid"], "k_col": c["k_collision"],
                "p_col": c["p_collision"], "col_class20": c["col_class20"],
                "k_nm": c["k_near_miss"], "k_fail": c["k_failure"],
                "p_fail": c["p_failure"], "fail_class20": c["fail_class20"]})
write_csv("c4c_v6.csv", c4c)
c5_cfgs = [(6.0, 1.5, -1.0), (7.5, 1.5, -1.0), (7.0, 1.5, 1.0),
           (8.0, 1.5, 1.5), (7.5, 1.5, 0.5), (7.5, 1.5, 0.0),
           (6.0, 2.5, -0.5), (7.5, 3.0, 1.0)]
c5 = []
for v, vp, dt in c5_cfgs:
    cl, cv = cell_of("lead", v, vp, dt), cell_of("vad", v, vp, dt)
    row = {"v_e": v, "v_p": vp, "dt": dt}
    for lab, c in (("lead", cl), ("vad", cv)):
        row[lab + "_n"] = c["n_valid"]
        row[lab + "_k_col"] = c["k_collision"]
        row[lab + "_p_col"] = c["p_collision"]
        row[lab + "_col_class20"] = c["col_class20"]
        row[lab + "_k_nm"] = c["k_near_miss"]
        row[lab + "_k_fail"] = c["k_failure"]
        row[lab + "_p_fail"] = c["p_failure"]
        row[lab + "_fail_class20"] = c["fail_class20"]
    c5.append(row)
write_csv("c5_v6.csv", c5)
# C2 offset cells under new failure
c2 = []
for c in CELLS:
    if c["on_base_grid"] == "1" or c["sources"] == "":
        continue
    # restrict to C2 lattice values
    v, vp, dt = round(f(c["v"]), 3), round(f(c["vp"]), 2), round(f(c["dt"]), 3)
    if v in (5.75, 6.25, 6.75, 7.25, 7.75) and vp in (1.25, 1.75, 2.25, 2.75) \
            and dt in (-0.75, -0.25, 0.25, 0.75, 1.25):
        c2.append({"model": c["model"], "v_e": c["v"], "v_p": c["vp"],
                   "dt": c["dt"], "n": c["n_valid"],
                   "k_col": c["k_collision"], "p_col": c["p_collision"],
                   "col_class20": c["col_class20"],
                   "k_nm": c["k_near_miss"], "k_fail": c["k_failure"],
                   "p_fail": c["p_failure"],
                   "fail_class20": c["fail_class20"]})
write_csv("c2_offset_v6.csv", sorted(c2, key=lambda r: (r["model"], r["v_e"],
                                                        r["v_p"], r["dt"])))

# ---------------- model overlap table (rules x thresholds) ----------------
common_cells = []
for v in VE:
    for vp in VP:
        for dt in DT:
            cl = cell_of("lead", v, vp, dt)
            cv = cell_of("vad", v, vp, dt)
            if cl and cv and int(cl["n_valid"]) > 0 and int(cv["n_valid"]) > 0:
                common_cells.append((v, vp, dt, cl, cv))
ov_rows = []
ov_lines = ["# V6 model overlap on %d common base cells" % len(common_cells), ""]
rule_stats = {}
for rname, tau in RULES:
    kind = "collision" if tau is None else "ttc"
    st_lead = rule_cell_stats(tau, kind) if tau is not None else None
    # build per-common-cell stats for this rule
    cells_stats = []
    for v, vp, dt, cl, cv in common_cells:
        out = {}
        for lab, c in (("lead", cl), ("vad", cv)):
            k = (lab, round(v, 3), round(vp, 2), round(dt, 3))
            if tau is None:
                n = int(c["n_valid"])
                kk = int(c["k_collision"])
            else:
                rs = RUN_CELL.get(k, [])
                n = len(rs)
                kk = sum(outcome(r, tau, "ttc") for r in rs)
            lo, hi = wilson(kk, n)
            out[lab] = (n, kk, kk / n, lo, hi)
        cells_stats.append((v, vp, dt, out))
    for thr in TAUS:
        hl = {(v, vp, dt) for v, vp, dt, o in cells_stats if o["lead"][3] >= thr}
        hv = {(v, vp, dt) for v, vp, dt, o in cells_stats if o["vad"][3] >= thr}
        both = hl & hv
        lo_ = hl - hv
        vo_ = hv - hl
        uni = hl | hv
        jac = (len(both) / len(uni)) if uni else None
        # clear-diff: one high, other confirmed low (hi < thr)
        clear = 0
        unc = 0
        for v, vp, dt, o in cells_stats:
            la, lb = o["lead"][3], o["lead"][4]
            va, vb = o["vad"][3], o["vad"][4]
            lh, vh = la >= thr, va >= thr
            ll, vl = lb < thr, vb < thr
            if (lh and vl) or (vh and ll):
                clear += 1
            if not lh and not vh and not ll and not vl:
                unc += 1
        rec = {"rule": rname, "tau": thr, "common": len(cells_stats),
               "lead_high": len(hl), "vad_high": len(hv),
               "both_high": len(both), "lead_only": len(lo_),
               "vad_only": len(vo_),
               "jaccard": ("%.3f" % jac) if jac is not None else "undef",
               "clear_diff": clear, "uncertain_both": unc}
        ov_rows.append(rec)
        ov_lines.append(str(rec))
        rule_stats[(rname, thr)] = rec
write_csv("overlap_table_v6.csv", ov_rows)
open(V6 + "/overlap_v6.txt", "w").write("\n".join(ov_lines) + "\n")
summary["overlap"] = ov_rows
print("overlap done")

# ---------------- ridge tables ----------------
lead_ridge = []
for c in sorted([c for c in CELLS if c["model"] == "lead"
                 and abs(f(c["vp"]) - 1.5) < 1e-9
                 and abs(f(c["dt"]) + 1.0) < 1e-9],
                key=lambda c: f(c["v"])):
    lead_ridge.append({"v_e": c["v"], "n": c["n_valid"],
                       "k_col": c["k_collision"], "p_col": c["p_collision"],
                       "col_class20": c["col_class20"],
                       "k_nm": c["k_near_miss"], "k_fail": c["k_failure"],
                       "p_fail": c["p_failure"], "fail_lo": c["fail_lo"],
                       "fail_hi": c["fail_hi"],
                       "fail_class20": c["fail_class20"]})
write_csv("lead_ridge_v6.csv", lead_ridge)
vad_scan = []
for c in sorted([c for c in CELLS if c["model"] == "vad"
                 and abs(f(c["v"]) - 7.5) < 1e-9
                 and abs(f(c["vp"]) - 1.5) < 1e-9],
                key=lambda c: f(c["dt"])):
    vad_scan.append({"dt": c["dt"], "n": c["n_valid"],
                     "k_col": c["k_collision"], "p_col": c["p_collision"],
                     "col_class20": c["col_class20"],
                     "k_nm": c["k_near_miss"], "k_fail": c["k_failure"],
                     "p_fail": c["p_failure"], "fail_class20": c["fail_class20"]})
write_csv("vad_scan_v6.csv", vad_scan)

# ---------------- geometry sensitivity (legacy P5 constants) ----------------
leg_path = os.path.join(V6, "ttc_runs_legacy.csv")
if os.path.exists(leg_path):
    LEG = {r["out_dir"]: r for r in csv.DictReader(open(leg_path))}
    def leg_out(r):
        t = LEG.get(r.get("out_dir"))
        coll = str(r.get("collision")) in ("1", "True")
        if not t:
            return coll, False, coll, None
        mt = f(t.get("min_ttc_s"))
        nm = (not coll) and (mt is not None) and (mt < 1.0)
        return coll, nm, (coll or nm), mt
    gs = {"totals": {}, "by_model": {}, "base_high20": {}}
    vals = [leg_out(r) for r in RUNS]
    gs["totals"] = {"collision": sum(int(v[0]) for v in vals),
                    "near_miss": sum(int(v[1]) for v in vals),
                    "failure": sum(int(v[2]) for v in vals)}
    for m in ("lead", "vad"):
        vv = [leg_out(r) for r in RUNS if r["model"] == m]
        gs["by_model"][m] = {"valid": len(vv),
                             "collision": sum(int(x[0]) for x in vv),
                             "near_miss": sum(int(x[1]) for x in vv),
                             "failure": sum(int(x[2]) for x in vv)}
    # legacy base-cell high20 failure
    for m in ("lead", "vad"):
        cc = [c for c in base_rows if c["model"] == m]
        h_leg = 0
        trans_l = Counter()
        for c in cc:
            k = (m, round(f(c["v"]), 3), round(f(c["vp"]), 2),
                 round(f(c["dt"]), 3))
            rs = RUN_CELL.get(k, [])
            if not rs:
                continue
            kk = sum(int(leg_out(r)[2]) for r in rs)
            lo, hi = wilson(kk, len(rs))
            lh = lo >= 0.2
            if lh:
                h_leg += 1
            trans_l[(c["col_class20"], cls(lo, hi, 0.2))] += 1
        gs["base_high20"][m] = {
            "legacy_high20": h_leg,
            "measured_high20": summary["base"][m]["failure"]["high20"],
            "legacy_transitions": {k[0] + "->" + k[1]: v
                                   for k, v in trans_l.items()},
        }
    summary["geometry_sensitivity"] = gs
    print("geometry sensitivity", json.dumps(gs, indent=1))
write_json("v6b_summary.json", summary)
print("ANALYSIS DONE")
