#!/usr/bin/env python3
"""V5-C analysis: C1 fix, C2 offset-grid structure, C3 VAD phase,
C4 LEAD local/connection, C5 model comparison, resolution coverage."""
import csv
import json
import math
import os
from collections import Counter, defaultdict

from v5c_common import (CFG, DT, OFF0, OUT, VE, VP, base_key, f, is_high,
                        is_potential, load_cells, load_runs, manifest_cells,
                        wilson, NAN)

CELLS = load_cells()
RUNS = load_runs()
MODELS = ("lead", "vad")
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


def cell_of(k):
    return CELLS.get(k)


def write(name, rows, fields=None):
    if not rows:
        print("skip empty", name)
        return
    fields = fields or list(rows[0].keys())
    with open(os.path.join(OUT, name), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)


def md(h, rows):
    s = ["| " + " | ".join(h) + " |",
         "|" + "|".join("---" for _ in h) + "|"]
    for r in rows:
        s.append("| " + " | ".join(str(x) for x in r) + " |")
    return "\n".join(s)


# ================= C1 =================
c1_rows = []
for m, v, vp, dt in (("lead", 6.5, 2.5, 1.5), ("lead", 8.0, 3.0, -1.0),
                     ("vad", 8.0, 2.5, -1.0)):
    c = cell_of(base_key(m, v, vp, dt))
    if c:
        c1_rows.append({"model": m, "v": v, "vp": vp, "dt": dt,
                        "n": c["n"], "k": c["k"],
                        "rate": "%.3f" % c["rate"], "lo": c["lo"],
                        "hi": c["hi"], "class20": c["class20"]})
write("c1_completed.csv", c1_rows)
print("C1", c1_rows)

# ================= C2 =================
c2_cells = manifest_cells("c2")
c2_out = []
for k in c2_cells:
    m, v, vp, dt = k
    c = cell_of(k)
    corners = []
    for sv in (-1, 1):
        for sp in (-1, 1):
            for st in (-1, 1):
                ck = (m, round(v + sv * 0.25, 3), round(vp + sp * 0.25, 2),
                      round(dt + st * 0.25, 3))
                corners.append(CELLS.get(ck))
    tested = [x for x in corners if x is not None and x["n"] > 0]
    c_tested = len(tested)
    c_coll = sum(x["k"] for x in tested)
    c_high = sum(1 for x in tested if is_high(x))
    c_rate_max = max((x["rate"] for x in tested), default=NAN)
    row = {"model": m, "v": v, "vp": vp, "dt": dt,
           "n": c["n"] if c else 0, "k": c["k"] if c else 0,
           "rate": "%.3f" % c["rate"] if c else "",
           "lo": c["lo"] if c else "", "hi": c["hi"] if c else "",
           "class20": c["class20"] if c else "untested",
           "corner_tested": c_tested, "corner_coll": c_coll,
           "corner_high": c_high,
           "corner_rate_max": "%.2f" % c_rate_max if not math.isnan(c_rate_max) else ""}
    if c and c["class20"] == "high":
        if c_high > 0:
            lab = "extension"
        elif c_tested == 8 and c_coll == 0:
            lab = "isolated_high_zero_corners"
        else:
            lab = "isolated_high_weak_corners"
    elif c and c["k"] == 0 and c_high >= 6:
        lab = "hole"
    else:
        lab = "not_high"
    row["label"] = lab
    c2_out.append(row)
write("c2_cells.csv", c2_out)
print("C2", len(c2_out), Counter(r["label"] for r in c2_out))
for r in c2_out:
    if r["label"] in ("isolated_high_zero_corners", "isolated_high_weak_corners",
                      "hole"):
        print("  C2 special", r["model"], r["v"], r["vp"], r["dt"], r["k"],
              "/", r["n"], "corners", r["corner_tested"], r["corner_coll"],
              r["corner_high"], r["label"])

# ================= C3 =================
c3_pairs = []
for ve in (5.5, 6.0, 6.5, 7.0):
    for vp in (1.0, 1.5, 3.0):
        c3_pairs.append((ve, vp))
for ve in (7.5, 8.0):
    for vp in (1.0, 1.5, 2.0, 2.5, 3.0):
        c3_pairs.append((ve, vp))
pairs = sorted(set(c3_pairs))
C3_DTS = ([-1.0, -0.75, -0.5, -0.25, 0.0, 0.25, 0.5, 0.75, 1.0, 1.25,
           1.5, 1.75, 2.0, 2.25, 2.5])
c3_out = []
for v, vp in pairs:
    dts = sorted(dt for dt in C3_DTS
                 if cell_of(("vad", v, vp, round(dt, 3))) is not None
                 and cell_of(("vad", v, vp, round(dt, 3)))["n"] > 0)
    cs = {dt: cell_of(("vad", v, vp, round(dt, 3))) for dt in dts}
    rates = {dt: cs[dt]["rate"] for dt in dts}
    mx = max(rates.values())
    ties = [dt for dt in dts if abs(rates[dt] - mx) < 1e-9]
    # base-only argmax
    base_dts = [dt for dt in dts if dt in DT]
    base_mx = max(rates[dt] for dt in base_dts) if base_dts else NAN
    base_ties = [dt for dt in base_dts if abs(rates[dt] - base_mx) < 1e-9]

    def intervals(sel_dts):
        ivs = []
        for dt in sel_dts:
            if ivs and dt - ivs[-1][1] <= 0.25 + 1e-9:
                ivs[-1][1] = dt
            else:
                ivs.append([dt, dt])
        step = 0.25 if len(dts) > 1 and min(
            b - a for a, b in zip(dts, dts[1:])) < 0.4 else 0.5
        return ivs, [(b - a) + step for a, b in ivs], step

    emp = [dt for dt in dts if rates[dt] >= 0.2]
    e_ivs, e_w, step = intervals(emp)
    wil = [dt for dt in dts if cs[dt]["lo"] >= 0.2]
    w_ivs, w_w, _ = intervals(wil)
    peak_lo = min(cs[dt]["lo"] for dt in ties)
    c3_out.append({
        "v_e": "%.1f" % v, "vp": "%.2f" % vp,
        "n_dt": len(dts), "dt_step": "%.2f" % step,
        "dt_tested": " ".join("%+g" % x for x in dts),
        "argmax_dt": " ".join("%+g" % x for x in ties),
        "p_max": "%.3f" % mx,
        "argmax_lo": "%.3f" % peak_lo,
        "peak_high": int(peak_lo >= 0.2),
        "tie_count": len(ties),
        "argmax_base": " ".join("%+g" % x for x in base_ties),
        "argmax_refined": " ".join("%+g" % x for x in ties
                                   if x not in base_ties or len(dts) > len(base_dts)),
        "shifted": int(set(ties) != set(base_ties)),
        "boundary": int(min(dts) in ties or max(dts) in ties),
        "emp_window": " ".join("[%+g,%+g]" % (a, b) for a, b in e_ivs),
        "emp_width": "%.2f" % sum(e_w),
        "wilson_window": " ".join("[%+g,%+g]" % (a, b) for a, b in w_ivs),
        "wilson_width": "%.2f" % sum(w_w),
    })
write("c3_danger.csv", c3_out)
print("C3 pairs", len(c3_out), "peak_high", sum(r["peak_high"] for r in c3_out),
      "shifted", sum(r["shifted"] for r in c3_out),
      "boundary", sum(r["boundary"] for r in c3_out))
# extension table at 7.5/8 for dt 1.5..2.25
ext = []
for v in (7.5, 8.0):
    for vp in VP:
        row = {"v_e": "%.1f" % v, "vp": "%.2f" % vp}
        for dt in (1.0, 1.25, 1.5, 1.75, 2.0, 2.25, 2.5):
            c = cell_of(("vad", v, vp, round(dt, 3)))
            row["dt%+g" % dt] = ("%d/%d" % (c["k"], c["n"])) if c and c["n"] > 0 else "-"
        ext.append(row)
write("c3_extension.csv", ext)

# ================= C4A =================
C4A_V = [7.375, 7.5, 7.625, 7.75]
C4A_VP = [1.25, 1.5, 1.75]
C4A_DT = [-1.0, -0.875, -0.75]
c4a = []
for v in C4A_V:
    for vp in C4A_VP:
        for dt in C4A_DT:
            feas = dt >= -OFF0[round(vp, 2)] - 1e-9
            c = cell_of(("lead", v, vp, dt))
            c4a.append({
                "v_e": "%.3f" % v, "vp": "%.2f" % vp, "dt": "%+.3f" % dt,
                "feasible": int(feas),
                "n": c["n"] if c else 0, "k": c["k"] if c else 0,
                "rate": "%.3f" % c["rate"] if c and c["n"] else "",
                "lo": c["lo"] if c else "", "hi": c["hi"] if c else "",
                "class20": c["class20"] if c and c["n"] else "untested",
                "high": int(bool(c) and is_high(c)),
            })
write("c4a_grid.csv", c4a)
# local connectivity on C4A grid
nodes = {}
for r in c4a:
    if r["high"]:
        i = C4A_V.index(round(float(r["v_e"]), 3))
        j = C4A_VP.index(round(float(r["vp"]), 2))
        kdt = C4A_DT.index(round(float(r["dt"]), 3))
        nodes[(i, j, kdt)] = r
c4a_conn = []
for rule in ("6", "18", "26"):
    cc = comps(set(nodes), NEIGH[rule])
    c4a_conn.append("C4A lead rule=%s high_nodes=%d comps=%d sizes=%s"
                    % (rule, len(nodes), len(cc),
                       ",".join(str(x) for x in sorted((len(x) for x in cc),
                                                       reverse=True))))
open(OUT + "/c4a_connectivity.txt", "w").write("\n".join(c4a_conn) + "\n")
print("C4A high", len(nodes), c4a_conn)

# ================= C4B =================
c4b_cells = [("lead", 7.0, 1.5, -0.5), ("lead", 7.0, 2.0, -0.5),
             ("lead", 8.0, 1.5, -0.5), ("lead", 7.5, 1.5, -0.5),
             ("lead", 7.5, 2.0, -1.0), ("lead", 7.5, 2.0, -0.5)]
c4b = []
for m, v, vp, dt in c4b_cells:
    c = cell_of(base_key(m, v, vp, dt))
    c4b.append({"model": m, "v": v, "vp": vp, "dt": dt,
                "n": c["n"] if c else 0, "k": c["k"] if c else 0,
                "rate": "%.3f" % c["rate"] if c else "",
                "lo": c["lo"] if c else "", "hi": c["hi"] if c else "",
                "class20": c["class20"] if c else "untested"})
write("c4b_cells.csv", c4b)
print("C4B", [(r["v"], r["vp"], r["dt"], r["k"], r["n"], r["class20"]) for r in c4b])

# ================= base-grid connectivity (after top-ups) =================
A = (6.0, 1.5, -1.0)
B = (7.5, 1.5, -1.0)
def base_index(k):
    return (VE.index(round(k[1], 3)), VP.index(round(k[2], 2)),
            DT.index(round(k[3], 3)))
def base_key_from_index(m, i):
    return (m, VE[i[0]], VP[i[1]], DT[i[2]])

base_cells = {k: c for k, c in CELLS.items() if c["on_base_grid"] == "1" and c["n"] > 0}
lines = ["# V5-C base-grid connectivity (0.5 m/s, 0.5 s; base cells only)", "",
         "Confirmed high: Wilson lower >= tau; potential: upper >= tau.",
         "A=(6.0,1.5,-1.0), B=(7.5,1.5,-1.0).", ""]
base_records = []
for m in MODELS:
    ia = base_index((m,) + A)
    ib = base_index((m,) + B)
    for tau in (0.2, 0.5, 0.8):
        conf = {base_index(k) for k, c in base_cells.items()
                if c["model"] == m and is_high(c, tau)}
        pot = {base_index(k) for k, c in base_cells.items()
               if c["model"] == m and is_potential(c, tau)}
        for rule in ("6", "18", "26"):
            for lab, nodes2 in (("confirmed", conf), ("potential", pot)):
                cc = comps(nodes2, NEIGH[rule])
                sizes = sorted((len(x) for x in cc), reverse=True)
                a_in, b_in = ia in nodes2, ib in nodes2
                ca = next((len(x) for x in cc if ia in x), 0)
                cb = next((len(x) for x in cc if ib in x), 0)
                ab = "-"
                if a_in and b_in:
                    ab = "same" if any(ia in x and ib in x for x in cc) else "diff"
                base_records.append((m, tau, rule, lab, len(nodes2), len(cc),
                                     sizes, a_in, b_in, ca, cb, ab))
                lines.append("%s tau=%.1f rule=%s %-9s nodes=%3d comps=%2d "
                             "sizes=%s A=%s(%d) B=%s(%d) AB=%s"
                             % (m, tau, rule, lab, len(nodes2), len(cc),
                                ",".join(str(s) for s in sizes[:8]),
                                "in" if a_in else "out", ca,
                                "in" if b_in else "out", cb, ab))
    lines.append("")
open(OUT + "/connectivity_base_v5c.txt", "w").write("\n".join(lines) + "\n")
print("base connectivity written")

# ================= C5 =================
C5_CFGS = [(6.0, 1.5, -1.0), (7.5, 1.5, -1.0), (7.0, 1.5, 1.0),
           (8.0, 1.5, 1.5), (7.5, 1.5, 0.5), (7.5, 1.5, 0.0),
           (6.0, 2.5, -0.5), (7.5, 3.0, 1.0)]
if True:
    cfgs = sorted({(round(v, 3), round(vp, 2), round(dt, 3))
                   for (v, vp, dt) in C5_CFGS})
    c5_out = []
    for v, vp, dt in cfgs:
        cl = cell_of(("lead", v, vp, dt))
        cv = cell_of(("vad", v, vp, dt))
        row = {"v_e": "%.3f" % v, "vp": "%.3f" % vp, "dt": "%+.3f" % dt}
        for lab, c in (("lead", cl), ("vad", cv)):
            row[lab + "_n"] = c["n"] if c else 0
            row[lab + "_k"] = c["k"] if c else 0
            row[lab + "_rate"] = "%.3f" % c["rate"] if c else ""
            row[lab + "_lo"] = c["lo"] if c else ""
            row[lab + "_hi"] = c["hi"] if c else ""
            row[lab + "_class20"] = c["class20"] if c else "untested"
        c5_out.append(row)
    write("c5_cells.csv", c5_out)
    print("C5 cells", len(c5_out))
    for r in c5_out:
        print("  C5", r["v_e"], r["vp"], r["dt"],
              "lead %s/%s %s" % (r["lead_k"], r["lead_n"], r["lead_class20"]),
              "vad %s/%s %s" % (r["vad_k"], r["vad_n"], r["vad_class20"]))

# model overlap on base grid (updated)
common = []
for v in VE:
    for vp in VP:
        for dt in DT:
            cl = cell_of(("lead", v, vp, dt))
            cv = cell_of(("vad", v, vp, dt))
            if cl and cv and cl["n"] > 0 and cv["n"] > 0:
                common.append((v, vp, dt, cl, cv))
ol = ["# V5-C base-grid model overlap (common tested base cells)", ""]
ol.append("common tested cells: %d" % len(common))
for tau in (0.2, 0.5):
    hl = {(v, vp, dt) for v, vp, dt, cl, cv in common if is_high(cl, tau)}
    hv = {(v, vp, dt) for v, vp, dt, cl, cv in common if is_high(cv, tau)}
    ol.append("tau=%.1f both=%d lead_only=%d vad_only=%d jaccard=%.3f"
              % (tau, len(hl & hv), len(hl - hv), len(hv - hl),
                 len(hl & hv) / max(1, len(hl | hv))))
    clear = [x for x in hl - hv
             if any(is_high(cv, tau) is False and cv["hi"] < tau
                    for v, vp, dt, cl, cv in common if (v, vp, dt) == x)]
    ol.append("  clear one-high-one-low (other hi < tau): %d" % len(clear))
ds = [cl["rate"] - cv["rate"] for v, vp, dt, cl, cv in common]
ol.append("D mean %.3f median %.3f lead>+0.2 %d vad<-0.2 %d"
          % (sum(ds) / len(ds), sorted(ds)[len(ds) // 2],
             sum(1 for d in ds if d > 0.2), sum(1 for d in ds if d < -0.2)))
# clear-diff count at any n
cl_clear = []
for v, vp, dt, cl, cv in common:
    if (is_high(cl) and cv["hi"] < 0.2) or (is_high(cv) and cl["hi"] < 0.2):
        cl_clear.append((v, vp, dt))
ol.append("base cells with Wilson-confirmed one-sided high at tau=0.2: %d" % len(cl_clear))
open(OUT + "/overlap_v5c.txt", "w").write("\n".join(ol) + "\n")
print("overlap", "\n".join(ol))

# C4C if present
c4c_cells = manifest_cells("c4c")
if c4c_cells:
    c4c = []
    for m, v, vp, dt in c4c_cells:
        c = cell_of((m, v, vp, dt))
        c4c.append({"model": m, "v": v, "vp": vp, "dt": dt,
                    "n": c["n"] if c else 0, "k": c["k"] if c else 0,
                    "rate": "%.3f" % c["rate"] if c and c["n"] else "",
                    "lo": c["lo"] if c else "", "hi": c["hi"] if c else "",
                    "class20": c["class20"] if c and c["n"] else "untested"})
    write("c4c_cells.csv", c4c)
    print("C4C cells", len(c4c), sum(1 for r in c4c if r["class20"] == "high"))

# ================= resolution coverage =================
# reference sets: base high (coarse) and all high (coarse + refined)
H_base = {k for k, c in CELLS.items() if c["on_base_grid"] == "1"
          and is_high(c, 0.2)}
H_all = {k for k, c in CELLS.items() if is_high(c, 0.2)}
one_d = set()
for v in VE:
    one_d.add(("lead_or_vad", v, 1.5, -1.0))
for dt in DT:
    one_d.add(("lead_or_vad", 7.5, 1.5, dt))
for vp in VP:
    one_d.add(("lead_or_vad", 7.5, vp, 0.0))


def on_one_d(k):
    m, v, vp, dt = k
    return ((v, vp, dt) in {(x[1], x[2], x[3]) for x in one_d})


def on_two_d_base(k):
    m, v, vp, dt = k
    if v == 7.5 or dt == 0.0 or vp == 1.5:
        return True
    if m == "vad" and dt == 1.0:
        return True
    return False


def cov_line(label, sethigh, ref):
    hit = {k for k in ref if sethigh(k)}
    return {"design": label, "n_ref": len(ref), "covered": len(hit),
            "R": "%.3f" % (len(hit) / len(ref) if ref else 0)}
cov_rows = []
for refname, ref in (("base_coarse", H_base), ("all_refined", H_all)):
    for label, fn in (("1-D lines", on_one_d),
                      ("all 2-D planes", on_two_d_base),
                      ("3-D coarse (V5)", lambda k: k[1] in VE and k[2] in VP
                       and k[3] in DT),
                      ("3-D refined (V5-C)", lambda k: True)):
        r = cov_line(label, fn, ref)
        r["reference"] = refname
        cov_rows.append(r)
write("resolution_coverage.csv", cov_rows)
print("resolution coverage")
for r in cov_rows:
    print(" ", r)
# yields of refined stages
NEW_SETS = ["c1", "c2", "c3a", "c3b", "c3c", "c4a", "c4b", "c4c", "c5"]
v5c_runs = [r for r in RUNS if r["stage"] == "v5c"]
valid_v5c = [r for r in v5c_runs if r["valid"] == "1"]
yield_rows = []
for s in NEW_SETS:
    rs = [r for r in valid_v5c if r["source_experiment"] == s]
    if not rs:
        continue
    cells_s = {(r["model"], round(f(r["v_target"]), 3),
                round(f(r["vp"]), 2), round(f(r["delta_t_target"]), 3))
               for r in rs}
    high_cells = [k for k in cells_s if cell_of(k) and is_high(cell_of(k), 0.2)]
    yield_rows.append({"set": s, "valid_runs": len(rs), "cells": len(cells_s),
                       "high_cells": len(high_cells),
                       "high_per_cell": "%.3f" % (len(high_cells) / max(1, len(cells_s))),
                       "high_per_100_runs": "%.1f" % (100.0 * len(high_cells) / max(1, len(rs)))})
write("refinement_yields.csv", yield_rows)
print("yields", yield_rows)

# ================= protocol audit of V5-C runs =================
arows = []
for r in v5c_runs:
    arows.append({
        "run_id": r["run_id"], "model": r["model"],
        "set": r["source_experiment"],
        "v_e_target": r["v_ego_target"], "v_e_actual": r["v_ego_actual"],
        "v_p_target": r["v_ped_target"], "v_p_actual": r["v_ped_actual"],
        "dt_target": r["delta_t_target"], "dt_realized": r["delta_t_realized"],
        "T_approach": r["T_approach"],
        "release_clamped": r.get("release_clamped", ""),
        "release_lag": r.get("release_lag", ""), "p_error": r.get("p_error", ""),
        "approach_time_error": r.get("approach_time_error", ""),
        "collision_pedestrian": r.get("collision_pedestrian", ""),
        "termination_reason": r.get("termination_reason", ""),
        "valid": r["valid"], "invalid_reason": r.get("invalid_reason", ""),
        "xml_mismatch": r.get("xml_mismatch", ""),
    })
write("protocol_audit_v5c.csv", arows)
print("audit rows", len(arows),
      "valid", sum(1 for r in arows if r["valid"] == "1"))


def absstats(key):
    xs = [abs(f(r.get(key))) for r in valid_v5c
          if f(r.get(key)) is not None]
    return {"n": len(xs), "max": max(xs) if xs else None,
            "median": sorted(xs)[len(xs) // 2] if xs else None}


summary = {
    "runs_all": len(RUNS), "valid_all": sum(1 for r in RUNS if r["valid"] == "1"),
    "v5c_runs": len(v5c_runs), "v5c_valid": len(valid_v5c),
    "v5c_by_set": dict(Counter(r["source_experiment"] for r in valid_v5c)),
    "c2_labels": dict(Counter(r["label"] for r in c2_out)),
    "c3_peaks": len(c3_out), "c3_peak_high": sum(r["peak_high"] for r in c3_out),
    "c3_shifted": sum(r["shifted"] for r in c3_out),
    "c3_boundary": sum(r["boundary"] for r in c3_out),
    "audit": {k: absstats(k) for k in ("p_error", "release_lag",
                                       "approach_time_error")},
    "xml_mismatch_v5c": sum(1 for r in v5c_runs if r.get("xml_mismatch") == "1"),
}
json.dump(summary, open(os.path.join(OUT, "v5c_summary.json"), "w"),
          indent=1, default=str)
print("DONE")
