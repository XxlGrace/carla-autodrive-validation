#!/usr/bin/env python3
"""V5-B: danger windows, slices, connectivity, overlap, coverage, audit."""
import csv
import json
import math
import os
from collections import Counter, defaultdict

from v5_common import (DT, OUT, VE, VP, cell_index, comps, f, is_high,
                       is_potential, key_from_index, load_cells, load_runs,
                       wilson, NEIGH, NAN)

cells = load_cells()
runs = load_runs()
MODELS = ("lead", "vad")


def cell(m, v, vp, dt):
    return cells[(m, round(v, 3), round(vp, 2), round(dt, 3))]


def rate_of(c):
    return c["rate"] if c["n"] > 0 else NAN


def md(header, rows):
    s = ["| " + " | ".join(header) + " |",
         "|" + "|".join("---" for _ in header) + "|"]
    for r in rows:
        s.append("| " + " | ".join(str(x) for x in r) + " |")
    return "\n".join(s)


# ---------- 1. summary ----------
summary = {"runs": len(runs), "valid": sum(1 for r in runs if r["valid"] == "1"),
           "grid_runs": sum(1 for r in runs if r["grid"] == "1"
                            and r["valid"] == "1")}
summary["class"] = {
    m: Counter(c["class20"] for c in cells.values() if c["model"] == m)
    for m in MODELS}
summary["tested"] = {m: sum(1 for c in cells.values()
                            if c["model"] == m and c["n"] > 0)
                     for m in MODELS}
summary["ped_collisions"] = sum(1 for r in runs if r["valid"] == "1"
                                and r.get("collision_pedestrian") == "1")
summary["n_dist"] = {m: Counter(c["n"] for c in cells.values()
                                if c["model"] == m and c["n"] > 0)
                     for m in MODELS}
print("summary", summary["runs"], summary["valid"], summary["tested"],
      summary["class"])

# ---------- 2. danger windows ----------
win_rows = []
for m in MODELS:
    for v in VE:
        for vp in VP:
            tested = [dt for dt in DT if cell(m, v, vp, dt)["n"] > 0]
            if not tested:
                continue
            rates = {dt: rate_of(cell(m, v, vp, dt)) for dt in tested}
            mx = max(rates.values())
            ties = [dt for dt in tested if abs(rates[dt] - mx) < 1e-9]
            high = [dt for dt in tested if rates[dt] >= 0.2]
            ivs = []
            for dt in high:
                if ivs and abs(dt - ivs[-1][1] - 0.5) < 1e-9:
                    ivs[-1][1] = dt
                else:
                    ivs.append([dt, dt])
            win_rows.append({
                "model": m, "v_e": "%.1f" % v, "vp": "%.1f" % vp,
                "n_tested": len(tested),
                "dt_argmax": " ".join("%+g" % x for x in ties),
                "argmax_rate": "%.3f" % mx,
                "dt_high": " ".join("%+g" % x for x in high),
                "intervals": " ".join("[%+g,%+g]" % (a, b) for a, b in ivs),
                "n_intervals": len(ivs),
                "width": sum(b - a + 0.5 for a, b in ivs),
            })
wf = list(win_rows[0].keys())
with open(OUT + "/danger_windows.csv", "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=wf)
    w.writeheader()
    w.writerows(win_rows)
multi = sum(1 for r in win_rows if r["n_intervals"] > 1)
print("danger rows", len(win_rows), "multi-interval", multi,
      "TIE", sum(1 for r in win_rows if " " in r["dt_argmax"]))

# ---------- 3. slices ----------
def slice_cells(m, axis, value):
    out = {}
    if axis == "vp":
        for v in VE:
            for dt in DT:
                out[(idx_v := VE.index(v), DT.index(dt))] = cell(m, v, value, dt)
    elif axis == "ve":
        for vp in VP:
            for dt in DT:
                out[(VP.index(vp), DT.index(dt))] = cell(m, value, vp, dt)
    else:
        for v in VE:
            for vp in VP:
                out[(VE.index(v), VP.index(vp))] = cell(m, v, vp, value)
    return out


slice_rows = []
for m in MODELS:
    for axis, values in (("vp", VP), ("ve", VE), ("dt", DT)):
        hs = {}
        for i, val in enumerate(values):
            sc = slice_cells(m, axis, val)
            tested = [k for k, c in sc.items() if c["n"] > 0]
            high = {k for k, c in sc.items() if is_high(c)}
            hs[i] = high
            n_high = len(high)
            if high:
                cr = sum(k[0] for k in high) / float(n_high)
                cc = sum(k[1] for k in high) / float(n_high)
            else:
                cr = cc = NAN
            nxt = hs.get(i - 1, set())
            inter = len(high & nxt)
            uni = len(high | nxt)
            slice_rows.append({
                "model": m, "axis": axis, "value": "%.2f" % val,
                "n_tested": len(tested), "n_high": n_high,
                "centroid_row": "" if math.isnan(cr) else "%.2f" % cr,
                "centroid_col": "" if math.isnan(cc) else "%.2f" % cc,
                "jaccard_prev": "" if uni == 0 else "%.3f" % (inter / uni),
                "n_high_prev": len(nxt)})
sf = list(slice_rows[0].keys())
with open(OUT + "/slice_analysis.csv", "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=sf)
    w.writeheader()
    w.writerows(slice_rows)
print("slices", len(slice_rows))

# ---------- 4. connectivity ----------
A = (6.0, 1.5, -1.0)
B = (7.5, 1.5, -1.0)
comp_lines = ["# V5 3-D connectivity", ""]
comp_lines.append("Grid: v_e %s, vp %s, dt %s." % (VE, VP, DT))
comp_lines.append("Confirmed high: Wilson lower >= tau; potential: upper >= tau.")
comp_lines.append("A=(6.0,1.5,-1.0), B=(7.5,1.5,-1.0) (LEAD).")
comp_lines.append("")
comp_records = []
for m in MODELS:
    ia = cell_index((m,) + A)
    ib = cell_index((m,) + B)
    for tau in (0.2, 0.5, 0.8):
        conf = {cell_index(k) for k, c in cells.items()
                if c["model"] == m and is_high(c, tau)}
        pot = {cell_index(k) for k, c in cells.items()
               if c["model"] == m and is_potential(c, tau)}
        for rule in ("6", "18", "26"):
            for lab, nodes in (("confirmed", conf), ("potential", pot)):
                cc = comps(nodes, NEIGH[rule])
                sizes = sorted((len(x) for x in cc), reverse=True)
                a_in, b_in = ia in nodes, ib in nodes
                ca = next((len(x) for x in cc if ia in x), 0)
                cb = next((len(x) for x in cc if ib in x), 0)
                ab = "-"
                if a_in and b_in:
                    ab = "same" if any(ia in x and ib in x for x in cc) else "diff"
                comp_records.append({"model": m, "tau": tau, "rule": rule,
                                     "set": lab, "n_nodes": len(nodes),
                                     "n_comp": len(cc), "sizes": sizes,
                                     "A": a_in, "B": b_in, "AB": ab})
                comp_lines.append(
                    "%s tau=%.1f rule=%s %-9s nodes=%3d comps=%2d sizes=%s "
                    "A=%s(%d) B=%s(%d) AB=%s"
                    % (m, tau, rule, lab, len(nodes), len(cc),
                       ",".join(str(s) for s in sizes[:8]),
                       "in" if a_in else "out", ca,
                       "in" if b_in else "out", cb, ab))
    comp_lines.append("")
# confirmed high cells and component ids (tau=0.2, 26-neigh)
for m in MODELS:
    conf = {cell_index(k) for k, c in cells.items()
            if c["model"] == m and is_high(c, 0.2)}
    cc = sorted(comps(conf, NEIGH["26"]), key=len, reverse=True)
    comp_lines.append("# %s confirmed high cells (tau=0.2, 26-neigh)" % m)
    for i, comp in enumerate(cc):
        mem = []
        for node in sorted(comp, key=lambda z: (VP[z[1]], DT[z[2]], VE[z[0]])):
            key = key_from_index(m, node)
            c = cells[key]
            mem.append("(v=%.1f,vp=%.2f,dt=%+.1f:%d/%d)"
                       % (key[1], key[2], key[3], c["k"], c["n"]))
        comp_lines.append("C%d (%d): %s" % (i + 1, len(comp), " ".join(mem)))
    comp_lines.append("")
open(OUT + "/components_3d.txt", "w").write("\n".join(comp_lines) + "\n")
print("components written")

# ---------- 5. overlap ----------
common = []
for m in MODELS:
    pass
for v in VE:
    for vp in VP:
        for dt in DT:
            cl, cv = cell("lead", v, vp, dt), cell("vad", v, vp, dt)
            if cl["n"] > 0 and cv["n"] > 0 and cl["feas"]:
                common.append((v, vp, dt, cl, cv))
overlap = {"common": len(common)}
orows = []
for tau in (0.2, 0.5):
    hl = {(v, vp, dt) for v, vp, dt, cl, cv in common if is_high(cl, tau)}
    hv = {(v, vp, dt) for v, vp, dt, cl, cv in common if is_high(cv, tau)}
    inter, uni = len(hl & hv), len(hl | hv)
    overlap["jaccard_%.1f" % tau] = inter / uni if uni else NAN
    overlap["lead_only_%.1f" % tau] = len(hl - hv)
    overlap["vad_only_%.1f" % tau] = len(hv - hl)
    overlap["both_%.1f" % tau] = inter
    OR = sum(1 for x in common if rate_of(x[3]) >= tau)
    OV = sum(1 for x in common if rate_of(x[4]) >= tau)
    I2 = sum(1 for x in common if rate_of(x[3]) >= tau and rate_of(x[4]) >= tau)
    overlap["rate_jaccard_%.1f" % tau] = (
        I2 / (OR + OV - I2) if (OR + OV - I2) else NAN)
ds = [rate_of(cl) - rate_of(cv) for v, vp, dt, cl, cv in common
      if not math.isnan(rate_of(cl)) and not math.isnan(rate_of(cv))]
ds.sort()
overlap["D_mean"] = sum(ds) / len(ds)
overlap["D_median"] = ds[len(ds) // 2]
overlap["D_lead_higher"] = sum(1 for d in ds if d > 0.2)
overlap["D_vad_higher"] = sum(1 for d in ds if d < -0.2)
with open(OUT + "/overlap_cells.csv", "w", newline="") as fh:
    w = csv.writer(fh)
    w.writerow(["v_e", "vp", "dt", "lead_n", "lead_rate", "vad_n",
                "vad_rate", "D"])
    for v, vp, dt, cl, cv in common:
        w.writerow([v, vp, dt, cl["n"], "%.3f" % rate_of(cl), cv["n"],
                    "%.3f" % rate_of(cv), "%.3f" % (rate_of(cl) - rate_of(cv))])
ol = ["# V5 3-D model overlap", ""]
ol += ["common tested cells: %d" % overlap["common"]]
for k in sorted(overlap):
    if k != "common":
        v = overlap[k]
        ol.append("%s = %s" % (k, "%.3f" % v if isinstance(v, float) else v))
open(OUT + "/overlap_3d.txt", "w").write("\n".join(ol) + "\n")
print("overlap", overlap)

# ---------- 6. coverage ----------
one_d = set()
for v in VE:
    one_d.add((v, 1.5, -1.0))
for dt in DT:
    one_d.add((7.5, 1.5, dt))
for vp in VP:
    one_d.add((7.5, vp, 0.0))
two_d_base = set()
for vp in VP:
    for dt in DT:
        two_d_base.add((7.5, vp, dt))
for v in VE:
    for vp in VP:
        two_d_base.add((v, vp, 0.0))
for v in VE:
    for dt in DT:
        two_d_base.add((v, 1.5, dt))
cov_rows = []
runs_by_cell = defaultdict(list)
for r in runs:
    if r["valid"] != "1" or r["grid"] != "1":
        continue
    k = (r["model"], round(f(r["v_target"]), 3),
         round(f(r["vp"]), 2), round(f(r["delta_t_target"]), 3))
    runs_by_cell[k].append(r)


def coverage(m, S, tau):
    H = {(v, vp, dt) for key, c in cells.items() if c["model"] == m
         and is_high(c, tau) for v, vp, dt in [(key[1], key[2], key[3])]}
    HS = H & S
    ident = 0
    for (v, vp, dt) in HS:
        rs = [r for r in runs_by_cell.get((m, round(v, 3), round(vp, 2),
                                           round(dt, 3)), [])
              if not str(r["source_experiment"]).startswith("v5")]
        k = sum(1 for r in rs if r.get("collision_pedestrian") == "1")
        lo, hi = wilson(k, len(rs))
        if len(rs) >= 3 and lo >= tau:
            ident += 1
    return len(H), len(HS), (len(HS) / len(H) if H else NAN), ident


for m in MODELS:
    S2 = set(two_d_base)
    if m == "vad":
        for v in VE:
            for vp in VP:
                S2.add((v, vp, 1.0))
    for tau in (0.2, 0.5):
        nH, nHS, R, ident = coverage(m, one_d, tau)
        cov_rows.append({"model": m, "tau": tau, "scheme": "1-D lines",
                         "n_high": nH, "covered": nHS, "R": "%.3f" % R,
                         "identified": ident,
                         "R_ident": "%.3f" % (ident / nH if nH else 0)})
        nH, nHS, R, ident = coverage(m, S2, tau)
        cov_rows.append({"model": m, "tau": tau, "scheme": "all 2-D planes",
                         "n_high": nH, "covered": nHS, "R": "%.3f" % R,
                         "identified": ident,
                         "R_ident": "%.3f" % (ident / nH if nH else 0)})
        nH = sum(1 for c in cells.values() if c["model"] == m and is_high(c, tau))
        cov_rows.append({"model": m, "tau": tau, "scheme": "3-D reference",
                         "n_high": nH, "covered": nH, "R": "1.000",
                         "identified": nH, "R_ident": "1.000"})
cf = list(cov_rows[0].keys())
with open(OUT + "/coverage_comparison.csv", "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=cf)
    w.writeheader()
    w.writerows(cov_rows)
print("coverage rows", len(cov_rows))
for r in cov_rows:
    print(r)

# ---------- 7. protocol audit ----------
arows = []
for r in runs:
    if r["grid"] != "1":
        continue
    arows.append({
        "run_id": r["run_id"], "model": r["model"],
        "source": r["source_experiment"],
        "v_e_target": r["v_ego_target"], "v_e_actual": r["v_ego_actual"],
        "v_p_target": r["v_ped_target"], "v_p_actual": r["v_ped_actual"],
        "dt_target": r["delta_t_target"], "dt_realized": r["delta_t_realized"],
        "T_approach": r["T_approach"],
        "v_ego_xml": r.get("v_ego_xml", ""),
        "dt_xml": r.get("delta_t_xml", ""),
        "xml_mismatch": r.get("xml_mismatch", ""),
        "handover_ok": r.get("handover_ok", ""),
        "release_clamped": r.get("release_clamped", ""),
        "release_lag": r.get("release_lag", ""), "p_error": r.get("p_error", ""),
        "init_speed_error": r.get("init_speed_error", ""),
        "approach_time_error": r.get("approach_time_error", ""),
        "collision_pedestrian": r.get("collision_pedestrian", ""),
        "termination_reason": r.get("termination_reason", ""),
        "valid": r["valid"], "invalid_reason": r.get("invalid_reason", ""),
    })
with open(OUT + "/protocol_audit.csv", "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=list(arows[0].keys()))
    w.writeheader()
    w.writerows(arows)
print("audit rows", len(arows))

# audit summary
def absstats(key):
    xs = [abs(f(r.get(key))) for r in runs
          if r["valid"] == "1" and r["grid"] == "1"
          and f(r.get(key)) is not None]
    return {"n": len(xs), "max": max(xs) if xs else None,
            "median": sorted(xs)[len(xs) // 2] if xs else None}


summary["audit"] = {k: absstats(k) for k in
                    ("p_error", "release_lag", "approach_time_error",
                     "init_speed_error")}
summary["xml_mismatch"] = sum(1 for r in runs if r.get("xml_mismatch") == "1")
hs = defaultdict(list)
for r in runs:
    if r["valid"] == "1" and r["grid"] == "1":
        x = f(r.get("v_at_handover"))
        if x is not None:
            hs[round(f(r["v_target"]), 3)].append(x)
summary["handover"] = {str(v): {"n": len(xs), "mean": sum(xs) / len(xs),
                                "sd": (sum((x - sum(xs) / len(xs)) ** 2
                                           for x in xs) / len(xs)) ** 0.5}
                       for v, xs in sorted(hs.items())}
json.dump({"summary": summary, "overlap": overlap},
          open(OUT + "/v5_summary.json", "w"), indent=1, default=str)
print("DONE")
