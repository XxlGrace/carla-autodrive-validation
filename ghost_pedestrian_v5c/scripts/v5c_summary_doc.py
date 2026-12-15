#!/usr/bin/env python3
"""Build docs/EXPERIMENT_2D_3D_SUMMARY.md (2-D + 3-D synthesis)."""
import csv
import json
import os
from collections import Counter

B = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
RC = B + "/ghost_pedestrian_v5c/results"
R5 = B + "/ghost_pedestrian_v5_3d/results"


def load(name, base=RC):
    p = os.path.join(base, name)
    return list(csv.DictReader(open(p))) if os.path.exists(p) else []


def md(h, rows):
    s = ["| " + " | ".join(str(x) for x in h) + " |",
         "|" + "|".join("---" for _ in h) + "|"]
    for r in rows:
        s.append("| " + " | ".join("" if x is None else str(x) for x in r) + " |")
    return "\n".join(s)


def tbl(name, cols=None, base=RC):
    rows = load(name, base)
    if not rows:
        return "(no data)\n"
    cols = cols or list(rows[0].keys())
    return md(cols, [[r[c] for c in cols] for r in rows]) + "\n"


runs = load("all_runs.csv")
cells = load("all_cells.csv")
by_src = Counter(r["source_experiment"] for r in runs if r["valid"] == "1")
valid_n = sum(1 for r in runs if r["valid"] == "1")
base_c = [c for c in cells if c["on_base_grid"] == "1" and int(c["n_valid"]) > 0]
ref_c = [c for c in cells if c["on_base_grid"] == "0" and int(c["n_valid"]) > 0]
base_hi = {m: [c for c in base_c if c["model"] == m and c["class20"] == "high"]
           for m in ("lead", "vad")}
ref_hi = [c for c in ref_c if c["class20"] == "high"]
cov = load("resolution_coverage.csv")
yld = load("refinement_yields.csv")
ol = open(os.path.join(RC, "overlap_v5c.txt")).read().strip()
conn = open(os.path.join(RC, "connectivity_base_v5c.txt")).read()
c3 = load("c3_danger.csv")
c4a_conn = open(os.path.join(RC, "c4a_connectivity.txt")).read().strip()
c4b = load("c4b_cells.csv")
c4c = load("c4c_cells.csv")
c5 = load("c5_cells.csv")
audit = load("protocol_audit_v5c.csv")
vl = [r for r in audit if r["valid"] == "1"]

L = []
A = L.append
A("# 2-D and 3-D failure-domain experiments — synthesis\n")
A("This document is organised by scientific finding, not by experiment "
  "version. It combines the 1-D/2-D rounds (V2-C, V3-A/B/C/D, V4-A/B/C) "
  "and the 3-D exploratory (V5) and refinement (V5-C) rounds under the "
  "frozen V1.2 scheme D protocol (`b130736`; CARLA 0.9.16, Town05_Opt, "
  "20 Hz, 25 s timeout, `T_approach = 3 s`, unchanged controller, weights, "
  "map and tolerances; LEAD and VAD closed loop).\n")
A("## 1. Data at a glance\n")
A(md(["quantity", "value"], [
    ["total runs in merged database", len(runs)],
    ["valid runs", valid_n],
    ["base-grid 3-D cells tested (0.5 grid)",
     "%d (LEAD %d, VAD %d)" % (len(base_c),
                                sum(1 for c in base_c if c["model"] == "lead"),
                                sum(1 for c in base_c if c["model"] == "vad"))],
    ["base-grid high cells (Wilson lower ≥ 20 %)",
     "LEAD %d, VAD %d" % (len(base_hi["lead"]), len(base_hi["vad"]))],
    ["off-base refined cells tested (V5-C and earlier refinement)",
     len(ref_c)],
    ["off-base high cells", len(ref_hi)],
    ["all high cells (base + off-base)",
     sum(1 for c in cells if c["class20"] == "high")],
    ["V5-C new runs (valid)", "%d (%d)" % (len(audit), len(vl))],
]))
A("Valid runs by source: " + ", ".join("%s %d" % kv for kv in sorted(by_src.items())) + ".\n")
A("Designs: 1-D sweeps (v_e at Δt=−1, v_p=1.5; Δt at v_e=7.5, v_p=1.5; "
  "v_p at v_e=7.5, Δt=0); 2-D planes (v_e×Δt at v_p=1.5; v_p×Δt at "
  "v_e=7.5; v_e×v_p at Δt=0; VAD v_e×v_p at Δt=+1); 3-D base grid "
  "(6 v_e × 5 v_p × 6 Δt, 5 runs per feasible cell, 24 protocol-infeasible "
  "cells at v_p=1, Δt=−1/−0.5); V5-C refinements: global offset grid "
  "(C2), VAD phase Δt refinement/extension (C3), LEAD local grid and "
  "connection top-ups/midpoints (C4), model comparison top-ups (C5).\n")
A("Feasibility: the pedestrian release cannot precede handover, "
  "`Δt ≥ −OFF0(v_p)` (OFF0 = 0.4/0.85/1.15/1.4/1.55/1.65/1.75/1.85/1.9 s "
  "for v_p = 1…3 in 0.25 steps). Infeasible cells are excluded from every "
  "denominator and marked in the maps.\n")

A("## 2. Finding 1 — the failure domain is the intersection of a physical window and the model's motion\n")
A("* **Physics.** The kinematic reference (lane window "
  "`[OFF0(v_p)+Δt+2.675/v_p, OFF0(v_p)+Δt+5.325/v_p]`; ego window "
  "`[(3v_e−2.8)/v_go, (3v_e+2.8)/v_go]`) reproduces the 2-D measured "
  "cells at `v_p=1.5` with r = 0.441, MAE = 0.323 (189 cells) using the "
  "models' own go speeds (LEAD 7.3, VAD 5.3 m/s). Mean braking at "
  "0.5 s reaction leaves a positive stop margin (+8…+11 m) everywhere: "
  "the environment is not impossible; failures come from motion choice.")
A("* **Behaviour (2-D).** LEAD: the high set follows the go/yield "
  "transition (7.0 m/s ridge; P(go) 0.03→0.95 at Δt=−0.25); 17 of the "
  "V3-D LEAD collisions occur after a full stop (11 restart, 6 end). "
  "VAD: the late band is a stable go mode; all 157 V3-D VAD collisions "
  "are go-mode.")
A("* **Behaviour (3-D).** VAD P(go) = 1 in all base cells; its collision "
  "map is physical. At v_e=7.5, Δt=+0.5 the VAD goes from 20/20 at "
  "v_p=1 to 0/20 at v_p=3; at Δt=+1.5 from 0/25 (v_p=1.5) to 9/20 "
  "(v_p=3); at Δt=+1 the slab is 30/30. LEAD at Δt=0 rises from 4/20 "
  "(v_p=1) to 20/20 (v_p=3) with contact=1 in all five cells — a pure "
  "behaviour (urgency) effect; Δt≥+1 is empty for LEAD.")
A("* **Speed profile, not stop state.** In the VAD late band collision "
  "runs pass the crossing at 7.2–8.4 m/s while safe VAD runs pass at a "
  "median 3.1 m/s; the safe VAD at (8,3,0) brakes to ≤3.7 m/s. The "
  "stop/no-stop label does not separate these runs; a braking/speed "
  "feature is needed.\n")

A("## 3. Finding 2 — model specificity is stable in 3-D\n")
A("* 2-D: the high sets of LEAD and VAD have Jaccard 0 on all three 2-D "
  "planes (V3-D and V4-A/B).")
A("* 3-D base grid: on the %d common base cells the confirmed high sets "
  "(Wilson lower ≥ 20 %%) remain disjoint: Jaccard 0.000 at 20 %% and "
  "0.000 at 50 %%.\n" % int(ol.split("common tested cells: ")[1].split("\n")[0]))
A("```\n" + ol + "\n```\n")
A("V5-C5 re-measured 8 selected configs (4 clear one-sided differences, "
  "4 boundary/path cells), topping both models to 20 runs:\n")
if c5:
    A(md(["v_e", "v_p", "Δt", "LEAD k/n", "LEAD class", "VAD k/n",
          "VAD class"],
         [[r["v_e"], r["vp"], r["dt"],
           "%s/%s" % (r["lead_k"], r["lead_n"]), r["lead_class20"],
           "%s/%s" % (r["vad_k"], r["vad_n"]), r["vad_class20"]]
          for r in c5]))
A("")
A("The spatial segregation is therefore not an artefact of one 2-D "
  "slice, 5-run cells or the base-grid resolution: it persists in 3-D "
  "and under top-ups.\n")

A("## 4. Finding 3 — in 3-D the VAD domain is one connected sheet with a regular phase surface; the LEAD domain remains split\n")
A("Base-grid connectivity (confirmed high = Wilson lower ≥ τ; potential = "
  "upper ≥ τ; neighbourhoods 6/18/26 reported separately):\n")
A("```\n" + conn.strip() + "\n```\n")
A("* **VAD.** At τ=20 % the 38 confirmed high cells form a single "
  "component for 6, 18 and 26 neighbourhoods; at τ=50 % they form one "
  "component for 18/26 (2 for 6-neighbourhood). The 2-D late band is "
  "one 3-D sheet.")
import re
_c = {}
for line in conn.splitlines():
    m = re.match(r"lead tau=0\.2 rule=(\d+) confirmed .*sizes=(\S+)", line)
    if m:
        _c[m.group(1)] = (m.group(2), "AB=same" in line)
A("* **LEAD.** At τ=20 %% after the V5-C4-B/C top-ups, the base-grid "
  "confirmed set has 6-neighbour component sizes: %s; 18-neighbour: %s; "
  "26-neighbour: %s. A=(6,1.5,−1) and B=(7.5,1.5,−1): in the same "
  "confirmed component for 6 / 18 / 26 neighbourhoods? %s / %s / %s. "
  "The new confirmed cells (7.0,1.5,−0.5) 21/60 and (7.0,2.0,−0.5) "
  "16/20 act as the bridge (diagonal at 18/26), and the three C4-C "
  "midpoints on the LEAD path are all high (3/5, 4/5, 5/5); the bridge "
  "is still absent under face-only (6) adjacency." % (
      _c.get("6", ("n/a", False))[0],
      _c.get("18", ("n/a", False))[0],
      _c.get("26", ("n/a", False))[0],
      "yes" if _c.get("6", (0, False))[1] else "no",
      "yes" if _c.get("18", (0, False))[1] else "no",
      "yes" if _c.get("26", (0, False))[1] else "no"))
_c3hi = sum(1 for r in c3 if r["peak_high"] == "1")
_c3sh = sum(1 for r in c3 if r["shifted"] == "1")
_c3bd = sum(1 for r in c3 if r["boundary"] == "1")
A("* **VAD danger phase.** `c3_danger.csv` and `fig4a–d`: the refined "
  "0.25 s grid and the extension to +2.25/+2.5 s show a ridge ordered by "
  "v_e: Δt* ≈ +0.25–0.75 at v_e 5.5–6 → +0.5–1.0 at 6.5–7.0 → +0.75–1.0 "
  "at 7.5 → +1.25–2.0 at 8, with a secondary v_p shift. %d of %d "
  "(v_e, v_p) pairs have a Wilson-confirmed peak, %d argmax values move "
  "relative to the 0.5 s base grid, and %d peaks sit on a scan boundary. "
  "At v_e=8 the ridge peaks at +1.75–2.0 and falls by +2.25/+2.5. Tied "
  "argmax values are kept; empirical-rate and Wilson-high windows are "
  "reported separately; widths are discrete-grid estimates." % (
      _c3hi, len(c3), _c3sh, _c3bd))
A("* **LEAD local peak B.** The C4-A local grid (0.125/0.25/0.125) and "
  "C4-B top-ups:\n")
A("```\n" + c4a_conn + "\n```\n")
if c4b:
    A(md(["v_e", "v_p", "Δt", "n", "k", "rate", "Wilson lo", "hi", "class"],
         [[r["v"], r["vp"], r["dt"], r["n"], r["k"], r["rate"], r["lo"],
           r["hi"], r["class20"]] for r in c4b]))
A("")
if c4c:
    A("Connection midpoints (C4-C):\n")
    A(md(["model", "v_e", "v_p", "Δt", "n", "k", "rate", "class"],
         [[r["model"], r["v"], r["vp"], r["dt"], r["n"], r["k"], r["rate"],
           r["class20"]] for r in c4c]))
    A("")

A("## 5. Finding 4 — the failure-domain picture depends on dimensionality, resolution and threshold\n")
A("Coverage of the 3-D high cells at τ=20 %:\n")
A(tbl("resolution_coverage.csv"))
A("Refinement yields (descriptive; budgets differ):\n")
A(tbl("refinement_yields.csv"))
def _cov(ref, des):
    r = [x for x in cov if x["reference"] == ref and x["design"] == des]
    return "%s/%s (%s)" % (r[0]["covered"], r[0]["n_ref"],
                           r[0]["R"]) if r else "n/a"
A("* Coverage of the 3-D base-grid high set (%s cells): 1-D sweeps %s, "
  "all 2-D planes %s. Coverage of the refined high set (%s cells at "
  "any resolution): 1-D %s, 2-D %s, 3-D coarse %s, refined 3-D 100 %%. "
  "The third dimension and the 0.25/0.5-offset refinement each add "
  "high cells that neither 1-D nor the 2-D planes covered.\n" % (
      _cov("base_coarse", "3-D coarse (V5)").split("/")[1].split(" ")[0],
      _cov("base_coarse", "1-D lines"),
      _cov("base_coarse", "all 2-D planes"),
      _cov("all_refined", "3-D refined (V5-C)").split("/")[1].split(" ")[0],
      _cov("all_refined", "1-D lines"),
      _cov("all_refined", "all 2-D planes"),
      _cov("all_refined", "3-D coarse (V5)")))
_c2 = load("c2_cells.csv")
_c2hi = [r for r in _c2 if r["class20"] == "high"]
_c2iso = [r for r in _c2 if r["label"] in
          ("isolated_high_zero_corners", "isolated_high_weak_corners")]
_c2hole = [r for r in _c2 if r["label"] == "hole"]
A("* The V5-C2 offset grid (50 configs × 2 models = 100 new cells) "
  "yielded %d high cells (%.0f %% of new cells): %d isolated highs and "
  "%d holes were found; every high cell is an extension of an existing "
  "high corner. The 0.5 grid did not hide isolated high islands on the "
  "sampled offset lattice, but it under-represents the boundary and "
  "interior extent of the existing regions. Full classification: "
  "`c2_cells.csv`, `figS1_c2_offset_map.png`." % (
      len(_c2hi), 100.0 * len(_c2hi) / max(1, len(_c2)),
      len(_c2iso), len(_c2hole)))
A("* V5-C3 shows how the 2-D picture changes when Δt is refined: "
  "argmax positions, ties, window widths and boundary truncation are "
  "recorded per (v_e, v_p) in `c3_danger.csv`.")
A("* Threshold dependence: at 50 % the 2-D design covers a smaller "
  "fraction of the 3-D high set than at 20 % (see "
  "`resolution_coverage.csv`, reference `base_coarse`).\n")

A("## 6. Implications for testing (descriptive)\n")
A("* Low-dimensional sweeps systematically miss multi-variable dangerous "
  "combinations: the 1-D sweeps cover %s of the base-grid high set and "
  "%s of the refined high set (2-D planes: %s / %s)." % (
      _cov("base_coarse", "1-D lines"), _cov("all_refined", "1-D lines"),
      _cov("base_coarse", "all 2-D planes"),
      _cov("all_refined", "all 2-D planes")))
A("* 5-run cells are fragile: Wilson lower ≥ 20 % needs 3/5, 0/5 has "
  "upper 43 %. Confirmations must use independent seeds (E3-C, V4-C, "
  "C5).")
A("* A collision-rate threshold on the empirical rate and a Wilson "
  "statistical threshold are different criteria; both are reported "
  "(§1.2 of the V5-C report).")
A("* Model-specificity claims survive dimension and resolution changes, "
  "but the *absolute* rate maps are threshold- and resolution-dependent.\n")

A("## 7. Open questions for a mechanism study (not started)\n")
A("* Why does the VAD keep its speed in the late band (collisions at "
  "7–8 m/s) but brake in the safe cells? A braking/speed-profile model "
  "is the missing variable for VAD prediction.")
A("* What makes the LEAD stop/go decision shift with v_p at Δt=0 "
  "(P(go) 0.2→1.0)? Perception of pedestrian urgency rather than the "
  "geometric contact (constant across v_p).")
A("* B connects to the main LEAD component at τ=20 % under 18/26 "
  "adjacency through the newly confirmed (7.0,1.5,−0.5)/(7.0,2.0,−0.5) "
  "cells, but not under face-only (6) adjacency; a 0.0625/0.125 grid on "
  "the B–(7.0,1.5,−0.5) edge and a 50 % confirmation are the next test.")
A("* Does a fourth physical variable (e.g. occluder geometry or "
  "T_approach) reduce the model specificity? Not tested.")
A("* ML risk prediction, adaptive search and dual-model behaviour "
  "reconstruction remain outside this round, per the plan.\n")

A("## 8. Data and code map\n")
A("* `ghost_pedestrian_v2/`, `v3c/`, `v3d/`, `v4ab/`, `v5_3d/`, `v5c/`: "
  "raw-derived result tables per round.")
A("* Merged 3-D database: `ghost_pedestrian_v5c/results/all_runs.csv` "
  "(%d runs) and `all_cells.csv`; V5 base: "
  "`ghost_pedestrian_v5_3d/results/all_3d_runs.csv`." % len(runs))
A("* V5-C report: `docs/EXPERIMENT_V5C_REPORT.md`; V5 report: "
  "`docs/EXPERIMENT_V5_3D_REPORT.md`; V3-D and V4 reports alongside.\n")

out = os.path.join(B, "docs", "EXPERIMENT_2D_3D_SUMMARY.md")
open(out, "w").write("\n".join(L) + "\n")
print("wrote", out, len(L), "blocks")
