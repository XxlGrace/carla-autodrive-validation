#!/usr/bin/env python3
"""Build docs/EXPERIMENT_V5C_REPORT.md from CSV results (tables auto)."""
import csv
import json
import os
from collections import Counter

B = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
R = B + "/ghost_pedestrian_v5c/results"


def load(name, base=R):
    p = os.path.join(base, name)
    return list(csv.DictReader(open(p))) if os.path.exists(p) else []


def md(h, rows):
    s = ["| " + " | ".join(str(x) for x in h) + " |",
         "|" + "|".join("---" for _ in h) + "|"]
    for r in rows:
        s.append("| " + " | ".join("" if x is None else str(x) for x in r) + " |")
    return "\n".join(s)


def tbl(name, cols=None, rename=None):
    rows = load(name)
    if not rows:
        return "(no data)\n"
    cols = cols or list(rows[0].keys())
    h = [rename.get(c, c) if rename else c for c in cols]
    return md(h, [[r[c] for c in cols] for r in rows]) + "\n"


summ = json.load(open(os.path.join(R, "v5c_summary.json")))
runs = load("all_runs.csv")
cells = load("all_cells.csv")
base_c = [c for c in cells if c["on_base_grid"] == "1" and int(c["n_valid"]) > 0]
ref_c = [c for c in cells if c["on_base_grid"] == "0" and int(c["n_valid"]) > 0]
base_hi = {m: sum(1 for c in base_c if c["model"] == m and c["class20"] == "high")
           for m in ("lead", "vad")}
audit = load("protocol_audit_v5c.csv")
valid_a = [r for r in audit if r["valid"] == "1"]
inv = Counter(r["invalid_reason"] for r in audit if r["valid"] != "1")
c1 = load("c1_completed.csv")
c2 = load("c2_cells.csv")
c3 = load("c3_danger.csv")
ext = load("c3_extension.csv")
c4a = load("c4a_grid.csv")
c4b = load("c4b_cells.csv")
c4c = load("c4c_cells.csv")
c5 = load("c5_cells.csv")
cov = load("resolution_coverage.csv")
yld = load("refinement_yields.csv")
c2_special = [r for r in c2 if r["label"] in
              ("isolated_high_zero_corners", "isolated_high_weak_corners", "hole")]
c2_cnt = Counter((r["model"], r["label"]) for r in c2)
c3_high = [r for r in c3 if r["peak_high"] == "1"]
c3_bnd = [r for r in c3 if r["boundary"] == "1"]
c3_shift = [r for r in c3 if r["shifted"] == "1"]
c4b_high = [r for r in c4b if r["class20"] == "high"]
c4c_high = [r for r in c4c if r["class20"] == "high"]
c5_pairs = []
for r in c5:
    c5_pairs.append((r["v_e"], r["vp"], r["dt"],
                     "%s/%s" % (r["lead_k"], r["lead_n"]), r["lead_class20"],
                     "%s/%s" % (r["vad_k"], r["vad_n"]), r["vad_class20"]))
conn_lines = open(os.path.join(R, "connectivity_base_v5c.txt")).read()
ol = open(os.path.join(R, "overlap_v5c.txt")).read().strip()
c4a_conn = open(os.path.join(R, "c4a_connectivity.txt")).read().strip()

L = []
A = L.append
A("# V5-C — 3-D failure-domain refinement and spatial-property validation\n")
A("Protocol: V1.2 scheme D frozen at `b130736`; `T_approach = 3 s`, "
  "CARLA 0.9.16, Town05_Opt, 20 Hz, 25 s timeout, unchanged controller, "
  "weights, map and tolerances; LEAD and VAD closed loop. This round "
  "follows `三维实验2`: V5-C1 fixes, V5-C2 global offset grid, V5-C3 VAD "
  "danger-phase refinement and extension, V5-C4 LEAD local structure and "
  "connection paths, V5-C5 model comparison, and publication figures. "
  "V5-C does not start the ML risk predictor, behaviour dual-model "
  "reconstruction, adaptive search or a fourth physical variable.\n")

A("## Executive summary\n")
A("* **V5-C1.** The three incomplete VAD/LEAD cells were filled to 5 "
  "valid runs (7 new runs): " +
  "; ".join("%s (%.1f, %.1f, %+.1f) %s/%s %s" % (
      r["model"], float(r["v"]), float(r["vp"]), float(r["dt"]),
      r["k"], r["n"], r["class20"]) for r in c1) + ".")
A("* **V5-C2 (global offset grid).** 50 offset configurations per model "
  "(index-sum even, 100 feasible cells, no history reuse) yielded %d new "
  "high cells (Wilson lower ≥ 20 %%): %s. The classification against the "
  "eight surrounding base-grid corners is: %s." % (
      sum(1 for r in c2 if r["class20"] == "high"),
      ", ".join("%s %s (%.2f, %.2f, %+.2f) %s/%s" % (
          r["model"], r["label"], float(r["v"]), float(r["vp"]),
          float(r["dt"]), r["k"], r["n"]) for r in c2
      if r["class20"] == "high") or "none",
      "; ".join("%s %s=%d" % (m, lab, c2_cnt[(m, lab)])
                for (m, lab) in sorted(c2_cnt))))
A("* **V5-C3 (VAD phase).** Refining Δt to 0.25 s and extending to "
  "+2.5 s keeps the danger phase ordered by v_e: %d of %d (v_e, v_p) "
  "pairs have a Wilson-confirmed peak, %d peaks sit on a scan boundary, "
  "and the refined argmax differs from the base-grid argmax in %d pairs. "
  "The extended cells (+1.75…+2.5 s) are in `c3_extension.csv`."
  % (len(c3_high), len(c3), len(c3_bnd), len(c3_shift)))
_lead18 = [l for l in conn_lines.splitlines()
           if l.startswith("lead tau=0.2 rule=18 confirmed")]
_lead6 = [l for l in conn_lines.splitlines()
          if l.startswith("lead tau=0.2 rule=6 confirmed")]
_ab18 = bool(_lead18 and "AB=same" in _lead18[0])
_ab6 = bool(_lead6 and "AB=same" in _lead6[0])
A("* **V5-C4 (LEAD local).** The B neighbourhood (28 feasible cells, "
  "0.125/0.25/0.125) and the six connection-path top-ups were measured. "
  "%d of the 6 top-up cells are Wilson-confirmed high; %d of the 6 "
  "connection midpoints are high. On the base grid at tau=20 %%, A and B "
  "are in the same confirmed component for the 18-neighbourhood: %s; "
  "for the 6-neighbourhood: %s." % (
      len(c4b_high), len(c4c_high), "yes" if _ab18 else "no",
      "yes" if _ab6 else "no"))
A("* **V5-C5 (model comparison).** On the %d common base cells the "
  "confirmed high sets have Jaccard %s at τ=20 %% and %s at τ=50 %%. "
  "After C5, %d base cells have Wilson-confirmed one-sided high evidence "
  "at 20 %%." % (
      int(ol.split("common tested cells: ")[1].split("\n")[0]),
      ol.split("tau=0.2 ")[1].split("\n")[0].split("jaccard=")[1],
      ol.split("tau=0.5 ")[1].split("\n")[0].split("jaccard=")[1],
      int(ol.split("one-sided high at tau=0.2: ")[1].split("\n")[0])))
A("* **Resolution.** Of the refined high set (%d cells), the 1-D designs "
  "cover %s, the 2-D designs %s, the 3-D coarse grid %s and the refined "
  "3-D design 100 %%." % (
      int([c for c in cov if c["reference"] == "all_refined" and
           c["design"] == "3-D refined (V5-C)"][0]["n_ref"]),
      [c["R"] for c in cov if c["reference"] == "all_refined"
       and c["design"] == "1-D lines"][0],
      [c["R"] for c in cov if c["reference"] == "all_refined"
       and c["design"] == "all 2-D planes"][0],
      [c["R"] for c in cov if c["reference"] == "all_refined"
       and c["design"] == "3-D coarse (V5)"][0]))

A("\n## 1. Data, protocol audit and corrections\n")
A("All V5 runs (base grid, 3270 runs / 3232 valid) are reused. V5-C adds "
  "%d runs, %d valid (%s). Invalid: %s. Audit maxima: %s. Handover XML "
  "mismatches among V5-C runs: %d. The merged database has %d runs / %d "
  "valid; %d base cells tested (LEAD %d, VAD %d; high at 20 %%: LEAD %d, "
  "VAD %d) and %d off-base refined cells tested.\n" % (
      len(audit), len(valid_a),
      ", ".join("%s %d" % kv for kv in sorted(summ["v5c_by_set"].items())),
      dict(inv) or "none",
      ", ".join("%s max %.4f" % (k, v["max"]) for k, v in summ["audit"].items()
                if v["max"] is not None),
      summ["xml_mismatch_v5c"], len(runs),
      sum(1 for r in runs if r["valid"] == "1"), len(base_c),
      sum(1 for c in base_c if c["model"] == "lead"),
      sum(1 for c in base_c if c["model"] == "vad"),
      base_hi["lead"], base_hi["vad"], len(ref_c)))
A("### 1.1 V5-C1 — completed cells\n")
A(tbl("c1_completed.csv", ["model", "v", "vp", "dt", "n", "k", "rate", "lo",
                           "hi", "class20"],
      {"v": "v_e", "vp": "v_p", "lo": "Wilson lo", "hi": "Wilson hi"}))
A("### 1.2 Report and table corrections required by `三维实验2`\n")
A("Every table in this report is generated directly from CSV "
  "(`scripts/v5c_tables.py`, `scripts/v5c_report.py`), so the tie and "
  "interval transcription errors of the previous round cannot recur. "
  "The specific corrections applied:\n")
A("* **Danger-phase ties.** `c3_danger.csv` lists all tied argmax Δt "
  "values explicitly (`argmax_dt`); the report and figures show all "
  "ties, not one chosen value.")
A("* **Two window definitions.** `c3_danger.csv` reports (i) the "
  "empirical window — tested Δt where the empirical collision rate is "
  "≥ 20 % — and (ii) the Wilson-high window — tested Δt where the "
  "Wilson lower bound is ≥ 20 %. They are different objects and are "
  "plotted separately (`fig4c`, `fig4d`).")
A("* **Window width is a grid estimate.** Widths are sums of cell "
  "spacings on the tested Δt grid (0.25 s in C3 rows, 0.5 s otherwise); "
  "they are discrete-grid widths, not continuous boundary estimates.")
A("* **LEAD components per neighbourhood.** `connectivity_base_v5c.txt` "
  "reports component counts for 6, 18 and 26 neighbourhoods separately "
  "at 20/50/80 %, for confirmed and potential sets.")
A("* **Geometry overlap vs collision label.** The oriented-box audit "
  "of V3-D P5 measures a geometric overlap under a box model; the "
  "sensor collision label is a separate criterion. The difference "
  "between the two criteria is described as such and is not called a "
  "'missed collision'.")
A("* **Representative trajectories** are presented as case observations "
  "for specific cells, not as an explanation of the whole failure "
  "mechanism (see `docs/EXPERIMENT_5_3D` figures and V5 report §8).")
A("* The window and connectivity wording of the V5 report is superseded "
  "by the definitions above where they differ; the V5 numbers are "
  "unchanged.\n")

A("## 2. V5-C2 — global 3-D offset grid\n")
A("Candidates: v_e ∈ {5.75, 6.25, 6.75, 7.25, 7.75}, v_p ∈ {1.25, 1.75, "
  "2.25, 2.75}, Δt ∈ {−0.75, −0.25, +0.25, +0.75, +1.25}; the 50 configs "
  "with even index sum were selected for both models. All 100 model-cells "
  "are feasible and untested before V5-C (5 runs each, 500 runs). Each "
  "new point is the centre of a 2×2×2 base-grid cube; its eight corners "
  "are the surrounding coarse-grid cells. Classification: `extension` = "
  "new high with ≥1 high corner; `isolated_high_zero_corners` = new high, "
  "all 8 corners tested with 0 observed collisions; "
  "`isolated_high_weak_corners` = new high with ≤0 high corners but some "
  "observed corner collisions; `hole` = new cell with 0 collisions while "
  "≥6 corners are high; `not_high` otherwise. A 0/5 corner is only "
  "'no collision observed', not a confirmed low cell.\n")
A(tbl("c2_cells.csv", ["model", "v", "vp", "dt", "n", "k", "rate", "class20",
                       "corner_tested", "corner_coll", "corner_high", "label"],
      {"v": "v_e", "vp": "v_p", "corner_coll": "corner collisions",
       "corner_high": "corner high", "corner_tested": "corners tested"}))
A("### 2.1 Special C2 cells (isolated high or hole)\n")
if c2_special:
    A(tbl_special := md(["model", "v_e", "v_p", "dt", "k/n", "rate",
                         "corners tested", "corner collisions", "corner high",
                         "label"],
                        [[r["model"], r["v"], r["vp"], r["dt"],
                          "%s/%s" % (r["k"], r["n"]), r["rate"],
                          r["corner_tested"], r["corner_coll"],
                          r["corner_high"], r["label"]] for r in c2_special]))
else:
    A("No C2 cell is an isolated high or a hole at 20 %; all new high "
      "cells are extensions of an existing high corner.\n")
A("")
A("![C2 offset map](../ghost_pedestrian_v5c/results/figures/publication/"
  "figS1_c2_offset_map.png)\n")

A("## 3. V5-C3 — VAD danger phase (refinement and extension)\n")
A("36 C3-A cells (0.25/0.75/1.25/1.75 offsets around the ridge), 27 "
  "C3-B cells (+1.75/+2/+2.25 s at v_e 7.5/8, all v_p; 3 cells already in "
  "C3-A reused) and 3 C3-C cells (v_e=8, v_p=2/2.5/3 at Δt=+2.5) were "
  "measured for the VAD, 5 runs per cell. The table "
  "gives, for every (v_e, v_p) pair tested in C3 (base Δt plus refined "
  "Δt): number of tested Δt, all argmax values (ties kept), p* = max "
  "rate, whether the peak is Wilson-confirmed high, whether an argmax "
  "sits on the scan boundary, whether the refined argmax differs from "
  "the 0.5-s base-grid argmax, the empirical and Wilson-high intervals "
  "and their discrete-grid widths (s).\n")
A(tbl("c3_danger.csv",
      ["v_e", "vp", "n_dt", "argmax_dt", "p_max", "peak_high", "boundary",
       "shifted", "emp_window", "emp_width", "wilson_window", "wilson_width"],
      {"vp": "v_p", "argmax_dt": "argmax Δt", "peak_high": "peak high",
       "emp_window": "empirical window", "emp_width": "emp width (s)",
       "wilson_window": "Wilson window", "wilson_width": "Wilson width (s)"}))
A("### 3.1 Extension cells (+1.5…+2.25 s, VAD k/n)\n")
if ext:
    cols = list(ext[0].keys())
    ext_cols = [c for c in cols if c.startswith("dt")]
    A(md(["v_e", "v_p"] + [c.replace("dt", "") for c in ext_cols],
         [[r["v_e"], r["vp"]] + [r[c] for c in ext_cols] for r in ext]))
A("")
A("![danger surface](../ghost_pedestrian_v5c/results/figures/publication/"
  "fig4a_danger_phase_surface.png)\n")
A("![max rate](../ghost_pedestrian_v5c/results/figures/publication/"
  "fig4b_max_rate.png)\n")
A("![window width](../ghost_pedestrian_v5c/results/figures/publication/"
  "fig4c_window_width.png)\n")
A("![intervals](../ghost_pedestrian_v5c/results/figures/publication/"
  "fig4d_window_intervals.png)\n")

A("## 4. V5-C4 — LEAD local structure and connection paths\n")
A("### 4.1 C4-A local grid around B\n")
A("v_e ∈ {7.375, 7.5, 7.625, 7.75}, v_p ∈ {1.25, 1.5, 1.75}, Δt ∈ {−1, "
  "−0.875, −0.75}; 28 of 36 cells are feasible (v_p = 1.25 with Δt = −1 "
  "and −0.875 needs a release before handover) and 50 historical runs "
  "are reused. Local-grid connectivity (high cells only):\n")
A("```\n" + c4a_conn + "\n```\n")
A(tbl("c4a_grid.csv", ["v_e", "vp", "dt", "feasible", "n", "k", "rate",
                       "class20"], {"vp": "v_p"}))
A("![B zoom](../ghost_pedestrian_v5c/results/figures/publication/"
  "fig5_lead_B_zoom.png)\n")
A("### 4.2 C4-B connection-path top-ups\n")
A(tbl("c4b_cells.csv", ["v", "vp", "dt", "n", "k", "rate", "lo", "hi",
                        "class20"],
      {"v": "v_e", "vp": "v_p", "lo": "Wilson lo", "hi": "Wilson hi"}))
A("### 4.3 C4-C connection-edge midpoints\n")
if c4c:
    A(tbl("c4c_cells.csv", ["model", "v", "vp", "dt", "n", "k", "rate",
                            "class20"], {"v": "v_e", "vp": "v_p"}))
else:
    A("(no data)\n")
A("Each midpoint was sampled at the midpoint of an edge between two "
  "adjacent confirmed-high base cells (VAD: (6,1,0.5)–(6,1.5,0.5), "
  "(6.5,1.5,1)–(6.5,2,1), (7.5,2,1)–(7.5,2.5,1); LEAD: "
  "(6,2,−1)–(6,2.5,−1), (7,2.5,−0.5)–(7,3,−0.5), "
  "(7.5,3,0)–(8,3,0)). They are analysed as an independent local "
  "resolution and are not merged into the base-grid adjacency.\n")
A("### 4.4 Base-grid connectivity after top-ups (separate from refined grids)\n")
A("```\n" + conn_lines.strip() + "\n```\n")

A("## 5. V5-C5 — model comparison\n")
A(tbl("c5_cells.csv", ["v_e", "vp", "dt", "lead_k", "lead_n", "lead_rate",
                       "lead_class20", "vad_k", "vad_n", "vad_rate",
                       "vad_class20"],
      {"vp": "v_p", "lead_k": "LEAD k", "lead_n": "LEAD n",
       "lead_rate": "LEAD rate", "lead_class20": "LEAD class",
       "vad_k": "VAD k", "vad_n": "VAD n", "vad_rate": "VAD rate",
       "vad_class20": "VAD class"}))
A("Base-grid overlap after V5-C:\n\n```\n" + ol + "\n```\n")
A("![overlay](../ghost_pedestrian_v5c/results/figures/publication/"
  "fig6a_overlay.png)\n")
A("![difference](../ghost_pedestrian_v5c/results/figures/publication/"
  "fig6b_difference.png)\n")

A("## 6. Discovery capability by dimensionality and resolution\n")
A(tbl("resolution_coverage.csv", ["reference", "design", "n_ref", "covered",
                                  "R"], {"n_ref": "n ref"}))
A(tbl("refinement_yields.csv", ["set", "valid_runs", "cells", "high_cells",
                                "high_per_cell", "high_per_100_runs"]))
A("Yield figures compare stages with different budgets and are "
  "descriptive only. `base_coarse` is the 68 base-grid high cells; "
  "`all_refined` adds all high cells found at any resolution.\n")
A("![coverage](../ghost_pedestrian_v5c/results/figures/publication/"
  "fig7_resolution_coverage.png)\n")

A("## 7. Publication figures\n")
A("* `fig1_3d_rate` — measured 3-D collision rate, both models, static "
  "(PNG/PDF/SVG) and `interactive/fig1_3d_rate.html` (hover: k/n, Wilson, "
  "class, sources).")
A("* `fig2a_components_3d`, `fig2b_voxels_3d` — confirmed high nodes, "
  "component links and counts at 20/50/80 % for 6/18/26 neighbourhoods; "
  "voxel view (sampled cells only).")
A("* `fig3_grid_*`, `fig3_stacked_*` — all 34 base-grid slices "
  "(small multiples with k/n; stacked views).")
A("* `fig4a–d` — VAD danger phase, p*, window widths, interval plot.")
A("* `fig5_lead_B_zoom` — LEAD local peak B with C4-A grid and C4-B cells.")
A("* `fig6a_overlay`, `fig6b_difference` — model overlay and D map; "
  "`interactive/fig6_overlay.html` (three scenes, hover with k/n and D).")
A("* `fig7_resolution_coverage` — coverage and yield by stage.")
A("* `figS1_c2_offset_map` — C2 classification against corners.\n")

A("## 8. Limitations\n")
A("* 5 runs per base cell and per refined cell; Wilson lower ≥ 20 % needs "
  "3/5, and 0/5 has upper 43 %. `uncertain` is not `low`.")
A("* V5-C3 refinement covers only the 22 (v_e, v_p) pairs selected by "
  "the design (v_p 2 and 2.5 only at v_e 7.5/8); interpolation in figure "
  "4a is a guide for the eye, not data.")
A("* Window widths are discrete-grid estimates; the 0.25 s grid bounds "
  "the resolution of the ridge; ties are kept.")
A("* Connectivity is graph connectivity on a sampled lattice; separate "
  "grids (base 0.5, C2 offset, C4-A 0.125/0.25, C4-C midpoints) are not "
  "mixed by index adjacency.")
A("* C4-A omits the 8 infeasible cells (v_p = 1.25, Δt = −1/−0.875).")
A("* The sensor collision label is conservative relative to oriented-box "
  "geometry; the two criteria are reported separately.")
A("* ML risk prediction, dual-model behaviour reconstruction, adaptive "
  "search and a fourth variable are not part of this round.\n")

A("## 9. Reproduction\n")
A("`ghost_pedestrian_v5c/configs/` holds every manifest (`c1.csv` … "
  "`v5c_full.csv`); `scripts/gen_v5c.py` and `scripts/gen_c5c.py` rebuild "
  "them; `scripts/run_v5c_batch.sh` runs the closed loop; "
  "`scripts/v5c_finalize.sh` runs collect → database → analysis → figures "
  "→ tables → this report. Raw runs: `~/Work/XXL/v5c_runs` (not in the "
  "repo).\n")

out = os.path.join(B, "docs", "EXPERIMENT_V5C_REPORT.md")
open(out, "w").write("\n".join(L) + "\n")
print("wrote", out, len(L), "blocks")
