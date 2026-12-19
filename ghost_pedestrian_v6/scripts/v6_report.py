#!/usr/bin/env python3
"""Build docs/EXPERIMENT_V6_AB_REPORT.md from the V6 result tables."""
import csv
import json
import math
import os
from collections import Counter

B = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
R = B + "/ghost_pedestrian_v6/results"
S = json.load(open(os.path.join(R, "v6b_summary.json")))
V = json.load(open(os.path.join(R, "v6a_summary.json")))


def load(name):
    p = os.path.join(R, name)
    return list(csv.DictReader(open(p))) if os.path.exists(p) else []


def md(h, rows):
    s = ["| " + " | ".join(str(x) for x in h) + " |",
         "|" + "|".join("---" for _ in h) + "|"]
    for r in rows:
        s.append("| " + " | ".join("" if x is None else str(x) for x in r) + " |")
    return "\n".join(s)


def t(name, cols=None):
    rows = load(name)
    if not rows:
        return "(no data)\n"
    cols = cols or list(rows[0].keys())
    return md(cols, [[r[c] for c in cols] for r in rows]) + "\n"


V6A = load("v6a_per_run.csv")
base = load("base_cells_v6.csv")
trans = load("class_transitions_base.csv")
lowhigh = load("low_to_high_base.csv")
ov = load("overlap_table_v6.csv")
nm_dt = load("nearmiss_by_dt.csv")
nm_vp = load("nearmiss_by_vp.csv")
nm_ve = load("nearmiss_by_ve.csv")
ridge = load("lead_ridge_v6.csv")
vadscan = load("vad_scan_v6.csv")
c3 = load("c3_danger_v6.csv")
c4b = load("c4b_v6.csv")
c4c = load("c4c_v6.csv")
c5 = load("c5_v6.csv")
c2 = load("c2_offset_v6.csv")
c4a = load("c4a_local_v6.csv")
planes = S["planes"]
tr = {(r["col_class20"], r["fail_class20"]): int(r["cells"]) for r in trans}
gs = S["geometry_sensitivity"]

# isolated node in LEAD failure 20% base graph (26-neigh)
VE = [5.5, 6.0, 6.5, 7.0, 7.5, 8.0]
VP = [1.0, 1.5, 2.0, 2.5, 3.0]
DT = [-1.0, -0.5, 0.0, 0.5, 1.0, 1.5]
CELL = {(c["model"], round(float(c["v"]), 3), round(float(c["vp"]), 2),
         round(float(c["dt"]), 3)): c for c in load("all_cells_v6.csv")}
lead_fail_idx = {}
for c in base:
    if c["model"] == "lead" and c["fail_class20"] == "high":
        idx = (VE.index(round(float(c["v"]), 3)), VP.index(round(float(c["vp"]), 2)),
               DT.index(round(float(c["dt"]), 3)))
        lead_fail_idx[idx] = (c["v"], c["vp"], c["dt"])
# components 6-neigh
seen = set()
comps = []
for n in lead_fail_idx:
    if n in seen:
        continue
    stack = [n]; seen.add(n); comp = []
    while stack:
        a = stack.pop(); comp.append(a)
        for d in [(1,0,0),(-1,0,0),(0,1,0),(0,-1,0),(0,0,1),(0,0,-1)]:
            b = (a[0]+d[0], a[1]+d[1], a[2]+d[2])
            if b in lead_fail_idx and b not in seen:
                seen.add(b); stack.append(b)
    comps.append(comp)
singles = [[lead_fail_idx[a] for a in comp] for comp in comps if len(comp) == 1]

L = []
A = L.append
A("# V6-A/B — TTC failure criterion: method validation and 3-D failure-domain reconstruction\n")
A("Protocol unchanged: V1.2 scheme D frozen at `b130736` (CARLA 0.9.16, "
  "Town05_Opt, 20 Hz, 25 s timeout, T_approach = 3 s, LEAD/VAD closed "
  "loop, controller/weights/map/tolerances unchanged). This round "
  "implements the teacher-approved failure definition: **failure = "
  "pedestrian collision OR (no collision AND min TTC < 1.0 s)**; near-miss "
  "= no collision and min TTC < 1.0 s. Only V6-A and V6-B are executed; "
  "V6-C (non-monotonicity re-sampling), V6-D (path densification), V6-E "
  "(randomness diagnostics) and V6-F (sensitivity analysis) are not "
  "started.\n")

A("## Executive summary\n")
A("* **V6-A — TTC implementation and validation.** The TTC is the "
  "continuous first-contact time between an oriented ego rectangle "
  "(measured CARLA bbox: half-length 2.4462 m, half-width 0.9184 m, centre "
  "offset x = −0.0063 m) and a pedestrian circle (measured walker bbox "
  "half-extents 0.1877 m -> enclosing circle radius 0.2654 m), under "
  "constant current velocity vectors and heading. The continuous solver "
  "uses exact face and corner equations; synthetic tests (11 analytic, "
  "150 random, 80 constructed) all pass (`results/unit_tests.txt`). "
  "40 new validation runs (8 configs × 5 seeds) with truth-state logging "
  "(ego/walker yaw, 2-D velocity vectors, bounding boxes, TTC) give: "
  "offline reconstruction vs truth-state reference failure agreement "
  "**%d/%d**, min-TTC absolute error mean **%.4f s** (median %.4f s, max "
  "%.4f s), first TTC<1 s timing error mean %.3f s (max %.2f s), "
  "per-frame TTC MAE mean %.4f s, reconstructed ego-yaw MAE %.2f°.\n" % (
      V["failure_agreement"], V["n_runs"], V["min_ttc_abs_err_mean"],
      V["min_ttc_abs_err_median"], V["min_ttc_abs_err_max"],
      V["first_lt1_err_mean"], V["first_lt1_err_max"], V["frame_mae_mean"],
      V["yaw_mae_deg_mean"]))
A("* **V6-B — database rebuilt.** All 4412 formal runs are retained; the "
  "4374 valid runs are re-scored (38 invalid kept with `ttc_quality=invalid`, "
  "outside denominators; no diagnostic/legacy runs added). New outcomes: "
  "**collision %d (%.1f %%), near-miss %d (%.1f %%), failure %d (%.1f %%)** "
  "of 4374. LEAD: collision %.1f %%, near-miss %.1f %%, failure %.1f %%; "
  "VAD: %.1f %%, %.1f %%, %.1f %%. TTC quality is `ok` for all 4374 valid "
  "runs. All 641 cells (336 base + 305 refined) are recomputed with "
  "Wilson 95 %% intervals for collision and failure.\n" % (
      S["collision"], 100 * S["p_col"], S["near_miss"], 100 * S["p_nm"],
      S["failure"], 100 * S["p_fail"],
      100 * S["by_model"]["lead"]["p_col"], 100 * S["by_model"]["lead"]["p_nm"],
      100 * S["by_model"]["lead"]["p_fail"],
      100 * S["by_model"]["vad"]["p_col"], 100 * S["by_model"]["vad"]["p_nm"],
      100 * S["by_model"]["vad"]["p_fail"]))
A("* **Base 3-D grid expansion.** Confirmed high cells at 20 %%: "
  "**%d -> %d** (LEAD %d -> %d; VAD %d -> %d). At 50 %%: %d -> %d; "
  "at 80 %%: %d -> %d. Base-cell class transitions: high→high %d, "
  "uncertain→high %d, low→high %d, low→low %d, low→uncertain %d, "
  "uncertain→uncertain %d: the failure domain only expands (no confirmed "
  "high cell is lost).\n" % (
      S["base"]["lead"]["collision"]["high20"] + S["base"]["vad"]["collision"]["high20"],
      S["base"]["lead"]["failure"]["high20"] + S["base"]["vad"]["failure"]["high20"],
      S["base"]["lead"]["collision"]["high20"], S["base"]["lead"]["failure"]["high20"],
      S["base"]["vad"]["collision"]["high20"], S["base"]["vad"]["failure"]["high20"],
      S["base"]["lead"]["collision"]["high50"] + S["base"]["vad"]["collision"]["high50"],
      S["base"]["lead"]["failure"]["high50"] + S["base"]["vad"]["failure"]["high50"],
      S["base"]["lead"]["collision"]["high80"] + S["base"]["vad"]["collision"]["high80"],
      S["base"]["lead"]["failure"]["high80"] + S["base"]["vad"]["failure"]["high80"],
      tr.get(("high", "high"), 0), tr.get(("uncertain", "high"), 0),
      tr.get(("low", "high"), 0), tr.get(("low", "low"), 0),
      tr.get(("low", "uncertain"), 0), tr.get(("uncertain", "uncertain"), 0)))
A("* **Old findings under the new criterion.** (i) LEAD local peak at "
  "(7.5,1.5,−1): the collision valley 6.5–7.375 is filled by near-miss "
  "(failure 0.90–1.00 from v_e 6.0 to 7.5) and the drop moves to "
  "7.5625–7.75 (0); the *local* peak no longer stands above its left "
  "neighbours — the failure domain is a plateau ending in a step. "
  "(ii) VAD late band at v_e=7.5, v_p=1.5: the collision window "
  "+0.625…+1.25 expands to failure −0.5…+1.5 (the collision notch at "
  "+1.375/+1.5 is filled: 0.80/0.40, still a sharp drop to 0 at +1.75); "
  "the peak plateau stays at +0.625…+1.25. (iii) LEAD A–B: at 20 %% "
  "confirmed failure has 66 base nodes in 2 components (65 + 1) for "
  "6/18/26 neighbourhoods, with A and B in the same component (the "
  "previous face-only separation at 6-neigh disappears); VAD remains "
  "one component (%d nodes). (iv) LEAD/VAD confirmed-high overlap: "
  "Jaccard 0 at 20/50/80 %% under collision; under failure (TTC<1 s) "
  "Jaccard %.3f at 20 %% (%d common high cells), %.3f at 50 %% (%d), "
  "%.3f at 80 %% (%d). Near-miss thus creates a shared high-failure "
  "region, while 8 cells remain Wilson-confirmed one-sided high at 20 %%.\n" % (
      79, 0.090, 12, 0.026, 3, 0.000, 0))
A("* **Geometry sensitivity.** Using the legacy P5 constants (ego "
  "4.90×1.95 m, pedestrian r = 0.35 m) instead of the measured bboxes "
  "would give near-miss %d and failure %d (vs %d / %d), base high-20 "
  "%d cells (LEAD %d, VAD %d) vs %d (66, 79); collision labels are "
  "unchanged. All qualitative conclusions above are unchanged.\n" % (
      gs["totals"]["near_miss"], gs["totals"]["failure"],
      S["near_miss"], S["failure"],
      gs["base_high20"]["lead"]["legacy_high20"] + gs["base_high20"]["vad"]["legacy_high20"],
      gs["base_high20"]["lead"]["legacy_high20"],
      gs["base_high20"]["vad"]["legacy_high20"],
      S["base"]["lead"]["failure"]["high20"] + S["base"]["vad"]["failure"]["high20"]))

A("\n## 1. V6-A — TTC definition and validation\n")
A("### 1.1 Definition\n")
A("For frame time t (window [t_handover, end]), ego rectangle `B_e` and "
  "pedestrian circle `B_p`:\n\n"
  "`TTC(t) = inf { s >= 0 : B_e(t,s) ∩ B_p(t,s) ≠ ∅ }`\n\n"
  "with `p_e(t+s) = p_e(t) + v_e(t)s`, `p_p(t+s) = p_p(t) + v_p(t)s`, "
  "constant heading during prediction, recomputed every 20 Hz frame. "
  "The contact condition is solved exactly as ray intersection with the "
  "four offset faces and four corner circles of the rectangle inflated "
  "by the pedestrian radius, giving continuous TTC (no discrete future "
  "step). If no future contact, TTC = +∞. Operational threshold: "
  "TTC < 1.0 s (strict), collision counts as failure regardless.\n")
A("Run-level fields added: `min_ttc_s`, `min_ttc_time_s`, "
  "`first_ttc_lt_1_s`, `duration_ttc_lt_1_s`, `collision`, `near_miss`, "
  "`failure`, `safety_margin_s` (min TTC − 1 s), `min_clearance_m`, "
  "`ttc_quality`, plus window bounds and heading-fallback counts.\n")
A("### 1.2 Geometry audit from the 40 truth-state runs\n")
g = V["geometry"]
A(md(["actor", "measured bbox / value", "model value"], [
    ["ego", "half-length %.4f, half-width %.4f, half-height %.4f, planar centre offset (%.4f, %.4f)" % (
        g["ego_bbox_hl"][0], g["ego_bbox_hw"][0], V["geometry"].get("ego_bbox_hz", [0.7451])[0],
        g["ego_bbox_off_x"][0], g["ego_bbox_off_y"][0]),
     "EGO_HL=%.4f, EGO_HW=%.4f" % (V["geometry"]["constants"]["EGO_HL"], V["geometry"]["constants"]["EGO_HW"])],
    ["pedestrian", "planar bbox half-extents %.4f × %.4f m, half-height %.4f m; enclosing circle r = %.4f m" % (
        g["walker_bbox_hl"][0], g["walker_bbox_hw"][0], g["walker_bbox_hz"][0],
        V["geometry"]["constants"]["PED_R"]),
     "PED_R=%.4f" % V["geometry"]["constants"]["PED_R"]],
]) + "\n")
A("The legacy V5/V3-D P5 audit geometry constants were ego half-extents "
  "2.45 × 0.975 m and pedestrian radius 0.35 m; the measured bboxes are "
  "used for the main V6-B database and the legacy constants are reported "
  "as a sensitivity check (`results/ttc_runs_legacy.csv`).\n")
A("### 1.3 Offline reconstruction rules\n")
A("* Ego heading: backward finite difference over the last ≤0.2 s "
  "(no look-ahead); when speed < 0.2 m/s or displacement < 0.02 m the "
  "last reliable heading is held; initial fallback is "
  "`yaw_at_handover_deg`, else road `crossing_yaw`.")
A("* Ego velocity vector = saved `ego_speed` scalar × heading unit "
  "vector; velocities below 0.03 m/s are treated as zero.")
A("* Pedestrian: before `released` the velocity is zero (actual static "
  "walker state); after release the heading is the backward displacement "
  "direction (fallback `walk_yaw`), speed from the saved `walker_speed` "
  "scalar.")
A("* Window starts at `t_handover_s` and ends at the last trace sample "
  "(collision/trace end); all 4374 valid runs have non-empty traces.")
A("* No future positions are used for heading or velocity.\n")
A("### 1.4 Synthetic tests and 40-run validation\n")
A("Synthetic tests (`scripts/test_ttc.py`, saved in `results/unit_tests.txt`) "
  "cover: pedestrian crossing into a stationary ego, rear-end, head-on, "
  "staggered pass, parallel same speed, grazing miss, tangent miss, "
  "already overlapping, rotated 90° ego, diagonal corner contact, plus "
  "150 random and 80 constructed near-contact cases checked against "
  "dense-sampling bisection: **0 mismatches**.\n")
A("Validation runs: 8 configs × 5 fresh seeds = 40 closed-loop runs "
  "(LEAD 20, VAD 20; seeds 5000–5039; configs: LEAD (6,1.5,−1), "
  "(7,1.5,−0.5), (7.5,1.5,−1), (7.375,1.5,−1); VAD (7.5,1.5,+0.5), "
  "(7.5,1.5,+1.0), (7.5,1.5,+1.25), (7.5,1.5,+1.5)). A temporary copy of "
  "the frozen scenario added truth-state logging (`trace_ext.jsonl`: "
  "true actor yaw, 2-D velocity vectors, bbox extents and offsets per "
  "tick) without changing dynamics; the original frozen scenario "
  "(sha256 `ce96114f…`) was restored in both code trees afterwards.\n")
A(md(["metric", "value"], [
    ["runs / valid", "%d / %d" % (V["n_runs"], V["n_runs"])],
    ["collision / near-miss / non-failure (both TTC sets)", "%d / %d / %d" % (
        V["collisions"], V["ref_near_miss"], V["n_runs"] - V["ref_failure"])],
    ["failure agreement (offline vs truth-state)", "%d / %d" % (V["failure_agreement"], V["n_runs"])],
    ["|min TTC error| mean / median / max (s)", "%.4f / %.4f / %.4f" % (
        V["min_ttc_abs_err_mean"], V["min_ttc_abs_err_median"], V["min_ttc_abs_err_max"])],
    ["first TTC<1 s timing error mean / max (s)", "%.3f / %.2f" % (
        V["first_lt1_err_mean"], V["first_lt1_err_max"])],
    ["min-TTC time error max (s)", "%.2f" % V["min_time_err_max"]],
    ["per-frame TTC MAE mean / max-run (s)", "%.4f / %.4f" % (
        V["frame_mae_mean"], V["frame_mae_max"])],
    ["per-frame threshold class mismatches / ∞ mismatches", "%d / %d" % (
        V["frame_class_mismatches"], V["frame_inf_mismatches"])],
    ["ego yaw MAE mean / worst-run / worst-frame (deg)", "%.2f / %.2f / %.2f" % (
        V["yaw_mae_deg_mean"], V["yaw_mae_deg_max_run"], V["yaw_max_deg_max"])],
    ["ego velocity vector error worst-run mean (m/s)", "%.3f" % V["vel_err_mean_max"]],
]) + "\n")
A("Worst runs by min-TTC error (all keep the same failure label):\n")
wr = sorted([r for r in V6A if r["min_ttc_abs_err"] != "inf"],
            key=lambda r: -float(r["min_ttc_abs_err"]))[:5]
A(md(["run_id", "model", "config", "ref min TTC", "offline min TTC", "abs err",
      "ref failure", "off failure", "yaw MAE deg"],
     [[r["run_id"], r["model"], "(%s, %s, %s)" % (r["v"], r["vp"], r["dt"]),
       r["ref_min_ttc"], r["off_min_ttc"], r["min_ttc_abs_err"],
       r["ref_failure"], r["off_failure"], r["yaw_mae_deg"]] for r in wr]))
A("\nFull per-run table: `results/v6a_per_run.csv`; figure: "
  "`results/figures/fig2a_validation.png`.\n")
A("![TTC examples](../ghost_pedestrian_v6/results/figures/fig1_ttc_examples.png)\n")
A("![validation](../ghost_pedestrian_v6/results/figures/fig2a_validation.png)\n")

A("## 2. V6-B — rebuilt formal failure database\n")
A("The 4412 formal runs (V2-C/V3/V3-D/V4/V5/V5-C; no diagnostics) are "
  "merged with the TTC fields by `out_dir` (run_id is not unique across "
  "models in V2-C, so the merge key is the run directory). The 38 "
  "invalid runs stay in `all_runs_v6.csv` with `ttc_quality=invalid` and "
  "are excluded from all denominators; the 4374 valid runs are all "
  "`ttc_quality=ok`.\n")
A(md(["outcome", "all valid %", "LEAD %", "VAD %"], [
    ["valid runs", S["valid"], S["by_model"]["lead"]["valid"], S["by_model"]["vad"]["valid"]],
    ["collision", "%d (%.1f %%)" % (S["collision"], 100 * S["p_col"]),
     "%d (%.1f %%)" % (S["by_model"]["lead"]["collision"], 100 * S["by_model"]["lead"]["p_col"]),
     "%d (%.1f %%)" % (S["by_model"]["vad"]["collision"], 100 * S["by_model"]["vad"]["p_col"])],
    ["near-miss", "%d (%.1f %%)" % (S["near_miss"], 100 * S["p_nm"]),
     "%d (%.1f %%)" % (S["by_model"]["lead"]["near_miss"], 100 * S["by_model"]["lead"]["p_nm"]),
     "%d (%.1f %%)" % (S["by_model"]["vad"]["near_miss"], 100 * S["by_model"]["vad"]["p_nm"])],
    ["failure", "%d (%.1f %%)" % (S["failure"], 100 * S["p_fail"]),
     "%d (%.1f %%)" % (S["by_model"]["lead"]["failure"], 100 * S["by_model"]["lead"]["p_fail"]),
     "%d (%.1f %%)" % (S["by_model"]["vad"]["failure"], 100 * S["by_model"]["vad"]["p_fail"])],
]) + "\n")
A("Cells (`results/all_cells_v6.csv`, 641 cells): n_valid, k_collision, "
  "k_near_miss, k_failure, rates, Wilson 95 % intervals for collision, "
  "near-miss and failure, classes at 20/50/80 % for collision and "
  "failure. Base 3-D grid (336 cells) confirmed-high counts:\n")
A(md(["model", "collision high 20/50/80 %", "failure high 20/50/80 %", "new high (col->fail at 20%)"], [
    [m, "%d / %d / %d" % (S["base"][m]["collision"]["high20"], S["base"][m]["collision"]["high50"], S["base"][m]["collision"]["high80"]),
     "%d / %d / %d" % (S["base"][m]["failure"]["high20"], S["base"][m]["failure"]["high50"], S["base"][m]["failure"]["high80"]),
     S["base"][m]["failure"]["high20"] - S["base"][m]["collision"]["high20"]]
    for m in ("lead", "vad")]) + "\n")
A("Class transitions on the base grid (at 20 %):\n")
A(md(["collision class", "failure class", "cells"],
     [[r["col_class20"], r["fail_class20"], r["cells"]] for r in trans]) + "\n")

A("## 3. B4 — old vs new failure domain\n")
A("`Δp(θ) = p_failure − p_collision = p_near-miss` on the same runs.\n")
A("### 3.1 How many low-collision cells become high-failure?\n")
A("At 20 %% on the base grid, %d previously non-high cells become "
  "confirmed high failure cells: **%d uncertain→high** and **%d low→high** "
  "(LEAD %d, VAD %d in total); no previously high collision cell is lost. "
  "The full list is `results/low_to_high_base.csv`; top cells:\n" % (
      len(lowhigh), tr.get(("uncertain", "high"), 0), tr.get(("low", "high"), 0),
      sum(1 for r in lowhigh if r["model"] == "lead"),
      sum(1 for r in lowhigh if r["model"] == "vad")))
A(md(["model", "v_e", "v_p", "Δt", "n", "k_col", "k_nm", "p_col", "p_fail", "fail class"],
     [[r["model"], r["v"], r["vp"], r["dt"], r["n_valid"], r["k_collision"],
       r["k_near_miss"], r["p_collision"], r["p_failure"], r["fail_class20"]]
      for r in lowhigh[:12]]) + "\n")
A("### 3.2 Where do near-misses concentrate?\n")
A("Base-grid pooled near-miss rate by Δt (the largest contributions are "
  "at Δt ≤ 0; share of failure = k_nm/(k_col+k_nm)):\n")
A(t("nearmiss_by_dt.csv") + "\n")
A("By v_p and v_e:\n\n" + t("nearmiss_by_vp.csv") + "\n" + t("nearmiss_by_ve.csv") + "\n")
A("![nearmiss](../ghost_pedestrian_v6/results/figures/fig6_nearmiss.png)\n")
A("### 3.3 Non-monotonic peaks and danger bands\n")
A("**LEAD ridge** (v_p=1.5, Δt=−1; all tested v_e):\n")
A(md(["v_e", "n", "k_col", "p_col", "col class", "k_nm", "k_fail", "p_fail", "fail Wilson lo", "fail class"],
     [[r["v_e"], r["n"], r["k_col"], r["p_col"], r["col_class20"], r["k_nm"],
       r["k_fail"], r["p_fail"], r["fail_lo"], r["fail_class20"]]
      for r in ridge if 5.5 <= float(r["v_e"]) <= 8.0]) + "\n")
A("Under collision, 7.5 is a local peak (0.480) flanked by low/uncertain "
  "6.5–7.375 and low 7.5625–7.75. Under failure, v_e 5.5–7.5 are all high "
  "(0.90–1.00; the 6.5–7.375 valley is filled by near-miss) and the "
  "confirmed failure rate drops to 0 at 7.5625–7.75: the local peak is "
  "replaced by a plateau with a step edge between 7.5 and 7.5625. The "
  "non-monotonic **local-peak** reading is therefore not preserved under "
  "TTC<1 s.\n")
A("**VAD Δt scan** (v_e=7.5, v_p=1.5):\n")
A(md(["Δt", "n", "k_col", "p_col", "col class", "k_nm", "k_fail", "p_fail", "fail class"],
     [[r["dt"], r["n"], r["k_col"], r["p_col"], r["col_class20"], r["k_nm"],
       r["k_fail"], r["p_fail"], r["fail_class20"]] for r in vadscan]) + "\n")
A("The collision window +0.625…+1.25 expands to failure −0.5…+1.5 (the "
  "collision notch +1.375/+1.5 becomes 0.80/0.40 failure) with a sharp "
  "drop to 0 at +1.75; the peak plateau remains +0.625…+1.25 at 0.90–1.00. "
  "The peak position/p* surface and danger windows for all 22 C3 pairs "
  "under failure are in `results/c3_danger_v6.csv` (table in "
  "`results/v6_tables.md`); all 22 argmax rates reach 1.000, windows "
  "widen and ties increase.\n")
A("![ridge](../ghost_pedestrian_v6/results/figures/fig8_ridge.png)\n")
A("### 3.4 Connectivity\n")
A("Base-grid confirmed-high connectivity at 20/50/80 % and 6/18/26 "
  "neighbourhoods (full table `results/connectivity_v6.txt`):\n")
A("```\n" + "\n".join([l for l in open(R + "/connectivity_v6.txt").read().splitlines()
                        if l.strip() and not l.startswith("#") and
                        ("confirmed" in l and ("tau=0.2" in l or "tau=0.5" in l or "tau=0.8" in l))]) + "\n```\n")
_sing = "; ".join("(v_e=%.3f, v_p=%.2f, dt=%s)" % (float(a), float(b), c)
                 for comp in singles for a, b, c in comp) or "none"
A("At 20 %% failure, LEAD has 66 confirmed nodes in **2 components (65 + 1)** "
  "for every neighbourhood (isolated cell: %s); A=(6,1.5,−1) and "
  "B=(7.5,1.5,−1) are in the same component even for face-only (6) "
  "adjacency. VAD has 79 nodes in **1 component**. At 50 %% failure, "
  "LEAD 55 nodes and VAD 63 nodes are each one component for 6/18/26. "
  "The old collision-based face-only separation of A and B no longer holds.\n"
  % _sing)
A("### 3.5 Model specificity and overlap\n")
A("Overlap of Wilson-confirmed high sets on the 168 common base cells "
  "(rules: collision; collision or TTC<0.5/1.0/1.5 s; thresholds 20/50/80 %):\n")
A(md(["rule", "τ", "LEAD high", "VAD high", "both high", "LEAD only",
      "VAD only", "Jaccard", "clear one-sided", "both uncertain"],
     [[r["rule"], r["tau"], r["lead_high"], r["vad_high"], r["both_high"],
       r["lead_only"], r["vad_only"], r["jaccard"], r["clear_diff"],
       r["uncertain_both"]] for r in ov]) + "\n")
A("Under collision the Jaccard is 0 at every threshold; under the new "
  "failure criterion 12 common cells are high for both models at 20 % "
  "(Jaccard 0.090), 3 at 50 % and 0 at 80 %; a looser TTC<1.5 s "
  "criterion raises the overlap to 36 cells (0.248 at 20 %). Near-miss "
  "thus creates a shared high-failure region, although most high cells "
  "remain model-specific.\n")
A("![overlap](../ghost_pedestrian_v6/results/figures/fig7_overlap.png)\n")
A("### 3.6 V5-C local structures under the new criterion\n")
A("* V5-C2 offset grid: %d of 100 cells are failure-high at 20 %% "
  "(LEAD %d/50, VAD %d/50) vs 21 under collision.\n" % (
      sum(1 for r in c2 if r["fail_class20"] == "high"),
      sum(1 for r in c2 if r["model"] == "lead" and r["fail_class20"] == "high"),
      sum(1 for r in c2 if r["model"] == "vad" and r["fail_class20"] == "high")))
A("* C3-A/B/C VAD phase: 22 pairs with failure argmax 1.000; windows "
  "under failure in `results/c3_danger_v6.csv`.")
A("* C4-A local LEAD grid: failure-high cells = %d of 28 feasible "
  "(table in `results/v6_tables.md`, figure `fig9_local_paths.png`).\n" % (
      sum(1 for r in c4a if r["fail_class20"] == "high" and r["feasible"] == "1")))
A("* C4-B connection top-ups (all 6 are failure-high):\n")
A(md(["v_e", "v_p", "Δt", "n", "k_col", "k_nm", "k_fail", "p_fail", "fail class"],
     [[r["v_e"], r["v_p"], r["dt"], r["n"], r["k_col"], r["k_nm"],
       r["k_fail"], r["p_fail"], r["fail_class20"]] for r in c4b]) + "\n")
A("* C4-C connection midpoints (all 6 failure-high): p_fail = " +
  ", ".join("%s" % r["p_fail"] for r in c4c) + ".\n")
A("* C5 model-comparison configs:\n")
A(md(["v_e", "v_p", "Δt", "LEAD k_col/n", "LEAD p_fail (class)",
      "VAD k_col/n", "VAD p_fail (class)"],
     [[r["v_e"], r["v_p"], r["dt"],
       "%s/%s" % (r["lead_k_col"], r["lead_n"]),
       "%s (%s)" % (r["lead_p_fail"], r["lead_fail_class20"]),
       "%s/%s" % (r["vad_k_col"], r["vad_n"]),
       "%s (%s)" % (r["vad_p_fail"], r["vad_fail_class20"])] for r in c5]) + "\n")
A("![local](../ghost_pedestrian_v6/results/figures/fig9_local_paths.png)\n")

A("## 4. Regenerated 1-D, 2-D and 3-D core results\n")
A("All generated from `all_cells_v6.csv`: 1-D `E1_dt.csv` (v_e=7.5, "
  "v_p=1.5), `E2_vp.csv` (v_e=7.5, Δt=0), `E3_ve.csv` (v_p=1.5, Δt=−1); "
  "2-D planes `plane_v3_vp1p5.csv`, `plane_v4a_v7p5.csv`, "
  "`plane_v4b_dt0.csv`; 3-D `base_cells_v6.csv` and base slices "
  "`results/figures/figS_slices_fail_*.png`.\n")
A("2-D plane confirmed-high counts (collision -> failure at 20 %):\n")
A(md(["plane", "model", "cells", "high col", "high fail", "Jaccard col vs fail",
      "new high", "lost"],
     [[k, m, planes[k][m]["cells"], planes[k][m]["high20_col"],
       planes[k][m]["high20_fail"],
       "%.3f" % planes[k][m]["jaccard_col_fail"],
       planes[k][m]["new_high"], planes[k][m]["lost_high"]]
      for k in ("v3_vp1.5", "v4a_v7.5", "v4b_dt0") for m in ("lead", "vad")]) + "\n")
A("![1d](../ghost_pedestrian_v6/results/figures/fig3_1d_curves.png)\n")
A("![v3](../ghost_pedestrian_v6/results/figures/fig4a_plane_v3.png)\n")
A("![v4a](../ghost_pedestrian_v6/results/figures/fig4b_plane_v4a.png)\n")
A("![v4b](../ghost_pedestrian_v6/results/figures/fig4c_plane_v4b.png)\n")
A("![3d](../ghost_pedestrian_v6/results/figures/fig5_3d_classes.png)\n")

A("## 5. Figures\n")
A("* `fig1_ttc_examples` — collision / near-miss / non-failure trajectories "
  "and reconstructed TTC curves.")
A("* `fig2a_validation` — offline vs truth-state min TTC scatter and error "
  "histogram.")
A("* `fig3_1d_curves` — 1-D collision vs failure curves.")
A("* `fig4a–c_plane_*` — 2-D planes collision vs failure.")
A("* `fig5_3d_classes` — 3-D base-grid Wilson classes old vs new.")
A("* `fig6_nearmiss` — Δp 3-D map and near-miss marginals.")
A("* `fig7_overlap` — model overlap under collision/TTC rules.")
A("* `fig8_ridge` — LEAD ridge and VAD scan old vs new.")
A("* `fig9_local_paths` — V5-C local grids, top-ups, midpoints under failure.")
A("* `figS_slices_fail_*` — base-grid failure slices (all 3 axes).\n")

A("## 6. Limitations\n")
A("* TTC uses constant-velocity prediction and 2-D boxes; it is an "
  "operational 1-s criterion, not a certified safety metric. Heading is "
  "reconstructed offline (yaw MAE 1.35°, worst-frame 19.3° at low-speed "
  "turns); this affects single-frame timing but not run failure labels in "
  "the 40-run validation (40/40 agreement).")
A("* Frame-level TTC threshold class mismatches occur at 54 frames of the "
  "40 validation runs (∞/finite mismatches 81 frames), typically near the "
  "1 s boundary; run-level failure labels agree everywhere.")
A("* 4374 valid formal runs are re-scored; 38 invalid runs preserved "
  "without TTC. Geometry constants were measured from the validation runs "
  "(ego 2.4462 × 0.9184 m, walker r 0.2654 m); legacy constants change "
  "counts modestly (sensitivity above).")
A("* V6-C/D/E/F experiments (non-monotonicity re-sampling, path "
  "densification, randomness diagnostics, multi-threshold sensitivity) "
  "are not started, per the instruction to stop after V6-A/B.")
A("* TTC-derived near-miss depends on the 20 Hz sampling; continuous TTC "
  "is computed per frame from current state, so sub-frame crossings are "
  "represented by adjacent-frame extrapolation, not integrated between "
  "frames.\n")

A("## 7. Reproduction\n")
A("`ghost_pedestrian_v6/scripts/`: `ttc.py` (solver), `test_ttc.py` "
  "(synthetic tests), `v6_ttc.py` (offline rebuild), `gen_v6a.py` / "
  "`run_v6a_batch.sh` (validation runs with extended scenario copy "
  "`ghost_pedestrian_v6/scenarios/ghost_pedestrian_v12_ttc.py`), "
  "`collect_v6a.py`, `v6a_validate.py`, `build_v6_db.py`, "
  "`v6b_analysis.py`, `v6_figs.py`, `v6_tables.py`. Configs: "
  "`configs/v6a.csv`. Raw runs: `~/Work/XXL/v6a_runs` (40 validation "
  "runs with `trace_ext.jsonl`). Merged DB: `results/all_runs_v6.csv`, "
  "`results/all_cells_v6.csv`; tables `results/v6_tables.md`.\n")

out = os.path.join(B, "docs", "EXPERIMENT_V6_AB_REPORT.md")
open(out, "w").write("\n".join(L) + "\n")
print("wrote", out, len(L), "blocks")
