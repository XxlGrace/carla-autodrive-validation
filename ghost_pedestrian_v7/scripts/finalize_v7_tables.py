#!/usr/bin/env python3
"""Generate V7 conclusion table, adaptive follow-up log, summary JSON and final file checks."""
import csv, json, math, os, collections, sys, hashlib
HERE = os.path.dirname(os.path.abspath(__file__))
REPO = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
V7 = REPO + "/ghost_pedestrian_v7"
RES = V7 + "/results"

def read_csv(p):
    with open(p, newline="") as fh: return list(csv.DictReader(fh))

def write_csv(p, rows):
    if not rows: return
    with open(p, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()), extrasaction="ignore")
        w.writeheader(); w.writerows(rows)

def wilson(k, n, z=1.96):
    p = k/n; d = 1+z*z/n; c = (p+z*z/(2*n))/d
    h = z*math.sqrt(p*(1-p)/n + z*z/(4*n*n))/d
    return max(0.0, c-h), min(1.0, c+h)

def label(k, n):
    lo, hi = wilson(k, n)
    return ("H" if lo >= 0.2 else ("L" if hi < 0.2 else "U")), lo, hi

ledger = read_csv(RES + "/run_ledger_v7.csv")
valid = [r for r in ledger if r["count_valid"] == "1"]
invalid = [r for r in ledger if r["count_valid"] != "1"]
tasks = {r["task"]: r for r in read_csv(RES + "/tasks_v7.csv")}
formal = read_csv(RES + "/formal_tests_v7.csv")
struct = read_csv(RES + "/structure_v7.csv")
path = read_csv(RES + "/path_analysis_v7.csv")
flips = read_csv(RES + "/flips_v7.csv")
diff = json.load(open(RES + "/model_diff_v7_summary.json"))
sens = read_csv(RES + "/ttc_sensitivity_v7.csv")
psens = [r for r in sens if int(r["n_runs_circle_rect_differ"] or 0) > 0]

# --- C_BR_LEAD_01 adaptive follow-up trajectory ---
br = [r for r in valid if r["task"] == "C_BR_LEAD_01"]
def step_stats(rows):
    n = len(rows); k = sum(int(r["failure_circle"]) for r in rows)
    if n == 0: return 0, 0, "", "", "", ""
    lab, lo, hi = label(k, n)
    return k, n, lab, "%.4f" % (k/n), "%.4f" % lo, "%.4f" % hi
first20 = [r for r in br if int(r["seed"]) < 170000]
at40 = [r for r in br if int(r["seed"]) < 172000]
at60 = br
k20, n20, lab20, p20, lo20, hi20 = step_stats(first20)
k40, n40, lab40, p40, lo40, hi40 = step_stats(at40)
k60, n60, lab60, p60, lo60, hi60 = step_stats(at60)

fu_rows = [
    {"model": "lead", "task": "C_BR_LEAD_01", "v": "5.50000", "vp": "2.00000", "dt": "+0.00000",
     "role": "key U bridge between historical isolated H (5.5,2,+0.5) and main H (5.5,2,-0.5)",
     "initial_k_n": "%d/%d" % (k20, n20), "initial_label": lab20, "initial_wilson": "[%s,%s]" % (lo20, hi20),
     "action_after_20": "topup to 40 with 20 fresh repeats (seeds 170000-170019)",
     "at40_k_n": "%d/%d" % (k40, n40), "at40_label": lab40, "at40_wilson": "[%s,%s]" % (lo40, hi40),
     "action_after_40": "still U and decisive for isolated-component connectivity -> topup to 60 (seeds 172000-172019)",
     "at60_k_n": "%d/%d" % (k60, n60), "at60_label": lab60, "at60_wilson": "[%s,%s]" % (lo60, hi60),
     "final_decision": "stop_keep_U_at_60",
     "rationale": "20% Wilson interval still straddles 0.20 at n=60; conservative H graph remains 2 components; possible graph route uses this single U; report as undecided bottleneck, no further repeats beyond pre-agreed 60."},
    {"model": "lead", "task": "C_BR_LEAD_03", "v": "6.00000", "vp": "1.50000", "dt": "-0.50000",
     "role": "U with 3 H neighbours, all inside the same main H component",
     "initial_k_n": "1/20", "initial_label": "U", "initial_wilson": "[0.009,0.237]",
     "action_after_20": "no top-up", "at40_k_n": "", "at40_label": "", "at40_wilson": "",
     "action_after_40": "", "at60_k_n": "", "at60_label": "", "at60_wilson": "",
     "final_decision": "stop_keep_U", "rationale": "Does not touch >=2 H components; classifying it cannot change H-component connectivity."},
    {"model": "vad", "task": "C_BR_VAD_03", "v": "5.50000", "vp": "1.50000", "dt": "+1.00000",
     "role": "U with 3 H neighbours inside the single VAD H component",
     "initial_k_n": "5/20", "initial_label": "U", "initial_wilson": "[0.112,0.469]",
     "action_after_20": "no top-up", "at40_k_n": "", "at40_label": "", "at40_wilson": "",
     "action_after_40": "", "at60_k_n": "", "at60_label": "", "at60_wilson": "",
     "final_decision": "stop_keep_U", "rationale": "VAD H graph is already one component and has an in-plane and off-plane H route between the two H neighbours; this U is not a required bridge."},
    {"model": "lead", "task": "C_BND_LEAD_01", "v": "7.75000", "vp": "1.50000", "dt": "-1.00000",
     "role": "H-L boundary midpoint", "initial_k_n": "0/20", "initial_label": "L", "initial_wilson": "[0,0.161]",
     "action_after_20": "stop route on L", "at40_k_n": "", "at40_label": "", "at40_wilson": "",
     "action_after_40": "", "at60_k_n": "", "at60_label": "", "at60_wilson": "",
     "final_decision": "stop_route_keep_L", "rationale": "Direct speed-line route contains L; boundary located between 7.53125/7.5625 (B2) and 7.75; no detour needed for the model-diff/boundary conclusion."},
    {"model": "lead", "task": "C_BND_LEAD_03", "v": "7.50000", "vp": "3.00000", "dt": "+0.75000",
     "role": "corner boundary U", "initial_k_n": "2/20", "initial_label": "U", "initial_wilson": "[0.028,0.302]",
     "action_after_20": "no top-up", "at40_k_n": "", "at40_label": "", "at40_wilson": "",
     "action_after_40": "", "at60_k_n": "", "at60_label": "", "at60_wilson": "",
     "final_decision": "stop_keep_U", "rationale": "Corner band boundary, not on a route or main speed/time profile; leave U and report missing boundary point."},
    {"model": "vad", "task": "C_BND_VAD_01", "v": "6.00000", "vp": "2.50000", "dt": "-0.25000",
     "role": "H-L boundary midpoint", "initial_k_n": "2/20", "initial_label": "U", "initial_wilson": "[0.028,0.302]",
     "action_after_20": "no top-up", "at40_k_n": "", "at40_label": "", "at40_wilson": "",
     "action_after_40": "", "at60_k_n": "", "at60_label": "", "at60_wilson": "",
     "final_decision": "stop_keep_U", "rationale": "Boundary midpoint at (v=6,vp=2.5); does not decide main VAD time-band/non-monotonic conclusion (tested at v=7.5); leave U."},
    {"model": "vad", "task": "C_BND_VAD_04", "v": "5.75000", "vp": "2.00000", "dt": "+0.00000",
     "role": "boundary midpoint", "initial_k_n": "4/20", "initial_label": "U", "initial_wilson": "[0.081,0.416]",
     "action_after_20": "no top-up", "at40_k_n": "", "at40_label": "", "at40_wilson": "",
     "action_after_40": "", "at60_k_n": "", "at60_label": "", "at60_wilson": "",
     "final_decision": "stop_keep_U", "rationale": "Boundary midpoint, not route/valley-decisive; leave U."},
]
write_csv(RES + "/adaptive_followup_log_v7.csv", fu_rows)
# overwrite stale followup_decisions_v7.csv with concise decision summary
fd=[{k:r[k] for k in ("model","task","v","vp","dt","initial_k_n","initial_label","final_decision")} for r in fu_rows]
write_csv(RES + "/followup_decisions_v7.csv", fd)

# --- conclusion table ---
def get(tid): return tasks.get(tid, {})
def kn(tid):
    r=get(tid); return "%s/%s" % (r.get("k_failure","?"), r.get("n_valid","?"))
def lab(tid): return get(tid).get("label","?")
def pstr(tid): return get(tid).get("p_failure","?")
t1=formal[0]; t2=formal[1]; t3=formal[2]
struct_d = {(r["graph"], r["model"]): r for r in struct}
s_lead=struct_d[("V7_unified","lead")]; s_vad=struct_d[("V7_unified","vad")]
s_nlead=struct_d[("V7_unified_plus_night","lead")]; s_nvad=struct_d[("V7_unified_plus_night","vad")]
s_blead=struct_d[("V6B_base","lead")]; s_bvad=struct_d[("V6B_base","vad")]
n_runs=len(ledger); n_valid=len(valid); n_invalid=len(invalid)
hi_flips=[f for f in flips if f["layer_a"]!="V6B_base" or f["layer_b"]!="V6night"]
rows=[
 {"id":"P1","property":"V6-B 历史基础三维失效域（分层保留）","model":"LEAD / VAD",
  "parameter_range":"v_e 5.5–8, v_p 1–3, Δt −1–+1.5; 168 feasible cells/model",
  "grade":"confirmed (historical layered snapshot)",
  "evidence":"LEAD H/L/U=66/7/95, H components 65+1 (isolated (5.5,2,+0.5)); VAD 79/4/85, 1 component. Direct H-L/H-U axial edges: LEAD 6/48, VAD 3/84. Aux 18/26-neighbour H components: LEAD 3/2, VAD 2/1.",
  "counterexample":"Historical labels use older non-unified geometry/counts; V6-Night independent overlay flips 6 base cells; V7 flips 5 additional base-U cells (2 LEAD→H, 1 VAD→L, 2 VAD→H).",
  "sensitive_to":"Yes: base per-cell n=5–30, geometry/count differences; kept as separate layer, not merged into V7 denominators.",
  "missing":"Re-running all 168 base cells under unified 5-decimal geometry at n=20 (not part of V7 first batch).",
  "figures":"Fig.1–3; structure_v7.csv (V6B_base)"},
 {"id":"P2","property":"LEAD 速度局部突变（B2 正式检验）","model":"LEAD",
  "parameter_range":"v_p=1.5, Δt=−1.0; v_e=7.53125 vs 7.56250 (difference 0.03125 m/s)",
  "grade":"confirmed",
  "evidence":"B2_LEAD_01 20/20 H vs B2_LEAD_02 0/20 L; one-sided Fisher raw p=%s, Holm p=%s; risk difference %s, 95%% CI [%s, %s]. Profile: 7.5 H 25/25 (history), 7.53125 H 20/20, 7.56250 L 0/20, 7.75 L 0/20, 8.0 L 0/19 (history)." % (t3["fisher_p_one_sided_raw"], t3["holm_adjusted_p"], t3["diff_p_a_minus_b"], t3["diff_ci95_lo"], t3["diff_ci95_hi"]),
  "counterexample":"None in V7; V6-Night 0/10 at 7.5625 had been U (repeat-count sensitive, now L at 20). Nearby B2_VAD_01 (same 7.53125) is U 4/20 and 7.5625 is L 0/20, so the sharp drop is model-specific.",
  "sensitive_to":"Yes to 5-decimal speed resolution and threshold; circle vs rectangle TTC labels identical at both B2 points; n=20 resolved night U→L. A single step is not called non-monotonic.",
  "missing":"Finer speed resolution below 0.03125 m/s not tested; exact crossing between 7.53125 and 7.56250 untested.",
  "figures":"Fig.6 (LEAD profile + adjacent slices); formal_tests_v7.csv"},
 {"id":"P3","property":"VAD 时间窗口非单调三点（B1 正式检验）","model":"VAD",
  "parameter_range":"v_e=7.5, v_p=1.5; Δt=−0.75, −0.25, +1.75",
  "grade":"confirmed (for these three points and surrounding B3 refinement)",
  "evidence":"B1_VAD_01 0/20 L, B1_VAD_02 20/20 H, B1_VAD_03 0/20 L. T1 middle>left and T2 middle>right both one-sided Fisher raw p=%s, Holm p=%s; diff %s [%s,%s]. B3 fills: −0.625 H 11/20, −0.375 H 16/20, +1.625 L 0/20. High band spans about −0.625…+1.5 at fixed v=7.5,v_p=1.5; LOW at −0.75 and ≥+1.625." % (t1["fisher_p_one_sided_raw"], t1["holm_adjusted_p"], t1["diff_p_a_minus_b"], t1["diff_ci95_lo"], t1["diff_ci95_hi"]),
  "counterexample":"V6-Night n=10 points had −0.75 U 1/10 and +1.75 U 0/10; V7 n=20 resolves both to L. Left boundary between −0.75 and −0.625 is sharp; right boundary between +1.5 (history H 10/25, night U 2/10) and +1.625 L 0/20. At Δt=−1 (history) U 3/20, not L.",
  "sensitive_to":"Yes at window boundaries/20% threshold; supported by two orthogonal independent batches (B1 20 + B3 20). Rectangle TTC labels unchanged at all four boundary points.",
  "missing":"Boundary values between −0.75/−0.625 and between +1.5/+1.625; V6-B Δt=1.5, vp=2, v=7.5 night U 12/40 remains U.",
  "figures":"Fig.6 (VAD profile); Fig.5; formal_tests_v7.csv"},
 {"id":"P4","property":"LEAD 与 VAD 在相同 B1 时间点上的模型差异","model":"LEAD vs VAD",
  "parameter_range":"v_e=7.5, v_p=1.5; Δt=−0.75, −0.25, +1.75 (same coordinates, n=20 each)",
  "grade":"confirmed",
  "evidence":"LEAD: 19/20 H, 15/20 H, 0/20 L (B3 −0.625 19/20 H, −0.375 15/20 H, +1.625 0/20 L) — high plateau at left/middle, drop only at right. VAD: L–H–L non-monotonic. Same-point probability differences (LEAD−VAD): +0.95 at −0.75 (H vs L), −0.25 at −0.25 (H 0.75 vs H 1.00), 0.00 at +1.75 (L vs L).",
  "counterexample":"No contradictory replicate; base LEAD at Δt=+0.5/−0.75? has different shape (base LEAD at (7.5,1.5,0.5) L 0/20 vs VAD H 3/5 history); model-difference direction is slice-dependent.",
  "sensitive_to":"Per-cell n=20; boundary points B3 near threshold; TTC circle/rect labels unchanged for B1/B3 VAD and LEAD points.",
  "missing":"Full 2D/3D aligned re-measurement of both models at every base cell; cross-model claims limited to measured coordinates.",
  "figures":"Fig.6; Fig.8; tasks_v7.csv"},
 {"id":"P5","property":"VAD 高失效路径 B4 中点无低谷","model":"VAD (and LEAD contrast)",
  "parameter_range":"v_p=2, Δt=+0.5; v_e=6.25, 6.75, 7.25",
  "grade":"confirmed at three B4 midpoints",
  "evidence":"VAD 20/20 H at all three points (6.25, 6.75, 7.25), joining history H at 5.5–7.5 and history U at 8.0. LEAD at same three: 0/20 L (6.25), 1/20 U (6.75), 4/20 U (7.25), while history LEAD is H at 5.5 (3/5 isolated), 7.5, 8.0 — valley between 5.5 and 7.5, not between the 7.5/8.0 high points.",
  "counterexample":"LEAD U at 6.75 and 7.25 not resolved to L (small counts 1/20, 4/20); VAD history 8.0 U 2/5 not re-tested.",
  "sensitive_to":"LEAD U at 1/20 and 4/20 is sample-size/threshold sensitive; VAD H robust.",
  "missing":"LEAD 6.75/7.25 top-up if a precise valley width is needed; VAD 8.0 boundary point.",
  "figures":"Fig.5 (Δt=+0.5 slices); tasks_v7.csv"},
 {"id":"P6","property":"LEAD 历史孤立 H 点 (5.5,2,+0.5) 及连通桥","model":"LEAD",
  "parameter_range":"(5.5,2,+0.5) history 3/5 H, V6-Night 6/40 U; bridge (5.5,2,0) V7 1/20→5/40→7/60 U",
  "grade":"not-reproduced as stable high island; connectivity undecided (U)",
  "evidence":"Unified map keeps historical base label H at isolated point, so conservative H graph has 2 components 75+1; V6-Night overlay sets it U (comp 1 of 75). Bridge C_BR_LEAD_01 at (5.5,2,0) stayed U at 20 (1/20), 40 (5/40), 60 (7/60, p=%.3f, Wilson [%s,%s]); possible graph connects S–U–T only through this U; no conservative H route and no H-only off-plane route." % (k60/n60, lo60, hi60),
  "counterexample":"V6-Night 6/40=15% at the isolated point (U, not H); at 60 the bridge remains U; adding the night overlay removes the isolated H component (conservative comps 1).",
  "sensitive_to":"Strongly sensitive to historical n=5 and repeat count: 3/5 looked H, 6/40 became U; 20% threshold keeps both points U at n=40/60.",
  "missing":"A larger fresh sample at the isolated point itself and/or bridge >60 (not in first-batch plan; stopped at 60 per follow-up rule) to resolve whether an isolated H exists or connects.",
  "figures":"Fig.4, Fig.5, Fig.7; path_analysis_v7.csv; adaptive_followup_log_v7.csv"},
 {"id":"P7","property":"VAD 单一 H 连通主区域及瓶颈 U","model":"VAD",
  "parameter_range":"Unified exploration map (base+V7, n=20 per V7 point; bridge n=40 where noted)",
  "grade":"confirmed on unified map; boundary/peninsula caveat",
  "evidence":"VAD unified H=88 cells, 1 H component, possible graph 1 component, 1 H articulation/1 H bridge; C_BR_VAD_01 (7,1,1) U→H 17/20, C_BR_VAD_02 (7.5,2,1.5) U→H 15/20, C_BR_VAD_04 (5.5,2,0) U→L 0/20; C_BR_VAD_03 (5.5,1.5,1) stays U 5/20 but both endpoints have in-plane and off-plane H paths, so it is not a required bottleneck. With V6-Night labels applied at non-V7 cells the H graph splits 85+1 (night U at (7.5,1.5,−0.5) isolates B3 −0.625 H); so the single component depends on the layered base label at −0.5.",
  "counterexample":"V6-Night flips 3 base H→U; plus-night sensitivity 2 components 85+1; B3 −0.625 H 11/20 and −0.375 H 16/20 are only moderately above 20%.",
  "sensitive_to":"Yes near H-U transition around p≈0.20–0.25; V6-B base per-cell n=5–30; test at 20% threshold only.",
  "missing":"Re-test of (7.5,1.5,−0.5) at n=20 (night 3/10 U vs base 3/5 H) and of the night-created U boundaries; no 2D-blocked/3D-detour claim.",
  "figures":"Fig.4, Fig.5, Fig.7; structure_v7.csv; ttc_sensitivity_v7.csv"},
 {"id":"P8","property":"三维结构搜索 C 组：边界中点、桥点、截面外邻点、模型差异点","model":"LEAD / VAD",
  "parameter_range":"C_boundary 4/model, C_bridge 4/model, C_cross 2/model (1 LEAD alias reused B1), C_diff 2 coords both models; n=20 (C_BR_LEAD_01 n=60)",
  "grade":"confirmed for measured points; U/L candidates classified separately",
  "evidence":"Boundaries: LEAD C_BND_01 0/20 L, C_BND_04 19/20 H, C_BND_02 10/20 H, C_BND_03 2/20 U; VAD C_BND_02/03 0/20 L, C_BND_01 2/20 U, C_BND_04 4/20 U. Bridges: LEAD C_BR_02 13/20 H, C_BR_04 9/20 H, C_BR_03 1/20 U, C_BR_01 7/60 U; VAD C_BR_01 17/20 H, C_BR_02 15/20 H, C_BR_03 5/20 U, C_BR_04 0/20 L. Cross: LEAD (7.5,1.75,−1) 20/20 H and alias B1_LEAD_01 19/20 H (mutation high point extends across both orthogonal directions); VAD (7.25,1.5,−0.5) 10/20 H, (7,1.75,−0.5) 0/20 L (high band localised in v_p). Diff: (6,2.5,−0.5) LEAD 20/20 H vs VAD 0/20 L; (6.5,1.5,−1) LEAD 20/20 H vs VAD 0/20 L — both replicated from base.",
  "counterexample":"%d of %d task rows remain U at n=20/60 (%s); U cells are not assigned H or L." % (sum(1 for r in tasks.values() if r["label"]=="U"), len(tasks), ", ".join(sorted(k for k,r in tasks.items() if r["label"]=="U"))),
  "sensitive_to":"48 points n=20; 1 bridge n=60; 1 retry replaced invalid run; rect TTC no label change; U thresholds near 0.2.",
  "missing":"See adaptive_followup_log_v7.csv; untested U boundary points and corner (7.5,3,0.75); no 3×3×3 block triggered because no thin-band vs block ambiguity remained around the prespecified questions.",
  "figures":"Fig.4–8; structural_evidence_v7.csv; tasks_v7.csv"},
 {"id":"P9","property":"两模型相同区域/差异区域（对齐坐标）","model":"LEAD vs VAD",
  "parameter_range":"179 aligned coordinates (168 base + 11 shared V7 new coords, base labels updated by V7 where measured)",
  "grade":"confirmed for aligned snapshot; model differences strong",
  "evidence":"Pair counts H/H=16, H/L=4, L/H=6, H/U=53, U/H=65, L/L=4, L/U=1, U/L=1, U/U=29; both_H=16, union_H=144, Jaccard=%s; %d opposite H/L pairs. Replicated C_diff pairs (2 coords) exact 20/20 vs 0/20." % (("%.3f" % diff["jaccard"]), len(diff["opposite_HL_pairs"])),
  "counterexample":"Only 16/179 aligned coordinates are H in both models; many coordinates U in both (29); Jaccard low partly due to small n / U regions.",
  "sensitive_to":"Yes: n differs (base 5–30 vs V7 20); U/U and H/U categories can move with repeats; 20% threshold.",
  "missing":"Full 20-repeat aligned re-measurement of base grid; base-only U/U cells untested in V7.",
  "figures":"Fig.8; model_diff_v7.csv; model_diff_v7_summary.json"},
 {"id":"P10","property":"TTC 判据敏感性：圆形 TTC vs 矩形 SAT TTC","model":"LEAD / VAD",
  "parameter_range":"All 45 V7 unique coordinates (20 runs each; C_BR_LEAD_01 60 runs)",
  "grade":"confirmed (no H/L/U label changes in V7)",
  "evidence":"%d points have run-level circle/rect failure differences (%d runs in total); 0/45 point labels change; H graph components, H/L/U counts and possible components identical under rect TTC for both models. Circle-TTC 54 runs lie in 0.9–1.1 s near-threshold band." % (len(psens), sum(int(r["n_runs_circle_rect_differ"]) for r in psens)),
  "counterexample":"Run-level differences exist (e.g., VAD 7.53125: circle 4/20 U vs rect 1/20 U; LEAD B1 −0.25: circle 15/20 H vs rect 12/20 H); none crosses a label threshold at n=20.",
  "sensitive_to":"Yes in principle near TTC=1 s and near 20% label boundary; at V7 points labels stable. V6 P0 found historical offline-only sensitive tasks A2L_01/EFL_02 (H→U offline; reference unchanged), not re-run here.",
  "missing":"Rectangle-TTC recomputation for all historical V6-B cells (only V7 points and V6night audit covered).",
  "figures":"Fig.9; ttc_sensitivity_v7.csv"},
 {"id":"P11","property":"二维阻隔与三维绕行（连通性表述）","model":"LEAD / VAD",
  "parameter_range":"Unified 20% graphs, axial adjacency; V6-B base density vs sparse V7-inserted planes",
  "grade":"absence of qualified pair (no detour claim)",
  "evidence":"No pair of H endpoints in the base-density sampled domain has 2D possible graph blocked while 3D H graph open at 20%% (historical count 0; V7 confirms). LEAD: 2 conservative H components separated only by U bridge; VAD: 1 conservative H component; no in-plane-blocked/off-plane-H-open pair. One sparse-plane pair in VAD slice v_e=7.25 exists only because most plane cells are unmeasured, not because of L blockers.",
  "counterexample":"At 50% threshold history had 29/60 candidate pairs (threshold sensitivity only, not used); discrete paths do not prove continuous topology.",
  "sensitive_to":"Threshold, resolution and sampling; possible graph on base grid has all 168 feasible cells measured, but inserted V7 planes are sparse.",
  "missing":"Dense 2D plane measurement or continuous-space analysis if a 3D-detour claim is desired; no such claim made.",
  "figures":"Fig.7; path_analysis_v7.csv; structure_v7.csv"},
]
write_csv(RES + "/conclusion_table_v7.csv", rows)

# --- summary json ---
summary = {
 "experiment":"V7 failure-domain structure-first validation",
 "runs":{"ledger_rows":n_runs,"valid":n_valid,"invalid_retained":n_invalid,
         "first_batch_rows":900,"first_batch_valid":900,"retry_rows":1,"retry_reason":"C_BR_LEAD_03 r08 no_summary (preserved invalid attempt)",
         "followup_rows":40,"followup_task":"C_BR_LEAD_01 (20->40->60)",
         "tasks":len(tasks),"unique_coords":46,"seeds_main":"160000-160899","seed_retry":"165000","seeds_followup":"170000-170019, 172000-172019"},
 "formal_tests_v7": formal,
 "structure_v7": struct,
 "model_diff": diff,
 "key_adaptive":{"C_BR_LEAD_01":{"20":[k20,n20,lab20],"40":[k40,n40,lab40],"60":[k60,n60,lab60],"wilson_60":[lo60,hi60],"final":"U"}},
 "key_task_labels": {r["task"]: {"model":r["model"],"group":r["group"],"v":r["v"],"vp":r["vp"],"dt":r["dt"],
                                  "k":r["k_failure"],"n":r["n_valid"],"label":r["label"],"label_rect":r["label_rect"]} for r in read_csv(RES+"/tasks_v7.csv")},
 "scenario_sha_after":{"vad":open(RES+"/scenario_sha_after.txt").read().splitlines()[0].split()[0] if os.path.exists(RES+"/scenario_sha_after.txt") else ""},
}
json.dump(summary, open(RES + "/v7_summary.json", "w"), indent=1, ensure_ascii=False)
print("wrote conclusion_table_v7.csv rows", len(rows), "adaptive rows", len(fu_rows))
