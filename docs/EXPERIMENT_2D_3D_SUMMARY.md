# 2-D and 3-D failure-domain experiments — synthesis

This document is organised by scientific finding, not by experiment version. It combines the 1-D/2-D rounds (V2-C, V3-A/B/C/D, V4-A/B/C) and the 3-D exploratory (V5) and refinement (V5-C) rounds under the frozen V1.2 scheme D protocol (`b130736`; CARLA 0.9.16, Town05_Opt, 20 Hz, 25 s timeout, `T_approach = 3 s`, unchanged controller, weights, map and tolerances; LEAD and VAD closed loop).

## 1. Data at a glance

| quantity | value |
|---|---|
| total runs in merged database | 4412 |
| valid runs | 4374 |
| base-grid 3-D cells tested (0.5 grid) | 336 (LEAD 168, VAD 168) |
| base-grid high cells (Wilson lower ≥ 20 %) | LEAD 32, VAD 38 |
| off-base refined cells tested (V5-C and earlier refinement) | 305 |
| off-base high cells | 89 |
| all high cells (base + off-base) | 159 |
| V5-C new runs (valid) | 1142 (1142) |
Valid runs by source: c1 7, c2 500, c3a 145, c3b 125, c3c 15, c4a 90, c4b 105, c4c 30, c5 125, e3a 100, e3b 60, e3c 60, e3d 40, v2c 889, v3a 250, v3b 60, v3c 350, v4a 180, v4b 200, v4badd 100, v4c 150, v5 793.

Designs: 1-D sweeps (v_e at Δt=−1, v_p=1.5; Δt at v_e=7.5, v_p=1.5; v_p at v_e=7.5, Δt=0); 2-D planes (v_e×Δt at v_p=1.5; v_p×Δt at v_e=7.5; v_e×v_p at Δt=0; VAD v_e×v_p at Δt=+1); 3-D base grid (6 v_e × 5 v_p × 6 Δt, 5 runs per feasible cell, 24 protocol-infeasible cells at v_p=1, Δt=−1/−0.5); V5-C refinements: global offset grid (C2), VAD phase Δt refinement/extension (C3), LEAD local grid and connection top-ups/midpoints (C4), model comparison top-ups (C5).

Feasibility: the pedestrian release cannot precede handover, `Δt ≥ −OFF0(v_p)` (OFF0 = 0.4/0.85/1.15/1.4/1.55/1.65/1.75/1.85/1.9 s for v_p = 1…3 in 0.25 steps). Infeasible cells are excluded from every denominator and marked in the maps.

## 2. Finding 1 — the failure domain is the intersection of a physical window and the model's motion

* **Physics.** The kinematic reference (lane window `[OFF0(v_p)+Δt+2.675/v_p, OFF0(v_p)+Δt+5.325/v_p]`; ego window `[(3v_e−2.8)/v_go, (3v_e+2.8)/v_go]`) reproduces the 2-D measured cells at `v_p=1.5` with r = 0.441, MAE = 0.323 (189 cells) using the models' own go speeds (LEAD 7.3, VAD 5.3 m/s). Mean braking at 0.5 s reaction leaves a positive stop margin (+8…+11 m) everywhere: the environment is not impossible; failures come from motion choice.
* **Behaviour (2-D).** LEAD: the high set follows the go/yield transition (7.0 m/s ridge; P(go) 0.03→0.95 at Δt=−0.25); 17 of the V3-D LEAD collisions occur after a full stop (11 restart, 6 end). VAD: the late band is a stable go mode; all 157 V3-D VAD collisions are go-mode.
* **Behaviour (3-D).** VAD P(go) = 1 in all base cells; its collision map is physical. At v_e=7.5, Δt=+0.5 the VAD goes from 20/20 at v_p=1 to 0/20 at v_p=3; at Δt=+1.5 from 0/25 (v_p=1.5) to 9/20 (v_p=3); at Δt=+1 the slab is 30/30. LEAD at Δt=0 rises from 4/20 (v_p=1) to 20/20 (v_p=3) with contact=1 in all five cells — a pure behaviour (urgency) effect; Δt≥+1 is empty for LEAD.
* **Speed profile, not stop state.** In the VAD late band collision runs pass the crossing at 7.2–8.4 m/s while safe VAD runs pass at a median 3.1 m/s; the safe VAD at (8,3,0) brakes to ≤3.7 m/s. The stop/no-stop label does not separate these runs; a braking/speed feature is needed.

## 3. Finding 2 — model specificity is stable in 3-D

* 2-D: the high sets of LEAD and VAD have Jaccard 0 on all three 2-D planes (V3-D and V4-A/B).
* 3-D base grid: on the 168 common base cells the confirmed high sets (Wilson lower ≥ 20 %) remain disjoint: Jaccard 0.000 at 20 % and 0.000 at 50 %.

```
# V5-C base-grid model overlap (common tested base cells)

common tested cells: 168
tau=0.2 both=0 lead_only=32 vad_only=38 jaccard=0.000
  clear one-high-one-low (other hi < tau): 3
tau=0.5 both=0 lead_only=16 vad_only=25 jaccard=0.000
  clear one-high-one-low (other hi < tau): 16
D mean -0.030 median 0.000 lead>+0.2 40 vad<-0.2 42
base cells with Wilson-confirmed one-sided high at tau=0.2: 6
```

V5-C5 re-measured 8 selected configs (4 clear one-sided differences, 4 boundary/path cells), topping both models to 20 runs:

| v_e | v_p | Δt | LEAD k/n | LEAD class | VAD k/n | VAD class |
|---|---|---|---|---|---|---|
| 6.000 | 1.500 | -1.000 | 20/20 | high | 0/20 | low |
| 6.000 | 2.500 | -0.500 | 20/20 | high | 0/20 | low |
| 7.000 | 1.500 | +1.000 | 0/20 | low | 9/20 | high |
| 7.500 | 1.500 | -1.000 | 12/25 | high | 0/20 | low |
| 7.500 | 1.500 | +0.000 | 7/20 | uncertain | 0/20 | low |
| 7.500 | 1.500 | +0.500 | 0/20 | low | 3/20 | uncertain |
| 7.500 | 3.000 | +1.000 | 0/20 | low | 20/20 | high |
| 8.000 | 1.500 | +1.500 | 0/20 | low | 15/20 | high |

The spatial segregation is therefore not an artefact of one 2-D slice, 5-run cells or the base-grid resolution: it persists in 3-D and under top-ups.

## 4. Finding 3 — in 3-D the VAD domain is one connected sheet with a regular phase surface; the LEAD domain remains split

Base-grid connectivity (confirmed high = Wilson lower ≥ τ; potential = upper ≥ τ; neighbourhoods 6/18/26 reported separately):

```
# V5-C base-grid connectivity (0.5 m/s, 0.5 s; base cells only)

Confirmed high: Wilson lower >= tau; potential: upper >= tau.
A=(6.0,1.5,-1.0), B=(7.5,1.5,-1.0).

lead tau=0.2 rule=6 confirmed nodes= 32 comps= 3 sizes=27,4,1 A=in(27) B=in(1) AB=diff
lead tau=0.2 rule=6 potential nodes=157 comps= 2 sizes=156,1 A=in(156) B=in(1) AB=diff
lead tau=0.2 rule=18 confirmed nodes= 32 comps= 1 sizes=32 A=in(32) B=in(32) AB=same
lead tau=0.2 rule=18 potential nodes=157 comps= 1 sizes=157 A=in(157) B=in(157) AB=same
lead tau=0.2 rule=26 confirmed nodes= 32 comps= 1 sizes=32 A=in(32) B=in(32) AB=same
lead tau=0.2 rule=26 potential nodes=157 comps= 1 sizes=157 A=in(157) B=in(157) AB=same
lead tau=0.5 rule=6 confirmed nodes= 16 comps= 2 sizes=14,2 A=in(14) B=out(0) AB=-
lead tau=0.5 rule=6 potential nodes= 53 comps= 8 sizes=42,4,2,1,1,1,1,1 A=in(42) B=in(1) AB=diff
lead tau=0.5 rule=18 confirmed nodes= 16 comps= 1 sizes=16 A=in(16) B=out(0) AB=-
lead tau=0.5 rule=18 potential nodes= 53 comps= 2 sizes=52,1 A=in(52) B=in(1) AB=diff
lead tau=0.5 rule=26 confirmed nodes= 16 comps= 1 sizes=16 A=in(16) B=out(0) AB=-
lead tau=0.5 rule=26 potential nodes= 53 comps= 1 sizes=53 A=in(53) B=in(53) AB=same
lead tau=0.8 rule=6 confirmed nodes=  3 comps= 3 sizes=1,1,1 A=in(1) B=out(0) AB=-
lead tau=0.8 rule=6 potential nodes= 28 comps= 3 sizes=26,1,1 A=in(26) B=out(0) AB=-
lead tau=0.8 rule=18 confirmed nodes=  3 comps= 3 sizes=1,1,1 A=in(1) B=out(0) AB=-
lead tau=0.8 rule=18 potential nodes= 28 comps= 2 sizes=27,1 A=in(27) B=out(0) AB=-
lead tau=0.8 rule=26 confirmed nodes=  3 comps= 3 sizes=1,1,1 A=in(1) B=out(0) AB=-
lead tau=0.8 rule=26 potential nodes= 28 comps= 2 sizes=27,1 A=in(27) B=out(0) AB=-

vad tau=0.2 rule=6 confirmed nodes= 38 comps= 1 sizes=38 A=out(0) B=out(0) AB=-
vad tau=0.2 rule=6 potential nodes=157 comps= 1 sizes=157 A=out(0) B=out(0) AB=-
vad tau=0.2 rule=18 confirmed nodes= 38 comps= 1 sizes=38 A=out(0) B=out(0) AB=-
vad tau=0.2 rule=18 potential nodes=157 comps= 1 sizes=157 A=out(0) B=out(0) AB=-
vad tau=0.2 rule=26 confirmed nodes= 38 comps= 1 sizes=38 A=out(0) B=out(0) AB=-
vad tau=0.2 rule=26 potential nodes=157 comps= 1 sizes=157 A=out(0) B=out(0) AB=-
vad tau=0.5 rule=6 confirmed nodes= 25 comps= 2 sizes=23,2 A=out(0) B=out(0) AB=-
vad tau=0.5 rule=6 potential nodes= 52 comps= 1 sizes=52 A=out(0) B=out(0) AB=-
vad tau=0.5 rule=18 confirmed nodes= 25 comps= 1 sizes=25 A=out(0) B=out(0) AB=-
vad tau=0.5 rule=18 potential nodes= 52 comps= 1 sizes=52 A=out(0) B=out(0) AB=-
vad tau=0.5 rule=26 confirmed nodes= 25 comps= 1 sizes=25 A=out(0) B=out(0) AB=-
vad tau=0.5 rule=26 potential nodes= 52 comps= 1 sizes=52 A=out(0) B=out(0) AB=-
vad tau=0.8 rule=6 confirmed nodes=  2 comps= 2 sizes=1,1 A=out(0) B=out(0) AB=-
vad tau=0.8 rule=6 potential nodes= 34 comps= 1 sizes=34 A=out(0) B=out(0) AB=-
vad tau=0.8 rule=18 confirmed nodes=  2 comps= 2 sizes=1,1 A=out(0) B=out(0) AB=-
vad tau=0.8 rule=18 potential nodes= 34 comps= 1 sizes=34 A=out(0) B=out(0) AB=-
vad tau=0.8 rule=26 confirmed nodes=  2 comps= 2 sizes=1,1 A=out(0) B=out(0) AB=-
vad tau=0.8 rule=26 potential nodes= 34 comps= 1 sizes=34 A=out(0) B=out(0) AB=-
```

* **VAD.** At τ=20 % the 38 confirmed high cells form a single component for 6, 18 and 26 neighbourhoods; at τ=50 % they form one component for 18/26 (2 for 6-neighbourhood). The 2-D late band is one 3-D sheet.
* **LEAD.** At τ=20 % after the V5-C4-B/C top-ups, the base-grid confirmed set has 6-neighbour component sizes: 27,4,1; 18-neighbour: 32; 26-neighbour: 32. A=(6,1.5,−1) and B=(7.5,1.5,−1): in the same confirmed component for 6 / 18 / 26 neighbourhoods? no / yes / yes. The new confirmed cells (7.0,1.5,−0.5) 21/60 and (7.0,2.0,−0.5) 16/20 act as the bridge (diagonal at 18/26), and the three C4-C midpoints on the LEAD path are all high (3/5, 4/5, 5/5); the bridge is still absent under face-only (6) adjacency.
* **VAD danger phase.** `c3_danger.csv` and `fig4a–d`: the refined 0.25 s grid and the extension to +2.25/+2.5 s show a ridge ordered by v_e: Δt* ≈ +0.25–0.75 at v_e 5.5–6 → +0.5–1.0 at 6.5–7.0 → +0.75–1.0 at 7.5 → +1.25–2.0 at 8, with a secondary v_p shift. 22 of 22 (v_e, v_p) pairs have a Wilson-confirmed peak, 18 argmax values move relative to the 0.5 s base grid, and 0 peaks sit on a scan boundary. At v_e=8 the ridge peaks at +1.75–2.0 and falls by +2.25/+2.5. Tied argmax values are kept; empirical-rate and Wilson-high windows are reported separately; widths are discrete-grid estimates.
* **LEAD local peak B.** The C4-A local grid (0.125/0.25/0.125) and C4-B top-ups:

```
C4A lead rule=6 high_nodes=2 comps=2 sizes=1,1
C4A lead rule=18 high_nodes=2 comps=1 sizes=2
C4A lead rule=26 high_nodes=2 comps=1 sizes=2
```

| v_e | v_p | Δt | n | k | rate | Wilson lo | hi | class |
|---|---|---|---|---|---|---|---|---|
| 7.0 | 1.5 | -0.5 | 60 | 21 | 0.350 | 0.2417 | 0.4764 | high |
| 7.0 | 2.0 | -0.5 | 20 | 16 | 0.800 | 0.584 | 0.9193 | high |
| 8.0 | 1.5 | -0.5 | 20 | 2 | 0.100 | 0.0279 | 0.301 | uncertain |
| 7.5 | 1.5 | -0.5 | 20 | 0 | 0.000 | 0.0 | 0.1611 | low |
| 7.5 | 2.0 | -1.0 | 20 | 0 | 0.000 | 0.0 | 0.1611 | low |
| 7.5 | 2.0 | -0.5 | 20 | 0 | 0.000 | 0.0 | 0.1611 | low |

Connection midpoints (C4-C):

| model | v_e | v_p | Δt | n | k | rate | class |
|---|---|---|---|---|---|---|---|
| vad | 6.0 | 1.25 | 0.5 | 5 | 5 | 1.000 | high |
| vad | 6.5 | 1.75 | 1.0 | 5 | 4 | 0.800 | high |
| vad | 7.5 | 2.25 | 1.0 | 5 | 5 | 1.000 | high |
| lead | 6.0 | 2.25 | -1.0 | 5 | 5 | 1.000 | high |
| lead | 7.0 | 2.75 | -0.5 | 5 | 3 | 0.600 | high |
| lead | 7.75 | 3.0 | 0.0 | 5 | 4 | 0.800 | high |

## 5. Finding 4 — the failure-domain picture depends on dimensionality, resolution and threshold

Coverage of the 3-D high cells at τ=20 %:

| design | n_ref | covered | R | reference |
|---|---|---|---|---|
| 1-D lines | 70 | 6 | 0.086 | base_coarse |
| all 2-D planes | 70 | 39 | 0.557 | base_coarse |
| 3-D coarse (V5) | 70 | 70 | 1.000 | base_coarse |
| 3-D refined (V5-C) | 70 | 70 | 1.000 | base_coarse |
| 1-D lines | 159 | 6 | 0.038 | all_refined |
| all 2-D planes | 159 | 79 | 0.497 | all_refined |
| 3-D coarse (V5) | 159 | 70 | 0.440 | all_refined |
| 3-D refined (V5-C) | 159 | 159 | 1.000 | all_refined |

Refinement yields (descriptive; budgets differ):

| set | valid_runs | cells | high_cells | high_per_cell | high_per_100_runs |
|---|---|---|---|---|---|
| c1 | 7 | 3 | 0 | 0.000 | 0.0 |
| c2 | 500 | 100 | 21 | 0.210 | 4.2 |
| c3a | 145 | 29 | 22 | 0.759 | 15.2 |
| c3b | 125 | 25 | 9 | 0.360 | 7.2 |
| c3c | 15 | 3 | 0 | 0.000 | 0.0 |
| c4a | 90 | 18 | 0 | 0.000 | 0.0 |
| c4b | 105 | 6 | 2 | 0.333 | 1.9 |
| c4c | 30 | 6 | 6 | 1.000 | 20.0 |
| c5 | 125 | 9 | 3 | 0.333 | 2.4 |

* Coverage of the 3-D base-grid high set (70 cells): 1-D sweeps 6/70 (0.086), all 2-D planes 39/70 (0.557). Coverage of the refined high set (159 cells at any resolution): 1-D 6/159 (0.038), 2-D 79/159 (0.497), 3-D coarse 70/159 (0.440), refined 3-D 100 %. The third dimension and the 0.25/0.5-offset refinement each add high cells that neither 1-D nor the 2-D planes covered.

* The V5-C2 offset grid (50 configs × 2 models = 100 new cells) yielded 21 high cells (21 % of new cells): 0 isolated highs and 0 holes were found; every high cell is an extension of an existing high corner. The 0.5 grid did not hide isolated high islands on the sampled offset lattice, but it under-represents the boundary and interior extent of the existing regions. Full classification: `c2_cells.csv`, `figS1_c2_offset_map.png`.
* V5-C3 shows how the 2-D picture changes when Δt is refined: argmax positions, ties, window widths and boundary truncation are recorded per (v_e, v_p) in `c3_danger.csv`.
* Threshold dependence: at 50 % the 2-D design covers a smaller fraction of the 3-D high set than at 20 % (see `resolution_coverage.csv`, reference `base_coarse`).

## 6. Implications for testing (descriptive)

* Low-dimensional sweeps systematically miss multi-variable dangerous combinations: the 1-D sweeps cover 6/70 (0.086) of the base-grid high set and 6/159 (0.038) of the refined high set (2-D planes: 39/70 (0.557) / 79/159 (0.497)).
* 5-run cells are fragile: Wilson lower ≥ 20 % needs 3/5, 0/5 has upper 43 %. Confirmations must use independent seeds (E3-C, V4-C, C5).
* A collision-rate threshold on the empirical rate and a Wilson statistical threshold are different criteria; both are reported (§1.2 of the V5-C report).
* Model-specificity claims survive dimension and resolution changes, but the *absolute* rate maps are threshold- and resolution-dependent.

## 7. Open questions for a mechanism study (not started)

* Why does the VAD keep its speed in the late band (collisions at 7–8 m/s) but brake in the safe cells? A braking/speed-profile model is the missing variable for VAD prediction.
* What makes the LEAD stop/go decision shift with v_p at Δt=0 (P(go) 0.2→1.0)? Perception of pedestrian urgency rather than the geometric contact (constant across v_p).
* B connects to the main LEAD component at τ=20 % under 18/26 adjacency through the newly confirmed (7.0,1.5,−0.5)/(7.0,2.0,−0.5) cells, but not under face-only (6) adjacency; a 0.0625/0.125 grid on the B–(7.0,1.5,−0.5) edge and a 50 % confirmation are the next test.
* Does a fourth physical variable (e.g. occluder geometry or T_approach) reduce the model specificity? Not tested.
* ML risk prediction, adaptive search and dual-model behaviour reconstruction remain outside this round, per the plan.

## 8. Data and code map

* `ghost_pedestrian_v2/`, `v3c/`, `v3d/`, `v4ab/`, `v5_3d/`, `v5c/`: raw-derived result tables per round.
* Merged 3-D database: `ghost_pedestrian_v5c/results/all_runs.csv` (4412 runs) and `all_cells.csv`; V5 base: `ghost_pedestrian_v5_3d/results/all_3d_runs.csv`.
* V5-C report: `docs/EXPERIMENT_V5C_REPORT.md`; V5 report: `docs/EXPERIMENT_V5_3D_REPORT.md`; V3-D and V4 reports alongside.

