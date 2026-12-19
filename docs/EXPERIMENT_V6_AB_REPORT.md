# V6-A/B — TTC failure criterion: method validation and 3-D failure-domain reconstruction

Protocol unchanged: V1.2 scheme D frozen at `b130736` (CARLA 0.9.16, Town05_Opt, 20 Hz, 25 s timeout, T_approach = 3 s, LEAD/VAD closed loop, controller/weights/map/tolerances unchanged). This round implements the teacher-approved failure definition: **failure = pedestrian collision OR (no collision AND min TTC < 1.0 s)**; near-miss = no collision and min TTC < 1.0 s. Only V6-A and V6-B are executed; V6-C (non-monotonicity re-sampling), V6-D (path densification), V6-E (randomness diagnostics) and V6-F (sensitivity analysis) are not started.

## Executive summary

* **V6-A — TTC implementation and validation.** The TTC is the continuous first-contact time between an oriented ego rectangle (measured CARLA bbox: half-length 2.4462 m, half-width 0.9184 m, centre offset x = −0.0063 m) and a pedestrian circle (measured walker bbox half-extents 0.1877 m -> enclosing circle radius 0.2654 m), under constant current velocity vectors and heading. The continuous solver uses exact face and corner equations; synthetic tests (11 analytic, 150 random, 80 constructed) all pass (`results/unit_tests.txt`). 40 new validation runs (8 configs × 5 seeds) with truth-state logging (ego/walker yaw, 2-D velocity vectors, bounding boxes, TTC) give: offline reconstruction vs truth-state reference failure agreement **40/40**, min-TTC absolute error mean **0.0108 s** (median 0.0000 s, max 0.0957 s), first TTC<1 s timing error mean 0.020 s (max 0.15 s), per-frame TTC MAE mean 0.0192 s, reconstructed ego-yaw MAE 1.35°.

* **V6-B — database rebuilt.** All 4412 formal runs are retained; the 4374 valid runs are re-scored (38 invalid kept with `ttc_quality=invalid`, outside denominators; no diagnostic/legacy runs added). New outcomes: **collision 1057 (24.2 %), near-miss 1229 (28.1 %), failure 2286 (52.3 %)** of 4374. LEAD: collision 19.8 %, near-miss 30.7 %, failure 50.5 %; VAD: 29.1 %, 25.2 %, 54.3 %. TTC quality is `ok` for all 4374 valid runs. All 641 cells (336 base + 305 refined) are recomputed with Wilson 95 % intervals for collision and failure.

* **Base 3-D grid expansion.** Confirmed high cells at 20 %: **70 -> 145** (LEAD 32 -> 66; VAD 38 -> 79). At 50 %: 41 -> 118; at 80 %: 5 -> 19. Base-cell class transitions: high→high 70, uncertain→high 67, low→high 8, low→low 11, low→uncertain 3, uncertain→uncertain 177: the failure domain only expands (no confirmed high cell is lost).

* **Old findings under the new criterion.** (i) LEAD local peak at (7.5,1.5,−1): the collision valley 6.5–7.375 is filled by near-miss (failure 0.90–1.00 from v_e 6.0 to 7.5) and the drop moves to 7.5625–7.75 (0); the *local* peak no longer stands above its left neighbours — the failure domain is a plateau ending in a step. (ii) VAD late band at v_e=7.5, v_p=1.5: the collision window +0.625…+1.25 expands to failure −0.5…+1.5 (the collision notch at +1.375/+1.5 is filled: 0.80/0.40, still a sharp drop to 0 at +1.75); the peak plateau stays at +0.625…+1.25. (iii) LEAD A–B: at 20 % confirmed failure has 66 base nodes in 2 components (65 + 1) for 6/18/26 neighbourhoods, with A and B in the same component (the previous face-only separation at 6-neigh disappears); VAD remains one component (79 nodes). (iv) LEAD/VAD confirmed-high overlap: Jaccard 0 at 20/50/80 % under collision; under failure (TTC<1 s) Jaccard 0.090 at 20 % (12 common high cells), 0.026 at 50 % (3), 0.000 at 80 % (0). Near-miss thus creates a shared high-failure region, while 8 cells remain Wilson-confirmed one-sided high at 20 %.

* **Geometry sensitivity.** Using the legacy P5 constants (ego 4.90×1.95 m, pedestrian r = 0.35 m) instead of the measured bboxes would give near-miss 1396 and failure 2453 (vs 1229 / 2286), base high-20 153 cells (LEAD 68, VAD 85) vs 145 (66, 79); collision labels are unchanged. All qualitative conclusions above are unchanged.


## 1. V6-A — TTC definition and validation

### 1.1 Definition

For frame time t (window [t_handover, end]), ego rectangle `B_e` and pedestrian circle `B_p`:

`TTC(t) = inf { s >= 0 : B_e(t,s) ∩ B_p(t,s) ≠ ∅ }`

with `p_e(t+s) = p_e(t) + v_e(t)s`, `p_p(t+s) = p_p(t) + v_p(t)s`, constant heading during prediction, recomputed every 20 Hz frame. The contact condition is solved exactly as ray intersection with the four offset faces and four corner circles of the rectangle inflated by the pedestrian radius, giving continuous TTC (no discrete future step). If no future contact, TTC = +∞. Operational threshold: TTC < 1.0 s (strict), collision counts as failure regardless.

Run-level fields added: `min_ttc_s`, `min_ttc_time_s`, `first_ttc_lt_1_s`, `duration_ttc_lt_1_s`, `collision`, `near_miss`, `failure`, `safety_margin_s` (min TTC − 1 s), `min_clearance_m`, `ttc_quality`, plus window bounds and heading-fallback counts.

### 1.2 Geometry audit from the 40 truth-state runs

| actor | measured bbox / value | model value |
|---|---|---|
| ego | half-length 2.4462, half-width 0.9184, half-height 0.7451, planar centre offset (-0.0063, 0.0000) | EGO_HL=2.4462, EGO_HW=0.9184 |
| pedestrian | planar bbox half-extents 0.1877 × 0.1877 m, half-height 0.9300 m; enclosing circle r = 0.2654 m | PED_R=0.2654 |

The legacy V5/V3-D P5 audit geometry constants were ego half-extents 2.45 × 0.975 m and pedestrian radius 0.35 m; the measured bboxes are used for the main V6-B database and the legacy constants are reported as a sensitivity check (`results/ttc_runs_legacy.csv`).

### 1.3 Offline reconstruction rules

* Ego heading: backward finite difference over the last ≤0.2 s (no look-ahead); when speed < 0.2 m/s or displacement < 0.02 m the last reliable heading is held; initial fallback is `yaw_at_handover_deg`, else road `crossing_yaw`.
* Ego velocity vector = saved `ego_speed` scalar × heading unit vector; velocities below 0.03 m/s are treated as zero.
* Pedestrian: before `released` the velocity is zero (actual static walker state); after release the heading is the backward displacement direction (fallback `walk_yaw`), speed from the saved `walker_speed` scalar.
* Window starts at `t_handover_s` and ends at the last trace sample (collision/trace end); all 4374 valid runs have non-empty traces.
* No future positions are used for heading or velocity.

### 1.4 Synthetic tests and 40-run validation

Synthetic tests (`scripts/test_ttc.py`, saved in `results/unit_tests.txt`) cover: pedestrian crossing into a stationary ego, rear-end, head-on, staggered pass, parallel same speed, grazing miss, tangent miss, already overlapping, rotated 90° ego, diagonal corner contact, plus 150 random and 80 constructed near-contact cases checked against dense-sampling bisection: **0 mismatches**.

Validation runs: 8 configs × 5 fresh seeds = 40 closed-loop runs (LEAD 20, VAD 20; seeds 5000–5039; configs: LEAD (6,1.5,−1), (7,1.5,−0.5), (7.5,1.5,−1), (7.375,1.5,−1); VAD (7.5,1.5,+0.5), (7.5,1.5,+1.0), (7.5,1.5,+1.25), (7.5,1.5,+1.5)). A temporary copy of the frozen scenario added truth-state logging (`trace_ext.jsonl`: true actor yaw, 2-D velocity vectors, bbox extents and offsets per tick) without changing dynamics; the original frozen scenario (sha256 `ce96114f…`) was restored in both code trees afterwards.

| metric | value |
|---|---|
| runs / valid | 40 / 40 |
| collision / near-miss / non-failure (both TTC sets) | 19 / 16 / 5 |
| failure agreement (offline vs truth-state) | 40 / 40 |
| |min TTC error| mean / median / max (s) | 0.0108 / 0.0000 / 0.0957 |
| first TTC<1 s timing error mean / max (s) | 0.020 / 0.15 |
| min-TTC time error max (s) | 0.20 |
| per-frame TTC MAE mean / max-run (s) | 0.0192 / 0.0702 |
| per-frame threshold class mismatches / ∞ mismatches | 54 / 81 |
| ego yaw MAE mean / worst-run / worst-frame (deg) | 1.35 / 9.35 / 19.32 |
| ego velocity vector error worst-run mean (m/s) | 0.259 |

Worst runs by min-TTC error (all keep the same failure label):

| run_id | model | config | ref min TTC | offline min TTC | abs err | ref failure | off failure | yaw MAE deg |
|---|---|---|---|---|---|---|---|---|
| v6a_lead_vp1p5_v7p5_dtm1_s5010_r0 | lead | (7.500, 1.50, -1.000) | 0.9474 | 0.8517 | 0.0957 | 1 | 1 | 1.750 |
| v6a_lead_vp1p5_v7_dtm0p5_s5009_r4 | lead | (7.000, 1.50, -0.500) | 0.9829 | 0.9267 | 0.0561 | 1 | 1 | 4.018 |
| v6a_lead_vp1p5_v7p375_dtm1_s5017_r2 | lead | (7.375, 1.50, -1.000) | 0.8540 | 0.8048 | 0.0492 | 1 | 1 | 5.581 |
| v6a_lead_vp1p5_v7p375_dtm1_s5016_r1 | lead | (7.375, 1.50, -1.000) | 0.8767 | 0.8286 | 0.0481 | 1 | 1 | 3.275 |
| v6a_lead_vp1p5_v7p375_dtm1_s5018_r3 | lead | (7.375, 1.50, -1.000) | 0.8714 | 0.8272 | 0.0442 | 1 | 1 | 2.973 |

Full per-run table: `results/v6a_per_run.csv`; figure: `results/figures/fig2a_validation.png`.

![TTC examples](../ghost_pedestrian_v6/results/figures/fig1_ttc_examples.png)

![validation](../ghost_pedestrian_v6/results/figures/fig2a_validation.png)

## 2. V6-B — rebuilt formal failure database

The 4412 formal runs (V2-C/V3/V3-D/V4/V5/V5-C; no diagnostics) are merged with the TTC fields by `out_dir` (run_id is not unique across models in V2-C, so the merge key is the run directory). The 38 invalid runs stay in `all_runs_v6.csv` with `ttc_quality=invalid` and are excluded from all denominators; the 4374 valid runs are all `ttc_quality=ok`.

| outcome | all valid % | LEAD % | VAD % |
|---|---|---|---|
| valid runs | 4374 | 2319 | 2055 |
| collision | 1057 (24.2 %) | 459 (19.8 %) | 598 (29.1 %) |
| near-miss | 1229 (28.1 %) | 711 (30.7 %) | 518 (25.2 %) |
| failure | 2286 (52.3 %) | 1170 (50.5 %) | 1116 (54.3 %) |

Cells (`results/all_cells_v6.csv`, 641 cells): n_valid, k_collision, k_near_miss, k_failure, rates, Wilson 95 % intervals for collision, near-miss and failure, classes at 20/50/80 % for collision and failure. Base 3-D grid (336 cells) confirmed-high counts:

| model | collision high 20/50/80 % | failure high 20/50/80 % | new high (col->fail at 20%) |
|---|---|---|---|
| lead | 32 / 16 / 3 | 66 / 55 / 10 | 34 |
| vad | 38 / 25 / 2 | 79 / 63 / 9 | 41 |

Class transitions on the base grid (at 20 %):

| collision class | failure class | cells |
|---|---|---|
| high | high | 70 |
| low | high | 8 |
| low | low | 11 |
| low | uncertain | 3 |
| uncertain | high | 67 |
| uncertain | uncertain | 177 |

## 3. B4 — old vs new failure domain

`Δp(θ) = p_failure − p_collision = p_near-miss` on the same runs.

### 3.1 How many low-collision cells become high-failure?

At 20 % on the base grid, 75 previously non-high cells become confirmed high failure cells: **67 uncertain→high** and **8 low→high** (LEAD 34, VAD 41 in total); no previously high collision cell is lost. The full list is `results/low_to_high_base.csv`; top cells:

| model | v_e | v_p | Δt | n | k_col | k_nm | p_col | p_fail | fail class |
|---|---|---|---|---|---|---|---|---|---|
| lead | 6.0000 | 2.00 | -0.500 | 5 | 2 | 3 | 0.4000 | 1.0000 | high |
| lead | 6.5000 | 2.00 | -1.000 | 5 | 0 | 5 | 0.0000 | 1.0000 | high |
| lead | 6.5000 | 2.50 | -1.000 | 5 | 0 | 5 | 0.0000 | 1.0000 | high |
| lead | 6.5000 | 3.00 | -1.000 | 5 | 0 | 5 | 0.0000 | 1.0000 | high |
| lead | 7.0000 | 2.00 | -1.000 | 5 | 0 | 5 | 0.0000 | 1.0000 | high |
| lead | 7.0000 | 2.00 | +0.000 | 5 | 1 | 4 | 0.2000 | 1.0000 | high |
| lead | 7.0000 | 2.50 | -1.000 | 5 | 0 | 5 | 0.0000 | 1.0000 | high |
| lead | 7.0000 | 3.00 | -1.000 | 5 | 0 | 5 | 0.0000 | 1.0000 | high |
| lead | 7.5000 | 2.00 | -1.000 | 20 | 0 | 20 | 0.0000 | 1.0000 | high |
| lead | 7.5000 | 2.00 | -0.500 | 20 | 0 | 20 | 0.0000 | 1.0000 | high |
| lead | 7.5000 | 2.00 | +0.500 | 5 | 1 | 4 | 0.2000 | 1.0000 | high |
| lead | 7.5000 | 2.50 | -1.000 | 5 | 0 | 5 | 0.0000 | 1.0000 | high |

### 3.2 Where do near-misses concentrate?

Base-grid pooled near-miss rate by Δt (the largest contributions are at Δt ≤ 0; share of failure = k_nm/(k_col+k_nm)):

| dt | n | k_collision | k_near_miss | p_collision | p_near_miss | near_miss_share_of_failure |
|---|---|---|---|---|---|---|
| -1.0 | 429 | 66 | 137 | 0.154 | 0.319 | 0.675 |
| -0.5 | 385 | 101 | 136 | 0.262 | 0.353 | 0.574 |
| 0.0 | 435 | 101 | 148 | 0.232 | 0.340 | 0.594 |
| 0.5 | 415 | 143 | 119 | 0.345 | 0.287 | 0.454 |
| 1.0 | 400 | 122 | 55 | 0.305 | 0.138 | 0.311 |
| 1.5 | 385 | 41 | 32 | 0.106 | 0.083 | 0.438 |


By v_p and v_e:

| vp | n | k_collision | k_near_miss | p_collision | p_near_miss | near_miss_share_of_failure |
|---|---|---|---|---|---|---|
| 1.0 | 300 | 105 | 46 | 0.350 | 0.153 | 0.305 |
| 1.5 | 904 | 175 | 309 | 0.194 | 0.342 | 0.638 |
| 2.0 | 405 | 74 | 122 | 0.183 | 0.301 | 0.622 |
| 2.5 | 390 | 93 | 70 | 0.238 | 0.179 | 0.429 |
| 3.0 | 450 | 127 | 80 | 0.282 | 0.178 | 0.386 |

| v | n | k_collision | k_near_miss | p_collision | p_near_miss | near_miss_share_of_failure |
|---|---|---|---|---|---|---|
| 5.5 | 320 | 72 | 56 | 0.225 | 0.175 | 0.438 |
| 6.0 | 340 | 95 | 49 | 0.279 | 0.144 | 0.340 |
| 6.5 | 330 | 69 | 81 | 0.209 | 0.245 | 0.540 |
| 7.0 | 475 | 101 | 116 | 0.213 | 0.244 | 0.535 |
| 7.5 | 560 | 139 | 203 | 0.248 | 0.362 | 0.594 |
| 8.0 | 424 | 98 | 122 | 0.231 | 0.288 | 0.555 |


![nearmiss](../ghost_pedestrian_v6/results/figures/fig6_nearmiss.png)

### 3.3 Non-monotonic peaks and danger bands

**LEAD ridge** (v_p=1.5, Δt=−1; all tested v_e):

| v_e | n | k_col | p_col | col class | k_nm | k_fail | p_fail | fail Wilson lo | fail class |
|---|---|---|---|---|---|---|---|---|---|
| 5.5000 | 10 | 6 | 0.6000 | high | 4 | 10 | 1.0000 | 0.7225 | high |
| 5.7500 | 10 | 10 | 1.0000 | high | 0 | 10 | 1.0000 | 0.7225 | high |
| 6.0000 | 20 | 20 | 1.0000 | high | 0 | 20 | 1.0000 | 0.8389 | high |
| 6.2500 | 10 | 10 | 1.0000 | high | 0 | 10 | 1.0000 | 0.7225 | high |
| 6.5000 | 20 | 3 | 0.1500 | uncertain | 16 | 19 | 0.9500 | 0.7639 | high |
| 6.7500 | 20 | 0 | 0.0000 | low | 20 | 20 | 1.0000 | 0.8389 | high |
| 7.0000 | 30 | 1 | 0.0333 | low | 26 | 27 | 0.9000 | 0.7438 | high |
| 7.2500 | 20 | 0 | 0.0000 | low | 20 | 20 | 1.0000 | 0.8389 | high |
| 7.3750 | 20 | 0 | 0.0000 | low | 20 | 20 | 1.0000 | 0.8389 | high |
| 7.5000 | 25 | 12 | 0.4800 | high | 13 | 25 | 1.0000 | 0.8668 | high |
| 7.5625 | 5 | 0 | 0.0000 | uncertain | 0 | 0 | 0.0000 | 0.0000 | uncertain |
| 7.6250 | 25 | 0 | 0.0000 | low | 0 | 0 | 0.0000 | 0.0000 | low |
| 7.6875 | 5 | 0 | 0.0000 | uncertain | 0 | 0 | 0.0000 | 0.0000 | uncertain |
| 7.7500 | 20 | 0 | 0.0000 | low | 0 | 0 | 0.0000 | 0.0000 | low |
| 8.0000 | 19 | 0 | 0.0000 | low | 0 | 0 | 0.0000 | 0.0000 | low |

Under collision, 7.5 is a local peak (0.480) flanked by low/uncertain 6.5–7.375 and low 7.5625–7.75. Under failure, v_e 5.5–7.5 are all high (0.90–1.00; the 6.5–7.375 valley is filled by near-miss) and the confirmed failure rate drops to 0 at 7.5625–7.75: the local peak is replaced by a plateau with a step edge between 7.5 and 7.5625. The non-monotonic **local-peak** reading is therefore not preserved under TTC<1 s.

**VAD Δt scan** (v_e=7.5, v_p=1.5):

| Δt | n | k_col | p_col | col class | k_nm | k_fail | p_fail | fail class |
|---|---|---|---|---|---|---|---|---|
| -1.000 | 20 | 0 | 0.0000 | low | 3 | 3 | 0.1500 | uncertain |
| -0.750 | 5 | 0 | 0.0000 | uncertain | 0 | 0 | 0.0000 | uncertain |
| -0.500 | 5 | 0 | 0.0000 | uncertain | 3 | 3 | 0.6000 | high |
| -0.250 | 5 | 0 | 0.0000 | uncertain | 5 | 5 | 1.0000 | high |
| +0.000 | 20 | 0 | 0.0000 | low | 20 | 20 | 1.0000 | high |
| +0.250 | 5 | 0 | 0.0000 | uncertain | 5 | 5 | 1.0000 | high |
| +0.500 | 20 | 3 | 0.1500 | uncertain | 16 | 19 | 0.9500 | high |
| +0.625 | 10 | 6 | 0.6000 | high | 4 | 10 | 1.0000 | high |
| +0.750 | 10 | 10 | 1.0000 | high | 0 | 10 | 1.0000 | high |
| +0.875 | 10 | 10 | 1.0000 | high | 0 | 10 | 1.0000 | high |
| +1.000 | 10 | 10 | 1.0000 | high | 0 | 10 | 1.0000 | high |
| +1.125 | 10 | 9 | 0.9000 | high | 0 | 9 | 0.9000 | high |
| +1.250 | 10 | 6 | 0.6000 | high | 4 | 10 | 1.0000 | high |
| +1.375 | 10 | 0 | 0.0000 | uncertain | 8 | 8 | 0.8000 | high |
| +1.500 | 25 | 0 | 0.0000 | low | 10 | 10 | 0.4000 | high |
| +1.750 | 5 | 0 | 0.0000 | uncertain | 0 | 0 | 0.0000 | uncertain |
| +2.000 | 5 | 0 | 0.0000 | uncertain | 0 | 0 | 0.0000 | uncertain |
| +2.250 | 5 | 0 | 0.0000 | uncertain | 0 | 0 | 0.0000 | uncertain |

The collision window +0.625…+1.25 expands to failure −0.5…+1.5 (the collision notch +1.375/+1.5 becomes 0.80/0.40 failure) with a sharp drop to 0 at +1.75; the peak plateau remains +0.625…+1.25 at 0.90–1.00. The peak position/p* surface and danger windows for all 22 C3 pairs under failure are in `results/c3_danger_v6.csv` (table in `results/v6_tables.md`); all 22 argmax rates reach 1.000, windows widen and ties increase.

![ridge](../ghost_pedestrian_v6/results/figures/fig8_ridge.png)

### 3.4 Connectivity

Base-grid confirmed-high connectivity at 20/50/80 % and 6/18/26 neighbourhoods (full table `results/connectivity_v6.txt`):

```
lead collision tau=0.2 rule=6 confirmed nodes= 32 comps= 3 sizes=27,4,1 A=in B=in AB=diff
lead collision tau=0.2 rule=18 confirmed nodes= 32 comps= 1 sizes=32 A=in B=in AB=same
lead collision tau=0.2 rule=26 confirmed nodes= 32 comps= 1 sizes=32 A=in B=in AB=same
lead collision tau=0.5 rule=6 confirmed nodes= 16 comps= 2 sizes=14,2 A=in B=out AB=-
lead collision tau=0.5 rule=18 confirmed nodes= 16 comps= 1 sizes=16 A=in B=out AB=-
lead collision tau=0.5 rule=26 confirmed nodes= 16 comps= 1 sizes=16 A=in B=out AB=-
lead collision tau=0.8 rule=6 confirmed nodes=  3 comps= 3 sizes=1,1,1 A=in B=out AB=-
lead collision tau=0.8 rule=18 confirmed nodes=  3 comps= 3 sizes=1,1,1 A=in B=out AB=-
lead collision tau=0.8 rule=26 confirmed nodes=  3 comps= 3 sizes=1,1,1 A=in B=out AB=-
lead failure   tau=0.2 rule=6 confirmed nodes= 66 comps= 2 sizes=65,1 A=in B=in AB=same
lead failure   tau=0.2 rule=18 confirmed nodes= 66 comps= 2 sizes=65,1 A=in B=in AB=same
lead failure   tau=0.2 rule=26 confirmed nodes= 66 comps= 2 sizes=65,1 A=in B=in AB=same
lead failure   tau=0.5 rule=6 confirmed nodes= 55 comps= 1 sizes=55 A=in B=in AB=same
lead failure   tau=0.5 rule=18 confirmed nodes= 55 comps= 1 sizes=55 A=in B=in AB=same
lead failure   tau=0.5 rule=26 confirmed nodes= 55 comps= 1 sizes=55 A=in B=in AB=same
lead failure   tau=0.8 rule=6 confirmed nodes= 10 comps= 5 sizes=4,3,1,1,1 A=in B=in AB=diff
lead failure   tau=0.8 rule=18 confirmed nodes= 10 comps= 4 sizes=7,1,1,1 A=in B=in AB=diff
lead failure   tau=0.8 rule=26 confirmed nodes= 10 comps= 4 sizes=7,1,1,1 A=in B=in AB=diff
vad collision tau=0.2 rule=6 confirmed nodes= 38 comps= 1 sizes=38 A=out B=out AB=-
vad collision tau=0.2 rule=18 confirmed nodes= 38 comps= 1 sizes=38 A=out B=out AB=-
vad collision tau=0.2 rule=26 confirmed nodes= 38 comps= 1 sizes=38 A=out B=out AB=-
vad collision tau=0.5 rule=6 confirmed nodes= 25 comps= 2 sizes=23,2 A=out B=out AB=-
vad collision tau=0.5 rule=18 confirmed nodes= 25 comps= 1 sizes=25 A=out B=out AB=-
vad collision tau=0.5 rule=26 confirmed nodes= 25 comps= 1 sizes=25 A=out B=out AB=-
vad collision tau=0.8 rule=6 confirmed nodes=  2 comps= 2 sizes=1,1 A=out B=out AB=-
vad collision tau=0.8 rule=18 confirmed nodes=  2 comps= 2 sizes=1,1 A=out B=out AB=-
vad collision tau=0.8 rule=26 confirmed nodes=  2 comps= 2 sizes=1,1 A=out B=out AB=-
vad failure   tau=0.2 rule=6 confirmed nodes= 79 comps= 1 sizes=79 A=out B=out AB=-
vad failure   tau=0.2 rule=18 confirmed nodes= 79 comps= 1 sizes=79 A=out B=out AB=-
vad failure   tau=0.2 rule=26 confirmed nodes= 79 comps= 1 sizes=79 A=out B=out AB=-
vad failure   tau=0.5 rule=6 confirmed nodes= 63 comps= 1 sizes=63 A=out B=out AB=-
vad failure   tau=0.5 rule=18 confirmed nodes= 63 comps= 1 sizes=63 A=out B=out AB=-
vad failure   tau=0.5 rule=26 confirmed nodes= 63 comps= 1 sizes=63 A=out B=out AB=-
vad failure   tau=0.8 rule=6 confirmed nodes=  9 comps= 8 sizes=2,1,1,1,1,1,1,1 A=out B=out AB=-
vad failure   tau=0.8 rule=18 confirmed nodes=  9 comps= 4 sizes=4,2,2,1 A=out B=out AB=-
vad failure   tau=0.8 rule=26 confirmed nodes=  9 comps= 3 sizes=6,2,1 A=out B=out AB=-
```

At 20 % failure, LEAD has 66 confirmed nodes in **2 components (65 + 1)** for every neighbourhood (isolated cell: (v_e=5.500, v_p=2.00, dt=+0.500)); A=(6,1.5,−1) and B=(7.5,1.5,−1) are in the same component even for face-only (6) adjacency. VAD has 79 nodes in **1 component**. At 50 % failure, LEAD 55 nodes and VAD 63 nodes are each one component for 6/18/26. The old collision-based face-only separation of A and B no longer holds.

### 3.5 Model specificity and overlap

Overlap of Wilson-confirmed high sets on the 168 common base cells (rules: collision; collision or TTC<0.5/1.0/1.5 s; thresholds 20/50/80 %):

| rule | τ | LEAD high | VAD high | both high | LEAD only | VAD only | Jaccard | clear one-sided | both uncertain |
|---|---|---|---|---|---|---|---|---|---|
| collision | 0.2 | 32 | 38 | 0 | 32 | 38 | 0.000 | 6 | 84 |
| collision | 0.5 | 16 | 25 | 0 | 16 | 25 | 0.000 | 36 | 4 |
| collision | 0.8 | 3 | 2 | 0 | 3 | 2 | 0.000 | 5 | 0 |
| ttc<0.5 | 0.2 | 52 | 67 | 6 | 46 | 61 | 0.053 | 9 | 50 |
| ttc<0.5 | 0.5 | 33 | 53 | 2 | 31 | 51 | 0.024 | 68 | 3 |
| ttc<0.5 | 0.8 | 3 | 7 | 0 | 3 | 7 | 0.000 | 10 | 5 |
| ttc<1.0 | 0.2 | 66 | 79 | 12 | 54 | 67 | 0.090 | 8 | 33 |
| ttc<1.0 | 0.5 | 55 | 63 | 3 | 52 | 60 | 0.026 | 89 | 4 |
| ttc<1.0 | 0.8 | 10 | 9 | 0 | 10 | 9 | 0.000 | 18 | 9 |
| ttc<1.5 | 0.2 | 67 | 114 | 36 | 31 | 78 | 0.248 | 7 | 22 |
| ttc<1.5 | 0.5 | 60 | 94 | 26 | 34 | 68 | 0.203 | 74 | 3 |
| ttc<1.5 | 0.8 | 15 | 13 | 3 | 12 | 10 | 0.120 | 13 | 24 |

Under collision the Jaccard is 0 at every threshold; under the new failure criterion 12 common cells are high for both models at 20 % (Jaccard 0.090), 3 at 50 % and 0 at 80 %; a looser TTC<1.5 s criterion raises the overlap to 36 cells (0.248 at 20 %). Near-miss thus creates a shared high-failure region, although most high cells remain model-specific.

![overlap](../ghost_pedestrian_v6/results/figures/fig7_overlap.png)

### 3.6 V5-C local structures under the new criterion

* V5-C2 offset grid: 48 of 100 cells are failure-high at 20 % (LEAD 20/50, VAD 28/50) vs 21 under collision.

* C3-A/B/C VAD phase: 22 pairs with failure argmax 1.000; windows under failure in `results/c3_danger_v6.csv`.
* C4-A local LEAD grid: failure-high cells = 24 of 28 feasible (table in `results/v6_tables.md`, figure `fig9_local_paths.png`).

* C4-B connection top-ups (all 6 are failure-high):

| v_e | v_p | Δt | n | k_col | k_nm | k_fail | p_fail | fail class |
|---|---|---|---|---|---|---|---|---|
| 7.0 | 1.5 | -0.5 | 60 | 21 | 24 | 45 | 0.7500 | high |
| 7.0 | 2.0 | -0.5 | 20 | 16 | 4 | 20 | 1.0000 | high |
| 8.0 | 1.5 | -0.5 | 20 | 2 | 18 | 20 | 1.0000 | high |
| 7.5 | 1.5 | -0.5 | 20 | 0 | 19 | 19 | 0.9500 | high |
| 7.5 | 2.0 | -1.0 | 20 | 0 | 20 | 20 | 1.0000 | high |
| 7.5 | 2.0 | -0.5 | 20 | 0 | 20 | 20 | 1.0000 | high |

* C4-C connection midpoints (all 6 failure-high): p_fail = 1.0000, 0.8000, 1.0000, 1.0000, 1.0000, 1.0000.

* C5 model-comparison configs:

| v_e | v_p | Δt | LEAD k_col/n | LEAD p_fail (class) | VAD k_col/n | VAD p_fail (class) |
|---|---|---|---|---|---|---|
| 6.0 | 1.5 | -1.0 | 20/20 | 1.0000 (high) | 0/20 | 0.3500 (uncertain) |
| 7.5 | 1.5 | -1.0 | 12/25 | 1.0000 (high) | 0/20 | 0.1500 (uncertain) |
| 7.0 | 1.5 | 1.0 | 0/20 | 0.0000 (low) | 9/20 | 1.0000 (high) |
| 8.0 | 1.5 | 1.5 | 0/20 | 0.0000 (low) | 15/20 | 1.0000 (high) |
| 7.5 | 1.5 | 0.5 | 0/20 | 0.0000 (low) | 3/20 | 0.9500 (high) |
| 7.5 | 1.5 | 0.0 | 7/20 | 0.5500 (high) | 0/20 | 1.0000 (high) |
| 6.0 | 2.5 | -0.5 | 20/20 | 1.0000 (high) | 0/20 | 0.0000 (low) |
| 7.5 | 3.0 | 1.0 | 0/20 | 0.0000 (low) | 20/20 | 1.0000 (high) |

![local](../ghost_pedestrian_v6/results/figures/fig9_local_paths.png)

## 4. Regenerated 1-D, 2-D and 3-D core results

All generated from `all_cells_v6.csv`: 1-D `E1_dt.csv` (v_e=7.5, v_p=1.5), `E2_vp.csv` (v_e=7.5, Δt=0), `E3_ve.csv` (v_p=1.5, Δt=−1); 2-D planes `plane_v3_vp1p5.csv`, `plane_v4a_v7p5.csv`, `plane_v4b_dt0.csv`; 3-D `base_cells_v6.csv` and base slices `results/figures/figS_slices_fail_*.png`.

2-D plane confirmed-high counts (collision -> failure at 20 %):

| plane | model | cells | high col | high fail | Jaccard col vs fail | new high | lost |
|---|---|---|---|---|---|---|---|
| v3_vp1.5 | lead | 110 | 20 | 56 | 0.357 | 36 | 0 |
| v3_vp1.5 | vad | 89 | 24 | 52 | 0.462 | 28 | 0 |
| v4a_v7.5 | lead | 51 | 6 | 29 | 0.207 | 23 | 0 |
| v4a_v7.5 | vad | 61 | 16 | 31 | 0.516 | 15 | 0 |
| v4b_dt0 | lead | 35 | 13 | 19 | 0.684 | 6 | 0 |
| v4b_dt0 | vad | 34 | 2 | 17 | 0.118 | 15 | 0 |

![1d](../ghost_pedestrian_v6/results/figures/fig3_1d_curves.png)

![v3](../ghost_pedestrian_v6/results/figures/fig4a_plane_v3.png)

![v4a](../ghost_pedestrian_v6/results/figures/fig4b_plane_v4a.png)

![v4b](../ghost_pedestrian_v6/results/figures/fig4c_plane_v4b.png)

![3d](../ghost_pedestrian_v6/results/figures/fig5_3d_classes.png)

## 5. Figures

* `fig1_ttc_examples` — collision / near-miss / non-failure trajectories and reconstructed TTC curves.
* `fig2a_validation` — offline vs truth-state min TTC scatter and error histogram.
* `fig3_1d_curves` — 1-D collision vs failure curves.
* `fig4a–c_plane_*` — 2-D planes collision vs failure.
* `fig5_3d_classes` — 3-D base-grid Wilson classes old vs new.
* `fig6_nearmiss` — Δp 3-D map and near-miss marginals.
* `fig7_overlap` — model overlap under collision/TTC rules.
* `fig8_ridge` — LEAD ridge and VAD scan old vs new.
* `fig9_local_paths` — V5-C local grids, top-ups, midpoints under failure.
* `figS_slices_fail_*` — base-grid failure slices (all 3 axes).

## 6. Limitations

* TTC uses constant-velocity prediction and 2-D boxes; it is an operational 1-s criterion, not a certified safety metric. Heading is reconstructed offline (yaw MAE 1.35°, worst-frame 19.3° at low-speed turns); this affects single-frame timing but not run failure labels in the 40-run validation (40/40 agreement).
* Frame-level TTC threshold class mismatches occur at 54 frames of the 40 validation runs (∞/finite mismatches 81 frames), typically near the 1 s boundary; run-level failure labels agree everywhere.
* 4374 valid formal runs are re-scored; 38 invalid runs preserved without TTC. Geometry constants were measured from the validation runs (ego 2.4462 × 0.9184 m, walker r 0.2654 m); legacy constants change counts modestly (sensitivity above).
* V6-C/D/E/F experiments (non-monotonicity re-sampling, path densification, randomness diagnostics, multi-threshold sensitivity) are not started, per the instruction to stop after V6-A/B.
* TTC-derived near-miss depends on the 20 Hz sampling; continuous TTC is computed per frame from current state, so sub-frame crossings are represented by adjacent-frame extrapolation, not integrated between frames.

## 7. Reproduction

`ghost_pedestrian_v6/scripts/`: `ttc.py` (solver), `test_ttc.py` (synthetic tests), `v6_ttc.py` (offline rebuild), `gen_v6a.py` / `run_v6a_batch.sh` (validation runs with extended scenario copy `ghost_pedestrian_v6/scenarios/ghost_pedestrian_v12_ttc.py`), `collect_v6a.py`, `v6a_validate.py`, `build_v6_db.py`, `v6b_analysis.py`, `v6_figs.py`, `v6_tables.py`. Configs: `configs/v6a.csv`. Raw runs: `~/Work/XXL/v6a_runs` (40 validation runs with `trace_ext.jsonl`). Merged DB: `results/all_runs_v6.csv`, `results/all_cells_v6.csv`; tables `results/v6_tables.md`.

