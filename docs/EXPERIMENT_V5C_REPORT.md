# V5-C — 3-D failure-domain refinement and spatial-property validation

Protocol: V1.2 scheme D frozen at `b130736`; `T_approach = 3 s`, CARLA 0.9.16, Town05_Opt, 20 Hz, 25 s timeout, unchanged controller, weights, map and tolerances; LEAD and VAD closed loop. This round follows `三维实验2`: V5-C1 fixes, V5-C2 global offset grid, V5-C3 VAD danger-phase refinement and extension, V5-C4 LEAD local structure and connection paths, V5-C5 model comparison, and publication figures. V5-C does not start the ML risk predictor, behaviour dual-model reconstruction, adaptive search or a fourth physical variable.

## Executive summary

* **V5-C1.** The three incomplete VAD/LEAD cells were filled to 5 valid runs (7 new runs): lead (6.5, 2.5, +1.5) 0/5 uncertain; lead (8.0, 3.0, -1.0) 0/5 uncertain; vad (8.0, 2.5, -1.0) 0/5 uncertain.
* **V5-C2 (global offset grid).** 50 offset configurations per model (index-sum even, 100 feasible cells, no history reuse) yielded 21 new high cells (Wilson lower ≥ 20 %): vad extension (5.75, 1.75, +0.75) 5/5, lead extension (5.75, 2.25, -0.75) 5/5, vad extension (5.75, 2.75, +0.75) 5/5, vad extension (6.25, 1.25, +0.75) 5/5, lead extension (6.25, 1.75, -0.75) 5/5, vad extension (6.25, 2.25, +0.75) 5/5, lead extension (6.25, 2.75, -0.75) 5/5, lead extension (6.75, 1.25, -0.75) 3/5, vad extension (6.75, 1.75, +0.75) 5/5, lead extension (6.75, 2.25, -0.75) 3/5, lead extension (6.75, 2.75, -0.25) 5/5, vad extension (6.75, 2.75, +0.75) 5/5, lead extension (7.25, 1.25, -0.25) 3/5, vad extension (7.25, 1.25, +0.75) 5/5, lead extension (7.25, 2.25, -0.25) 4/5, vad extension (7.25, 2.25, +0.75) 5/5, lead extension (7.25, 2.75, +0.25) 3/5, vad extension (7.25, 2.75, +1.25) 4/5, vad extension (7.75, 1.25, +1.25) 5/5, lead extension (7.75, 2.25, +0.25) 5/5, vad extension (7.75, 2.25, +1.25) 5/5. The classification against the eight surrounding base-grid corners is: lead extension=10; lead not_high=40; vad extension=11; vad not_high=39.
* **V5-C3 (VAD phase).** Refining Δt to 0.25 s and extending to +2.5 s keeps the danger phase ordered by v_e: 22 of 22 (v_e, v_p) pairs have a Wilson-confirmed peak, 0 peaks sit on a scan boundary, and the refined argmax differs from the base-grid argmax in 18 pairs. The extended cells (+1.75…+2.5 s) are in `c3_extension.csv`.
* **V5-C4 (LEAD local).** The B neighbourhood (28 feasible cells, 0.125/0.25/0.125) and the six connection-path top-ups were measured. 2 of the 6 top-up cells are Wilson-confirmed high; 6 of the 6 connection midpoints are high. On the base grid at tau=20 %, A and B are in the same confirmed component for the 18-neighbourhood: yes; for the 6-neighbourhood: no.
* **V5-C5 (model comparison).** On the 168 common base cells the confirmed high sets have Jaccard 0.000 at τ=20 % and 0.000 at τ=50 %. After C5, 6 base cells have Wilson-confirmed one-sided high evidence at 20 %.
* **Resolution.** Of the refined high set (159 cells), the 1-D designs cover 0.038, the 2-D designs 0.497, the 3-D coarse grid 0.440 and the refined 3-D design 100 %.

## 1. Data, protocol audit and corrections

All V5 runs (base grid, 3270 runs / 3232 valid) are reused. V5-C adds 1142 runs, 1142 valid (c1 7, c2 500, c3a 145, c3b 125, c3c 15, c4a 90, c4b 105, c4c 30, c5 125). Invalid: none. Audit maxima: p_error max 0.0500, release_lag max 0.0500, approach_time_error max 0.0492. Handover XML mismatches among V5-C runs: 0. The merged database has 4412 runs / 4374 valid; 336 base cells tested (LEAD 168, VAD 168; high at 20 %: LEAD 32, VAD 38) and 305 off-base refined cells tested.

### 1.1 V5-C1 — completed cells

| model | v_e | v_p | dt | n | k | rate | Wilson lo | Wilson hi | class20 |
|---|---|---|---|---|---|---|---|---|---|
| lead | 6.5 | 2.5 | 1.5 | 5 | 0 | 0.000 | 0.0 | 0.4345 | uncertain |
| lead | 8.0 | 3.0 | -1.0 | 5 | 0 | 0.000 | 0.0 | 0.4345 | uncertain |
| vad | 8.0 | 2.5 | -1.0 | 5 | 0 | 0.000 | 0.0 | 0.4345 | uncertain |

### 1.2 Report and table corrections required by `三维实验2`

Every table in this report is generated directly from CSV (`scripts/v5c_tables.py`, `scripts/v5c_report.py`), so the tie and interval transcription errors of the previous round cannot recur. The specific corrections applied:

* **Danger-phase ties.** `c3_danger.csv` lists all tied argmax Δt values explicitly (`argmax_dt`); the report and figures show all ties, not one chosen value.
* **Two window definitions.** `c3_danger.csv` reports (i) the empirical window — tested Δt where the empirical collision rate is ≥ 20 % — and (ii) the Wilson-high window — tested Δt where the Wilson lower bound is ≥ 20 %. They are different objects and are plotted separately (`fig4c`, `fig4d`).
* **Window width is a grid estimate.** Widths are sums of cell spacings on the tested Δt grid (0.25 s in C3 rows, 0.5 s otherwise); they are discrete-grid widths, not continuous boundary estimates.
* **LEAD components per neighbourhood.** `connectivity_base_v5c.txt` reports component counts for 6, 18 and 26 neighbourhoods separately at 20/50/80 %, for confirmed and potential sets.
* **Geometry overlap vs collision label.** The oriented-box audit of V3-D P5 measures a geometric overlap under a box model; the sensor collision label is a separate criterion. The difference between the two criteria is described as such and is not called a 'missed collision'.
* **Representative trajectories** are presented as case observations for specific cells, not as an explanation of the whole failure mechanism (see `docs/EXPERIMENT_5_3D` figures and V5 report §8).
* The window and connectivity wording of the V5 report is superseded by the definitions above where they differ; the V5 numbers are unchanged.

## 2. V5-C2 — global 3-D offset grid

Candidates: v_e ∈ {5.75, 6.25, 6.75, 7.25, 7.75}, v_p ∈ {1.25, 1.75, 2.25, 2.75}, Δt ∈ {−0.75, −0.25, +0.25, +0.75, +1.25}; the 50 configs with even index sum were selected for both models. All 100 model-cells are feasible and untested before V5-C (5 runs each, 500 runs). Each new point is the centre of a 2×2×2 base-grid cube; its eight corners are the surrounding coarse-grid cells. Classification: `extension` = new high with ≥1 high corner; `isolated_high_zero_corners` = new high, all 8 corners tested with 0 observed collisions; `isolated_high_weak_corners` = new high with ≤0 high corners but some observed corner collisions; `hole` = new cell with 0 collisions while ≥6 corners are high; `not_high` otherwise. A 0/5 corner is only 'no collision observed', not a confirmed low cell.

| model | v_e | v_p | dt | n | k | rate | class20 | corners tested | corner collisions | corner high | label |
|---|---|---|---|---|---|---|---|---|---|---|---|
| lead | 5.75 | 1.25 | -0.75 | 5 | 0 | 0.000 | uncertain | 4 | 26 | 2 | not_high |
| vad | 5.75 | 1.25 | -0.75 | 5 | 0 | 0.000 | uncertain | 4 | 0 | 0 | not_high |
| lead | 5.75 | 1.25 | 0.25 | 5 | 0 | 0.000 | uncertain | 8 | 1 | 0 | not_high |
| vad | 5.75 | 1.25 | 0.25 | 5 | 0 | 0.000 | uncertain | 8 | 31 | 5 | not_high |
| lead | 5.75 | 1.25 | 1.25 | 5 | 0 | 0.000 | uncertain | 8 | 0 | 0 | not_high |
| vad | 5.75 | 1.25 | 1.25 | 5 | 0 | 0.000 | uncertain | 8 | 1 | 0 | not_high |
| lead | 5.75 | 1.75 | -0.25 | 5 | 0 | 0.000 | uncertain | 8 | 2 | 0 | not_high |
| vad | 5.75 | 1.75 | -0.25 | 5 | 0 | 0.000 | uncertain | 8 | 0 | 0 | not_high |
| lead | 5.75 | 1.75 | 0.75 | 5 | 0 | 0.000 | uncertain | 8 | 3 | 0 | not_high |
| vad | 5.75 | 1.75 | 0.75 | 5 | 5 | 1.000 | high | 8 | 19 | 3 | extension |
| lead | 5.75 | 2.25 | -0.75 | 5 | 5 | 1.000 | high | 8 | 44 | 6 | extension |
| vad | 5.75 | 2.25 | -0.75 | 5 | 0 | 0.000 | uncertain | 8 | 0 | 0 | not_high |
| lead | 5.75 | 2.25 | 0.25 | 5 | 0 | 0.000 | uncertain | 8 | 3 | 0 | not_high |
| vad | 5.75 | 2.25 | 0.25 | 5 | 0 | 0.000 | uncertain | 8 | 19 | 4 | not_high |
| lead | 5.75 | 2.25 | 1.25 | 5 | 0 | 0.000 | uncertain | 8 | 0 | 0 | not_high |
| vad | 5.75 | 2.25 | 1.25 | 5 | 0 | 0.000 | uncertain | 8 | 7 | 1 | not_high |
| lead | 5.75 | 2.75 | -0.25 | 5 | 0 | 0.000 | uncertain | 8 | 34 | 4 | not_high |
| vad | 5.75 | 2.75 | -0.25 | 5 | 0 | 0.000 | uncertain | 8 | 0 | 0 | not_high |
| lead | 5.75 | 2.75 | 0.75 | 5 | 0 | 0.000 | uncertain | 8 | 1 | 0 | not_high |
| vad | 5.75 | 2.75 | 0.75 | 5 | 5 | 1.000 | high | 8 | 32 | 7 | extension |
| lead | 6.25 | 1.25 | -0.25 | 5 | 0 | 0.000 | uncertain | 6 | 5 | 1 | not_high |
| vad | 6.25 | 1.25 | -0.25 | 5 | 0 | 0.000 | uncertain | 6 | 5 | 1 | not_high |
| lead | 6.25 | 1.25 | 0.75 | 5 | 0 | 0.000 | uncertain | 8 | 1 | 0 | not_high |
| vad | 6.25 | 1.25 | 0.75 | 5 | 5 | 1.000 | high | 8 | 36 | 5 | extension |
| lead | 6.25 | 1.75 | -0.75 | 5 | 5 | 1.000 | high | 8 | 38 | 4 | extension |
| vad | 6.25 | 1.75 | -0.75 | 5 | 0 | 0.000 | uncertain | 8 | 0 | 0 | not_high |
| lead | 6.25 | 1.75 | 0.25 | 5 | 0 | 0.000 | uncertain | 8 | 1 | 0 | not_high |
| vad | 6.25 | 1.75 | 0.25 | 5 | 0 | 0.000 | uncertain | 8 | 27 | 3 | not_high |
| lead | 6.25 | 1.75 | 1.25 | 5 | 0 | 0.000 | uncertain | 8 | 0 | 0 | not_high |
| vad | 6.25 | 1.75 | 1.25 | 5 | 0 | 0.000 | uncertain | 8 | 10 | 2 | not_high |
| lead | 6.25 | 2.25 | -0.25 | 5 | 0 | 0.000 | uncertain | 8 | 32 | 3 | not_high |
| vad | 6.25 | 2.25 | -0.25 | 5 | 0 | 0.000 | uncertain | 8 | 0 | 0 | not_high |
| lead | 6.25 | 2.25 | 0.75 | 5 | 0 | 0.000 | uncertain | 8 | 0 | 0 | not_high |
| vad | 6.25 | 2.25 | 0.75 | 5 | 5 | 1.000 | high | 8 | 20 | 4 | extension |
| lead | 6.25 | 2.75 | -0.75 | 5 | 5 | 1.000 | high | 8 | 44 | 6 | extension |
| vad | 6.25 | 2.75 | -0.75 | 5 | 0 | 0.000 | uncertain | 8 | 0 | 0 | not_high |
| lead | 6.25 | 2.75 | 0.25 | 5 | 0 | 0.000 | uncertain | 8 | 4 | 1 | not_high |
| vad | 6.25 | 2.75 | 0.25 | 5 | 0 | 0.000 | uncertain | 8 | 11 | 2 | not_high |
| lead | 6.25 | 2.75 | 1.25 | 5 | 0 | 0.000 | uncertain | 8 | 0 | 0 | not_high |
| vad | 6.25 | 2.75 | 1.25 | 5 | 0 | 0.000 | uncertain | 8 | 13 | 3 | not_high |
| lead | 6.75 | 1.25 | -0.75 | 5 | 3 | 0.600 | high | 4 | 29 | 2 | extension |
| vad | 6.75 | 1.25 | -0.75 | 5 | 0 | 0.000 | uncertain | 4 | 0 | 0 | not_high |
| lead | 6.75 | 1.25 | 0.25 | 5 | 0 | 0.000 | uncertain | 8 | 7 | 0 | not_high |
| vad | 6.75 | 1.25 | 0.25 | 5 | 1 | 0.200 | uncertain | 8 | 30 | 3 | not_high |
| lead | 6.75 | 1.25 | 1.25 | 5 | 0 | 0.000 | uncertain | 8 | 0 | 0 | not_high |
| vad | 6.75 | 1.25 | 1.25 | 5 | 0 | 0.000 | uncertain | 8 | 14 | 2 | not_high |
| lead | 6.75 | 1.75 | -0.25 | 5 | 0 | 0.000 | uncertain | 8 | 49 | 4 | not_high |
| vad | 6.75 | 1.75 | -0.25 | 5 | 0 | 0.000 | uncertain | 8 | 0 | 0 | not_high |
| lead | 6.75 | 1.75 | 0.75 | 5 | 0 | 0.000 | uncertain | 8 | 1 | 0 | not_high |
| vad | 6.75 | 1.75 | 0.75 | 5 | 5 | 1.000 | high | 8 | 44 | 6 | extension |
| lead | 6.75 | 2.25 | -0.75 | 5 | 3 | 0.600 | high | 8 | 30 | 4 | extension |
| vad | 6.75 | 2.25 | -0.75 | 5 | 0 | 0.000 | uncertain | 8 | 0 | 0 | not_high |
| lead | 6.75 | 2.25 | 0.25 | 5 | 0 | 0.000 | uncertain | 8 | 7 | 1 | not_high |
| vad | 6.75 | 2.25 | 0.25 | 5 | 0 | 0.000 | uncertain | 8 | 4 | 1 | not_high |
| lead | 6.75 | 2.25 | 1.25 | 5 | 0 | 0.000 | uncertain | 8 | 0 | 0 | not_high |
| vad | 6.75 | 2.25 | 1.25 | 5 | 0 | 0.000 | uncertain | 8 | 18 | 4 | not_high |
| lead | 6.75 | 2.75 | -0.25 | 5 | 5 | 1.000 | high | 8 | 33 | 7 | extension |
| vad | 6.75 | 2.75 | -0.25 | 5 | 0 | 0.000 | uncertain | 8 | 0 | 0 | not_high |
| lead | 6.75 | 2.75 | 0.75 | 5 | 0 | 0.000 | uncertain | 8 | 0 | 0 | not_high |
| vad | 6.75 | 2.75 | 0.75 | 5 | 5 | 1.000 | high | 8 | 23 | 5 | extension |
| lead | 7.25 | 1.25 | -0.25 | 5 | 3 | 0.600 | high | 6 | 36 | 1 | extension |
| vad | 7.25 | 1.25 | -0.25 | 5 | 0 | 0.000 | uncertain | 6 | 4 | 0 | not_high |
| lead | 7.25 | 1.25 | 0.75 | 5 | 0 | 0.000 | uncertain | 8 | 2 | 0 | not_high |
| vad | 7.25 | 1.25 | 0.75 | 5 | 5 | 1.000 | high | 8 | 53 | 5 | extension |
| lead | 7.25 | 1.75 | -0.75 | 5 | 0 | 0.000 | uncertain | 8 | 50 | 3 | not_high |
| vad | 7.25 | 1.75 | -0.75 | 5 | 0 | 0.000 | uncertain | 8 | 0 | 0 | not_high |
| lead | 7.25 | 1.75 | 0.25 | 5 | 0 | 0.000 | uncertain | 8 | 14 | 0 | not_high |
| vad | 7.25 | 1.75 | 0.25 | 5 | 0 | 0.000 | uncertain | 8 | 7 | 1 | not_high |
| lead | 7.25 | 1.75 | 1.25 | 5 | 0 | 0.000 | uncertain | 8 | 1 | 0 | not_high |
| vad | 7.25 | 1.75 | 1.25 | 5 | 0 | 0.000 | uncertain | 8 | 28 | 4 | not_high |
| lead | 7.25 | 2.25 | -0.25 | 5 | 4 | 0.800 | high | 8 | 33 | 4 | extension |
| vad | 7.25 | 2.25 | -0.25 | 5 | 0 | 0.000 | uncertain | 8 | 0 | 0 | not_high |
| lead | 7.25 | 2.25 | 0.75 | 5 | 0 | 0.000 | uncertain | 8 | 3 | 0 | not_high |
| vad | 7.25 | 2.25 | 0.75 | 5 | 5 | 1.000 | high | 8 | 22 | 5 | extension |
| lead | 7.25 | 2.75 | -0.75 | 5 | 0 | 0.000 | uncertain | 8 | 10 | 2 | not_high |
| vad | 7.25 | 2.75 | -0.75 | 5 | 0 | 0.000 | uncertain | 8 | 0 | 0 | not_high |
| lead | 7.25 | 2.75 | 0.25 | 5 | 3 | 0.600 | high | 8 | 38 | 4 | extension |
| vad | 7.25 | 2.75 | 0.25 | 5 | 0 | 0.000 | uncertain | 8 | 3 | 1 | not_high |
| lead | 7.25 | 2.75 | 1.25 | 5 | 0 | 0.000 | uncertain | 8 | 0 | 0 | not_high |
| vad | 7.25 | 2.75 | 1.25 | 5 | 4 | 0.800 | high | 8 | 46 | 5 | extension |
| lead | 7.75 | 1.25 | -0.75 | 10 | 1 | 0.100 | uncertain | 4 | 14 | 1 | not_high |
| vad | 7.75 | 1.25 | -0.75 | 5 | 0 | 0.000 | uncertain | 4 | 0 | 0 | not_high |
| lead | 7.75 | 1.25 | 0.25 | 5 | 1 | 0.200 | uncertain | 8 | 41 | 3 | not_high |
| vad | 7.75 | 1.25 | 0.25 | 5 | 0 | 0.000 | uncertain | 8 | 28 | 2 | not_high |
| lead | 7.75 | 1.25 | 1.25 | 5 | 0 | 0.000 | uncertain | 8 | 4 | 0 | not_high |
| vad | 7.75 | 1.25 | 1.25 | 5 | 5 | 1.000 | high | 8 | 54 | 5 | extension |
| lead | 7.75 | 1.75 | -0.25 | 5 | 0 | 0.000 | uncertain | 8 | 28 | 2 | not_high |
| vad | 7.75 | 1.75 | -0.25 | 5 | 0 | 0.000 | uncertain | 8 | 0 | 0 | not_high |
| lead | 7.75 | 1.75 | 0.75 | 5 | 0 | 0.000 | uncertain | 8 | 15 | 1 | not_high |
| vad | 7.75 | 1.75 | 0.75 | 5 | 1 | 0.200 | uncertain | 8 | 18 | 2 | not_high |
| lead | 7.75 | 2.25 | -0.75 | 5 | 0 | 0.000 | uncertain | 8 | 0 | 0 | not_high |
| vad | 7.75 | 2.25 | -0.75 | 5 | 0 | 0.000 | uncertain | 8 | 0 | 0 | not_high |
| lead | 7.75 | 2.25 | 0.25 | 5 | 5 | 1.000 | high | 8 | 20 | 3 | extension |
| vad | 7.75 | 2.25 | 0.25 | 5 | 0 | 0.000 | uncertain | 8 | 0 | 0 | not_high |
| lead | 7.75 | 2.25 | 1.25 | 5 | 0 | 0.000 | uncertain | 8 | 0 | 0 | not_high |
| vad | 7.75 | 2.25 | 1.25 | 5 | 5 | 1.000 | high | 8 | 15 | 2 | extension |
| lead | 7.75 | 2.75 | -0.25 | 5 | 0 | 0.000 | uncertain | 8 | 28 | 3 | not_high |
| vad | 7.75 | 2.75 | -0.25 | 5 | 0 | 0.000 | uncertain | 8 | 0 | 0 | not_high |
| lead | 7.75 | 2.75 | 0.75 | 5 | 0 | 0.000 | uncertain | 8 | 14 | 2 | not_high |
| vad | 7.75 | 2.75 | 0.75 | 5 | 0 | 0.000 | uncertain | 8 | 25 | 2 | not_high |

### 2.1 Special C2 cells (isolated high or hole)

No C2 cell is an isolated high or a hole at 20 %; all new high cells are extensions of an existing high corner.


![C2 offset map](../ghost_pedestrian_v5c/results/figures/publication/figS1_c2_offset_map.png)

## 3. V5-C3 — VAD danger phase (refinement and extension)

36 C3-A cells (0.25/0.75/1.25/1.75 offsets around the ridge), 27 C3-B cells (+1.75/+2/+2.25 s at v_e 7.5/8, all v_p; 3 cells already in C3-A reused) and 3 C3-C cells (v_e=8, v_p=2/2.5/3 at Δt=+2.5) were measured for the VAD, 5 runs per cell. The table gives, for every (v_e, v_p) pair tested in C3 (base Δt plus refined Δt): number of tested Δt, all argmax values (ties kept), p* = max rate, whether the peak is Wilson-confirmed high, whether an argmax sits on the scan boundary, whether the refined argmax differs from the 0.5-s base-grid argmax, the empirical and Wilson-high intervals and their discrete-grid widths (s).

| v_e | v_p | n_dt | argmax Δt | p_max | peak high | boundary | shifted | empirical window | emp width (s) | Wilson window | Wilson width (s) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 5.5 | 1.00 | 6 | +0.25 +0.5 +0.75 | 1.000 | 1 | 0 | 1 | [+0,+0.75] | 1.00 | [+0,+0.75] | 1.00 |
| 5.5 | 1.50 | 8 | +0.75 | 1.000 | 1 | 0 | 1 | [+0.5,+0.75] [+1.5,+1.5] | 0.75 | [+0.75,+0.75] | 0.25 |
| 5.5 | 3.00 | 8 | +0.5 +0.75 +1 | 1.000 | 1 | 0 | 1 | [+0.5,+1] | 0.75 | [+0.5,+1] | 0.75 |
| 6.0 | 1.00 | 6 | +0.25 +0.5 | 1.000 | 1 | 0 | 1 | [+0,+0.75] | 1.00 | [+0,+0.75] | 1.00 |
| 6.0 | 1.50 | 8 | +0.5 | 1.000 | 1 | 0 | 0 | [+0.25,+0.75] | 0.75 | [+0.5,+0.75] | 0.50 |
| 6.0 | 3.00 | 8 | +0.5 +0.75 | 1.000 | 1 | 0 | 1 | [+0.25,+1] | 1.00 | [+0.25,+1] | 1.00 |
| 6.5 | 1.00 | 6 | +0.25 +0.5 +0.75 | 1.000 | 1 | 0 | 1 | [+0,+0.75] | 1.00 | [+0.25,+0.75] | 0.75 |
| 6.5 | 1.50 | 9 | +1 | 1.000 | 1 | 0 | 0 | [+0.5,+1] | 0.75 | [+0.5,+1] | 0.75 |
| 6.5 | 3.00 | 8 | +0.75 +1 +1.25 | 1.000 | 1 | 0 | 1 | [+0.5,+1.25] | 1.00 | [+0.75,+1.25] | 0.75 |
| 7.0 | 1.00 | 6 | +0.25 +0.5 +0.75 | 1.000 | 1 | 0 | 1 | [+0,+0.75] | 1.00 | [+0.25,+0.75] | 0.75 |
| 7.0 | 1.50 | 9 | +0.75 | 1.000 | 1 | 0 | 1 | [+0.5,+1] | 0.75 | [+0.75,+1] | 0.50 |
| 7.0 | 3.00 | 8 | +0.75 +1 | 1.000 | 1 | 0 | 1 | [+0.5,+1.25] | 1.00 | [+0.5,+1] | 0.75 |
| 7.5 | 1.00 | 9 | +0.5 +0.75 +1 | 1.000 | 1 | 0 | 1 | [+0,+0] [+0.5,+1] | 1.00 | [+0.5,+1] | 0.75 |
| 7.5 | 1.50 | 14 | +0.75 +1 | 1.000 | 1 | 0 | 1 | [+0.75,+1.25] | 0.75 | [+0.75,+1.25] | 0.75 |
| 7.5 | 2.00 | 9 | +1 | 1.000 | 1 | 0 | 0 | [+1,+1] | 0.25 | [+1,+1] | 0.25 |
| 7.5 | 2.50 | 9 | +1 | 1.000 | 1 | 0 | 0 | [+1,+1] [+1.5,+1.5] | 0.50 | [+1,+1] | 0.25 |
| 7.5 | 3.00 | 11 | +1 +1.25 | 1.000 | 1 | 0 | 1 | [+0.75,+1.5] | 1.00 | [+0.75,+1.5] | 1.00 |
| 8.0 | 1.00 | 8 | +1.25 +1.5 +1.75 | 1.000 | 1 | 0 | 1 | [+0.5,+0.5] [+1,+2] | 1.50 | [+0.5,+0.5] [+1,+1.75] | 1.25 |
| 8.0 | 1.50 | 11 | +1.75 +2 | 1.000 | 1 | 0 | 1 | [+1.25,+2] | 1.00 | [+1.25,+2] | 1.00 |
| 8.0 | 2.00 | 10 | +2 | 1.000 | 1 | 0 | 1 | [+1.5,+2.25] | 1.00 | [+1.75,+2.25] | 0.75 |
| 8.0 | 2.50 | 10 | +1.75 +2 | 1.000 | 1 | 0 | 1 | [+1.5,+2.25] | 1.00 | [+1.75,+2.25] | 0.75 |
| 8.0 | 3.00 | 11 | +2 | 1.000 | 1 | 0 | 1 | [+1.5,+2.25] | 1.00 | [+1.75,+2.25] | 0.75 |

### 3.1 Extension cells (+1.5…+2.25 s, VAD k/n)

| v_e | v_p | +1 | +1.25 | +1.5 | +1.75 | +2 | +2.25 | +2.5 |
|---|---|---|---|---|---|---|---|---|
| 7.5 | 1.00 | 5/5 | 0/5 | 0/5 | 0/5 | 0/5 | 0/5 | - |
| 7.5 | 1.50 | 10/10 | 6/10 | 0/25 | 0/5 | 0/5 | 0/5 | - |
| 7.5 | 2.00 | 5/5 | - | 0/5 | 0/5 | 0/5 | 0/5 | - |
| 7.5 | 2.50 | 5/5 | - | 2/5 | 0/5 | 0/5 | 0/5 | - |
| 7.5 | 3.00 | 20/20 | 5/5 | 9/20 | 0/5 | 0/5 | 0/5 | - |
| 8.0 | 1.00 | 19/20 | 5/5 | 5/5 | 5/5 | 2/5 | 0/5 | - |
| 8.0 | 1.50 | 0/5 | 8/10 | 15/20 | 5/5 | 5/5 | 0/5 | - |
| 8.0 | 2.00 | 0/5 | - | 1/5 | 4/5 | 5/5 | 3/5 | 0/5 |
| 8.0 | 2.50 | 0/5 | - | 2/5 | 5/5 | 5/5 | 3/5 | 0/5 |
| 8.0 | 3.00 | 0/20 | 0/5 | 2/5 | 4/5 | 5/5 | 4/5 | 0/5 |

![danger surface](../ghost_pedestrian_v5c/results/figures/publication/fig4a_danger_phase_surface.png)

![max rate](../ghost_pedestrian_v5c/results/figures/publication/fig4b_max_rate.png)

![window width](../ghost_pedestrian_v5c/results/figures/publication/fig4c_window_width.png)

![intervals](../ghost_pedestrian_v5c/results/figures/publication/fig4d_window_intervals.png)

## 4. V5-C4 — LEAD local structure and connection paths

### 4.1 C4-A local grid around B

v_e ∈ {7.375, 7.5, 7.625, 7.75}, v_p ∈ {1.25, 1.5, 1.75}, Δt ∈ {−1, −0.875, −0.75}; 28 of 36 cells are feasible (v_p = 1.25 with Δt = −1 and −0.875 needs a release before handover) and 50 historical runs are reused. Local-grid connectivity (high cells only):

```
C4A lead rule=6 high_nodes=2 comps=2 sizes=1,1
C4A lead rule=18 high_nodes=2 comps=1 sizes=2
C4A lead rule=26 high_nodes=2 comps=1 sizes=2
```

| v_e | v_p | dt | feasible | n | k | rate | class20 |
|---|---|---|---|---|---|---|---|
| 7.375 | 1.25 | -1.000 | 0 | 0 | 0 |  | untested |
| 7.375 | 1.25 | -0.875 | 0 | 0 | 0 |  | untested |
| 7.375 | 1.25 | -0.750 | 1 | 5 | 1 | 0.200 | uncertain |
| 7.375 | 1.50 | -1.000 | 1 | 20 | 0 | 0.000 | low |
| 7.375 | 1.50 | -0.875 | 1 | 10 | 0 | 0.000 | uncertain |
| 7.375 | 1.50 | -0.750 | 1 | 10 | 0 | 0.000 | uncertain |
| 7.375 | 1.75 | -1.000 | 1 | 5 | 0 | 0.000 | uncertain |
| 7.375 | 1.75 | -0.875 | 1 | 5 | 0 | 0.000 | uncertain |
| 7.375 | 1.75 | -0.750 | 1 | 5 | 0 | 0.000 | uncertain |
| 7.500 | 1.25 | -1.000 | 0 | 0 | 0 |  | untested |
| 7.500 | 1.25 | -0.875 | 0 | 0 | 0 |  | untested |
| 7.500 | 1.25 | -0.750 | 1 | 5 | 0 | 0.000 | uncertain |
| 7.500 | 1.50 | -1.000 | 1 | 25 | 12 | 0.480 | high |
| 7.500 | 1.50 | -0.875 | 1 | 15 | 0 | 0.000 | uncertain |
| 7.500 | 1.50 | -0.750 | 1 | 15 | 0 | 0.000 | uncertain |
| 7.500 | 1.75 | -1.000 | 1 | 5 | 0 | 0.000 | uncertain |
| 7.500 | 1.75 | -0.875 | 1 | 5 | 0 | 0.000 | uncertain |
| 7.500 | 1.75 | -0.750 | 1 | 5 | 0 | 0.000 | uncertain |
| 7.625 | 1.25 | -1.000 | 0 | 0 | 0 |  | untested |
| 7.625 | 1.25 | -0.875 | 0 | 0 | 0 |  | untested |
| 7.625 | 1.25 | -0.750 | 1 | 5 | 0 | 0.000 | uncertain |
| 7.625 | 1.50 | -1.000 | 1 | 25 | 0 | 0.000 | low |
| 7.625 | 1.50 | -0.875 | 1 | 15 | 7 | 0.467 | high |
| 7.625 | 1.50 | -0.750 | 1 | 15 | 0 | 0.000 | uncertain |
| 7.625 | 1.75 | -1.000 | 1 | 5 | 2 | 0.400 | uncertain |
| 7.625 | 1.75 | -0.875 | 1 | 5 | 0 | 0.000 | uncertain |
| 7.625 | 1.75 | -0.750 | 1 | 5 | 0 | 0.000 | uncertain |
| 7.750 | 1.25 | -1.000 | 0 | 0 | 0 |  | untested |
| 7.750 | 1.25 | -0.875 | 0 | 0 | 0 |  | untested |
| 7.750 | 1.25 | -0.750 | 1 | 10 | 1 | 0.100 | uncertain |
| 7.750 | 1.50 | -1.000 | 1 | 20 | 0 | 0.000 | low |
| 7.750 | 1.50 | -0.875 | 1 | 5 | 0 | 0.000 | uncertain |
| 7.750 | 1.50 | -0.750 | 1 | 5 | 1 | 0.200 | uncertain |
| 7.750 | 1.75 | -1.000 | 1 | 5 | 0 | 0.000 | uncertain |
| 7.750 | 1.75 | -0.875 | 1 | 5 | 0 | 0.000 | uncertain |
| 7.750 | 1.75 | -0.750 | 1 | 5 | 0 | 0.000 | uncertain |

![B zoom](../ghost_pedestrian_v5c/results/figures/publication/fig5_lead_B_zoom.png)

### 4.2 C4-B connection-path top-ups

| v_e | v_p | dt | n | k | rate | Wilson lo | Wilson hi | class20 |
|---|---|---|---|---|---|---|---|---|
| 7.0 | 1.5 | -0.5 | 60 | 21 | 0.350 | 0.2417 | 0.4764 | high |
| 7.0 | 2.0 | -0.5 | 20 | 16 | 0.800 | 0.584 | 0.9193 | high |
| 8.0 | 1.5 | -0.5 | 20 | 2 | 0.100 | 0.0279 | 0.301 | uncertain |
| 7.5 | 1.5 | -0.5 | 20 | 0 | 0.000 | 0.0 | 0.1611 | low |
| 7.5 | 2.0 | -1.0 | 20 | 0 | 0.000 | 0.0 | 0.1611 | low |
| 7.5 | 2.0 | -0.5 | 20 | 0 | 0.000 | 0.0 | 0.1611 | low |

### 4.3 C4-C connection-edge midpoints

| model | v_e | v_p | dt | n | k | rate | class20 |
|---|---|---|---|---|---|---|---|
| vad | 6.0 | 1.25 | 0.5 | 5 | 5 | 1.000 | high |
| vad | 6.5 | 1.75 | 1.0 | 5 | 4 | 0.800 | high |
| vad | 7.5 | 2.25 | 1.0 | 5 | 5 | 1.000 | high |
| lead | 6.0 | 2.25 | -1.0 | 5 | 5 | 1.000 | high |
| lead | 7.0 | 2.75 | -0.5 | 5 | 3 | 0.600 | high |
| lead | 7.75 | 3.0 | 0.0 | 5 | 4 | 0.800 | high |

Each midpoint was sampled at the midpoint of an edge between two adjacent confirmed-high base cells (VAD: (6,1,0.5)–(6,1.5,0.5), (6.5,1.5,1)–(6.5,2,1), (7.5,2,1)–(7.5,2.5,1); LEAD: (6,2,−1)–(6,2.5,−1), (7,2.5,−0.5)–(7,3,−0.5), (7.5,3,0)–(8,3,0)). They are analysed as an independent local resolution and are not merged into the base-grid adjacency.

### 4.4 Base-grid connectivity after top-ups (separate from refined grids)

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

## 5. V5-C5 — model comparison

| v_e | v_p | dt | LEAD k | LEAD n | LEAD rate | LEAD class | VAD k | VAD n | VAD rate | VAD class |
|---|---|---|---|---|---|---|---|---|---|---|
| 6.000 | 1.500 | -1.000 | 20 | 20 | 1.000 | high | 0 | 20 | 0.000 | low |
| 6.000 | 2.500 | -0.500 | 20 | 20 | 1.000 | high | 0 | 20 | 0.000 | low |
| 7.000 | 1.500 | +1.000 | 0 | 20 | 0.000 | low | 9 | 20 | 0.450 | high |
| 7.500 | 1.500 | -1.000 | 12 | 25 | 0.480 | high | 0 | 20 | 0.000 | low |
| 7.500 | 1.500 | +0.000 | 7 | 20 | 0.350 | uncertain | 0 | 20 | 0.000 | low |
| 7.500 | 1.500 | +0.500 | 0 | 20 | 0.000 | low | 3 | 20 | 0.150 | uncertain |
| 7.500 | 3.000 | +1.000 | 0 | 20 | 0.000 | low | 20 | 20 | 1.000 | high |
| 8.000 | 1.500 | +1.500 | 0 | 20 | 0.000 | low | 15 | 20 | 0.750 | high |

Base-grid overlap after V5-C:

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

![overlay](../ghost_pedestrian_v5c/results/figures/publication/fig6a_overlay.png)

![difference](../ghost_pedestrian_v5c/results/figures/publication/fig6b_difference.png)

## 6. Discovery capability by dimensionality and resolution

| reference | design | n ref | covered | R |
|---|---|---|---|---|
| base_coarse | 1-D lines | 70 | 6 | 0.086 |
| base_coarse | all 2-D planes | 70 | 39 | 0.557 |
| base_coarse | 3-D coarse (V5) | 70 | 70 | 1.000 |
| base_coarse | 3-D refined (V5-C) | 70 | 70 | 1.000 |
| all_refined | 1-D lines | 159 | 6 | 0.038 |
| all_refined | all 2-D planes | 159 | 79 | 0.497 |
| all_refined | 3-D coarse (V5) | 159 | 70 | 0.440 |
| all_refined | 3-D refined (V5-C) | 159 | 159 | 1.000 |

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

Yield figures compare stages with different budgets and are descriptive only. `base_coarse` is the 68 base-grid high cells; `all_refined` adds all high cells found at any resolution.

![coverage](../ghost_pedestrian_v5c/results/figures/publication/fig7_resolution_coverage.png)

## 7. Publication figures

* `fig1_3d_rate` — measured 3-D collision rate, both models, static (PNG/PDF/SVG) and `interactive/fig1_3d_rate.html` (hover: k/n, Wilson, class, sources).
* `fig2a_components_3d`, `fig2b_voxels_3d` — confirmed high nodes, component links and counts at 20/50/80 % for 6/18/26 neighbourhoods; voxel view (sampled cells only).
* `fig3_grid_*`, `fig3_stacked_*` — all 34 base-grid slices (small multiples with k/n; stacked views).
* `fig4a–d` — VAD danger phase, p*, window widths, interval plot.
* `fig5_lead_B_zoom` — LEAD local peak B with C4-A grid and C4-B cells.
* `fig6a_overlay`, `fig6b_difference` — model overlay and D map; `interactive/fig6_overlay.html` (three scenes, hover with k/n and D).
* `fig7_resolution_coverage` — coverage and yield by stage.
* `figS1_c2_offset_map` — C2 classification against corners.

## 8. Limitations

* 5 runs per base cell and per refined cell; Wilson lower ≥ 20 % needs 3/5, and 0/5 has upper 43 %. `uncertain` is not `low`.
* V5-C3 refinement covers only the 22 (v_e, v_p) pairs selected by the design (v_p 2 and 2.5 only at v_e 7.5/8); interpolation in figure 4a is a guide for the eye, not data.
* Window widths are discrete-grid estimates; the 0.25 s grid bounds the resolution of the ridge; ties are kept.
* Connectivity is graph connectivity on a sampled lattice; separate grids (base 0.5, C2 offset, C4-A 0.125/0.25, C4-C midpoints) are not mixed by index adjacency.
* C4-A omits the 8 infeasible cells (v_p = 1.25, Δt = −1/−0.875).
* The sensor collision label is conservative relative to oriented-box geometry; the two criteria are reported separately.
* ML risk prediction, dual-model behaviour reconstruction, adaptive search and a fourth variable are not part of this round.

## 9. Reproduction

`ghost_pedestrian_v5c/configs/` holds every manifest (`c1.csv` … `v5c_full.csv`); `scripts/gen_v5c.py` and `scripts/gen_c5c.py` rebuild them; `scripts/run_v5c_batch.sh` runs the closed loop; `scripts/v5c_finalize.sh` runs collect → database → analysis → figures → tables → this report. Raw runs: `~/Work/XXL/v5c_runs` (not in the repo).

