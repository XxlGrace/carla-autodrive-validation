# V5 — initial 3-D exploration of the failure domain

Protocol: V1.2 scheme D frozen at `b130736`; `T_approach = 3 s`, CARLA
0.9.16, Town05_Opt, 20 Hz, 25 s timeout, unchanged controller, weights,
map and tolerances; LEAD and VAD closed loop. This is the exploratory
3-D stage of `三维实验1`: merge every compatible 1-D/2-D run into one
`(v_e, v_p, Δt)` database, fill the untested cells to 5 valid runs, and
describe the 3-D failure domain. V5-C (local densification) and the
mechanism/ML stages are not started.

New runs: V5-Pilot 7, V5-A1 350, V5-A2 450 — 800 runs, 793 valid.
The merged database is 3270 runs (3232 valid); on the 3-D grid
(6 v_e × 5 v_p × 6 Δt = 180 configurations per model) 24 cells are
protocol-infeasible (12 per model: v_p = 1 with Δt = −1/−0.5), 335 of
the 336 feasible cells are tested (LEAD 168/168, VAD 167/168), and 2212
grid runs are valid. Three cells are below the 5-run target (§1.4).

## Executive summary

* **RQ1 — connectivity.** In 3-D the VAD confirmed high set
  (Wilson lower ≥ 20 %) is a **single 6/18/26-connected component of 38
  cells**; at 50 % it is one component under 18/26 (25 cells) and two
  (23 + 2) under 6-neighbourhood. The LEAD confirmed set at 20 % has
  **two components** under 18/26 (29 + 1; three, 25/4/1, under
  6-neighbourhood): a 29-cell main component containing
  A = (6, 1.5, −1) and the singleton B = (7.5, 1.5, −1); A and B are
  **not** connected under 6/18/26 in the confirmed graph. A and B do
  connect in the 50 % potential graph (upper bound ≥ 50 %, 54 cells)
  under 18/26, through cells that are uncertain at 50 %. The 20 %
  potential graph is one component for both models, but at 20 % a 0/5
  cell is still "uncertain" (upper 43 %), so that graph is close to
  trivial.
* **RQ2 — third variable.** Slices move and reconfigure. For the VAD the
  number of high cells by Δt is 0/0/2/16/17/3 for Δt = −1/−0.5/0/+0.5/
  +1/+1.5; the Jaccard between adjacent Δt slices is only 0.13/0.32/0.11.
  For the LEAD the high cells concentrate at Δt ≤ 0 (8/10/9 at
  −1/−0.5/0, 3 at +0.5, none at +1/+1.5).
* **RQ3 — regularity.** The VAD danger phase Δt*(v_e, v_p) is a regular
  surface: Δt* = +0.5 s at v_e = 5.5–6.0, +1 s at v_e = 6.5–7.5, +1.5 s
  at v_e = 8.0, with a secondary v_p shift (at v_e = 7.5, v_p = 1 has
  +0.5/+1 tie while v_p ≥ 2.5 has +1/+1.5 tie). The VAD band is one
  connected 3-D sheet, not a set of islands. The LEAD high set is not
  regular: an early cluster (Δt = −1…0, v_p 2–3, v_e 5.5–7.5) plus the
  isolated B cell and a high-speed corner at v_e = 8, Δt = 0…+0.5.
* **RQ4 — interaction.** The sign of the v_p effect depends on (v_e, Δt):
  at v_e = 7.5, Δt = +0.5 the VAD goes 20/20 at v_p = 1 to 0/20 at
  v_p = 3; at Δt = +1.5 the order flips (0/25 at v_p = 1.5, 9/20 at
  v_p = 3); the LEAD at v_e = 8, Δt = +0.5 is 12/25 at v_p = 1.5 and
  5/5 at v_p = 3.
* **RQ5 — model specificity.** On the 167 common tested cells the
  confirmed high sets are disjoint at 20 % and at 50 % (Jaccard 0.000;
  both-high 0; LEAD-only 30, VAD-only 38; D = p_LEAD − p_VAD has mean
  −0.035, median 0, 40 cells > +0.2, 43 cells < −0.2). The 2-D result
  is unchanged in 3-D: the two models fail in different places.
* **RQ6 — coverage.** Of the 30 LEAD 3-D high cells, the 1-D lines
  covered 5 (16.7 %) and all 2-D planes 14 (46.7 %); 3-D adds 16 cells
  (53.3 %). Of the 38 VAD 3-D high cells, 1-D covered 1 (2.6 %) and 2-D
  24 (63.2 %); 3-D adds 14 cells (36.8 %). The same cells that are
  "covered" are also "identified" from the 2-D-only repetitions.

## 1. V5-0 — database, feasibility and protocol audit

### 1.1 Grid and reuse

| variable | values | points |
|---|---|---|
| v_e | 5.5, 6, 6.5, 7, 7.5, 8 m/s | 6 |
| v_p | 1, 1.5, 2, 2.5, 3 m/s | 5 |
| Δt | −1, −0.5, 0, +0.5, +1, +1.5 s | 6 |

All compatible runs from V2-C, V3-A/B/C, V3-D (including E3-A/B/C/D),
V4-A/B/C and V5 are merged by `out_dir` (no run duplicated). A grid cell
with ≥ 5 valid runs is reused; cells with < 5 are topped up to 5 with
fresh seeds (800–1599). This leaves 160 untested feasible cells
(80 per model) → 800 new runs: V5-A1 (v_p = 1/1.5/3) 350, V5-A2
(v_p = 2/2.5) 450.

![3-D collision rate](../ghost_pedestrian_v5_3d/results/figures/v5_3d_rate.png)

The interactive version is `ghost_pedestrian_v5_3d/results/v5_3d_rate.html`
(Plotly, two scenes, hover gives the counts and Wilson class).

### 1.2 Feasibility mask

The pedestrian reaches the crossing 3 s after handover at Δt = 0
(`tp = 3 − OFF0(v_p)`, OFF0 = 0.4/1.15/1.55/1.75/1.9 s). The release must
not precede handover: `Δt ≥ −OFF0(v_p)`. At v_p = 1 that is Δt ≥ −0.4 s,
so Δt = −1 and −0.5 are infeasible. Across the two models 24 cells are
infeasible; they are flagged in `results/feasibility_mask.csv`
(`feasible=0`, `infeasible_reason=release_before_handover`) and are
neither safe nor failing. All 24 have zero valid runs.

### 1.3 Protocol audit (2212 grid-valid runs)

| check | result |
|---|---|
| grid runs valid / grid runs | 2212 / 2240 |
| v5 new runs valid / planned | 793 / 800 |
| handover speed mean (target 5.5/6/6.5/7/7.5/8) | 5.498/6.007/6.489/7.005/7.487/7.984 m/s |
| handover speed SD | ≤ 0.002 m/s |
| max abs p_error / release_lag / approach_time_error | 0.049 / 0.049 / 0.0492 m or s |
| XML with 2-decimal rounding (historical) | 100 runs |

The 2-decimal XML runs are kept with their true target values
(`v_ego_xml`, `delta_t_xml`, `xml_mismatch` columns in
`results/all_3d_runs.csv`); they are historical V2/V3 runs and are not
merged into neighbouring cells. Full per-run checks are in
`results/protocol_audit.csv`.

### 1.4 Cells below the 5-run target

| model | v_e | v_p | Δt | valid | reason |
|---|---|---|---|---|---|
| LEAD | 6.5 | 2.5 | +1.5 | 0/4 | one run failed the approach-time acceptance |
| LEAD | 8.0 | 3.0 | −1.0 | 0/4 | one run failed the approach-time acceptance |
| VAD | 8.0 | 2.5 | −1.0 | untested | 5 runs hit the wall-time guard; the retries could not start because another job on the shared GPU held 20 GB (CARLA OOM) |

Both LEAD cells are 0/4 (not high at any threshold); the missing VAD
cell is at Δt = −1, where every tested VAD cell is 0. The conclusions
below do not depend on them; they are reported as a limitation rather
than imputed.

## 2. Three-dimensional failure structure

| model | tested | high (lo ≥ 20 %) | uncertain | low (hi < 20 %) | high at 50 % | high at 80 % |
|---|---|---|---|---|---|---|
| LEAD | 168 | 30 | 132 | 6 | 15 | 2 |
| VAD | 167 | 38 | 120 | 9 | 25 | 1 |

![3-D Wilson class](../ghost_pedestrian_v5_3d/results/figures/v5_3d_class.png)

**LEAD.** The 30 confirmed high cells split into two mechanisms. (i) An
early cluster at Δt = −1/−0.5 with fast pedestrians and low-to-mid ego
speed: 6/1.5/−1 (20/20), 5.5–7/2.5–3/−0.5 (mostly 5/5), 6/2–3/−1 (5/5),
plus 7.5/1.5/−1 (12/25) as an isolated cell. (ii) A high-speed corner at
v_e = 8, Δt = 0…+0.5 (8/1.5/0 14/25, 8/1.5/+0.5 12/25, 8/2.5/+0.5 5/5,
8/3/+0.5 5/5) and the Δt = 0 ridge at v_e 6.5–7.5, v_p 2.5–3 (7.5/3/0
20/20, 7/2.5/0 5/5). No LEAD high cell has Δt ≥ +1.

**VAD.** The 38 confirmed high cells form the late band: no high cell
at Δt ≤ −0.5; 2 at Δt = 0 (5.5–6/1/0), 16 at +0.5, 17 at +1, 3 at +1.5
(7.5/3, 8/1, 8/1.5). The band shifts and narrows with speed: at v_e = 8
it sits only at +1.5 (5 cells: 5/5 at v_p = 1, 15/20 at v_p = 1.5,
1–2/5 for v_p ≥ 2), while at v_e = 5.5–6 it spans +0.5…+1.5 for some
v_p.

![components](../ghost_pedestrian_v5_3d/results/figures/v5_components.png)

## 3. Slices — how the failure region changes with the third variable

All 34 slices (5 v_p + 6 v_e + 6 Δt per model) are in
`ghost_pedestrian_v5_3d/results/figures/` (`v5_slice_vp*_*`,
`v5_slice_ve*_*`, `v5_slice_dt*_*`). Each shows k/n, untested cells as
"–", with a common 0–1 colour scale.

| model | slice |
|---|---|
| VAD | ![vp=1.5](../ghost_pedestrian_v5_3d/results/figures/v5_slice_vp1.5_vad.png) |
| LEAD | ![dt=+1](../ghost_pedestrian_v5_3d/results/figures/v5_slice_dtp1_lead.png) |

High-cell counts and adjacent-slice Jaccard (full table
`results/slice_analysis.csv`):

| model | axis | high cells per slice | Jaccard to previous slice |
|---|---|---|---|
| LEAD | v_p | 1, 6, 4, 9, 10 | –, 0.167, 0.667, 0.300, 0.727 |
| LEAD | v_e | 5, 6, 5, 4, 3, 7 | –, 0.833, 0.222, 0.500, 0.400, 0.111 |
| LEAD | Δt | 8, 10, 9, 3, 0, 0 | –, 0.200, 0.188, 0.200, 0.000, – |
| VAD | v_p | 11, 6, 6, 6, 9 | –, 0.308, 0.500, 0.714, 0.667 |
| VAD | v_e | 7, 7, 6, 7, 7, 4 | –, 0.750, 0.300, 0.625, 0.556, 0.222 |
| VAD | Δt | 0, 0, 2, 16, 17, 3 | –, –, 0.000, 0.125, 0.320, 0.111 |

The VAD region does not translate rigidly: the adjacent-slice Jaccard is
highest along v_p (0.3–0.7) and lowest along Δt (0.1–0.3), i.e. the band
keeps its shape across pedestrian speeds but reconfigures across Δt.
LEAD slices change even more (Jaccard 0.1–0.5 except at v_e = 5.5→6).

![movement](../ghost_pedestrian_v5_3d/results/figures/v5_slice_movement.png)

## 4. VAD danger-phase surface Δt*(v_e, v_p)

Δt* is the tested Δt with the highest collision rate for each
(v_e, v_p); ties are all kept (`results/danger_windows.csv`, with the
high intervals and widths).

![ridge](../ghost_pedestrian_v5_3d/results/figures/v5_danger_ridge.png)

* **v_e = 5.5:** Δt* = +0.5 for every v_p.
* **v_e = 6.0:** Δt* = +0.5 for v_p ≤ 2.5; +0.5/+1 tie at v_p = 3.
* **v_e = 6.5 and 7.0:** Δt* = +0.5 at v_p = 1, +1 for v_p ≥ 1.5.
* **v_e = 7.5:** Δt* = +0.5/+1 tie at v_p = 1, +1 at v_p = 1.5–2.0,
  +1/+1.5 tie at v_p = 2.5–3.0.
* **v_e = 8.0:** Δt* = +1.5 for every v_p.

So the ridge has a dominant v_e slope (+0.5 s per +1.0–1.5 m/s) and a
weaker v_p slope that pushes the phase later for faster pedestrians at
intermediate speeds. Window width is not constant: at v_e = 5.5 the high
set spans +0.5…+1.5 (three Δt steps) for v_p = 2, while at v_e = 7.5–8
it is mostly one Δt step (width 0.5 s; the exceptions are v_p = 3 at
7.5 and v_p = 1 at 8). Several cells have two separated high intervals
(recorded separately in `danger_windows.csv`), e.g. LEAD 5.5/1.5/… has
−1 and +0.5, and VAD 5.5/1.5/… has +0.5 and +1.5.

## 5. Connectivity — can the LEAD islands connect in 3-D?

Full table: `results/components_3d.txt`. Confirmed = Wilson lower ≥ τ;
potential = Wilson upper ≥ τ (high + uncertain).

| model | τ | rule | set | nodes | comps | sizes | A–B |
|---|---|---|---|---|---|---|---|
| LEAD | 0.2 | 6 | confirmed | 30 | 3 | 25, 4, 1 | diff |
| LEAD | 0.2 | 18 | confirmed | 30 | 2 | 29, 1 | diff |
| LEAD | 0.2 | 26 | confirmed | 30 | 2 | 29, 1 | diff |
| LEAD | 0.2 | 6/18/26 | potential | 162 | 1 | 162 | same |
| LEAD | 0.5 | 6 | confirmed | 15 | 2 | 13, 2 | B out |
| LEAD | 0.5 | 18/26 | confirmed | 15 | 1 | 15 | B out |
| LEAD | 0.5 | 6 | potential | 54 | 8 | 43, 4, 2, 1… | diff |
| LEAD | 0.5 | 18/26 | potential | 54 | 1 | 54 | same |
| LEAD | 0.8 | 18/26 | confirmed | 2 | 2 | 1, 1 | A only |
| VAD | 0.2 | 6/18/26 | confirmed | 38 | 1 | 38 | – |
| VAD | 0.2 | 6/18/26 | potential | 158 | 1 | 158 | – |
| VAD | 0.5 | 6 | confirmed | 25 | 2 | 23, 2 | – |
| VAD | 0.5 | 18/26 | confirmed | 25 | 1 | 25 | – |
| VAD | 0.5 | 18/26 | potential | 53 | 1 | 53 | – |
| VAD | 0.8 | 6/18/26 | confirmed | 1 | 1 | 1 | – |

**LEAD A = (6, 1.5, −1) and B = (7.5, 1.5, −1).** A lies in the 29-cell
main component (it connects through the early cluster at v_p 2–3,
Δt = −1…0 and along the Δt = 0 ridge to the v_e = 8 corner). B is the
isolated singleton at τ = 20 % for every neighbourhood: all its grid
neighbours are non-high (mostly 0/5; one 1/30 and one 1/5). The closest
is 7.0/1.5/−0.5 at 9/30 (rate 30 %, Wilson lower 16 %, uncertain), a
diagonal neighbour of B. In the confirmed graph the two historical islands therefore
remain **disconnected** in 3-D at the 20 % level. They connect only in
the 50 % potential graph under 18/26 neighbourhood — i.e. through cells
whose 5-run Wilson upper bound still reaches 50 % (e.g. 2/5 and 3/5
cells). The 20 % potential graph connects trivially because 0/5 has
upper 43 %; it is not evidence of a real channel.

**VAD.** All 38 confirmed cells are one component already at 6-neigh.
Unlike the LEAD, the 2-D late band is not a collection of islands: the
3-D grid joins them through the intermediate pedestrian speeds.

If A and B connect only in the potential graph at 50 %, the next round
(V5-C) should densify the 18/26 potential path between A and B rather
than the whole box.

## 6. Model specificity in 3-D

On the 167 cells tested by both models (`results/overlap_cells.csv`):

| statistic | value |
|---|---|
| Jaccard of confirmed high sets, τ = 20 % | 0.000 |
| Jaccard of confirmed high sets, τ = 50 % | 0.000 |
| both high at 20 % / at 50 % | 0 / 0 |
| LEAD only at 20 % / VAD only at 20 % | 30 / 38 |
| Jaccard of rate ≥ 20 % sets | 0.101 |
| mean / median D = p_LEAD − p_VAD | −0.035 / 0.000 |
| cells with D > +0.2 / D < −0.2 | 40 / 43 |

![overlay](../ghost_pedestrian_v5_3d/results/figures/v5_overlay.png)

![difference](../ghost_pedestrian_v5_3d/results/figures/v5_overlap_diff.png)

The spatial segregation is complete at the 20 % and 50 % Wilson levels:
the LEAD fails early (Δt ≤ 0 plus the v_e = 8 late corner), the VAD fails
late (Δt ≥ +0.5). Mean D is near zero because the two models are high
in different regions, not because one model is uniformly safer.

## 7. What the 1-D and 2-D designs missed

Definitions: H3 = confirmed high cells (Wilson lower ≥ τ) on the 3-D
grid. 1-D lines = the three V2/V3 sweeps (v_e line at v_p = 1.5,
Δt = −1; Δt line at v_e = 7.5, v_p = 1.5; v_p line at v_e = 7.5,
Δt = 0). 2-D planes = v_e = 7.5, Δt = 0, v_p = 1.5, and for the VAD
Δt = +1. "Covered" = cell lies in the design; "identified" = also has
non-V5 runs with Wilson lower ≥ τ.

| model | τ | design | n(H3) | covered | R | identified | R_ident |
|---|---|---|---|---|---|---|---|
| LEAD | 0.2 | 1-D lines | 30 | 5 | 0.167 | 5 | 0.167 |
| LEAD | 0.2 | all 2-D planes | 30 | 14 | 0.467 | 14 | 0.467 |
| LEAD | 0.2 | 3-D reference | 30 | 30 | 1.000 | 30 | 1.000 |
| LEAD | 0.5 | 1-D lines | 15 | 2 | 0.133 | 2 | 0.133 |
| LEAD | 0.5 | all 2-D planes | 15 | 4 | 0.267 | 4 | 0.267 |
| VAD | 0.2 | 1-D lines | 38 | 1 | 0.026 | 1 | 0.026 |
| VAD | 0.2 | all 2-D planes | 38 | 24 | 0.632 | 24 | 0.632 |
| VAD | 0.5 | 1-D lines | 25 | 1 | 0.040 | 1 | 0.040 |
| VAD | 0.5 | all 2-D planes | 25 | 15 | 0.600 | 15 | 0.600 |

![coverage](../ghost_pedestrian_v5_3d/results/figures/v5_coverage.png)

Adding the third dimension found 16 new LEAD high cells (53 % of the
3-D high set) and 14 new VAD high cells (37 %). The 2-D designs did not
fail to *identify* cells they covered — every covered high cell was
already high from its 2-D repetitions — they failed to *cover* almost
half (LEAD) to a third (VAD) of the 3-D high set. The coverage is
threshold-dependent: at τ = 50 % the 2-D design finds only 27 % of the
LEAD and 60 % of the VAD high cells.

## 8. Representative trajectories

![trajectories](../ghost_pedestrian_v5_3d/results/figures/v5_trajectories.png)

Four cells: LEAD (6, 1.5, −1) (20/20), LEAD (7.5, 1.5, −0.5) (0/5),
VAD (7.5, 1.5, +1) (10/10), VAD (8, 3, 0) (0/5). Dashed line = handover,
dotted = collision. The LEAD early cell meets the pedestrian at 7.5–8.0
m/s (20/20); the safe LEAD at (7.5, 1.5, −0.5) slows to 6.1–7.3 m/s.
The VAD late-band collision happens at 7.2–8.4 m/s — the VAD keeps its
speed and drives into the late pedestrian — while the safe VAD at
(8, 3, 0) brakes to ≤ 3.7 m/s (one run to 0) and lets the pedestrian
pass. Collision in the late band is therefore a go-fast outcome, not a
slow arrival; consistent with the V4 pass-speed split (safe VAD median
3.1 m/s, collisions 7.2 m/s).

## 9. Limitations

* Cell size is 5 runs on the 3-D grid. Wilson lower ≥ 20 % needs 3/5;
  a 0/5 cell has upper 43 % and is "uncertain", not low. "Confirmed
  high" and "potential" graphs are separated for this reason; statements
  about low regions rest on the historical 20–30-run cells.
* Three cells are below the 5-run target (§1.4), one VAD cell is
  untested because the shared GPU was occupied by another job.
* Connectivity is graph connectivity on a 0.5 m/s / 0.5 s grid with
  6/18/26 neighbourhoods. "Not connected" means not connected at this
  resolution and threshold, not topological disconnection.
* The grid is coarse; the historical 0.25/0.125 refinements (7.625/−0.875
  etc.) are outside the 3-D grid and not used here. V5-C densification
  is not started.
* Coverage is relative to the measured 3-D reference set H3, not to all
  real dangerous scenes.
* The sensor collision label under-reports shallow oriented overlaps
  (V3-D P5), so absolute rates are conservative.
* The LEAD cells 6.5/2.5/+1.5 and 8/3/−1 have 4 valid runs; the two
  failed runs were rejected by the approach-time acceptance.

## 10. Reproduction

```
ghost_pedestrian_v5_3d/
  configs/  v5all.csv v5a1.csv v5a2.csv pilot.csv feasibility_grid.csv
  scripts/  gen_v5.py run_v5.py run_v5_batch.sh collect_v5.py
            build_v5_db.py v5_common.py v5_analysis.py v5_figs.py
            v5_tables.py split_sets.py finalize_v5.sh
  results/  all_3d_runs.csv all_3d_cells.csv feasibility_mask.csv
            protocol_audit.csv danger_windows.csv slice_analysis.csv
            components_3d.txt overlap_3d.txt overlap_cells.csv
            coverage_comparison.csv v5_tables.md v5_summary.json
            v5_3d_rate.html figures/ pilot/ v5a1/ v5a2/
```

Raw runs: `~/Work/XXL/v5_3d_runs` (routes, runs, logs; not in the
repo). Pipeline: `gen_v5.py` → `run_v5_batch.sh` →
`collect_v5.py` → `build_v5_db.py` → `v5_analysis.py` → `v5_figs.py`
→ `v5_tables.py` (wrapper `finalize_v5.sh`).
