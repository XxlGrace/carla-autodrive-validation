# V3-C — data consolidation, densification and mechanism

Protocol: scheme D frozen at `b130736`; T_approach = 3 s, v_p = 1.5 m/s,
20 Hz, 25 s timeout, no changes to the controller, weights, map, tolerances
or the v_e–d_0 coupling. All V3-C runs were generated with the same
`ghost_pedestrian_v12.py` installed in both code trees. History is never
overwritten: V2/V3 results stay in place, V3-C writes a new tree.

## Executive summary

* **P0.** The V2-C/V3-A/V3-B merge gives 1210 runs (1199 valid); V3-C
  adds 350 formal and 60 diagnostic runs. Keying by `out_dir` (not
  `run_id`) corrects the observed-set Jaccard to **0.0870** (LEAD 15,
  VAD 10, intersection 2); the high-set Jaccard remains **0** at
  20/50/80 %. 11 P0 runs are invalid (0 of the 350 new); 100 older
  3-decimal labels were written with 2 decimals (≤0.005). Every
  collision is a pedestrian collision (219 P0, 280 after C; 249 in the
  vp=1.5 2-D subset).
* **C1.** At v_e = 7.0 m/s the 0.5-step row hid a **75 % cell at
  Δt = −0.25** (15/20, Wilson 53–89 %); the ridge is one 0.25 s cell
  wide (0/20 at +0.25, 3/30 at 0, 30 % at −0.5). The supplementary seed
  check gives 6/10 (combined 21/30 = 70 %), with a seed-block range of
  40–80 %.
* **C2.** The VAD late band is a **diagonal strip, not a rectangle**:
  (6.5,+0.75) 9/10, (7,+1.25) 0/10 (a local hole), (8,+1.25) 8/10,
  (8,+1.5) 15/20. Adding these cells merges the base 6×6 VAD high set
  into one connected band. LEAD is 0/10–0/30 at all four cells.
* **C3.** The (7.5,−1) peak is 10/20 (D4 5/10); it has a **diagonal
  shoulder at (7.625,−0.875) 4/10**, while the 7.375 edge and the −0.75
  row are 0. A 0.125 m/s × 0.25 s scan is needed to see it.
* **D1–D3.** Collisions are go-mode runs with <1 s brake dose before the
  zone and a reaction window of ≈ −0.4…+0.5 s. Above 2 s of brake dose,
  **0/395** runs collide; collisions that stop do so within 0.5 m of the
  line, safe yields 3–25 m back.
* **D4.** The C3 peak and its v-edges reproduce (5/10, 0/10, 0/10);
  the 5-run base cells are fragile: (8,0) 5/5 → 4/10 and VAD
  (6.5,+0.5) 3/5 → 2/10. A 5/5 cell is a high-risk cell, not a
  deterministic 100 % rate.
* **Bottom line.** The 2-D map is a set of narrow, model-specific
  islands/diagonal bands created by the controller's go/yield decision.
  A 0.5-step scan and a 1-D slice can both miss a 50–75 % cell; safety
  claims at a single (v_e, Δt) need the local mode (brake dose / stop
  margin) and a seed-sensitivity check.

## 1. P0: one compatible 2-D database

### 1.1 Sources

| source | runs | valid | role |
|---|---|---|---|
| V2-C merged | 900 | 889 | 1-D scans, v_e–d_0 coupling, fine late-phase points |
| V3-A | 250 | 250 | 6×6 base grid, 25 new cells/model |
| V3-B | 60 | 60 | −0.75/+0.75 connection cells |
| V3-C new | 350 + 60 | 350 + 60 | C1/C2/C3 (formal) + D4/D4b (diagnostic) |

`results/v3c/all_compatible_runs.csv` keeps one row per **out_dir** and
tags every row with its source. `all_2d_cells.csv` aggregates by
(model, v_e, Δt, v_p); `config_audit.csv` keeps the run ids and invalid
reasons per cell.

### 1.2 What the audit found

* **`run_id` is not unique across models.** In the V2-C merged file 420
  ids occur twice (LEAD and VAD); V3-A repeats 125. A first-pass dedupe by
  `run_id` silently deleted 420 VAD runs and made VAD's observed set
  empty. The V3-C database keys runs by absolute output directory instead.
  This is the direct cause of the old report's “Jaccard = 0” for the
  any-collision sets.
* **Invalid runs:** 11/1210 in the P0 baseline (10 `lateral`, 1
  `approach_time_error`); the 350 formal V3-C runs are all valid. Invalid
  rows are kept in the audit and excluded from denominators.
* **Route-XML rounding:** 100 V2-C refinement runs were labelled with
  3-decimal coordinates (e.g. Δt = +0.625, v_e = 7.625) but the V1.2
  writer emitted `%+.2f` (`+0.62`, `7.62`). The actual XML value is now
  stored as `dt_xml` / `v_xml` with an `xml_mismatch` flag. The error is
  ≤ 0.005 s or 0.005 m/s, i.e. a tenth of one 20 Hz frame; V3-C writes
  3 decimals for C3. The six base-grid columns and rows are unaffected.
* **All 219 P0 collisions are pedestrian collisions** (no other object
  is hit); one run times out at 25 s. After C1/C2/C3 the formal database
  has 280 collisions, still all pedestrian (249 in the vp=1.5 2-D subset). “Any collision” and “pedestrian
  collision” therefore coincide, and the any-collision map is reported
  only to document the correction.

### 1.3 Corrected set overlap (base 6×6 grid)

Observed sets (any collision in the cell):

* LEAD 15 cells: (5.5,−1) (5.5,+0.5) (6,−1) (6.5,−1) (6.5,−0.5)
  (6.5,+0.5) (7,−1) (7,−0.5) (7,0) (7.5,−1) (7.5,0) (7.5,+1.5)
  (8,−0.5) (8,0) (8,+0.5)
* VAD 10 cells: (5.5,+0.5) (5.5,+1.5) (6,+0.5) (6.5,+0.5) (6.5,+1)
  (7,+0.5) (7,+1) (7.5,+0.5) (7.5,+1) (8,+1.5)
* Intersection 2: (5.5,+0.5), (6.5,+0.5). Union 23.
  **J = 2/23 = 0.0870**, not 0. The previous 0 was the *high-set*
  Jaccard, which remains 0.

| level | LEAD | VAD | ∩ | ∪ | J |
|---|---|---|---|---|---|
| observed | 15 | 10 | 2 | 23 | 0.0870 |
| high 20% | 6 | 6 | 0 | 12 | 0 |
| high 50% | 3 | 3 | 0 | 6 | 0 |
| high 80% | 1 | 0 | 0 | 1 | 0 |

High sets: LEAD 20% = (5.5,−1) (6,−1) (6.5,−0.5) (7.5,−1) (8,0)
(8,+0.5); VAD 20% = (6,+0.5) (6.5,+0.5) (6.5,+1) (7,+1) (7.5,+1)
(8,+1.5). At 50%: LEAD (6,−1) (8,0) (8,+0.5); VAD (6,+0.5) (6.5,+1)
(7.5,+1). At 80%: LEAD (6,−1) only; VAD none.

### 1.4 Components

4-neighbour components of the 20% high set: LEAD 4 components
(sizes 2,2,1,1; the 6 m/s and 7.5 m/s groups are not connected),
VAD 2 components (5,1; the 6–7.5 m/s late band is connected, 8/+1.5 is
separate). With 8 neighbours LEAD has 3 components and VAD 1. The
“possible” map (high + uncertain) joins everything at 20%, so
connectedness of the uncertain fringe is not evidence of a single
mechanism.

### 1.5 The v_p axis already present in V2-C

V2-C also contains a pedestrian-speed scan at v_e = 7.5 m/s, Δt = 0
(v_p = 1.0…3.0, 5 runs each). It is kept under `space = vp_dt` and is not
part of the v_e×Δt maps, but it already shows the timing mechanism:
LEAD rises from 3/5 at v_p = 1.0 to 5/5 at v_p ≥ 2.25, while VAD stays
0/5 for v_p ≥ 1.25 (2/5 only at v_p = 1.0). A faster pedestrian spends
less time in the lane, but reaches the ego's path earlier at a given
release phase; for LEAD this moves the reaction window into the hazard
band, for VAD it does not. With n = 5 per point this is supporting
evidence only, not a second map.

## 2. Methods added in this round

### 2.1 Outcomes and uncertainty

A run is valid only if handover succeeded, no initial collision occurred,
the pedestrian was released within 0.10 s of plan, P was hit within 0.10 s,
the handover speed error ≤ 0.10 m/s, the position error ≤ 5 % of v_e + 2 cm,
the approach-time error ≤ 0.05 s, |lateral| ≤ 0.10 m, the heading error
≤ 1°, there was no post-handover override, and the trace has ≥ 20 records.
The primary outcome is the CARLA collision sensor event whose other actor is
the walker; 219/1210 P0 runs are collisions (280/1560 after C; the
vp=1.5 2-D subset has 249/1480) and every collision is a pedestrian
collision. Rates are k/n with Wilson 95 % intervals. A cell is
*high* at τ when the Wilson lower bound ≥ τ, *low* when the upper bound < τ,
otherwise *uncertain*; no interpolation or smoothing is used anywhere.

### 2.2 Set overlap and components

For the base 6×6 grid we report both the *observed* sets (any collision in
the cell) and the *high* sets at 20/50/80 %. Jaccard J = |A∩B| / |A∪B|.
Components use 4- and 8-neighbour adjacency in the (v_e, Δt) index grid;
the “possible” map adds uncertain cells to the high set.

### 2.3 Independent behaviour features

Features are computed from the trace and the summary only, without using
the collision label: speed at handover v0; Δv at 0.5/1.0 s; maximum
acceleration in the first second; first and sustained brake (smoothed
applied brake, 0.25 s window); front-bumper distance to the crossing line
at brake onset; brake dose (integral of applied brake) over 0–1, 0–3 s and
up to conflict-zone entry; stop onset and duration; restart after stop;
stop margin (front bumper to line at stop); ego clearance time; pedestrian
lane entry/exit and whether exit was observed; number of brake episodes.
Events the run never reaches are empty and marked unobserved/censored.

### 2.4 Conflict timing from body extents

The ego is treated as a 4.90 m × 1.95 m rectangle (half-length 2.45 m,
half-width 0.975 m) aligned with the road; the pedestrian is a 0.35 m disc.
The ego occupies the conflict zone while |s| ≤ 2.45 + 0.35 = 2.80 m; the
pedestrian occupies it while |ped_lateral| ≤ 0.975 + 0.35 = 1.325 m.
T_overlap is the intersection length of the two occupancy intervals and G
the gap when they are disjoint. If the trace ends inside an interval,
T_overlap is a lower bound and `overlap_censored` is set. A secondary
geometric minimum box clearance is reported only as a near-miss descriptor.

### 2.5 D4 seed diagnostic

Five configurations (LEAD 7.375/7.5/7.625 at Δt=−1, LEAD 8/0, VAD 6.5/+0.5)
were run 5 times with seed 0 and once with each of seeds 90–94. D4 is kept
out of every formal denominator; its purpose is to measure how much of a
cell's rate can be explained by the seed rather than by (v_e, Δt).

## 3. C1 — LEAD v_e = 7.0 m/s: a 0.25 s wide go-mode ridge

The base 0.5-step row at v_e = 7.0 m/s looked harmless: 1/30 at Δt = −1,
1/5 at −0.5, 1/5 at 0, 0/5 at +0.5. C1 adds 15–25 runs at every 0.25 s
point (185 new runs; the C1 portion of the row is 250 runs). The table
also includes 10 C2 LEAD controls at +1.25, so that point has n=30. The
row becomes:

| Δt | n | k | rate | Wilson 95 % | class20 | v@zone | brake dose | stop frac | go: k/n (hazard) |
|---|---|---|---|---|---|---|---|---|---|
| −1.00 | 30 | 1 | 0.033 | 0.005–0.166 | low | 5.38 | 6.85 | 0.97 | 1/1 (1.00) |
| −0.75 | 20 | 3 | 0.150 | 0.052–0.360 | uncertain | 5.57 | 8.32 | 0.85 | 3/3 (1.00) |
| −0.50 | 30 | 9 | 0.300 | 0.166–0.478 | uncertain | 4.71 | 6.93 | 0.70 | 9/9 (1.00) |
| −0.25 | 20 | 15 | **0.750** | 0.531–0.888 | **high** | 6.74 | 0.28 | 0.05 | 15/19 (0.79) |
| +0.00 | 30 | 3 | 0.100 | 0.034–0.256 | uncertain | 7.45 | 0.15 | 0.00 | 3/30 (0.10) |
| +0.25 | 20 | 0 | 0.000 | 0.000–0.161 | low | 7.46 | 0.15 | 0.00 | 0/20 (0.00) |
| +0.50 | 20 | 0 | 0.000 | 0.000–0.161 | low | 7.27 | 0.17 | 0.00 | 0/20 (0.00) |
| +0.75 | 20 | 0 | 0.000 | 0.000–0.161 | low | 7.01 | 0.30 | 0.00 | 0/20 (0.00) |
| +1.00 | 20 | 0 | 0.000 | 0.000–0.161 | low | 7.36 | 0.15 | 0.00 | 0/20 (0.00) |
| +1.25 | 30 | 0 | 0.000 | 0.000–0.113 | low | 7.52 | 0.10 | 0.00 | 0/30 (0.00) |
| +1.50 | 20 | 0 | 0.000 | 0.000–0.161 | low | 7.61 | 0.10 | 0.00 | 0/20 (0.00) |

The new grid finds a **single high cell at Δt = −0.25: 15/20 = 75 %
(Wilson 53–89 %)**, high at both 20 % and 50 %, with a shoulder at −0.5
(9/30 = 30 %, interval 17–48 %) and a sharp drop by Δt = 0. The 0.5-step
grid did not smooth this ridge; it missed it entirely, because both
neighbouring base cells were 1/5.

Behaviour along the row explains the shape. At −0.75/−0.5 the brake dose
is 8.3/6.9 s and 85/70 % of runs come to a full stop (yield mode); at
−0.25 the dose collapses to 0.28 s and only 5 % stop (go mode). Writing
the rate as R = P(go) × P(collision | go):

| Δt | P(go) | P(collision \| go) | rate |
|---|---|---|---|
| −1.00 | 0.03 (1/30) | 1.00 (1/1) | 0.033 |
| −0.75 | 0.15 (3/20) | 1.00 (3/3) | 0.150 |
| −0.50 | 0.30 (9/30) | 1.00 (9/9) | 0.300 |
| −0.25 | 0.95 (19/20) | 0.79 (15/19) | 0.750 |
| +0.00 | 1.00 (30/30) | 0.10 (3/30) | 0.100 |
| +0.25 | 1.00 (20/20) | 0.00 (0/20) | 0.000 |
| +0.50 | 1.00 (20/20) | 0.00 (0/20) | 0.000 |
| +0.75 | 1.00 (20/20) | 0.00 (0/20) | 0.000 |
| +1.00 | 1.00 (20/20) | 0.00 (0/20) | 0.000 |
| +1.25 | 1.00 (30/30) | 0.00 (0/30) | 0.000 |
| +1.50 | 1.00 (20/20) | 0.00 (0/20) | 0.000 |

From +0.25 to +1.5 every tail row is 0 (n = 20, except +1.25 where the
30 includes 10 C2 controls): P(go) = 1 but P(coll|go) = 0,
because the pedestrian has already cleared the lane before the ego
reaches the line. The ridge is where the model has switched to go (P(go) ≈ 1) while the
pedestrian is still in the hazard window (P(coll|go) ≈ 0.8). Before −0.5,
P(coll|go) = 1 but the model mostly yields; after 0, P(go) = 1 but the
pedestrian has already cleared (P(coll|go) ≈ 0.1). The five safe runs
inside the −0.25 cell are the fast go runs (median 7.6 m/s at zone entry
vs 6.2 m/s for the 15 collisions): they cross just before the pedestrian
and clear, while the slower go runs are caught at the front/side. The
cell is a narrow speed–timing knife edge, not a broad unsafe region.

The supplementary seed check (D4b, 10 runs at seeds 0 and 120–124)
gives 6/10: 4/5 at seed 0 and 2/5 at the fresh seeds. The ridge is
therefore robust above 20 % (21/30 = 70 % combined, Wilson 52–84 %), but
its point rate is seed-block dependent: 75 % in the formal seeds 90–109,
80 % at seed 0 and 40 % at seeds 120–124. This is the clearest evidence
in the round that a 0.5-step 2-D scan can miss a 50–75 % cell, and that
a cell rate must be read together with the local mode and the seed
sensitivity.

## 4. C2 — VAD late band and LEAD controls

C2 densifies four intermediate cells for both models (90 runs, 45/model):
(6.5,+0.75) 10/model, (7.0,+1.25) 10/model, (8.0,+1.25) 10/model and
(8.0,+1.5) 15/model. In the V2/V3-A base the only occupied cell was (8,+1.5) (VAD 3/5,
LEAD 0/5); C1 added 20 LEAD runs at (7,+1.25), and C2 adds the other
cells. The question is whether the VAD late
band extends through these cells and whether the 8/+1.5 island is
separate from it.

| model | v_e | Δt | n | k | rate | Wilson 95% | class20 | v@zone | stop frac |
|---|---|---|---|---|---|---|---|---|---|
| LEAD | 6.500 | +0.75 | 10 | 0 | 0.0000 | [0.000, 0.277] | uncertain | 7.86 | 0.00 |
| LEAD | 7.000 | +1.25 | 30 | 0 | 0.0000 | [0.000, 0.113] | low | 7.52 | 0.00 |
| LEAD | 8.000 | +1.25 | 10 | 0 | 0.0000 | [0.000, 0.277] | uncertain | 7.03 | 0.00 |
| LEAD | 8.000 | +1.5 | 20 | 0 | 0.0000 | [0.000, 0.161] | low | 7.22 | 0.00 |
| VAD-Base | 6.500 | +0.75 | 10 | 9 | 0.9000 | [0.595, 0.982] | high | 7.20 | 0.00 |
| VAD-Base | 7.000 | +1.25 | 10 | 0 | 0.0000 | [0.000, 0.277] | uncertain | 8.18 | 0.00 |
| VAD-Base | 8.000 | +1.25 | 10 | 8 | 0.8000 | [0.490, 0.943] | high | 4.58 | 0.00 |
| VAD-Base | 8.000 | +1.5 | 20 | 15 | 0.7500 | [0.531, 0.888] | high | 5.45 | 0.00 |

The four cells map a diagonal VAD band, but not a single mechanism.
VAD (6.5,+0.75) is 9/10 (90 %, high), crossing at 7.2 m/s: a fast go
run and a direct hit. (7,+1.25) is 0/10 (upper 28 %), crossing at
8.2 m/s: also go, but it clears before the pedestrian. (8,+1.25) is
8/10 (80 %, high) at 4.6 m/s and (8,+1.5) is 15/20 (75 %, high) at
5.5 m/s: slow go runs caught at the rear/side. The late band is
therefore a diagonal strip whose centre moves from +0.75 s at v=6.5 to
+1.25 s at v=8; the (7,+1.25) cell is a local hole where the ego is
fast enough to clear.

Adding the C2 cells changes the connectivity. On the base 6×6 grid the
VAD high set had two components (the 6–7.5 band and the isolated
8/+1.5 cell). With (7.5,+1.25) 6/10, (8,+1.25) 8/10 and (8,+1.5) 15/20,
the 8/+1.5 island connects to the main band through the diagonal, so
the 20 % VAD high set becomes one connected band. LEAD is 0/10 at
6.5/+0.75 and 8/+1.25, 0/30 at 7/+1.25 (20 C1 + 10 C2) and 0/20 at
8/+1.5: there is no LEAD counterpart at any of the four cells.

## 5. C3 — LEAD narrow peak at (7.5, −1)

C3 adds 75 runs around the narrow LEAD peak: v_e 7.375/7.5/7.625 (0.125
steps) × Δt −1/−0.875/−0.75, with 10 runs per new cell and 5 added to
the existing (7.5,−0.75) cell. The centre (7.5,−1) already had 20 runs
and is reused. The route XML for C3 writes 3 decimals, so
the new points are exact; the earlier 7.375/7.625 runs were written as
7.38/7.62 (`n_xml_mismatch` is shown in the audit).

| model | v_e | Δt | n | k | rate | Wilson 95% | class20 | v@zone | stop frac |
|---|---|---|---|---|---|---|---|---|---|
| LEAD | 7.375 | -1 | 20 | 0 | 0.0000 | [0.000, 0.161] | low | 4.94 | 1.00 |
| LEAD | 7.500 | -1 | 20 | 10 | 0.5000 | [0.299, 0.700] | high | 6.77 | 0.45 |
| LEAD | 7.625 | -1 | 20 | 0 | 0.0000 | [0.000, 0.161] | low | 6.36 | 1.00 |
| LEAD | 7.375 | -0.875 | 10 | 0 | 0.0000 | [0.000, 0.277] | uncertain | 4.64 | 1.00 |
| LEAD | 7.500 | -0.875 | 10 | 0 | 0.0000 | [0.000, 0.277] | uncertain | 4.78 | 1.00 |
| LEAD | 7.625 | -0.875 | 10 | 4 | 0.4000 | [0.168, 0.687] | uncertain | 7.12 | 0.50 |
| LEAD | 7.375 | -0.75 | 10 | 0 | 0.0000 | [0.000, 0.277] | uncertain | 5.39 | 1.00 |
| LEAD | 7.500 | -0.75 | 10 | 0 | 0.0000 | [0.000, 0.277] | uncertain | 5.58 | 1.00 |
| LEAD | 7.625 | -0.75 | 10 | 0 | 0.0000 | [0.000, 0.277] | uncertain | 5.47 | 1.00 |

At Δt = −1 the peak is confined to v_e = 7.5: 7.375 is 0/20, 7.5 is
10/20 (50 %), 7.625 is 0/20. Each of the 7.375/−1 and 7.625/−1 rows contains 10 older runs written as
7.38/7.62 and 10 exact C3 runs; both subsets are 0/10, so the ≤0.005
round-off does not explain the peak.

At Δt = −0.875 the band moves diagonally: 7.375 is 0/10, 7.5 is 0/10,
7.625 is **4/10 (40 %, Wilson 17–69 %)**. At Δt = −0.75 all three are
0/10 (including the existing 7.5/−0.75 runs). The 0.125 grid therefore
resolves a two-cell diagonal shoulder — (7.5,−1) and (7.625,−0.875) —
which a 0.25 grid would have averaged into zero at (7.5,−0.875) and
(7.625,−1).

The behaviour agrees with the mode story: the 7.375 cells and the
7.5/−0.875 cell stop in 100 % of runs (yield), while the 7.625/−0.875
cell stops in 50 %; its go half (5 runs) crosses at 7.3 m/s with a
1.1 s reaction window and four of the five collide. The (7.5,−1) cell is an 11 go / 9 yield split (10 of 11 go runs collide). The peak
is therefore a controller decision boundary, not a smooth speed
threshold. The 40 % shoulder is not high at 20 % with n=10 (lower bound
17 %), but it is far above the 0/10 neighbours and shows that the
0.125 step is needed to see the shape.

## 6. D1 — independent behaviour features

The features are computed without the collision label (Section 2.3) on
the vp = 1.5 subset (1469 valid runs; the 80 vp-scan runs and the 11
invalid vp=1.5 runs are kept out of the 2-D analysis). The database is split by model and sensor outcome:

| model | outcome | n | v@zone | brake dose | onset | stop frac | stop margin | window |
|---|---|---|---|---|---|---|---|---|
| LEAD | collision | 134 | 7.135 | 0.4 | 0.65 | 0.075 | 0.534 | 0.075 |
| LEAD | safe | 759 | 7.043 | 0.95 | 0.55 | 0.464 | 3.064 | 5.45 |
| VAD | collision | 115 | 6.545 | 0.6 | 1.15 | 0.0 | – | 0.0 |
| VAD | safe | 460 | 5.278 | 0.85 | 0.9 | 0.167 | 10.169 | 2.0 |

Collision runs are not “no brake” runs: median brake onset is 0.65 s
(LEAD) / 1.15 s (VAD), so both models brake. The discriminator is the
**dose before the conflict zone**: 0.40/0.60 s in collisions vs 0.95/0.85 s
in safe runs. The dose–response is monotone (table below) and, above 2 s,
absolute: no run with ≥2 s of brake before zone entry collides (0/395), against
22 % (LEAD) and 43 % (VAD) below 0.5 s. Stop margin separates the modes
even more sharply: collisions that stop do so with the front bumper
within ~0.5 m of the line, while safe yields stop 3–25 m back. The cell
table (`v3c_behaviour_cells.csv`) also carries stop duration, restart,
ego-clear time and rear clearance: safe runs clear with a median rear
clearance of ~1.1 m, while collision runs end with negative clearance
(−2.2 m LEAD, −4.1 m VAD).

| brake dose before zone (s) | LEAD n | LEAD k | LEAD rate | VAD n | VAD k | VAD rate |
|---|---|---|---|---|---|---|
| 0-0.5 | 397 | 86 | 0.22 | 82 | 35 | 0.43 |
| 0.5-1 | 101 | 30 | 0.30 | 341 | 72 | 0.21 |
| 1-2 | 56 | 18 | 0.32 | 78 | 8 | 0.10 |
| 2-10 | 321 | 0 | 0.00 | 74 | 0 | 0.00 |

Initial speed gain is not the discriminator: both outcomes accelerate
after handover (the models target ~7.5 m/s regardless of v_e). This is
why v_e acts mainly through d_0 (T_approach = 3 s), not through a simple
speed threshold.

## 7. D2 — mechanism: a go/yield mode switch and a hazard window

The rate decomposes as R = P(go) × P(collision | go), where go = no full
stop before/at the zone. C1 is the cleanest example (fig18): P(go) rises
from 0.03 at Δt=−1 to 1.0 at Δt≥0, while P(coll|go) falls from 1.0 at
−0.5 to 0.1 at 0 and 0 by +0.5. The product is the observed row.

Across the database the two factors vary independently:

* **P(go)** is high when the pedestrian is late (Δt ≥ −0.25 for LEAD,
  +0.5…+1.5 for VAD) and low when the pedestrian is early and visible
  long enough (Δt ≤ −0.5 for LEAD, −1 for VAD).
* **P(collision | go)** is high when the ego crosses within ~0.5 s of the
  pedestrian's lane entry (window −0.4…+0.5 s) and drops to ~0 when the
  ego crosses well before (< −1 s) or well after (> +2.5 s).

The product produces the islands. The run-level phase diagram (fig19)
shows the collision cloud bounded by window ≈ −0.4…+0.5 s and speed
4–8 m/s, plus a low-speed tail at window 0.5–1.5 s where the pedestrian
walks into a slow/stopped car.

The narrow peaks are mode boundaries: a 0.125–0.25 change flips the
controller between go and yield. At (7.5,−1) the cell splits 11 go (window 1.3–1.4 s, 10 collide,
1 clears) and 9 yield (window 7.5–10.8 s, all safe); its v-neighbours
7.375 and 7.625 yield 20/20 each (windows 7.8/5.2 s). The 7.375→7.5→7.625 change is therefore a
decision boundary, not a smooth speed trend. The same holds for the C1
ridge at (7.0,−0.25).

Model differences: LEAD's go mode extends to low v on the early edge
(6,−1: 20/20) and to high v at Δt≥0 (8,0 and 8,+0.5: 10/10); VAD's go
mode is concentrated in the late band and at (8,+1.5). This is why the
high sets are disjoint even though the observed sets overlap at
(5.5,+0.5) and (6.5,+0.5).

## 8. D3 — conflict timing from body extents

With the 2.80 m longitudinal and 1.325 m lateral body bands, 243/249
sensor collisions have a positive conflict-zone overlap; the 6 exceptions
are contacts after the pedestrian left the lateral band (rear/side).
Median observed overlap at impact is 0.15 s (censored lower bound; the
trace ends at impact).

For the 1219 safe runs, 314 have a positive overlap (co-presence without
contact), 619 are disjoint (median gap 4.05 s), and 286 never enter the
zone (they stop before the line). The 200 censored safe runs end after
the ego clears while the pedestrian is still crossing; this is
administrative censoring, not a missed collision.

Stop margins separate the modes: collisions that stop do so at 0–3 m
from the line (median 0.53 m), while safe yields stop 10–25 m back. The
scenario's 1.2 m lane band is narrower than the car body, so side
contacts can fall outside it; the 1.325 m body band leaves only 6/249
sensor collisions without a positive overlap, and those are rear/side
contacts after the ego has left the zone. Body extents, not the lane
band, are the right conflict definition.

The secondary box-clearance check confirms all sensor collisions
(maximum −0.11 m) but also flags shallow overlaps in ~17 % of sensor-safe
runs. These are bumper-corner/flank passes at low relative speed, so the
binary label is conservative (“sensor-confirmed”); the continuous
overlap/clearance is reported alongside.

## 9. D4 — seed diagnostic

The planned D4 (50 runs) and the supplementary D4b (10 runs at the C1
ridge, seeds 0 and 120–124) separate into four points.

1. **The C3 v-edge is robust.** 7.375/−1 and 7.625/−1 are 0/20 formally
   and 0/10 in D4 (0/5 seed 0 + 0/5 other seeds).
2. **The C3 peak reproduces.** (7.5,−1) is 10/20 formally and 5/10 in D4
   (2/5 seed 0 + 3/5 other seeds), i.e. ≈50 %. The five seed-0 repeats
   alone split 2/5, so the simulator is not deterministic at fixed seed;
   the rate is a probability, not a seed label.
3. **The 5-run base cells are fragile.** (8,0) is 5/5 formally but 4/10
   in D4 (2/5 + 2/5); VAD (6.5,+0.5) is 3/5 formally but 2/10 in D4
   (2/5 + 0/5). The Wilson intervals are wide and overlap, but the point
   estimates drop from 100 %/60 % to 40 %/20 %: a 5/5 cell is a high-risk
   cell, not a deterministic 100 % rate. The C1/C2/C3 densified cells
   (n=10–30) are the reliable cells; the 5-run cells need the same
   treatment.
4. **The C1 ridge is seed-block dependent.** The supplementary check
   gives 6/10 (4/5 seed 0 + 2/5 fresh 120–124), consistent with the
   formal 15/20 but ranging from 40 % to 80 % across blocks.

D4 and D4b are excluded from every formal denominator; they are a
sensitivity check on the seed, not extra evidence for the maps.

| model | v_e | Δt | formal k/n | seed 0 k/n | other seeds k/n |
|---|---|---|---|---|---|
| LEAD | 7.000 | -0.250 | 15/20 | 4/5 | 2/5 |
| LEAD | 7.375 | -1.000 | 0/20 | 0/5 | 0/5 |
| LEAD | 7.500 | -1.000 | 10/20 | 2/5 | 3/5 |
| LEAD | 7.625 | -1.000 | 0/20 | 0/5 | 0/5 |
| LEAD | 8.000 | +0.000 | 5/5 | 2/5 | 2/5 |
| VAD | 6.500 | +0.500 | 3/5 | 2/5 | 0/5 |

The first row (7.0,−0.25) is the supplementary D4b check (seeds 0 and
120–124); the other five rows are the planned D4 (other seeds 90–94).

## 10. Synthesis

The 2-D map is not one monotone boundary. It contains several islands:
LEAD at (6,−1), (7,−0.25) [C1], (7.5,−1), (8,0), (8,+0.5); VAD in the
late band (6…7.5, +0.5…+1) and at (8,+1.5). The base 0.5-step grid saw
the 6 and 7.5 islands but missed the narrow 7/−0.25 ridge; C1 resolves it
at 0.25 s, and C3 resolves the width of the 7.5/−1 peak at 0.125 m/s.
The islands are projections of a **go/yield mode switch**, not separate
physics. The VAD late band is a diagonal strip (C2), and the LEAD 7.5/−1
peak has a diagonal shoulder at 7.625/−0.875 (C3); both are segments of
the same decision boundary. In go mode the ego keeps roughly 6–8 m/s and accumulates <1 s of
brake before the conflict zone; in yield mode it accumulates ≥2 s, stops
3–25 m before the line, and crosses only after the pedestrian has left
(window >2.5 s). Sensor collisions occur only in go mode, and only when
the reaction window is roughly −0.5…+2 s; outside that window the
pedestrian has either not entered or already cleared the lane.

The two models place the switch differently. LEAD goes at low speed on
the early-pedestrian edge (6,−1: 20/20) and at high speed for Δt≥0
(8,0 and 8,+0.5: 5/5 each, 10/10 combined); VAD goes in the late band (+0.5…+1.5) and at
8/+1.5, and yields for every v at Δt=−1. This is why the high sets are
disjoint even though the observed sets overlap at (5.5,+0.5) and
(6.5,+0.5) (J = 0.087).

A practical consequence for the benchmark: a 1-D Δt slice at fixed v_e
can miss a narrow high band, and a 0.5-step 2-D scan can miss a
0.25-wide ridge (C1). A single (v_e, Δt) point therefore needs the local
mode check (brake dose, stop margin), not only the cell collision rate.
The C series also shows that a 0.125 m/s change can flip the model's
decision (7.375 → 7.5 → 7.625 at Δt=−1), so “the boundary” is a
decision boundary of the controller, not a smooth kinematic surface.

## 11. Limitations

* **Sample size.** New base cells have n=5; a 0/5 is not proof of safety
  (Wilson upper bound 43 %), and a 5/5 is not proof of 100 % risk
  (D4: the formal 5/5 at (8,0) gives 4/10 at fresh repeats; VAD
  (6.5,+0.5) 3/5 → 2/10). C1/C2/C3 densify selected cells to 10–30, but
  the 6×6 corners remain sparse.
* **Seed correlation.** Most cells use 5 consecutive seeds; seeds are not
  re-randomised per cell. D4/D4b measure the effect at six configurations.
  The fixed-seed repeats themselves vary (the seed is not a deterministic
  label), and the C1 ridge ranges from 40 % to 80 % across seed blocks;
  it is the strongest warning that a narrow peak can be seed-sensitive.
  The 7.5/−1 peak, by contrast, reproduces at 50 % with fresh seeds.
* **No interpolation.** Every map is empirical k/n. Empty cells are
  empty, not zero.
* **Route-XML rounding.** 100 V2-C 1-D refinement runs were written with
  2 decimals (≤0.005 s or m/s error). C3 writes 3 decimals; base-grid
  cells are unaffected.
* **Collision label.** The primary label is the CARLA sensor event.
  A conservative box test finds shallow bumper-corner/flank overlaps in
  ~17 % of sensor-safe runs, so absolute rates are conservative
  (“sensor-confirmed”); the continuous overlap/clearance is reported
  alongside.
* **v_e–d_0 coupling.** T_approach is fixed at 3 s, so v_e also changes
  the handover distance (d_0 = 3 v_e). Speed and distance cannot be
  separated within scheme D; the reaction window is the combined
  variable.
* **Resolution.** 20 Hz traces cannot resolve events below 50 ms; the
  brake signal is binary and intermittent, so the brake dose is a
  coarse integral.
* **Scope.** One map (Town05_Opt), one weather, one vehicle, one
  pedestrian blueprint, no 3-D and no V4-A/B or V3-E runs.

## 12. Reproduction

All formal runs are listed in `configs/c1.csv`, `configs/c2.csv`,
`configs/c3.csv`; D4 is `configs/d4.csv`. The frozen scenario is
`ghost_pedestrian_v1_2/scenarios/ghost_pedestrian_v12.py`
(sha256 ce96114f…). Raw routes/runs/logs are in `~/Work/XXL/v3c_runs`;
the committed results are the CSVs and figures under
`ghost_pedestrian_v3c/results/`.

```bash
# generate manifests (already committed)
python3 ghost_pedestrian_v3c/scripts/gen_v3c.py --mode c1 --out .../c1.csv
# run (2 workers, ports 2000/2010)
bash run_v3c_batch.sh ghost_pedestrian_v3c/configs/c1.csv 2 45
# collect + rebuild + analyse
bash ghost_pedestrian_v3c/scripts/finalize_v3c.sh
```

Figures are in `ghost_pedestrian_v3c/results/figures/`: fig1 rate,
fig2 any/failure, fig3 Wilson class, fig4 slices, fig5 class overlap,
fig6 components, fig7 run scatter, fig8 C1, fig9 C2, fig10 C3,
fig11 behaviour maps, fig12 outcome composition, fig13 conflict timing,
fig14 D4, fig16 bubble map, fig17 reaction window, fig18 C1 mode
decomposition, fig19 phase diagram. There is no fig15.

The database is keyed by absolute `out_dir`; `run_id` alone is not
unique across models. `config_audit.csv` retains every invalid run and
its reason. `all_compatible_runs.csv` is the single source for all maps,
features and timing; `v3c_tables.md` and `v3c_d_stats.json` contain the
numbers quoted here.
