# V4 — pedestrian speed in the 2-D v_e × Δt structure (V4-A/B/C)

Protocol: V1.2 scheme D frozen at `b130736`; `T_approach = 3 s`, CARLA
0.9.16, Town05_Opt, 20 Hz, 25 s timeout, unchanged controller, weights,
map and tolerances; LEAD and VAD closed loop. This is stage 4 of
`二维实验3`: the remaining 2-D combinations after the V3-D revision,
behaviour/physics decoupling and E3 densification.

650 new runs were planned and executed: V4-A (vp × Δt at v_e = 7.5)
200, V4-B (v_e × vp at Δt = 0) 200, the VAD Δt = +1 slice 100 and
V4-C (10 fragile cells × 15 fresh seeds) 150. Twenty V4-A runs at
vp = 1.0, Δt = −1/−0.5 need a release before handover and are rejected
by scheme D (`release_clamped`): the formal new set is 630 runs, with
182 pedestrian collisions. Cells already measured (the vp scan at
v_e = 7.5, Δt = 0 from V2-C; the vp = 1.5 cross-sections from V2/V3/V3-D)
are reused, not regenerated.

## Executive summary

* **V4-A — LEAD.** The go/yield decision is a function of Δt, not of
  vp: P(go) is 0 for Δt ≤ −0.5, 0.2→1.0 across vp at Δt = 0, and ≥0.8
  for Δt ≥ +0.5. The collision map follows it: Δt = +1 is empty
  (0/30), Δt = −1 is empty except the historical 7.5 m/s, vp = 1.5 cell
  (12/25), and at Δt = 0 the rate rises with pedestrian speed from
  4/20 (vp = 1) to 20/20 (vp = 3) — a behaviour effect, since the
  physical contact is the same.
* **V4-A — VAD.** The VAD never reaches a full stop (P(go) = 1 in all 28
  cells), so its map is physical. The high set is a diagonal late band:
  Δt = +1 is 30/30 at every vp; at Δt = +0.5 only the slow pedestrian is
  high (20/20 at vp = 1 versus 0/20 at vp = 3); at Δt = +1.5 only the
  fast pedestrians are (0/25 at vp = 1.5, 9/20 at vp = 3). As vp rises
  the band moves to later Δt, consistent with the lane occupancy
  2.65/vp and the release offset OFF0(vp).
* **V4-B — Δt = 0.** LEAD collisions need both a high handover speed and
  a fast pedestrian: 20/20 at (7.5, 3), 5/5 at (7, 2.5), 14/25 at
  (8, 1.5), while v_e ≤ 6.5 is almost empty. The VAD is high only for
  slow pedestrians at low speed (10/20 at (5.5, 1), 4/5 at (6, 1)) and
  0 in every cell with vp ≥ 1.5 — 135 runs, no collision.
* **V4-B+1 — VAD at Δt = +1.** The late slice is a near-universal hazard
  (101/185 = 55 %), with two safe corners: a slow pedestrian with
  v_e ≤ 7 (0/20) and a fast pedestrian at v_e = 8 (0/20). The corner
  (8, vp = 1) is the opposite: 19/20.
* **V4-C.** Ten fragile 5-run cells were rerun with 15 fresh seeds. All
  ten keep their sign and the main contrasts separate at 95 %: LEAD
  Δt = 0 vp = 1 4/20 versus vp = 3 20/20; VAD Δt = +0.5 vp = 1 20/20
  versus vp = 3 0/20; VAD Δt = +1.5 vp = 1.5 0/25 versus vp = 3 9/20;
  VAD (8, +1) vp = 1 19/20 versus vp = 3 0/20.
* **Physics.** The contact model of Exp 2, extended to vp, reproduces
  the V3-D cells (189 cells, r = 0.441, MAE = 0.323) and reaches
  r = 0.698 (LEAD, V4-A) but over-predicts the VAD (MAE 0.45–0.82).
  The reason is visible in the traces: safe VAD runs pass the crossing at
  a median 3.1 m/s, VAD collisions at 7.2 m/s. The model's single go
  speed cannot represent that speed choice; for the VAD it is an upper
  bound, not a rate predictor.

## 1. Design, validity and database

| set | scanned | fixed | runs |
|---|---|---|---|
| V4-A | vp × Δt | v_e = 7.5, vp = 1/1.5/2/2.5/3, Δt = −1…+1.5 | 200 |
| V4-B | v_e × vp | Δt = 0, v_e = 5.5/6/6.5/7/8, vp = 1/2/2.5/3 | 200 |
| V4-B+1 | v_e × vp | VAD only, Δt = +1, same grid | 100 |
| V4-C | confirmation | 10 cells × 15 fresh seeds | 150 |

The pedestrian reaches the crossing 3 s after handover at Δt = 0
(`tp = 3 − OFF0(vp)`: 2.600/1.850/1.450/1.250/1.100 s). A run is
protocol-infeasible when the release would precede handover,
`Δt < tp − T`; at vp = 1 that is Δt < −0.4 s, so both the −1 and −0.5
cells are impossible. They are excluded from every denominator and the
V4-A map has a two-cell hole in the vp = 1 column.

Audit of the 650 new runs: 630 valid, 20 `release_clamped|release_lag|
p_error`; no missing summary; route XML target mismatches 0; actual
handover speeds 5.498/6.008/6.489/7.005/7.487/7.984 m/s (SD ≤ 0.004);
`|p_error| ≤ 0.049 m`, `|release_lag| ≤ 0.049 s`,
`|approach_time_error| ≤ 0.050 s`. The merged database is 2470 runs
(2439 valid, 307 cells) with 556 pedestrian collisions; the V3-D part is
unchanged.

## 2. V4-A — v_e = 7.5 m/s, vp × Δt

Cell counts (k/n) for both models:

**LEAD**

| Δt \ vp | 1.0 | 1.5 | 2.0 | 2.5 | 3.0 |
|---|---|---|---|---|---|
| −1.0 | – | 12/25 | 0/5 | 0/5 | 0/5 |
| −0.5 | – | 0/5 | 0/5 | 0/5 | 0/5 |
| 0.0 | 4/20 | 2/5 | 2/5 | 4/5 | 20/20 |
| +0.5 | 1/5 | 0/10 | 1/5 | 2/5 | 2/5 |
| +1.0 | 0/5 | 0/10 | 0/5 | 0/5 | 0/5 |
| +1.5 | 2/5 | 1/10 | 0/5 | 0/5 | 0/5 |

**VAD**

| Δt \ vp | 1.0 | 1.5 | 2.0 | 2.5 | 3.0 |
|---|---|---|---|---|---|
| −1.0 | – | 0/20 | 0/5 | 0/5 | 0/5 |
| −0.5 | – | 0/5 | 0/5 | 0/5 | 0/5 |
| 0.0 | 2/5 | 0/5 | 0/5 | 0/5 | 0/5 |
| +0.5 | 20/20 | 3/10 | 0/5 | 0/5 | 0/20 |
| +1.0 | 5/5 | 10/10 | 5/5 | 5/5 | 5/5 |
| +1.5 | 0/5 | 0/25 | 0/5 | 2/5 | 9/20 |

![V4-A collision rate](../ghost_pedestrian_v4ab/results/figures/v4_a_rate.png)

![V4-A P(go)](../ghost_pedestrian_v4ab/results/figures/v4_a_go.png)

**LEAD.** Behaviour gates the map. The go state
turns on between Δt = −0.5 and +0.5 and is essentially independent of
vp, so collisions at Δt ≤ −0.5 occur only in the one historical cell
whose go fraction is 0.52 (7.5/−1/vp = 1.5), and Δt = +1 has no
collision at any speed because even the go runs arrive before the
pedestrian. At Δt = 0 the go fraction rises with vp (0.2/0.6/0.4/0.8/1.0)
and the collision rate follows (4/20 → 20/20). The contact model gives
contact = 1 in all five Δt = 0 cells, so that row is a pure behaviour
effect: a faster pedestrian produces a more urgent scene and the LEAD
commits more often.

**VAD.** There is no go/yield gate (P(go) = 1 in all 28 cells), so the
map is the physical interaction. The high set is a diagonal band in
(vp, Δt): the Δt = +1 slab is 30/30 for every vp; at Δt = +0.5 the slow
pedestrian is hit 20/20 while vp = 3 is 0/20; at Δt = +1.5 the order
reverses (0/25 at vp = 1.5, 9/20 at vp = 3). This is the predicted
geometry: the pedestrian's lane window is
`[OFF0(vp) + Δt + 2.675/vp, OFF0(vp) + Δt + 5.325/vp]` seconds after
handover. A fast pedestrian clears sooner and needs a later Δt to meet
the ego; a slow one stays in the lane long enough to be met at a smaller
Δt. The VAD's own slow go speed shifts the ego's arrival to ≈4.2 s,
which is why the whole band sits at positive Δt.

## 3. V4-B — Δt = 0, v_e × vp

**LEAD** (k/n)

| v_e \ vp | 1.0 | 1.5 | 2.0 | 2.5 | 3.0 |
|---|---|---|---|---|---|
| 5.5 | 0/5 | 0/5 | 0/5 | 1/5 | 0/5 |
| 6.0 | 0/5 | 0/5 | 0/5 | 0/5 | 0/5 |
| 6.5 | 1/5 | 0/5 | 0/5 | 1/5 | 3/5 |
| 7.0 | 1/5 | 3/30 | 1/5 | 5/5 | 5/5 |
| 7.5 | 4/20 | 2/5 | 2/5 | 4/5 | 20/20 |
| 8.0 | 3/5 | 14/25 | 3/5 | 1/5 | 3/5 |

**VAD** (k/n)

| v_e \ vp | 1.0 | 1.5 | 2.0 | 2.5 | 3.0 |
|---|---|---|---|---|---|
| 5.5 | 10/20 | 0/20 | 0/5 | 0/5 | 0/5 |
| 6.0 | 4/5 | 0/5 | 0/5 | 0/5 | 0/5 |
| 6.5 | 1/5 | 0/5 | 0/5 | 0/5 | 0/5 |
| 7.0 | 2/5 | 0/5 | 0/5 | 0/5 | 0/5 |
| 7.5 | 2/5 | 0/5 | 0/5 | 0/5 | 0/5 |
| 8.0 | 0/5 | 0/5 | 0/5 | 0/5 | 0/5 |

![V4-B collision rate](../ghost_pedestrian_v4ab/results/figures/v4_b_rate.png)

![V4-B P(go)](../ghost_pedestrian_v4ab/results/figures/v4_b_go.png)

**LEAD.** At Δt = 0 the rate needs both a high handover speed and a fast
pedestrian. The two-variable high corner is (v_e ≥ 7.5, vp ≥ 2.5):
20/20 at (7.5, 3), 5/5 at (7, 2.5), 4/5 at (7.5, 2.5); (8, 1.5) is
14/25. Below v_e = 7 collisions are rare even for fast pedestrians, and
at vp = 1 they occur only at 7.5–8 (4/20, 3/5). The go fraction again
tracks the rate at 7.5 (0.2→1.0 with vp); at 8 it drops at high vp
(P(go) 0.8/0.4/0.2/0.0/0.6), which is why the 8 m/s row does not
continue the trend.

**VAD.** Only the slow-pedestrian, low-speed corner is hazardous: 10/20
at (5.5, 1), 4/5 at (6, 1), then 1–2/5 up to 7.5 m/s; at (8, 1) it is
0/5. Every cell with vp ≥ 1.5 is empty (135 runs, 0 collisions). This is
the complement of the late band: at Δt = 0 the fast pedestrian crosses
before the slow ego arrives, and only the slow pedestrian's long lane
occupancy reaches the VAD's arrival.

## 4. V4-B+1 — VAD, Δt = +1

**VAD** (k/n)

| v_e \ vp | 1.0 | 1.5 | 2.0 | 2.5 | 3.0 |
|---|---|---|---|---|---|
| 5.5 | 0/5 | 0/5 | 2/5 | 4/5 | 5/5 |
| 6.0 | 0/5 | 0/5 | 0/5 | 0/5 | 4/5 |
| 6.5 | 0/5 | 5/5 | 5/5 | 4/5 | 5/5 |
| 7.0 | 0/5 | 4/5 | 4/5 | 5/5 | 5/5 |
| 7.5 | 5/5 | 10/10 | 5/5 | 5/5 | 5/5 |
| 8.0 | 19/20 | 0/5 | 0/5 | 0/5 | 0/20 |

![V4-B+1 collision rate](../ghost_pedestrian_v4ab/results/figures/v4_add_rate.png)

The late slice is high almost everywhere (101/185 = 55 %): with the
pedestrian one second late, the ego's ≈4.2 s arrival falls inside the
lane window for nearly every combination. The exceptions are the two
corners where the speeds are mismatched in opposite directions: a slow
pedestrian with v_e ≤ 7 (0/20; the ego arrives before the lane window
opens) and a fast pedestrian at v_e = 8 (0/20; the ego holds speed and
passes before the pedestrian). At (8, 1) the same speed but the slow
pedestrian keeps the ego in the scene long enough for 19/20 collisions.
This corner is the clearest evidence that the VAD's speed profile is
state-dependent: the constant-go-speed reference predicts contact there
but the observed outcome is a safe pass for vp ≥ 1.5.

## 5. V4-C — confirmation of ten fragile cells

| model | v_e | Δt | vp | historical | V4-C (15 fresh) | combined | Wilson | class |
|---|---|---|---|---|---|---|---|---|
| LEAD | 7.5 | 0.0 | 1.0 | 3/5 | 1/15 | 4/20 | [0.081, 0.416] | uncertain |
| LEAD | 7.5 | 0.0 | 3.0 | 5/5 | 15/15 | 20/20 | [0.839, 1.000] | high |
| VAD | 5.5 | 0.0 | 1.0 | 3/5 | 7/15 | 10/20 | [0.299, 0.701] | high |
| VAD | 5.5 | 0.0 | 1.5 | 0/5 | 0/15 | 0/20 | [0.000, 0.161] | low |
| VAD | 7.5 | +0.5 | 1.0 | 5/5 | 15/15 | 20/20 | [0.839, 1.000] | high |
| VAD | 7.5 | +0.5 | 3.0 | 0/5 | 0/15 | 0/20 | [0.000, 0.161] | low |
| VAD | 7.5 | +1.5 | 1.5 | 0/10 | 0/15 | 0/25 | [0.000, 0.133] | low |
| VAD | 7.5 | +1.5 | 3.0 | 3/5 | 6/15 | 9/20 | [0.258, 0.658] | high |
| VAD | 8.0 | +1.0 | 1.0 | 5/5 | 14/15 | 19/20 | [0.764, 0.991] | high |
| VAD | 8.0 | +1.0 | 3.0 | 0/5 | 0/15 | 0/20 | [0.000, 0.161] | low |

All ten keep their sign on fresh seeds, and the four main contrasts are
separated at 95 %: LEAD Δt = 0 vp 1 vs 3 (0.42 < 0.84), VAD Δt = +0.5
vp 1 vs 3 (0.16 < 0.84), VAD Δt = +1.5 vp 1.5 vs 3 (0.13 < 0.26), VAD
(8, +1) vp 1 vs 3 (0.16 < 0.76). The two 5-run cells at Δt = 0 are the
exception the confirmation corrects in degree, not in direction: LEAD
vp = 1 falls from 3/5 to 4/20, so the vp effect at Δt = 0 is steeper than
the 5-run cells suggested.

## 6. Behaviour × physics

The reference model is the V3-D Exp 2 kinematic contact, extended with
the vp-dependent release offset:

```
lane window : [OFF0(vp) + Δt + 2.675/vp, OFF0(vp) + Δt + 5.325/vp]
ego window  : [(3 v_e − 2.8)/v_go, (3 v_e + 2.8)/v_go]
prediction  : P(go) × contact
```

with OFF0 = 0.4/1.15/1.55/1.75/1.9 s and v_go = 7.30 (LEAD) / 5.26
(VAD) m/s. On the 189 measured V3-D cells at vp = 1.5 it reproduces the
Exp 2 result (r = 0.441, MAE = 0.323), which is why it is used here as
the reference rather than refitted.

| set | model | cells | r(pred, rate) | MAE |
|---|---|---|---|---|
| V4-A | LEAD | 28 | 0.698 | 0.137 |
| V4-A | VAD | 28 | 0.422 | 0.445 |
| V4-B | LEAD | 30 | 0.404 | 0.307 |
| V4-B | VAD | 30 | 0.132 | 0.815 |
| V4-B+1 | VAD | 30 | 0.194 | 0.402 |

![prediction](../ghost_pedestrian_v4ab/results/figures/v4_prediction.png)

For the LEAD the product is a good description of the 2-D maps: the
behaviour factor carries the Δt gate and the vp-dependent urgency at
Δt = 0, the contact factor carries the empty Δt = +1 slab and the
Δt = −0.5 rows. For the VAD the contact factor is nearly saturated over
the late band, so the prediction becomes an upper bound; the observed
rate is set by whether the VAD slows down. The traces separate the two
VAD modes cleanly: safe runs pass the crossing line at a median 3.1 m/s,
collisions at 7.2 m/s. A per-cell braking feature, not a stop/go state,
is what a V5 predictor would need.

The same decomposition answers the V3-D correction: the E3-B "peak" is
one cell of a diagonal band in (v_e, Δt) — 7.5/−1 12/25 and 7.625/−0.875
7/15 — and V4-A shows the analogous diagonal in (vp, Δt) for the VAD.
A 1-D slice through either variable pair cannot show the band; the 2-D
grids are the smallest design that does.

## 7. Synthesis

1. **The high set is an intersection, not a region.** It is the overlap
   of (i) the physical lane/ego windows and (ii) the model choosing a
   motion that meets the window (go, or braking too late). The LEAD
   Δt = 0 row is (ii) alone (contact = 1 everywhere, rate 4/20→20/20
   with vp); the VAD Δt = +1 slab is (i) alone (P(go) = 1, 101/185).
2. **Pedestrian speed rotates the VAD band.** The late band is stable in
   Δt but its position depends on vp: +0.5 s for vp = 1, +1 s for all
   vp, +1.5 s for vp ≥ 2.5. The 2.65/vp occupancy explains the direction
   and the release offset OFF0(vp) the magnitude.
3. **The LEAD's gate is Δt, with vp as an urgency modulation.** At
   Δt = 0 a fast pedestrian raises P(go) from 0.2 to 1.0; at Δt ≥ +0.5
   the go runs arrive before the pedestrian and nothing happens.
4. **Seed noise matters at 5 runs.** The V4-C reruns moved one cell by
   0.4 in rate (LEAD Δt = 0, vp = 1: 3/5 → 4/20) and left the other nine
   within 0.15; all signs survived, and the four main contrasts remain
   separated. Statements about exact rates should use the combined
   counts, not the 5-run cells.
5. **The VAD needs a speed-profile model.** Its collision map is not a
   function of the stop/go state (which is always go) but of how much it
   brakes. The constant-go-speed contact over-predicts it by 0.4–0.8 in
   rate; the observed pass-speed split (3.1 vs 7.2 m/s) says where the
   missing variable is.

## 8. Limitations

* Cell sizes are 5 except the ten V4-C cells (20–25). A 0/5 cell has a
  95 % upper bound of 43 %, so only the confirmed contrasts are claimed
  as resolved; the rest are descriptive.
* vp = 1.0 with Δt = −1/−0.5 is protocol-infeasible under scheme D and
  leaves a two-cell hole in V4-A.
* The contact model uses one go speed per model and constant-speed
  geometry; it ignores the initial transient and the actual braking
  profile. It is a reference, not a controller model, and for the VAD it
  is an upper bound.
* Two 2-D slices are sampled (v_e = 7.5 and Δt = 0/+1); the full
  3-D v_e × vp × Δt volume is not. The stage-5 ML risk comparison and the
  stage-6 adaptive search are not started.
* The sensor collision label under-reports shallow oriented overlaps
  (V3-D P5: 199/214 sensor-safe runs overlap the oriented ego box), so
  absolute rates are conservative.
* The V3-D report was corrected in this round: E3-B 7.5/−1 is 12/25
  (not 15/25), 7.5625/−1 is 0/5, and 7.625/−0.875 is 7/15 high; the
  "sub-0.0625 m/s peak" wording was replaced by the diagonal-band
  reading. All other V3-D numbers are unchanged.

## 9. Reproduction

Manifests `configs/v4a.csv`, `v4b.csv`, `v4badd.csv`, `v4c.csv` (merged
grid `v4all.csv`); raw runs `~/Work/XXL/v4ab_runs`; scripts in
`ghost_pedestrian_v4ab/scripts/` (`gen_v4.py`, `gen_v4c.py`, `run_v4.py`,
`run_v4_batch.sh`, `run_v4c_batch.sh`, `collect_v4.py`, `build_v4_db.py`,
`revision_v4.py`, `v4_analysis.py`, `v4_tables.py`, `audit_v4.py`,
`v4_stats.py`, `finalize_v4.sh`); tables `results/v4_tables.md`, audit
`results/audit_v4.txt`, merged database `results/all_v4_runs.csv`.
