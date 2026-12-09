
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
