# V2-A — formal 1-D infeasibility sweep (360 runs)

Protocol: scheme D frozen at `b130736` (`docs/EXPERIMENT_V1_2_PROTOCOL.md`).
Grid/seeds: `ghost_pedestrian_v2/README.md`, `configs/v2a_grid.csv`.

## 1. Grid and validity

37 shared configurations × 2 models × 5 repetitions. T_a = 3 s, CARLA
0.9.16, Town05_Opt, 20 Hz. Seeds: `seed = repeat = 0…4` (V1_SEED and the
traffic-manager seed; walker blueprint and geometry fixed).

| experiment | variable | range | step | points |
|---|---|---|---|---|
| E1 | Δt | −1.00 … +2.00 s | 0.25 | 13 |
| E2 | v_p | 1.00 … 3.00 m/s | 0.25 | 9 |
| E3 | v_e | 4.0 … 11.0 m/s | 0.5 | 15 |

Endpoints checked before the sweep:
* E3 10.0 / 10.5 / 11.0 / **11.5** / 12.0: 11.0 passes. 11.5 fails the
  lateral criterion (0.103 m > 0.10) and 12.0 fails speed (12.161 m/s,
  error 0.161) and T_a (0.058 s). Both are excluded, not widened.
* E2 vp=3.0 and E1 Δt=+2.0 pass; the E1 +2.0 run clears before the walker
  reaches P, so its P time is unobservable (noted, not an invalidity).

Result: **350/360 valid**; the 10 invalid runs are the five 11.5 m/s
repetitions of each model (`invalid_reason = lateral`).

Acceptance maxima over the 350 valid runs:

| check | criterion | max |
|---|---|---|
| handover speed | ≤ 0.10 m/s | 0.079 |
| handover position | ≤ v·0.05+0.02 m | 0.402 (tol 0.445) |
| \|T_a−3\| | ≤ 0.05 s | 0.0492 |
| lateral | ≤ 0.10 m | 0.094 |
| heading | ≤ 1° | 0.425 |
| release / P error | ≤ 0.10 s | 0.049 |
| post-handover override | 0 | 0 |

No other-object collisions and no timeouts occurred; all failures below are
pedestrian collisions. Failure rate = pedestrian collision rate.

## 2. E1 — Δt at v=7.5, vp=1.5 (5 per point)

| Δt | LEAD | VAD |
|---|---|---|
| −1.00 | **3/5** | 0/5 |
| −0.75…−0.25 | 0/5 | 0/5 |
| 0.00 | **2/5** | 0/5 |
| +0.25 | **2/5** | 0/5 |
| +0.50 | 0/5 | 0/5 |
| +0.75 | 0/5 | **5/5** |
| +1.00 | 0/5 | **5/5** |
| +1.25 | 0/5 | **2/5** |
| +1.50…+2.00 | 0/5 | 0/5 |

Wilson 95%: LEAD −1 = [0.23, 0.88], 0 and +0.25 = [0.12, 0.77];
VAD +0.75/+1.0 = [0.57, 1.00], +1.25 = [0.12, 0.77].
**The two models' failure intervals do not overlap**; VAD's band is ~1 s later.

## 3. E2 — v_p at v=7.5, Δt=0 (5 per point)

| v_p | LEAD | VAD |
|---|---|---|
| 1.00 | 3/5 | **2/5** |
| 1.25 | 1/5 | 0/5 |
| 1.50 | 2/5 | 0/5 |
| 1.75 | 4/5 | 0/5 |
| 2.00 | 2/5 | 0/5 |
| 2.25 | 5/5 | 0/5 |
| 2.50 | 4/5 | 0/5 |
| 2.75 | 5/5 | 0/5 |
| 3.00 | 5/5 | 0/5 |

LEAD is non-monotonic: peaks at 1.0, 1.75, and 2.25–3.0, with dips at 1.25,
1.5 and 2.0. VAD fails only at the slowest pedestrian (1.0, 2/5).

## 4. E3 — v_e at Δt=−1, vp=1.5 (5 per point)

| v_e | 4.0 | 4.5 | 5.0 | 5.5 | 6.0 | 6.5 | 7.0 | 7.5 | 8.0–11.0 |
|---|---|---|---|---|---|---|---|---|---|
| LEAD | 0/5 | 0/5 | 3/5 | 4/5 | **5/5** | 1/5 | 0/5 | **3/5** | 0/5 |
| VAD | 0/5 | 0/5 | 0/5 | 0/5 | 0/5 | 0/5 | 0/5 | 0/5 | 0/5 |

LEAD: a main band 5–6.5 and a **second, separate point at 7.5** (3/5,
[0.23, 0.88]) bracketed by 7.0 and 8.0 (0/5, [0, 0.43]). VAD is 0/75 on this
slice.

## 5. Structure (Wilson lower-bound classification)

Points with at least one collision (empirical observation):
LEAD E1 −1/0/+0.25; VAD E1 +0.75/+1.0/+1.25; LEAD E2 all nine; VAD E2 1.0;
LEAD E3 5.0/5.5/6.0/6.5/7.5; VAD E3 none.

Connected components of "high" points (Wilson lower bound ≥ τ):

| exp | model | τ=0.2 | τ=0.5 | τ=0.8 |
|---|---|---|---|---|
| E1 | LEAD | {−1} | — | — |
| E1 | VAD | {0.75…1.0} | {0.75…1.0} | — |
| E2 | LEAD | {1.0}, {1.75}, {2.25…3.0} | {2.25}, {2.75…3.0} | — |
| E2 | VAD | — | — | — |
| E3 | LEAD | {5.0…6.0}, {7.5} | {6.0} | — |
| E3 | VAD | — | — | — |

At the 20 % threshold the LEAD E3 set is already **two components**; at the
50 % threshold only the 6.0 m/s point remains high. With 5 repetitions the
CIs are wide (0/5 goes up to 0.43), so the 7.5 island is a candidate, not a
proven disconnected region.

## 6. Mechanism

* LEAD v=6 (5/5): throttle 1.0 at handover, speed 6 → 8.6 m/s in 0.65 s,
  first brake 0.35 s after the ego is already at the line, collision
  2.65 s after handover, min distance 1.22 m.
* LEAD v=7 (0/5): brakes 0.7 s after handover, comes to a full stop, waits
  ~10 s, then passes (min distance 6.97 m).
* LEAD v=7.5 (3/5): the ego slows but does not fully stop; collision.
* LEAD E1 Δt=−1: brakes immediately (0.05 s) but still reaches the line at
  3.55 s and collides; the pedestrian is already in the lane.
* VAD E1 +0.75 (5/5): the pedestrian is released at 1.9 s and reaches P at
  3.75 s; VAD is still near the line at 4.65 s and collides at 4.7 s. VAD
  is systematically slower to clear the conflict zone, which shifts its
  failure region to later appearance times.
* VAD v=6 (0/5): brakes at 7.55 s (8.17 m/s) and clears at 10.8 s with
  1.86 m clearance.

So the two failure modes are different: LEAD's acceleration impulse at
handover removes the stopping margin at 5–6.5 m/s, while VAD's slow
clearing makes late-appearing pedestrians (Δt≥+0.75) dangerous even though
its speed axis is safe.

## 7. Caveats

* 5 repetitions per point; counts are repeated-run empirical failures, not
  road probabilities. The CIs overlap at several edges.
* Seed = repeat; the scene is fixed, so the seed only drives the traffic
  manager and the RNG state of the model process.
* E3 11.5/12.0 are protocol-limited, not collision-free results.
* The E1 +2.0 run clears before the walker reaches P; P is not observable.
* No other-object collisions in this batch (V1 had them for VAD; the
  cleaner route/behavior removed them here).

## 8. Artifacts

* `results/runs.csv` (360), `results/summary.csv` (per-experiment rates).
* `results/figures/v2_fig1…6` + `v2_summary.csv`.
* Raw runs: `~/Work/XXL/v2_runs/{lead,vad}/runs/`.
