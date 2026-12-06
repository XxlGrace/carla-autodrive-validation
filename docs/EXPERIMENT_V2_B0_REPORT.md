# V2-B0 — credibility checks and randomness diagnostics

Protocol unchanged (scheme D, `b130736`). No systematic protocol error was
found; the densification can proceed. The one caveat is that the 7.5 m/s
point is a genuine boundary: identical seed/config repeats flip there.

## 1. Data and protocol checks

| item | result |
|---|---|
| GitHub data | V2-A runs/summary/figures + manifests pushed (`52122c9`, `9cd4065`) |
| 350 valid V2-A runs | no missing/NaN in speed, distance, T_a, release lag, min distance or termination; P missing only in 26 late-release runs where the ego clears first |
| route direction | map waypoint along the route: lane_id −1, yaw 89.9°, next yaw 89.9°; the ego follows the lane, not reverse |
| pedestrian | no physics fallback, no spawn fallback; measured speed at P equals the commanded v_p |
| collisions | 63 / 63 are `walker.pedestrian.0022`; 0 other-object collisions |
| early clear | diagnostic Δt=+6 (LEAD): `early_clear`, ego cleared 9.3 s, release 12.3 s |
| timeout | diagnostic with oracle full stop (LEAD): `scenario_timeout`, termination exactly 25.0 s after handover, no clear/collision |
| config | CARLA 0.9.16, Town05_Opt, 20 Hz, weights and PID+Stanley unchanged |
| resume | B0/B1/B2 run ids are new (`v2b0_/v2b1_/v2b2_`); V2-A untouched |

## 2. Randomness diagnostics (40 new runs + V2-A reference)

Grid v = 6/7/7.5/8 m/s, Δt=−1, vp=1.5. Groups: V2-A seeds 0–4 (5),
B0 seed 0 fresh repeats r5–r7 (3), B0 new seeds 5 and 6 (2). One B0 run
(v6, seed 5) is protocol-invalid (T_a error 0.051 s) and is excluded.

| model | v | V2-A 5 seeds | B0 seed 0 ×3 | B0 seeds 5,6 | total |
|---|---:|---|---|---|---|
| LEAD | 6.0 | 5/5 | 3/3 | 2/2 | 10/10 |
| LEAD | 7.0 | 0/5 | 0/3 | 0/2 | 0/10 |
| LEAD | 7.5 | 3/5 | 1/3 | 0/2 | 4/10 |
| LEAD | 8.0 | 0/5 | 0/3 | 0/2 | 0/10 |
| VAD | 6.0 | 0/5 | 0/3 | 0/1 | 0/9 |
| VAD | 7.0 | 0/5 | 0/3 | 0/2 | 0/10 |
| VAD | 7.5 | 0/5 | 0/3 | 0/2 | 0/10 |
| VAD | 8.0 | 0/5 | 0/3 | 0/2 | 0/10 |

Event-level detail (same-seed set = V2-A r0 + B0 r5–r7):

* LEAD 6: all 4 collide; first brake 0.65 s (B0) vs 2.5 s (V2-A r0),
  collision 2.65–2.75 s, min distance 1.14–1.22 m.
* LEAD 7: all 4 safe; first brake 0.7 s; min distance 4.26–7.14 m.
* LEAD 7.5: 2 collide / 2 safe; all brake at 0.05 s; collision at 3.55 s;
  min distance 1.9–4.7 m. The V2-A r0 and B0 r5 collide, r6/r7 are safe.
* LEAD 8: all 4 safe; brake at 0.05 s; min distance 6.6–8.5 m.
* VAD: all safe at every point; min distance 2.0–2.6 m at 6 m/s.

Same-seed speed traces (first time the spread exceeds 0.2 m/s):

| model | 6.0 | 7.0 | 7.5 | 8.0 |
|---|---|---|---|---|
| LEAD | 0.40 s | 1.20 s | 0.50 s | 1.55 s |
| VAD | 1.20 s | 1.50 s | 0.40 s | 0.40 s |

## 3. Interpretation

* At 6, 7 and 8 m/s the outcome is stable across fresh seed-0 repeats and
  across new seeds. The trajectories diverge (0.4–1.5 s after handover) but
  the collision/safe label does not flip.
* At 7.5 m/s the outcome flips **within the same seed** (1/3 fresh seed-0
  collisions; 2/4 including the V2-A reference). The seed is therefore not
  the cause: the boundary is sensitive to uncontrolled run-to-run
  differences in the closed loop. The 7.5 point must be reported as a
  boundary with a wide empirical rate, not as a deterministic island.
* There is no evidence of a systematic protocol error (route, walker,
  labels, timeout, collisions, data fields). Proceed with B1/B2 and report
  fixed-protocol empirical failure counts, not road probabilities.

## Artifacts

`results/b0/` (b0_repeatability.png, b0 runs CSV), `results/manifests/`.
