# V1.2-B — E1/E2/E3 protocol validation (40 runs)

Protocol: `docs/EXPERIMENT_V1_2_PROTOCOL.md` (frozen). All 40 runs use the
same initialisation controller, handover rule, schedule and labels.

## Validation

40/40 runs pass every acceptance check. Maxima over the 40 runs:

| check | criterion | max observed |
|---|---|---|
| speed at handover | ≤ 0.10 m/s | 0.0159 |
| position at handover | ≤ v·0.05 + 0.02 m | 0.273 m (tol 0.32 at v=6) |
| approach time \|T_a−3\| | ≤ 0.05 s | 0.0492 |
| lateral at handover | ≤ 0.10 m | 0.055 |
| heading at handover | ≤ 1° | 0.34 |
| release time error | ≤ 0.10 s | 0.049 |
| pedestrian P error | ≤ 0.10 s | 0.049 |
| post-handover overrides | 0 | 0 |

The handover state is identical for the two models at each point (same
init controller): e.g. E3 v=6 both at v=6.008 m/s, d=17.727 m.

## E1 — Δt sweep (v=7.5, vp=1.5, one run per model)

| Δt | release−t0 | P−t0 | LEAD | VAD |
|---|---|---|---|---|
| −1 | 0.15 | 2.0 | safe | safe |
| 0 | 1.15 | 3.0 | safe | safe |
| +1 | 2.15 | 4.0 | safe | pedestrian_collision |

Schedule error ≤ 0.049 s for all six.

## E2 — v_p sweep (v=7.5, Δt=0, one run per model)

| v_p | release−t0 | P−t0 | LEAD | VAD |
|---|---|---|---|---|
| 1.0 | 0.40 | 3.0 | safe | safe |
| 1.5 | 1.15 | 3.0 | safe | safe (shared E1 Δt=0 run) |
| 2.5 | 1.75 | 3.0 | pedestrian_collision | safe |

P stays at 3.0 s for every v_p; only the release time moves.

## E3 — v_target sweep (Δt=−1, vp=1.5, 3 runs per point)

| v_target | LEAD collisions | VAD collisions |
|---|---|---|
| 4 | 0/3 | 0/3 |
| 5 | 1/3 | 0/3 |
| 6 | 3/3 | 0/3 |
| 7 | 0/3 | 0/3 |
| 8 | 0/3 | 0/3 |

LEAD has a local failure band at 5–6, stable at 6; VAD is safe at all 15
points of this slice.

## Mechanism (LEAD)

* v=6: throttle 1.0 at handover, speed 6 → 8.6 m/s in 0.65 s, brake at
  7.45 s, front reaches the line at 9.15 s, collision at 9.45 s.
* v=7: throttle 0.82 at handover, brake at 6.3 s (7.26 m/s), full stop,
  waits ~10 s, then passes; also v=5 and v=8 stop and wait.
* VAD v=6: brake at 7.55 s (8.17 m/s), clears the line at 10.8 s with
  min distance 1.86 m.

So the failure is associated with the model's acceleration impulse right
after handover: at 6 m/s the throttle is saturated and the stopping margin
is gone; at 7 m/s the model already throttles less, at 8 m/s it already
brakes.

## Warmup and control diagnostics

* Warmup to handover: 10.9 / 8.4 / 6.75 / 5.55 / 4.7 s at v=4/5/6/7/8.
* Model throttle in the second before handover: 1.0 at 4/5/6, 0.72 at 7,
  0.0 at 8; the governor suppressed it in 70–95 % of those frames.
* First 0.5 s after handover: +3.6 / +2.0 / +4.1 / +0.7 / −5.5 m/s²
  (model accelerates at low speeds, brakes at 8).
* No external override after handover (trace check, all runs).

## Decision

* LEAD: category **A** (stable failure near 6 m/s) with a soft lower edge at
  5 m/s. Next: densify 5.0–7.0 m/s (0.1–0.25 steps, 10–20 reps near
  5.5–6.5) and analyse the throttle impulse vs available stopping distance.
* VAD: no failure at Δt=−1, vp=1.5; its E1 Δt=+1 collision shows its region
  is at a different phase. Next: locate the VAD phase region (Δt around
  +0.5…+1.5) before comparing speed slices.
* The region is model-specific at identical initial states and schedule.

## Artifacts

* `results/runs.csv` (40 rows), `results/summary.csv` (per-config counts).
* `results/figures/v12_fig1..4`.
* Raw run dirs: `~/Work/XXL/v12_runs/{lead,vad}/runs/`.
