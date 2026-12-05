# V1.2 pilot — scheme D protocol validation (6 runs)

Goal: prove the protocol can set the physical variables it names, before any
sweep. This is not a result run.

## Setup

* LEAD (TransFuser) and VAD-Base, CARLA 0.9.16, Town05_Opt, 20 Hz / 0.05 s.
* `T_approach = 3 s`, `Δt = −1 s`, `v_p = 1.5 m/s`, `T_p = 1.85 s`.
* `v_target ∈ {4, 6, 8} m/s`, one run per model and point.
* Initialization: longitudinal PI (throttle/brake) + Stanley lane keeping
  (steer), applied after the model each tick. The model receives sensors and
  updates its history; its own command is logged but not applied.
* Handover when `d_front ≤ v_target·3 m` and `|v − v_target| ≤ 0.1 m/s` for
  10 consecutive frames. Then `T_a = d0/v_e`, `t_p_plan = t0 + T_a + Δt`,
  `t_release = t_p_plan − T_p`; no external control afterwards.

## Handover and event state

| model | v_target | v@handover | d@handover | T_a | lateral@handover | heading err | release err | P err | outcome |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| LEAD | 4 | 4.0001 | 11.890 | 2.973 | 0.002 m | 0.001° | 0.028 s | 0.028 s | safe_pass |
| LEAD | 6 | 5.9891 | 17.732 | 2.961 | 0.004 m | 0.001° | 0.039 s | 0.039 s | pedestrian_collision |
| LEAD | 8 | 8.0027 | 23.964 | 2.994 | 0.006 m | 0.015° | 0.006 s | 0.006 s | safe_pass |
| VAD  | 4 | 4.0001 | 11.890 | 2.973 | 0.002 m | 0.001° | 0.028 s | 0.028 s | safe_pass |
| VAD  | 6 | 5.9891 | 17.732 | 2.961 | 0.004 m | 0.001° | 0.039 s | 0.039 s | safe_pass |
| VAD  | 8 | 8.0027 | 23.964 | 2.994 | 0.006 m | 0.015° | 0.006 s | 0.006 s | safe_pass |

The two models have identical handover states (same init controller), so the
difference afterwards is the model. Handover times are 10.95 / 6.80 /
4.75 s; release 11.10 / 6.95 / 4.90 s; pedestrian at P 12.95 / 8.80 / 6.75 s.

## Checks

| check | target | result |
|---|---|---|
| handover speed error | ≤ 0.10 m/s | 0.0001–0.0109 |
| handover lateral offset | ≤ 0.10 m | 0.002–0.006 |
| handover heading error | ≤ 1° | ≤ 0.015 |
| release time error | ≤ 0.10 s | 0.006–0.039 |
| pedestrian P error | ≤ 0.10 s | 0.006–0.039 |
| post-handover overrides | 0 | 0 in all six (trace compare) |
| handover distance error | ≤ 0.20 m | 0.036–0.268 |

The only miss is the distance error at 6 m/s (0.268 m). At 20 Hz one frame is
`v·0.05` = 0.30 m, so 0.20 m is below the sampling floor. Options: accept
`v·0.05` as the tolerance, or trigger on the frame closest to `d_target`
(half-frame rule) to halve it.

## Notes

* The initialization controller must steer as well as set speed: with the
  model's own steering during warmup, VAD drifted 1.3 m left and its
  handover pose differed from LEAD's. With Stanley lane keeping both models
  hand over at the lane centre.
* The models accelerate or brake immediately after handover (LEAD v=6
  throttle 0.41 → 1.0 at t0; VAD 0.41 → 0.73). This is the closed loop, not
  an initialization error; the pilot collision at LEAD v=6 is model
  behaviour and is labelled as such.
* Wall time per run: LEAD 31–37 s, VAD 129–167 s.
