# V1.2 protocol (frozen for the validation batch)

Status: frozen after the six-run pilot. All validation runs below use exactly
this protocol.

## Platform

* CARLA 0.9.16, Town05_Opt, synchronous, fixed step 0.05 s (20 Hz).
* LEAD (TransFuser, `checkpoints/transfuser/model_0030.pth`) and VAD-Base
  (`vad_b2d_base.pth`), weights and native controllers unchanged.
* Original ghost-pedestrian road: Town05 straight section, Nissan Patrol
  occluder with 1.2 m nose gap, walker blueprint `walker.pedestrian.0022`,
  crossing 55 m from the ego spawn.

## Five phases

* **S0** init: map, ego, occluder, walker, sensors. The walker stands at the
  kerb (4.0 m offset) and does not move.
* **S1** warmup: the model receives sensors and updates its history; the
  initialisation controller owns the vehicle:
  * longitudinal PI on the speed error (throttle/brake),
  * lateral Stanley on the crossing road axis (steer). The map-waypoint
    direction is not used: this route runs against the lane direction and
    that flips every sign.
  * `model_control` and `applied_control` are logged every tick.
* **S2** handover at the **first frame at the position trigger**
  `d_front ≤ v_target · T_approach`; we never drive past it to wait for
  speed stability. At that frame record `t0, v_e, d0, yaw, lateral`.
  `T_a = d0 / v_e`. If the state misses the acceptance criteria the run is
  invalid, not delayed.
* **S3** interaction: `t_p_plan = t0 + T_a + Δt`,
  `t_release = t_p_plan − T_p(v_p)`. No external control after handover.
  A negative release time is never clamped: the run is invalid
  (`release_clamped`).
* **S4** end: `pedestrian_collision`, `other_collision`, `safe_pass`,
  `early_clear`, `scenario_timeout`, `technical_invalid`.

## Acceptance criteria

| quantity | criterion |
|---|---|
| speed at handover | \|v − v_target\| ≤ 0.10 m/s |
| position at handover | \|d − v_target·T_approach\| ≤ v_target·0.05 + 0.02 m |
| approach time | \|T_a − T_approach\| ≤ 0.05 s |
| lateral offset at handover | \|lat\| ≤ 0.10 m |
| heading at handover | \|yaw − road yaw\| ≤ 1° |
| release time | \|actual − plan\| ≤ 0.10 s |
| pedestrian at P | |actual − plan| ≤ 0.10 s |
| after handover | external override count = 0 |
| init | no collision during warmup |

## Labels

* `safe_pass`: no collision, rear bumper cleared the line by 1 m after the
  walker was released.
* `early_clear`: the ego cleared the line before the walker was released.
* `scenario_timeout`: no collision and not cleared within 25 s of handover.
* collisions are split by object (`walker` vs anything else).
