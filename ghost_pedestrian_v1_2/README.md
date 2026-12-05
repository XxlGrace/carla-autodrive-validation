# ghost_pedestrian_v1_2 — scheme D protocol validation

Purpose: verify that the physical variables the experiment names are the
variables CARLA actually produces, before any large sweep.

## Protocol (S0–S4)

* **S0** — scenario initialization: Town05_Opt, original road, Nissan Patrol
  occluder (1.2 m nose gap), fixed walker blueprint
  (`walker.pedestrian.0022`), 20 Hz / 0.05 s synchronous.
* **S1** — model warmup: the model receives sensors and updates its history,
  but an initialization controller holds the pose: longitudinal PI
  (throttle/brake) plus Stanley lane keeping (steer). Both the model's own
  command and the applied command are logged; only the applied one reaches
  the vehicle.
* **S2** — handover: when the front bumper reaches
  `d_target = v_target * T_approach` and the speed has been within
  ±0.1 m/s for 10 frames, record `t0, v_e, d0` and start the schedule.
* **S3** — interaction: `T_a = d0 / v_e`,
  `t_p_plan = t0 + T_a + Δt`, `t_release = t_p_plan − T_p(v_p)`.
  No external control after handover.
* **S4** — outcome: `pedestrian_collision`, `other_collision`,
  `safe_pass`, `early_clear`, `scenario_timeout`, `technical_invalid`.

## Files

* `scenarios/ghost_pedestrian_v12.py` — scenario + governor + logs.
* `scripts/gen_v12_routes.py` — routes/manifest for a point list.
* `scripts/run_v12.py` — runner (same CARLA boot/stop as V1).
* `scripts/collect_v12.py` — per-run CSV from `summary.json` + trace.

## Pilot (P2 step 1–8)

LEAD and VAD, `T_approach = 3 s`, `Δt = −1 s`, `v_p = 1.5 m/s`,
`v_target ∈ {4, 6, 8}`, one run each. Pass criteria checked in
`results/pilot/`: speed error ≤ 0.1 m/s, position error ≤ 0.2 m,
heading error ≤ 1°, release/P error ≤ 0.10 s, zero post-handover overrides.
