# ghost_pedestrian_v2 — V2-A formal 1-D sweep

Protocol: V1.2 scheme D, frozen at commit `b130736`
(`docs/EXPERIMENT_V1_2_PROTOCOL.md`). Scenario snapshot:
`scenarios/ghost_pedestrian_v12.py` (same file installed as
`srunner/scenarios/ghost_pedestrian_v12.py`).

## Grid (V2-A)

Both models use the same 37 unique configurations, 5 repetitions each
(370 runs). `T_approach = 3 s`, CARLA 0.9.16, Town05_Opt, 20 Hz.

| experiment | scanned variable | range | step | points | fixed |
|---|---|---|---|---|---|
| E1 | Δt | −1.00 … +2.00 s | 0.25 | 13 | v=7.5, vp=1.5 |
| E2 | v_p | 1.00 … 3.00 m/s | 0.25 | 9 | v=7.5, Δt=0 |
| E3 | v_e | 4.0 … 12.0 m/s | 0.5 | 17 | Δt=−1, vp=1.5 |

Memberships total 39; two configurations coincide:
* E1 Δt=0 (v=7.5, vp=1.5) = E2 vp=1.5
* E1 Δt=−1 (v=7.5, vp=1.5) = E3 v=7.5

so 37 unique runs per repetition. The analysis maps the shared runs to both
experiments.

## Repetitions and seed

Each configuration is run 5 times with `seed = repeat = 0…4` and
`repeat_id = same`. The seed is passed to the scenario (`V1_SEED`) and to
CARLA's traffic manager (`--traffic-manager-seed`); it seeds Python, NumPy,
PyTorch and cuDNN in the scenario process. The walker blueprint and scene
geometry are fixed, so the seed does not change the scenario layout; the
repetitions sample the remaining run-to-run and traffic-manager variability.
Results are reported as repeated-run empirical failure counts, not as road
crash probabilities.

## Endpoint checks (before the sweep)

The unverified ends of the grid are checked first and, if they pass the
acceptance criteria, counted as the first repetition of their point:

* E3 v=12.0 and v=10.0 (the 55 m lead may be too short for a stable 12 m/s
  handover; this is a protocol limit, not a tolerance to widen),
* E2 vp=3.0,
* E1 Δt=+2.0.

If an endpoint fails systematically, that experiment's affected points stop
and the failure is reported; the acceptance tolerances are not widened.

## Files

* `configs/v2a_grid.csv` — 37 unique configurations.
* `scripts/gen_v2_sweep.py` — manifest/routes.
* `scripts/run_v2.py` — runner (CARLA boot/stop, summary polling).
* `scripts/collect_v2.py` — per-run CSV.
* `scripts/analyze_v2.py` — V2 report figures.
* `results/` — runs.csv, summary.csv, figures.
