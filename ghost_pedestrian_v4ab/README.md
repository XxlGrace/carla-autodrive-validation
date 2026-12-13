# ghost_pedestrian_v4ab — V4-A/B/C: pedestrian speed in the 2-D structure

Protocol: V1.2 scheme D, frozen at commit `b130736`
(`docs/EXPERIMENT_V1_2_PROTOCOL.md`). `T_approach = 3 s`, CARLA 0.9.16,
Town05_Opt, 20 Hz, 25 s timeout, unchanged controller, weights, map and
tolerances; LEAD and VAD closed loop. This is stage 4 of `二维实验3`,
after V3-D (stages 1–3).

The earlier `ghost_pedestrian_v4` directory (November) is a different,
superseded scenario and is untouched by this round.

## Grid

| set | scanned variable | fixed | new runs |
|---|---|---|---|
| V4-A | vp × Δt | v_e = 7.5 m/s, vp = 1/1.5/2/2.5/3, Δt = −1 … +1.5 | 200 |
| V4-B | v_e × vp | Δt = 0, v_e = 5.5/6/6.5/7/8, vp = 1/2/2.5/3 | 200 |
| V4-B+1 | v_e × vp | VAD only, Δt = +1, same v_e and vp | 100 |
| V4-C | confirmation | 10 fragile 5-run cells × 15 fresh seeds | 150 |

Cells already measured are reused, not regenerated: the vp scan at
v_e = 7.5, Δt = 0 (V2-C) and the vp = 1.5 cross-sections (V2/V3/V3-D).
The walker arrival offset follows the V1.2 rule `tp = 3 − OFF0(vp)`
(tp = 2.600/1.850/1.450/1.250/1.100 s), so the pedestrian reaches the
crossing 3 s after handover for Δt = 0.

`vp = 1.0` with Δt = −1/−0.5 needs a release before handover
(`dt < tp − T = −0.4 s`) and is rejected by scheme D
(`release_clamped`); those 20 runs are reported as protocol-infeasible
and stay out of every denominator.

## Seeds and repetitions

V4-A/B use seeds 400–599, five per cell (repeat 0–4, `seed = repeat + base`
within a cell). V4-C uses 600–749, fifteen per cell on fresh seeds.
Seeds are passed to the scenario and the traffic manager as in V2/V3.

## Files

* `configs/v4a.csv`, `v4b.csv`, `v4badd.csv`, `v4c.csv`, merged
  `v4all.csv` (the 500-run grid; V4-C has its own manifest).
* `scripts/gen_v4.py` (grid manifest + route XML), `gen_v4c.py`
  (confirmation manifest), `run_v4.py` / `run_v4_batch.sh` (closed loop),
  `collect_v4.py` (summary → CSV), `build_v4_db.py` (merge with V3-D,
  cells, audits), `revision_v4.py` (behaviour/timing features),
  `v4_analysis.py` (contact model, figures), `v4_tables.py`,
  `audit_v4.py`, `v4_stats.py`.
* `results/`: `v4all_runs.csv` (raw summaries), `all_v4_runs.csv` /
  `all_v4_cells.csv` (merged 2320-run database after V4-C),
  `v4_a_cells.csv`, `v4_b_cells.csv`, `v4_add_cells.csv`,
  `v4_tables.md`, `v4_stats.json`, `audit_v4.txt`, `figures/`.

## Reproduction

```bash
python3 scripts/gen_v4.py --mode v4a --out configs/v4a.csv
python3 scripts/gen_v4.py --mode v4b --out configs/v4b.csv
python3 scripts/gen_v4.py --mode v4badd --out configs/v4badd.csv
python3 scripts/gen_v4c.py
bash scripts/run_v4_batch.sh configs/v4all.csv 2 45
bash scripts/run_v4c_batch.sh configs/v4c.csv 2 45
bash scripts/finalize_v4.sh
```

Raw runs: `~/Work/XXL/v4ab_runs` (routes, runs, logs; not in the repo).

## Result summary

See `docs/EXPERIMENT_V4_AB_REPORT.md`.
