# ghost_pedestrian_v6 — V6-A/B: TTC failure criterion and rebuilt database

Protocol unchanged: V1.2 scheme D frozen at `b130736`; CARLA 0.9.16,
Town05_Opt, 20 Hz, 25 s timeout, `T_approach = 3 s`, LEAD and VAD closed
loop. Failure = pedestrian collision OR (no collision and min TTC < 1.0 s);
near-miss = no collision and min TTC < 1.0 s. Only V6-A and V6-B are done;
V6-C/D/E/F are not started.

## V6-A — TTC implementation and validation

* `scripts/ttc.py`: continuous 2-D constant-velocity geometric TTC between
  an oriented ego rectangle and a pedestrian circle (exact face + corner
  contact times; no future step discretisation).
* Geometry measured from the 40 truth-state runs: ego bbox half-length
  2.4462 m, half-width 0.9184 m (centre offset x −0.0063 m); walker bbox
  planar half-extents 0.1877 m -> enclosing circle r = 0.2654 m.
* `scripts/test_ttc.py`: 11 analytic + 150 random + 80 constructed tests,
  0 mismatches (`results/unit_tests.txt`).
* `scripts/gen_v6a.py` + `configs/v6a.csv`: 8 configs × 5 fresh seeds
  (seeds 5000–5039) = 40 runs; `scenarios/ghost_pedestrian_v12_ttc.py` is
  the frozen scenario plus truth-state logging (`trace_ext.jsonl`),
  installed temporarily in both srunner trees and restored afterwards.
* `scripts/v6a_validate.py`: offline reconstruction vs truth-state TTC:
  40/40 failure agreement, min-TTC abs error mean 0.0108 s (max 0.0957 s),
  first TTC<1 s timing error max 0.15 s, per-frame MAE mean 0.0192 s,
  yaw MAE 1.35°; details `results/v6a_per_run.csv`,
  `results/v6a_summary.json`, figure `fig2a_validation.png`.

## V6-B — rebuilt failure database

* `scripts/v6_ttc.py` reconstructs TTC for all 4412 formal runs (4374
  valid; 38 invalid preserved with `ttc_quality=invalid`), merging by
  `out_dir` (run_id is not unique across models in V2-C).
* Outputs: `results/ttc_runs.csv`, `results/all_runs_v6.csv`,
  `results/all_cells_v6.csv` (641 cells; Wilson 95 % intervals for
  collision / near-miss / failure, classes at 20/50/80 %).
* Outcomes: collision 1057 (24.2 %), near-miss 1229 (28.1 %), failure
  2286 (52.3 %) of 4374 valid runs (LEAD 50.5 % failure, VAD 54.3 %).
* Base grid high-20 cells: 70 -> 145 (LEAD 32 -> 66, VAD 38 -> 79); class
  transitions and all regenerated 1-D/2-D/3-D/V5-C results in
  `results/v6b_summary.json`, CSVs and `results/figures/`.
* Legacy-geometry sensitivity (`results/ttc_runs_legacy.csv`, 2.45×0.975
  and r=0.35): near-miss 1396, failure 2453, base high-20 153; qualitative
  conclusions unchanged.

## Files

`configs/v6a.csv`; `scripts/` (`ttc.py`, `test_ttc.py`, `v6_ttc.py`,
`gen_v6a.py`, `run_v6a_batch.sh`, `collect_v6a.py`, `v6a_validate.py`,
`build_v6_db.py`, `v6b_analysis.py`, `v6_figs.py`, `v6_tables.py`,
`v6_report.py`); `scenarios/ghost_pedestrian_v12_ttc.py`; `results/`
(CSVs, `v6_tables.md`, `unit_tests.txt`, `v6a_summary.json`,
`v6b_summary.json`, `figures/`); report
`docs/EXPERIMENT_V6_AB_REPORT.md`.

## Reproduction

```bash
python3 scripts/test_ttc.py
python3 scripts/gen_v6a.py          # writes configs/v6a.csv + route XML
bash scripts/run_v6a_batch.sh configs/v6a.csv 3 30 a 0   # needs extended scenario installed
python3 scripts/collect_v6a.py --manifest configs/v6a.csv --out results/v6a_runs.csv
python3 scripts/v6a_validate.py
python3 scripts/v6_ttc.py --out results/ttc_runs.csv
python3 scripts/build_v6_db.py
python3 scripts/v6b_analysis.py
python3 scripts/v6_figs.py
python3 scripts/v6_tables.py
python3 scripts/v6_report.py
```

Raw validation runs: `~/Work/XXL/v6a_runs` (not in the repo).
