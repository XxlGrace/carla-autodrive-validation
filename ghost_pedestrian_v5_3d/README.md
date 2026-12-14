# ghost_pedestrian_v5_3d — V5 initial 3-D exploration

Protocol: V1.2 scheme D, frozen at commit `b130736`
(`docs/EXPERIMENT_V1_2_PROTOCOL.md`). LEAD and VAD closed loop, CARLA
0.9.16, Town05_Opt, 20 Hz, 25 s timeout, `T_approach = 3 s`, unchanged
controller, weights, map and tolerances. This is the exploratory 3-D
stage of `三维实验1`: build the 3-D physical space
`(v_e, v_p, Δt)` from all compatible 1-D/2-D runs, fill the missing
cells to 5 valid runs, and analyse the 3-D failure structure. V5-C
(local densification) is not started.

## Grid

| variable | values | points |
|---|---|---|
| v_e | 5.5, 6, 6.5, 7, 7.5, 8 m/s | 6 |
| v_p | 1, 1.5, 2, 2.5, 3 m/s | 5 |
| Δt | −1, −0.5, 0, +0.5, +1, +1.5 s | 6 |
| model | LEAD, VAD | 2 |

180 physical configurations per model, 168 realisable (12 per model are
protocol-infeasible: `vp = 1` with Δt = −1/−0.5 needs a pedestrian release
before handover, `dt < −OFF0(vp)`). Infeasible cells are marked in
`results/feasibility_mask.csv` and are neither safe nor failing.

Existing runs are reused: any grid cell that already has ≥ 5 valid runs
is not rerun. V5-0 found 160 untested feasible cells (80 per model), so
the new set is 800 runs: V5-A1 (vp = 1/1.5/3) 350 and V5-A2
(vp = 2/2.5) 450, of which 7 pilot runs are part of A1/A2.

Seeds 800–1599, five per cell (`repeat 0–4`), passed to the scenario and
the traffic manager. The pilot uses `repeat 0` of four untested cells.

Result: 800 new runs, 793 valid; 335 of 336 feasible cells are tested.
Three cells stay below 5: LEAD (6.5, 2.5, +1.5) and LEAD (8, 3, −1) have
4 valid runs (one approach-time rejection each), and VAD (8, 2.5, −1) is
untested because the 5 runs hit the wall-time guard and the retries could
not start while another job held 20 GB of the shared GPU (CARLA OOM).
All three are non-high / at Δt = −1 where every VAD cell is empty.

## Files

* `configs/v5all.csv` (800 rows), `v5a1.csv` (350), `v5a2.csv` (450),
  `pilot.csv` (7), `feasibility_grid.csv`.
* `scripts/`: `gen_v5.py` (V5-0 manifests + XML), `run_v5.py`,
  `run_v5_batch.sh` (sharded, per-model friendly), `collect_v5.py`,
  `build_v5_db.py` (merge, feasibility, cells, audit), `v5_analysis.py`
  (danger windows, slices, connectivity, overlap, coverage, protocol
  audit), `v5_common.py`, `v5_figs.py` (3-D maps, 34 slices, ridges),
  `v5_tables.py`, `split_sets.py`, `finalize_v5.sh`.
* `results/`: `all_3d_runs.csv` (3270 runs, 3232 valid) /
  `all_3d_cells.csv` (360 cells: 30 LEAD + 38 VAD high at 20 %,
  12 infeasible per model), `feasibility_mask.csv`, `protocol_audit.csv`,
  `danger_windows.csv`, `slice_analysis.csv`, `components_3d.txt`,
  `overlap_3d.txt`, `overlap_cells.csv`, `coverage_comparison.csv`,
  `v5_3d_rate.html`, `figures/` (3-D rate/class, 34 slices, ridge,
  movement, overlap, coverage, trajectories), and `pilot/`, `v5a1/`,
  `v5a2/` per-set run tables.

## Reproduction

```bash
python3 scripts/gen_v5.py
bash scripts/run_v5_batch.sh configs/v5_vad_rest.csv 2 45 a 0     # VAD shards
bash scripts/run_v5_batch.sh configs/v5_lead_rest.csv 1 0 b 30   # LEAD shard
bash scripts/finalize_v5.sh
```

Raw runs: `~/Work/XXL/v5_3d_runs` (routes, runs, logs; not in the repo).
