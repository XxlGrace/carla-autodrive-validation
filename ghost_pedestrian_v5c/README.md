# ghost_pedestrian_v5c — V5-C refinement and spatial-property validation

Protocol: V1.2 scheme D, frozen at `b130736` (`docs/EXPERIMENT_V1_2_PROTOCOL.md`).
LEAD and VAD closed loop, CARLA 0.9.16, Town05_Opt, 20 Hz, 25 s timeout,
`T_approach = 3 s`, unchanged controller, weights, map and tolerances.
This round follows `三维实验2`: V5-C1 fixes, V5-C2 global 3-D offset grid,
V5-C3 VAD danger-phase refinement/extension, V5-C4 LEAD local structure
and connection paths, V5-C5 model comparison, and the publication figures.

## Sets and manifests

| set | directory | cells | new runs | notes |
|---|---|---|---|---|
| C1 | `results/fix/` | 3 | 7 | fill LEAD (6.5,2.5,+1.5) and (8,3,−1) to 5; VAD (8,2.5,−1) 0→5 |
| C2 | `results/global_refinement/` | 50 configs × 2 | 500 | offset 3-D grid: v_e 5.75–7.75, v_p 1.25–2.75, Δt −0.75…+1.25, index-sum even |
| C3-A | `results/vad_phase_refinement/` | 36 VAD | 145 | Δt ±0.25/0.75/1.25/1.75 around the ridge, 5 per cell |
| C3-B | `results/vad_phase_extension/` | 27 VAD | 125 | Δt +1.75/+2/+2.25 at v_e 7.5/8, all v_p (overlap with C3-A reused) |
| C4-A | `results/lead_local_refinement/` | 28 feasible LEAD | 90 | B neighbourhood: v_e 7.375–7.75, v_p 1.25–1.75, Δt −1/−0.875/−0.75 |
| C4-B | `results/lead_local_refinement/` | 6 LEAD | 105 | top-ups on the candidate connection path (7.0/1.5/−0.5 → 60; others → 20) |
| C4-C | `results/connectivity_validation/` | 6 midpoints | 30 | midpoints of six adjacent high-node edges (3 VAD, 3 LEAD) |
| C5 | `results/model_comparison/` | 8 configs × 2 | 125 | top both models to 20 on 4 clear-difference + 4 boundary/path cells |

C3-C (added after the first C3 pass): `Δt = +2.5 s` at v_e = 8 for
v_p = 2/2.5/3 (15 runs), following the document's rule "extend to +2.5 s
only if +2.25 s is still high"; +2.25 s was 3/5, 3/5, 4/5.

Existing runs are reused everywhere: a cell already at target is not
rerun (e.g. C4-A reuses 50 historical runs, C3-A/B reuse 35 and 10).
Seeds 1600–2571 (C1–C4B), 3000–3279 (C5/C4C) and 4000–4014 (C3-C) are
fresh; 1142 new runs in total.

## Files

* `configs/`: `c1.csv`, `c2.csv`, `c3a.csv`, `c3b.csv`, `c4a.csv`,
  `c4b.csv`, `c4c.csv`, `c5.csv`, `v5c_full.csv`, `v5c_vad.csv`,
  `v5c_lead.csv`.
* `scripts/`: `gen_v5c.py`, `gen_c5c.py`, `run_v5c_batch.sh`,
  `collect_v5c.py`, `build_v5c_db.py`, `v5c_common.py`,
  `v5c_analysis.py`, `v5c_style.py`, `v5c_figs.py`, `v5c_tables.py`,
  `v5c_report.py`, `split_sets_v5c.py`, `v5c_finalize.sh`.
* `results/`: `all_runs.csv`, `all_cells.csv` (all resolutions),
  `c1_completed.csv`, `c2_cells.csv`, `c3_danger.csv`,
  `c3_extension.csv`, `c4a_grid.csv`, `c4a_connectivity.txt`,
  `c4b_cells.csv`, `c4c_cells.csv`, `c5_cells.csv`,
  `connectivity_base_v5c.txt`, `overlap_v5c.txt`,
  `resolution_coverage.csv`, `refinement_yields.csv`,
  `protocol_audit_v5c.csv`, `v5c_tables.md`, `v5c_summary.json`,
  `figures/publication/` (PNG 300 dpi + PDF + SVG),
  `figures/interactive/` (Plotly HTML), `figures/slices/`,
  `figures/supplementary/`, and the per-set subdirectories above.

## Reproduction

```bash
python3 scripts/gen_v5c.py
python3 scripts/gen_c5c.py
python3 scripts/split_full.py
bash scripts/run_v5c_batch.sh configs/v5c_vad.csv 3 45 a 0
bash scripts/run_v5c_batch.sh configs/v5c_lead.csv 1 0 b 40
bash scripts/v5c_finalize.sh
```

Raw runs: `~/Work/XXL/v5c_runs` (routes, runs, logs; not in the repo).
