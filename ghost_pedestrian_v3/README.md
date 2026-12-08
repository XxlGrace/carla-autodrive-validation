# ghost_pedestrian_v3 — V3-A 2-D scan (v_e × Δt)

Protocol: scheme D frozen at `b130736` (same scenario, PID+Stanley init,
T_approach = 3 s, v_p = 1.5 m/s, 25 s timeout). Only the two scanned
variables change.

## Grid

v_e ∈ {5.5, 6.0, 6.5, 7.0, 7.5, 8.0} m/s; Δt ∈ {−1.0, −0.5, 0.0, +0.5,
+1.0, +1.5} s → 36 physical cells per model.

Reuse: the exact V2-A/B/C configurations (the Δt=−1 column and the
v=7.5 row; 11 cells per model) are not re-run. 25 new cells per model,
5 repetitions each (seeds 30–34) → 250 new runs. Existing cells with
more than 5 valid runs keep all of them.

## Phases

* V3-0: 4 cells ((5.5,0), (6.0,+1), (7.0,−0.5), (8.0,+1.5)), seed 30,
  both models (8 runs); protocol check before the batch.
* V3-A1: all 25 cells, seeds 30–32, both models (150 runs incl. V3-0).
* V3-A2: all 25 cells, seeds 33–34 (100 runs) → 5 per cell.
* V3-B (optional, if time): the −0.75 s connection candidates and the
  +0.75 s VAD band.

Run order: V3-0 → A1 → A2. `run_v3.py` is the same runner as V2;
`config_key = protocol|model|v|dt|vp|T` is written in every manifest and
run row.

## Commands

```
python scripts/gen_v3.py --phase 0 --out /tmp/v3_p0.csv
bash run_v3_batch.sh /tmp/v3_p0.csv 2 45
...
```

## Artifacts

`results/v3/` (runs, merged grid, summary, heatmaps, components,
behaviour maps), `docs/EXPERIMENT_V3_A_REPORT.md`.
