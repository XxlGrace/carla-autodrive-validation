# Raw trace and summary backup (2026-12-19)

Backup of the raw per-run data of the CARLA ghost-pedestrian
validation experiments, created 2026-12-19 on the lab server.

* Source: `~/Work/XXL/{v2_runs,v3_runs,v3c_runs,v3d_runs,v4ab_runs,v5_3d_runs,v5c_runs}`
* Repository main commit at backup time: `fa2a0a0bab24e99bea1b1d138493fa00bd5afa3e`
* Archive: `raw_runs_2026-12-19.tar.zst` (49869011 bytes compressed from ~1.1 GB,
  4412 formal runs in `manifest_runs.csv` + 101 diagnostic/legacy run dirs;
  31,349 files; empty `frames/` directories pruned)
* SHA-256: `503e09ce7dae32dffc344152fb511c57573155a33578ddbfe53170214cadb0e4`
* `manifest_runs.csv`: one row per formal database run
  (`run_id, source_experiment, model, valid, rel_dir`); the 101 diagnostic /
  legacy directories not in the formal database are also inside the archive.

## Contents

For every run directory:
`trace.jsonl` (20 Hz per-frame ego/pedestrian positions, speeds, distances,
controls, occlusion/in_fov; 34 fields), `summary.json` (~75 fields incl.
`min_distance_m`, `min_distance_time_s`, collision/termination/release
timing, geometry), `run_meta.json`, `vad_trace.jsonl` (VAD runs only),
`frames_manifest.jsonl` (empty: formal runs save no images),
`checkpoint.json`, `eval.log`; plus the route XML files under `routes/`.

Formal run counts by source: c1 7, c2 500, c3a 145, c3b 125, c3c 15, c4a 90, c4b 105, c4c 30, c5 125, e3a 100, e3b 60, e3c 60, e3d 40, v2c 900, v3a 250, v3b 60, v3c 350, v4a 200, v4b 200, v4badd 100, v4c 150, v5 800.

## Restore

```bash
sha256sum -c SHA256SUMS.txt
zstd -d raw_runs_2026-12-19.tar.zst | tar -C /path/to/Work/XXL -xf -
```
