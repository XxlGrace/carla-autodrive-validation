# Raw data backup — V6 overnight follow-up (2026-12-20)

- `v6night_raw_2026-12-20.tar.zst`: zstd-compressed archive of the server
  directory `~/Work/XXL/v6night_runs` (242 MB uncompressed), containing every
  attempt's raw `summary.json`, `trace.jsonl`, `trace_ext.jsonl`,
  `ttc_frames.jsonl`, `ttc_labels.json`, route XML, `run_meta.json`,
  `eval.log` and runner logs/manifests for the V6 overnight experiment.
- 595 attempts / 591 valid logical runs / 4 technical invalid attempts.
  No frame images were saved. Historical V6-A/B data are untouched.
- SHA256: `cf5ad7757c35de1df90943c8dd152417036f789e9dba1687f074a64f1900b070`.
- `run_ledger.csv` and `summary.json` are copied here for quick inspection;
  analysis tables and morning report are on `main` under
  `ghost_pedestrian_v6night/` (commit `835e792`).
