# V6 overnight follow-up experiment (2026-12-20)

Independent workspace for the V6 follow-up overnight experiment described in
`V6_整夜补充实验.md`, built on top of V6-A/B (`f914576`).  No historical
database, trajectories, weights, controller code, map or tolerances were
overwritten.

## What was run

- Protocol: V1.2 scheme D (`b130736`), CARLA 0.9.16 Town05_Opt, 20 Hz,
  `T_approach=3 s`, frozen LEAD/VAD agents, measured TTC geometry including
  planar bbox offset `-0.0063 m` and walker circle `r=0.2654 m`.
- 88 pre-registered tasks (`tasks/V6_tasks.csv`), 14-point first batch
  (C1 VAD dt=0/+0.5 and C2 LEAD vp=2 dt=+0.5), adaptive queue
  (`tasks/V6_queue.py`) with Wilson 95% alpha=0.20 H/L/U, U top-up once,
  gap/path triggers, 8 h budget with 20 min dispatch cutoff, hard cap 1465.
- Three parallel workers (CARLA ports 2500/2510/2520, TM ports
  9900/9910/9920), one independent route/run directory per attempt, seeds
  allocated from 60000+ (old manifests max seed 5039; `state/seed_scan.json`).
- Results: **595 attempts, 591 valid logical runs, 4 technical invalid
  attempts** (retained in `results/run_ledger.csv`), 55,405 s elapsed
  (01:16:52–09:16:52; last in-flight settled 08:58:55).  All triggered
  adaptive coordinates that fired at first batch: C1 gap=0 (C1_02/C1_03/
  C1_04 U after 40) so D0/D1/D3/D4 were not triggered; C2_01 (I) U after 40
  so D2/D2R/X1 were not triggered; C2_05/C2_06/C2_02/C2_03 etc labels are
  in `morning_report.md`; C3L/C3V/A2 completed; X2 triggered by C3V_02 vs
  C3V_03 difference 0.70 but budget ended before execution; E partial
  (6/10 or 5/10 per point).
- At completion the temporary extended-logging scenario was restored in
  both trees (sha256 `ce96114ff8c676e87a414c9235f5456f900dc71eafcf802cf89f85504cce499b`).

## Files

- `morning_report.md`: answers to the main questions, tables, limitations and
  next steps.
- `results/`: final ledger, progress/next, cells_by_batch, path_nodes,
  decisions, ttc_audit/crosstab/impact/review, sensitivity, F1–F4, geometry,
  model overlap, readback audit, E repeatability, summary.json and
  `results/figures/fig1..fig7` (PNG + vector PDF).
- `scripts/`: task generator, queue, orchestrator (`runner.py`),
  collector (`collect_night.py`), two-label TTC (`night_ttc.py`,
  `offline_geo.py`), analysis/figures/report and cleanup (`finalize.sh`).
- `tasks/`: `V6_tasks.csv` (88 rows) and `V6_queue.py`.
- `configs/readback_preflight.csv`: XML readback of all 88 tasks
  (5-decimal targets, Tp table).
- `reference/`: frozen copies of V6-B summary tables used by the offline
  analysis (not new data; do not overwrite).

## Raw data preservation

All raw run directories (`summary.json`, `trace.jsonl`, `trace_ext.jsonl`,
`ttc_frames.jsonl`, `ttc_labels.json`, route XML, `run_meta.json`,
`eval.log`, no frame images) and logs remain on the lab server at
`~/Work/XXL/v6night_runs/` and are archived as
`~/Work/XXL/v6night_raw_2026-12-20.tar.zst` (14,967,472 bytes,
SHA256 `cf5ad7757c35de1df90943c8dd152417036f789e9dba1687f074a64f1900b070`).
Run `scripts/finalize.sh` only reads the ledger and results; it never
touches historical V6 data.
