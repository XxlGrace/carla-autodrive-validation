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

## Follow-up P0 / P1 / P2 (2026-12-20)

- **P0 offline audit (`results/p0_zero_audit.csv`, `results/ttc_rect_rect_runs.csv`,
  `results/ttc_rect_rect_tasks.csv`, `results/p0_summary.json`,
  `scripts/p0_offline_audit.py`)**:
  corrected CARLA local axes (local +Y = right), separated first circle vs exact
  bbox overlap, replaced the fixed 2.3 m/s bump threshold with a baseline-relative
  residual split into pre/during/post-contact phases, and recomputed swept
  rectangle-rectangle TTC (offline + full-state reference). Result: 106 old
  circle-zero uncollided runs -> 97 exact bbox overlaps / 9 circle-only; 49
  during-contact and 42 post-contact (+0.05 s) walker-velocity anomalies; old
  threshold had 5 high-vp false positives. Rectangle-rectangle TTC: 277 -> 263
  failures (196 -> 182 near-misses), 14 run failures flip to safe; offline point
  H/L/U changes only A2L_01 and EFL_02 (H->U); reference point labels unchanged.
- **P1 physical-contact validation (`p1_contact_audit/results/`)**:
  60 runs (6 configs x 10 seeds 130000+), full 3D actor state, yaw/pitch/roll,
  3D bbox, walker control, both-side collision sensor setup and top/side MP4
  videos. 60/60 complete, 60/60 3D, 60/60 videos. 16 ego-sensor collisions all
  on vehicle right (front-right 14, rear-right 2); 31 exact bbox overlaps
  (front-left 20, front-right 10, rear-right 1); 17 post-contact walker-velocity
  anomalies (front-left 14, front-right 3), all with zero ego-sensor collision.
  Vertical bbox overlap median 1466.8 mm (vertical separation ruled out).
  Walker-side sensor attached but returned 0 events even on 16 ego-confirmed
  collisions (teardown timing / CARLA walker-sensor limitation to check).
  Raw data and videos: `~/Work/XXL/v6p1_runs/`.
- **P2 mirrored actor/crossing validation (`p2_mirror_audit/results/`)**:
  60 runs (same 6 configs, seeds 140000+, walker direction and occluder mirrored
  across ego longitudinal axis). 60/60 complete, 3D and videos. VAD configs had
  0 collisions / 0 exact overlaps / 0 post-contact anomalies; only LEAD had 1
  rear-left overlap. Compare P1: VAD release speed median rose 0.72-2.21 ->
  7.52-8.06 m/s and min center distance 1.36-1.79 -> 2.32-3.28 m, showing the
  actor-level mirror on fixed Town05_Opt did not preserve occlusion/behavior
  (not a clean test of collision-side asymmetry; a truly symmetric map/route
  mirror is required). Raw data and videos: `~/Work/XXL/v6p2_runs/`.
