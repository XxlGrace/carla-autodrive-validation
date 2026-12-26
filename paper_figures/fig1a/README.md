# Paper Fig. 1(a) — CARLA top-down scene figure

This directory contains a **visualization-only** reproduction of the V7 task
`B3_VAD_01` used for paper Fig. 1(a). It does not modify the formal V7/V8
experiment scripts, routes, ledgers, summaries or statistics.

## Selected reference run

- Task: `B3_VAD_01` (VAD), model checkpoint/agent identical to V7 formal runs
- Reference run selected from `ghost_pedestrian_v7/configs/v7_all.csv`:
  run 2 in ascending-seed order = `v7_B3_VAD_01_r01_s160221` (**seed 160221**)
- Parameters: `v_e = 7.50000 m/s`, `v_p = 1.50000 m/s`, `Δt = -0.62500 s`,
  `t_approach = 3.00000 s`, `T_p = 1.85000 s`
- Map/scene: `Town05_Opt`, road 19, lane -1, V1.2 Scheme-D protocol,
  20 Hz synchronous simulation, same CARLA 0.9.16 off-screen renderer, weather,
  ego/occluder/walker blueprints and map-derived geometry as V7.

The screenshot run is a separate deterministic reproduction using the same
route parameters and seed as the selected run. Its handover state matches the
selected original run exactly (handover `t = 5.15000 s`, `d_front = 22.4286 m`,
`v = 7.4867 m/s`, yaw `90.257°`, release `t = 5.700 s`, conflict-point arrival
`t = 7.550 s`). **It is not claimed to be the identical raw frame of the
original statistical run**; its CARLA frame counter differs because it is a
new visualization run (handover frame in this capture: `5050`).

## Actual command sequence that produced the deliverables

Run from the repository root with the VAD Python environment
(`/home/lab2439/Work/XXL/envs/vad/vad-b2d-310/bin/python`), which provides
`carla`, `torch`, `matplotlib`, `Pillow` and the VAD dependencies:

```bash
python paper_figures/scripts/capture_scene.py \
    --task B3_VAD_01 \
    --model vad \
    --event handover \
    --width 3840 \
    --height 2160 \
    --camera-height 33 \
    --pitch -90 \
    --fov 55 \
    --output paper_figures/fig1a

python paper_figures/scripts/annotate_scene.py \
    --input paper_figures/fig1a/raw_handover.png \
    --metadata paper_figures/fig1a/scene_metadata.json \
    --lang zh \
    --output paper_figures/fig1a
```

Notes:

- The initial recommended camera height was 36 m; it was adjusted slightly to
  **33 m** after checking framing. At 33 m / FOV 55° the 4K frame gives about
  2.3 m behind the ego rear bumper and about 4.7 m ahead of the conflict line,
  matching the requested rear 2–3 m / front 3–5 m margins while keeping the
  ego, occluder, pedestrian start and conflict point inside the image.
- `capture_scene.py` temporarily installs the working-copy scenario
  `paper_figures/scripts/ghost_pedestrian_v12_paperfig.py` as
  `bench2drive/.../ghost_pedestrian_v12.py`, backs up the frozen file, and
  restores it exactly in a `finally` block. The frozen SHA256 before/after is
  `ce96114ff8c676e87a414c9235f5456f900dc71eafcf802cf89f85504cce499b`.
- The visualization run's raw `summary.json`, `trace.jsonl`,
  `trace_ext.jsonl`, `paper_capture_meta.json` and the 4K frame cache are kept
  outside the repository at
  `/home/lab2439/Work/XXL/paper_figures_runs/paperfig_B3_VAD_01_r01_s160221/`.
- Annotation needs a Chinese serif font (SimSun) and Times New Roman for
  math/Latin symbols. The script searches
  `PAPER_FIG_SIMSUN` / `PAPER_FIG_TIMES`, `/home/lab2439/Work/XXL/paperfig_fonts/`,
  `paper_figures/fonts/`, Windows fonts and system fallbacks. Matplotlib /
  Pillow are required for annotation; capture requires the CARLA/VAD
  environment.
- Because the repository `.gitignore` ignores `*.png`, `*.pdf`, and `*.csv`,
  these paper-figure artifacts were added with `git add -f paper_figures`.

## Outputs in this directory

| File | Description |
|---|---|
| `raw_handover.png` | Untouched 3840×2160 CARLA RGB top-down capture at handover `t0` (pitch −90°, FOV 55°, height 33 m) |
| `raw_oblique.png` | Untouched 3840×2160 near-top view at `t0`, pitch −80° |
| `fig1a_annotated.pdf` | Vector annotation over the top view, physical width 85 mm (IEEE figure-size check) |
| `fig1a_annotated.png` | High-resolution preview of the annotated top view (600 dpi) |
| `fig1a_zoom.pdf` / `.png` | Alternative with a local pedestrian/occluder zoom panel cropped from the same raw frame |
| `candidates/` | Top-view captures at `t0−0.25 s`, `t0`, `t0+0.25 s`, actual pedestrian release, first visible (`occ<0.5`), and pedestrian arrival at conflict point `P` |
| `candidates_preview.png` | Side-by-side comparison sheet of the six candidates, oblique view and annotated version |
| `scene_metadata.json` | Selected/visualization run IDs, seed, event frame numbers, camera intrinsics/extrinsics, waypoint vectors, handover pose, actual distances/speeds and world coordinates of ego, occluder, walker, conflict point and observation pose |
| `reference_run.json` | Selected original V7 run record, original handover pose read from its trace, original summary key metrics and original route metadata |
| `route_paper.xml` | Visualization route XML (same weather, waypoints and scenario parameters as original; output directory points to the isolated raw visualization run) |

## Frame/event checks

- `handover_frame = 5050` at `t0 = 5.15000 s`, trace phase `interaction`,
  selected by the scenario's `d_front <= v_target * 3.0` condition (never by a
  hard-coded time). The trace row at frame 5045 has `t = 4.900 s`
  (`t0 − 0.25 s`) and frame 5055 has `t = 5.400 s` (`t0 + 0.25 s`).
- `release_frame = 5061` (`t = 5.700 s`), `visible_frame = 5094`
  (`t = 7.350 s`), `p_reached_frame = 5098` (`t = 7.550 s`).
- Both 4K cameras are world-fixed (not attached to ego), spawned before the
  scenario starts, and buffer frames by `image.frame`; targets are matched to
  the handover/release/visible/conflict frames after GPU callback arrival.
  `paper_capture_meta.json` reports `status: ok`, `saved=7`, `missing=0`.
- Existing default demo cameras are disabled (`save_frames=0`); only the two
  paper cameras plus VAD's own driving sensors are active. No HUD/axes/window
  is in the saved image.

## Camera, geometry and left/right verification

- Top camera: `(pitch, yaw, roll) = (−90°, −0.0526°, 0°)`, location
  `(150.599, −55.546, 33.039)` m; FOV 55°, `fx=fy=3688.29 px`,
  `cx=1920, cy=1080`. Yaw = crossing waypoint yaw `89.947° − 90°`.
- Camera centre = midpoint of the selected run's actual handover ego position
  `(151.46733, −67.98857)` and conflict point
  `P = crossing + right × p_off = (149.731, −43.104)` m; the reproduced run's
  actual handover midpoint differs by `< 1e-6 m`.
- Waypoint `get_forward_vector()` ≈ `(0.000918, 0.999999, 0)` and
  `get_right_vector()` ≈ `(−0.999999, 0.000918, 0)`. Projection maps forward
  to image **right** and right to image **down**:
  - ego travels left → right;
  - right-side parking lane is below the ego lane, sidewalk below it;
  - occluder is ahead/right-front of ego (lateral offset +2.75 m);
  - pedestrian start is on the right at lateral offset +4.00 m;
  - conflict point `P` is at lateral offset +1.75 m on the crossing line;
  - pedestrian velocity `v_p` arrow points upward in the image.
- All annotation positions are generated by projecting the recorded 3D world
  coordinates through the recorded camera intrinsics/extrinsics; no positions
  are placed by visual guess. `d0 = 22.43 m` uses the ego **front** longitudinal
  position (`crossing − forward × d_front`), not the ego geometric centre.
- On the right sidewalk at `t0` a large tree canopy partly overlies the
  pedestrian from the top view; no object or tree was moved or hidden. The
  orange hollow circle, `v_p` arrow, and the zoom alternative are included so
  the pedestrian start remains identifiable.

## Formal data untouched

- Original V7 run `v7_B3_VAD_01_r01_s160221` files and route XML were only read.
- No existing experiment summary, trace, ledger, point table or V8 RQ2 files
  were modified by the capture or annotation scripts.
- The frozen scenario file was restored byte-for-byte after the capture
  (SHA256 verified as `ce96114f…`).
