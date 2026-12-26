# Fig. 1(a) v2 — CARLA scene capture and English vector annotations

Independent directory `paper_figures/fig1a_en_v2/` for the recaptured Fig. 1(a)
scene illustration. It does not modify existing V7/V8 experimental data,
protocols, the old `paper_figures/fig1a/` artifacts, old scripts, or the paper.

## Reference run and reproduction

- Task: `B3_VAD_01`, driving system VAD, model weights and agent identical to V7 formal runs.
- Reference run: `v7_B3_VAD_01_r01_s160221`, seed `160221` (second run in ascending seed order).
- Map/road/lane: `Town05_Opt`, road 19, lane −1.
- Parameters: `v_e = 7.50000 m/s`, `v_p = 1.50000 m/s`, `Δt = −0.62500 s`,
  `t_approach = 3.00000 s`, calibrated `T_p = 1.85000 s`, default Bench2Drive background traffic.
- Selected visualization run `fig1a_en_v2_b04_E_m2_E_op_m2_E_p2_E_op_p2`:
  handover frame **5010**, `t0 = 5.15000 s`, `d0 = 22.4286 m`, measured speed
  `7.4867 m/s`, yaw `90.257°`, release `5.700 s`, conflict-point arrival `7.550 s`.
  Reproduction differences vs the original reference summary are all **0.0** for
  these handover/release/conflict quantities (see `scene_metadata.json`).
- The new capture is an independent visualization reproduction, **not claimed to
  be the same raw frame** as the original statistical run (frame counters differ).
- Handover is selected by the scenario rule `d_front <= v_e × 3.0 s`; frames are
  matched to the actual handover/release events, never a historical absolute frame.
- The frozen formal scenario was backed up during capture and restored byte-for-byte
  (SHA256 `ce96114ff8c676e87a414c9235f5456f900dc71eafcf802cf89f85504cce499b`).

## Best-view selection

**Selected view: `E_op_m2`** — nominal height 25 m, FOV 69°, opposite-side (road-left/up)
camera with road-transverse shift `shift_right_m = −2 m` and aimed orientation:
actual location `(157.007, −55.552, 25.039) m`, rotation
`(pitch, yaw, roll) = (−75.623°, 179.947°, 180°)`, horizontal `fov = 69°`,
`fx = fy = 2793.62 px`, principal point `(1920, 1080)`.

Selection rationale (checked by viewing rendered candidates):
1. The pedestrian body, head, red shirt and blue trousers are clearly identifiable
   in front of the roadside foliage; the original A-view had the person hidden by
   the tree canopy, and `E_op` (−80°) still had foliage across the lower body.
2. `E_op_m2` is the closest-to-vertical captured view that solves this occlusion;
   its height 25 m and FOV 69° give less wide-angle perspective distortion than
   `F_op` (height 20 m, FOV 82°, pitch −75°), which also exposes the person.
3. Road longitudinal direction remains horizontal (ego left → right; right-side
   parking/sidewalk below; pedestrian crossing direction up), verified from the
   waypoint forward/right vectors and camera roll=180°.
4. Ego, yellow parked occluding vehicle, pedestrian start, conflict point/line and
   the full ego-front-to-conflict-line distance remain inside the frame with room
   for English labels and the dimension arrow. No mirror or image flip was used.
5. Labels avoid vehicles and one another; the pedestrian label sits over foliage
   with a thin white outline for contrast.

Because the default `BackgroundBehavior` is active, real background traffic
vehicles are retained untouched (not annotated); they are not scene-control
parameters and must not be mistaken for the yellow oriented occluder.

## Candidate gallery

Twenty-five candidate views are retained in `candidates/` (full 4K files; 25 PNGs
are kept on the server under `paper_figures_runs/fig1a_en_v2/` and the repo copy
uses 4K JPEG q95 copies to keep the repository manageable; `raw_handover.png` is
the untouched 4K PNG of the selected view). `candidates_preview.png` shows all
25 with nominal and actual camera parameters. Metadata for every tag is in
`scene_metadata.json` (`all_candidates`) and `candidates/<tag>.json`.

Captured set (25):
- Base candidates A (33 m, −90°, FOV 55°), B (28 m, −90°, 62°),
  C (25 m, −90°, 69°), D (25 m, −85°, 69°), E (25 m, −80°, 69°),
  F (20 m, −75°, adaptive FOV 82°).
- Opposite-side views: `D_op`, `E_op`, `F_op` (roll 180°, aimed at scene centre).
- Road-transverse shifted target-centred variants (aimed, road horizontal):
  `D_p2`, `D_p4`, `D_p6`, `D_op_m2`, `D_op_m4`, `D_op_m6`;
  `E_m2`, `E_p2`, `E_op_m2`, `E_op_p2`, `E_op_m4`, `E_op_m6`;
  `F_m2`, `F_m4`, `F_op_p2`, `F_op_p4`.

Eight extreme oblique shifts (`E_p4`, `E_p6`, `F_op_m6`, `F_op_m4`, `F_op_m2`,
`F_p2`, `F_p4`, `F_p6`) were excluded: their recomputed aimed pitch becomes
shallower than about −70° (down to −60°), and the trial batch stalled CARLA
rendering; they are not needed because the selected view already exposes the
pedestrian clearly while remaining closer to vertical. All captured raw
trajectories/candidates remain on the server (`/home/lab2439/Work/XXL/paper_figures_runs/fig1a_en_v2/`).

## Annotation specification

- All geometry uses the selected camera intrinsics/extrinsics and world
  coordinates from `scene_metadata.json`; no old pixel positions are reused.
- Projected annotations: ego label/leader; parked occluder label/leader;
  pedestrian start (orange hollow circle at true world start); blue `v_e` arrow
  (target speed 7.5 m/s) along road forward; orange `v_p` arrow (preset 1.5 m/s)
  along crossing direction; filled red `P` at conflict point; red dashed conflict
  line through P perpendicular to road forward; dark gray double-headed `d0`
  dimension arrow from **ego front bumper longitudinal position** to the conflict
  line, with dashed extension lines. No sightline, no background-vehicle labels,
  no Chinese text, no old-text cover-up blocks.
- Version A `fig1a_en.pdf` labels only `$d_0$`.
- Version B `fig1a_en_distance.pdf` labels `$d_0 = 22.43\\ \\mathrm{m}$`; the
  measured reproduction value is 22.4286 m, which rounds to 22.43 m.
- Palette: blue `#1657B0`, orange `#D97706`, red `#C62828`, dark gray `#252525`.
- Annotation polish (same raw frame, camera, scene and geometry): the Parked occluding vehicle and Ego vehicle leaders start below their complete text bounding boxes (never through letters); Conflict line sits near the upper end of the dashed line; d0 is near the middle of the dimension line, clear of the upper background vehicle and separated from Conflict line; v_p is shifted right of the arrowhead; the pedestrian-start circle linewidths are 0.78 pt (orange) / 1.35 pt (white halo); text white stroke is 1.22 pt (about 28% thinner than the previous 1.7 pt). All physical anchors (P, conflict-line endpoints, v_e/v_p arrow endpoints, d0 endpoints and ego-front reference) are byte-for-byte unchanged in `annotation_metadata.json`.
- Fonts: labels use Liberation Sans (Arial-metric-compatible; Arial/Helvetica are
  not installed on the capture server), math uses STIX mathtext (Times-like).
  Label size 8.0 pt, math 9.3 pt, d0 8.2 pt at 85 mm final column width.
- PDFs contain one raster background image (raw screenshot) and vector-only
  annotations (text with white outline is emitted as vector paths; arrows,
  circles, lines, dimension arrow/dashes are vector patches). PNGs are 600 dpi
  previews (2007×1129 px, 85 mm width). `fig1a_print_preview.pdf` is the exact
  85 mm × 47.81 mm column-width check file.

## Reproduction commands

From the repository root, with the server VAD Python environment:

```bash
W=/home/lab2439/Work/XXL
V2=$W/repo/carla-autodrive-validation/paper_figures/fig1a_en_v2
cd $W/repo/carla-autodrive-validation

# Full recapture of all 25 candidates (multiple independent reproductions; each
# batch restores the frozen scenario) plus finalization of the selected view:
$W/envs/vad/vad-b2d-310/bin/python $V2/capture_scene.py \
  --best-tag E_op_m2 \
  --selection-reason "closest-to-vertical captured view that clearly exposes the pedestrian; height 25 m FOV 69 deg; road horizontal; less perspective than F_op" \
  --output paper_figures/fig1a_en_v2

# Reuse already captured raw frames and only finalize selection/metadata:
$W/envs/vad/vad-b2d-310/bin/python $V2/capture_scene.py \
  --reuse-existing --best-tag E_op_m2 --selection-reason "..." \
  --output paper_figures/fig1a_en_v2

# English vector annotation (run in the output directory):
cd paper_figures/fig1a_en_v2
$W/envs/vad/vad-b2d-310/bin/python annotate_scene_en.py \
  --input raw_handover.png --metadata scene_metadata.json --outdir .
```

Capture runs fresh CARLA 0.9.16 off-screen (`Low` quality, 20 Hz synchronous,
port 2500/TM 9900), using the same route/weather/blueprints/VAD weights/seed as
V7, temporarily installs `ghost_pedestrian_v12_paperfig_multi.py` as the formal
scenario, and restores the frozen scenario in a `finally` block. Existing
measurement/experiment data are never written by either script.

## Files

- `candidates/` — 25 candidate images (4K) + per-candidate JSON metadata.
- `candidates_preview.png` — annotated gallery with nominal/actual camera parameters.
- `raw_handover.png` — untouched 3840×2160 PNG of the selected handover frame.
- `fig1a_en.pdf`, `fig1a_en.png` — recommended version A (`$d_0$` only).
- `fig1a_en_distance.pdf`, `fig1a_en_distance.png` — version B (`22.43 m`).
- `fig1a_print_preview.pdf` — exact 85 mm print-size proof.
- `scene_metadata.json` — selected run/frame/camera/geometry/handover participants and all candidate summaries.
- `annotation_metadata.json` — every annotation's world coordinates, projected pixels, styles, fonts, camera info.
- `capture_scene.py`, `annotate_scene_en.py` — reproducible capture and annotation CLIs.
- `ghost_pedestrian_v12_paperfig_multi.py` — temporary multi-camera visualization-only scenario working copy (restored after capture).
- `route_paper.xml` — route XML of the selected visualization run (same scenario parameters; separate output dir).
