# V3-A — 2-D infeasibility scan (v_e × Δt)

Protocol: scheme D frozen at `b130736`; T_approach = 3 s, v_p = 1.5 m/s;
25 s timeout. Grid v_e {5.5…8.0 step 0.5} × Δt {−1…+1.5 step 0.5}
(36 cells/model). The exact V2-C cells (11/model) are reused; 25 new cells
per model × 5 runs (seeds 30–34) = 250 new runs, 250/250 valid. Existing
cells keep their 5–30 runs.

## 1. V3-0 protocol check (8 runs)

4 cells ((5.5,0), (6.0,+1), (7.0,−0.5), (8.0,+1.5)) × 2 models, seed 30:
8/8 valid; handover speed error ≤ 0.016 m/s, position ≤ 0.273 m, T_a
≤ 0.049 s, lateral ≤ 0.035 m, release/P ≤ 0.049 s, overrides 0, config_key
present. The VAD (8.0,+1.5) run collided; the others passed.

## 2. 2-D rates (pedestrian collision, k/n)

LEAD:

| Δt\v | 5.5 | 6.0 | 6.5 | 7.0 | 7.5 | 8.0 |
|---|---|---|---|---|---|---|
| −1.0 | 6/10 | 20/20 | 3/20 | 1/30 | 10/20 | 0/19 |
| −0.5 | 0/5 | 0/5 | 4/5 | 1/5 | 0/5 | 1/5 |
| 0.0 | 0/5 | 0/5 | 0/5 | 1/5 | 2/5 | 5/5 |
| +0.5 | 1/5 | 0/5 | 1/5 | 0/5 | 0/10 | 5/5 |
| +1.0 | 0/5 | 0/5 | 0/5 | 0/5 | 0/10 | 0/5 |
| +1.5 | 0/5 | 0/5 | 0/5 | 0/5 | 1/10 | 0/5 |

VAD:

| Δt\v | 5.5 | 6.0 | 6.5 | 7.0 | 7.5 | 8.0 |
|---|---|---|---|---|---|---|
| −1.0 | 0/10 | 0/20 | 0/20 | 0/20 | 0/20 | 0/20 |
| −0.5 | 0/5 | 0/5 | 0/5 | 0/5 | 0/5 | 0/5 |
| 0.0 | 0/5 | 0/5 | 0/5 | 0/5 | 0/5 | 0/5 |
| +0.5 | 2/5 | 5/5 | 3/5 | 1/5 | 3/10 | 0/5 |
| +1.0 | 0/5 | 0/5 | 5/5 | 4/5 | 10/10 | 0/5 |
| +1.5 | 1/5 | 0/5 | 0/5 | 0/5 | 0/10 | 3/5 |

No interpolation; each cell is k/n. Fig. `v3_fig1_rate_heatmap.png`.

## 3. Wilson classes and components

At 20 %: LEAD has 6 high cells — (5.5,−1), (6.0,−1), (6.5,−0.5), (7.5,−1),
(8.0,0), (8.0,+0.5); VAD has 6 — (6.0,+0.5), (6.5,+0.5), (6.5,+1.0),
(7.0,+1.0), (7.5,+1.0), (8.0,+1.5). The 50/80 % maps are in
`v3_fig3_class_50/80.png`.

Discrete connectivity (4-neighbour; 8-neighbour in parentheses), 20 %:

* LEAD: 4 components (3): {5.5,−1; 6.0,−1}, {6.5,−0.5}, {7.5,−1},
  {8.0,0; 8.0,+0.5}. **The 6.0 band and the 7.5 peak are not connected**
  at the conservative high level. The high+uncertain "possible" map is one
  component (34/36 cells), which is not evidence of a channel.
* VAD: 2 components (1): the 5-cell late band
  {(6.0,+0.5), (6.5,+0.5), (6.5,+1.0), (7.0,+1.0), (7.5,+1.0)} plus
  {(8.0,+1.5)}; at 8-neighbour all six join. **VAD's high region is
  connected across v=6…7.5 at the late phase**, although its Δt=−1 slice
  is completely safe.

Jaccard of the high sets: 20 % 0.000 (6 vs 6, no intersection); 50 % 0.000;
80 % 0.000. Both-empty is reported undefined (not 1). Fig.
`v3_fig5_overlap.png`, `v3_fig6_components.png`, `components.txt`.

## 4. Velocity slices

`v3_fig4_slices.png`: at Δt=−1 the LEAD main band (5.5–6.5) and the 7.5
peak; at Δt=0/+0.5 the high point moves to 8.0; at Δt=+1.0 all LEAD cells
are 0/5–10. VAD is flat at −1/−0.5/0 and develops the +0.5/+1.0 band
(6.5–7.5); at +1.5 only 8.0 is high (3/5).

## 5. Model comparison

The two high-failure regions are disjoint (J=0 at every threshold) and
live at different phases: LEAD at Δt −1…0 (5.5–8.0), VAD at Δt +0.5…+1.5
(6–8). The 2-D scan therefore shows strong model specificity that the
single Δt=−1 slice hid.

## 6. Behaviour (fig `v3_fig7_behaviour.png`)

Exclusive classes: direct / yield / yield with early restart /
brake-insufficient collision / collision without prior brake / timeout.

The behaviour map follows the failure map closely:
* LEAD (6.0,−1): 20/20 **brake-insufficient** (accelerate at handover,
  brake after the line); (6.0,0): 5/5 **direct**.
* LEAD (8.0,−1): 19/19 **yield** (stop and wait); (8.0,0): 5/5
  **brake-insufficient** (collision).
* VAD (6.5,+1.0): 5/5 brake-insufficient; (7.5,+1.0): 10/10
  brake-insufficient.
The high cells are dominated by brake-insufficient collisions, the low
cells by direct pass or yield; the mixed/uncertain boundary cells show
both, which is why the 5-run classification is uncertain there.

## 7. Key trajectories

`v3_fig8_key_traces.png`: the contrast cells (LEAD 6.0 and 8.0 at −1 and 0;
7.5 at −1/0; VAD 6/7/8 at +1 and 8 at +1.5).

## 8. Answers to RQ1–RQ4

* **RQ1 (LEAD connectivity)**: in the conservative 20 % high map the 6.0
  band and the 7.5 peak remain separate (4 high components; 4-/8-neigh
  alike). The possible map (including uncertain cells) joins them, but that
  is not a demonstrated channel at the 5-run resolution. The V3-B
  densification at Δt=−0.75 (6.5/7.0/7.25) found no high cell (1/5, 0/5,
  0/5), so the separation persists at the refined phase.
* **RQ2 (VAD)**: VAD has a connected high band at Δt +0.5/+1.0 from 6.0 to
  7.5 (5 high cells; 10/10 at 7.5,+1.0) and a separate 8.0,+1.5 point.
  The 1-D E3 slice at Δt=−1 missed it entirely.
* **RQ3 (model specificity)**: Jaccard 0 at 20/50/80 %; the high regions
  occupy different (v, Δt) sectors.
* **RQ4 (mechanism)**: see the behaviour and key-trace figures; the
  failures combine early-phase speed-band effects (LEAD) with late-phase
  timing effects (VAD).

## 9. Caveats

* 5 runs per new cell (existing cells 5–30); 0/5 is not proof of safety;
  the 0.5 × 0.5 grid may miss narrow channels.
* Discrete connectivity is not a continuum proof. No interpolation.
* Behaviour classes are exclusive per run (timeout > collision > early
  restart > yield > direct); mixed cells should be read from the
  proportions.
* `min_distance_m` is the actor reference-position distance, not body
  clearance.

## 10. V3-B optional densification

Five runs per cell, both models:
* LEAD Δt=−0.75: 6.5 1/5, 7.0 0/5, 7.25 0/5 (all uncertain) — no
  conservative channel from the 6 band towards 7.5. LEAD Δt=+0.75:
  6.0/7.0/8.0 all 0/5.
* VAD Δt=+0.75: 6.0 3/5 (high), 7.0 5/5 (high), 8.0 0/5. The late band
  therefore extends to +0.75 at 6.0/7.0; 8.0 is high only at +1.5.
  VAD Δt=−0.75: all 0/5.
The V3-B local figure is `v3b_local.png`; the table `v3b_cells.csv`.
The LEAD 6–7.5 separation is robust to the −0.75 refinement; the VAD late
band is not a single-point effect.

## 11. Artifacts

`results/v3/` (runs.csv 250, grid.csv, grid_runs.csv, components.txt,
behaviour CSVs, ten figures), `docs/EXPERIMENT_V3_A_REPORT.md`, scripts
(`gen_v3.py`, `run_v3.py`, `collect_v3.py`, `v3_summary.py`,
`v3_analysis.py`, `v3_behavior.py`, `v3_key_traces.py`), V3-0/V3-A
manifests. (Commit hash after commit.)
