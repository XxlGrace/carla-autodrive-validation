# V2-C — final 1-D validation (LEAD, 60 new runs)

Protocol: scheme D frozen at `b130736`, T_approach = 3 s, Δt = −1 s,
v_p = 1.5 m/s. Only LEAD was densified in this round. V2-C closes the 1-D
experiment; E4–E6 and 2-D are not started.

## 1. Design

| group | points (m/s) | new | cumulative |
|---|---|---|---|
| C1 low-failure valley | 6.75, 7.00, 7.25, 7.75 | 10 each | 20, 30, 20, 20 |
| C2 peak width | 7.375, 7.625 | 10 each | 10 each |

Seeds 20–29 (unused before), unique `v2c_*` ids. 60/60 valid, all
`safe_pass`; 0 collisions, 0 timeouts. The protocol acceptance holds:
max speed error 0.014 m/s, position error 0.300 m (tol 0.358 at 6.75),
T_a error 0.043 s.

## 2. C1/C2 results

| v_e | k/n | Wilson 95% | classification at 20 % |
|---|---|---|---|
| 6.75 | 0/20 | 0.000–0.161 | low |
| 7.00 | 1/30 | 0.006–0.167 | low |
| 7.25 | 0/20 | 0.000–0.161 | low |
| 7.75 | 0/20 | 0.000–0.161 | low |
| 7.375 | 0/10 | 0.000–0.278 | uncertain (0 observed) |
| 7.625 | 0/10 | 0.000–0.278 | uncertain (0 observed) |

The four C1 points are now below the 20 % threshold with 95 % confidence;
the two 0.125-offset points observed no collision but have only 10 runs
(upper bound 27.8 %). The 7.5 point stays at 10/20 (0.299–0.701); the
6.0 point is 20/20 (0.839–1.000).

## 3. Final 1-D structure

* E3 at the 20 % threshold: high points {4.75}, {5.25–6.25}, {7.5};
  low valley {6.75, 7.00, 7.25, 7.75, 8.00} (upper bound ≤ 16.8 %);
  uncertain {7.375, 7.625}.
* The main band (4.75–6.5, with a dip at 5.0) and the 7.5 point are
  separated by a statistically low valley; the 7.5 peak is narrow:
  0/10 at ±0.125 m/s, 10/20 at the centre.
* The 4.75 lower-edge peak (7/10, 0.397–0.892) remains a local peak but is
  not claimed as an independent island.
* E1: VAD's contiguous band +0.625…+1.25 (10/10 at 0.75–1.0) vs LEAD's
  sporadic −1.0 (10/20 after the shared-config correction), 0/+0.25
  (2/5) and +0.75/+1.5 (2/10, 1/10). E2 unchanged from V2-A.

## 4. Corrected statistics

* **Shared config**: E1 Δt=−1 s and E3 7.5 m/s are one physical group
  (20 LEAD runs: 5 V2-A + 15 V2-B1). Both axes now use all 20 (LEAD
  10/20), not 5/20. The merged file has one `config_key` for it.
* **Config key**: model + v + Δt + v_p + T_approach + protocol
  (`v1.2_scheme_d_b130736`); `T_approach = 3.000` is the frozen configured
  value.
* **P-time missing audit**: 55 valid records — 49 `cleared_before_P`
  (ego left the crossing before the walker reached P), 6
  `cleared_at_plan_no_P` (ego cleared within 0.034 s after the planned P;
  the walker's actual P was slightly later), 0 early-clear/timeout.
  `p_missing_audit.csv`.
* **Invalid records kept**: 11 protocol-invalid (10 × 11.5 m/s lateral
  0.103 m, 1 × 8.0 m/s T_a 0.051 s); they are not counted as safe or
  collision. No tolerance was widened.
* **B0**: the 40 diagnostics remain separate from the formal denominator.
* **Overlap** (Jaccard, physical groups): E1 observed 0.091 (shared +0.75
  only), high at 20/50 % 0.000; E2 observed 0.111 (shared 1.0), high 0.000;
  E3 observed 0.000, high 0.000. Both-empty sets are reported as
  **undefined**, not 1. The high-failure regions are disjoint.

## 5. Mechanism

Figures in `results/v2c/figures/`:
`v2c_mech_speed.png`, `v2c_mech_controls.png`,
`v2c_mech_distance.png`, `v2c_mech_occupancy.png`.

* **7.5 collision**: the ego is in the crossing ~3.5–4.1 s after handover
  while the pedestrian is in the lane ~2.0–4.2 s; overlap → collision.
  The safe 7.5 runs stop and cross at ~13–15 s, after the pedestrian has
  cleared. The timeout run never enters the crossing.
* **7.375/7.625**: all safe; the ego yields and crosses at ~7–9 s, after
  the pedestrian has left the lane. The peak is narrow at this resolution.
* **Low valley 6.75/7.0/7.25/7.75**: the ego stops/waits and crosses after
  the pedestrian; no overlap. This is why the valley is low-risk.
* **6.0**: the ego enters the crossing at ~3.5 s while the pedestrian is
  in the lane; the handover throttle impulse (speed 6 → ~8.6 m/s before
  braking) leaves no margin.
* **4.75**: the separate lower-edge peak; the collision runs enter just
  as the pedestrian reaches the lane.
* **VAD 6.0**: safe; VAD brakes earlier and waits. **Δt=+1**: VAD collides
  (late pedestrian), LEAD passes; the occupied windows do not overlap for
  LEAD.

**Distance caveat**: `min_distance_m` is the distance between actor
reference positions, not the vehicle body-outline clearance. The figures
use the signed centre coordinate and the ±2.45 m body-edge lines; no
true geometric clearance is claimed.

## 6. Artifacts

* `results/v2c/runs.csv` (60), `merged_runs.csv` (900 = V2-A/B/C, with
  config_key/T_approach), `summary.csv` (per-axis), `p_missing_audit.csv`,
  `overlap.txt`, `manifest.csv`.
* `results/v2c/figures/` (six distribution figures + four mechanism
  figures).
* Scripts: `gen_v2c.py`, `finalize_v2c.py`, `analyze_v2c.py`,
  `final_overlap_v2c.py`, `mech_v2c.py`.
* V2-C commit: (fill after commit).
