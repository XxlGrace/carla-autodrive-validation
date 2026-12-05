# V1.1 report — what the old protocol actually measured

Status: archive note. The V1/V1.1 results stay in `ghost_pedestrian_v1/`; the
V1.2 protocol starts in `ghost_pedestrian_v1_2/`. Numbers from different
protocols are never pooled.

## 1. What V1 did

* 380 runs (190 LEAD + 190 VAD), CARLA 0.9.16, Town05_Opt, one ghost
  pedestrian behind a parked Nissan Patrol (1.2 m nose gap).
* Protocol: fixed-time release computed from the *commanded* ego speed
  `v_ref` (`release = t0 + d0/v_ref + Δt − T_p`), one-shot
  `set_target_velocity(v_ref)` at handover, 15 s interaction window.
* Pass was inferred from the run length (`tmax < 44 s`) and could not tell
  "ego passed first" from "pedestrian never entered the lane".

## 2. V1.1 fixes (kept, but not sufficient)

* Signed along-road coordinate; pass requires the **rear bumper** to clear
  the line by 1 m.
* Termination reason taken from the behaviour tree
  (`pedestrian_collision` / `other_collision` / `safe_pass` /
  `scenario_timeout` / `technical_error`), not from `tmax`.
* Collision object, time, impulse and ego speed recorded; pedestrian and
  other-object collisions counted separately.
* Repeat ids and a seed check (random / numpy / torch / cuDNN, TM seed).

## 3. The decisive finding: E3 was not a speed experiment

The scenario sets `v_ref` **once** at handover and schedules the pedestrian
from it. LEAD then converges to its own speed (7.8–8.4 m/s at every
`v_ref` from 4 to 7), so the release phase drifts with `v_ref`:

| v_ref | release | ego at line (no yield) | pedestrian at P | outcome |
|------:|--------:|-----------------------:|----------------:|---------|
| 4.0 | 10.95 s | 8.8 s | never walked | empty encounter |
| 5.0 | 8.20 s | 8.75 s | never walked | empty encounter |
| 6.0 | 6.40 s | 8.75 s | 8.25 s | 6/6 collisions in repeats |
| 7.0 | 5.10 s | 12.8 s | 6.95 s | ego stops, then passes |

At `v_ref` 4–5 the pedestrian is released after the ego has already cleared
the line; at 6–7 the pedestrian is released into the ego's path. The old
0/5 → 5/5 → 0/5 triangle is therefore mostly release-phase drift, not a
speed boundary. `Δt` (E1) is realised only because `v_ref = 7.5` happens to
be close to LEAD's actual speed; VAD's offset differs, so the two models are
not comparable at equal nominal `Δt`.

## 4. Repeatability

* `v_ref = 6`, seed 0, six identical runs: 6/6 pedestrian collisions,
  8.8–9.05 s.
* E1 `Δt = 0`, seed 0, five identical runs: 5/5 safe passes, but the ego's
  clearing time scattered 15.0–19.55 s and the minimum distance 3.8–6.0 m.

Outcomes repeat, continuous metrics do not. Sub-second phase claims need
re-planning from measured state, not a fixed clock.

## 5. Consequence

V1.2 replaces the fixed clock with a controlled initialization (S0–S4) and
a schedule derived from the measured handover state `(t0, v_e, d0)`. The
initialization controller holds the target speed with a longitudinal PID
while the model warms up, then hands over control with no further override.
The pilot validates that speed, distance, release time and P time are the
ones the experiment intends to set.
