# V3-D — behaviour/ physics decoupling and the next 2-D checks

Protocol: scheme D frozen at `b130736`; T_approach = 3 s, v_p = 1.5 m/s,
20 Hz, 25 s timeout, unchanged controller, weights, map and tolerances.
This round follows 二维实验3's recommended stages 1–3: V3-D-Revision
(P1–P8), Experiment 1 (behaviour transition maps), Experiment 2
(offline physics/behaviour decoupling) and Experiment 3 (E3-A/B/C/D,
real closed-loop). V4-A/B, the pre-crash ML comparison (Experiment 5)
and the adaptive search (Experiment 6) are deliberately not started.

> **Correction (2026-12-13, V4 round).** Re-reading E3-B against the
> merged run database showed three transcription errors in the first
> version of this report: 7.5/−1 is 12/25 (48 %), not 15/25; the 7.5625
> and 7.6875 cells have 5 runs at each of Δt = −1/−0.875/−0.75 (15 across
> the three, not 15 at Δt=−1); and 7.625/−0.875 is high at 7/15, so the
> Δt=−0.875/−0.75 rows are not all zero. The corrected reading is a
> diagonal high band, §4.3. The correction changes the "sub-0.0625 m/s"
> wording, not the behaviour/physics conclusion.

## Executive summary

* **V3-D-Revision (P1–P8).** P1 extracts independent behaviour states: 17
  LEAD collisions occur after a full stop (11 restart, 6 end), so stop ≠
  safe; all 157 VAD collisions are go-mode. P2 classifies all 343 vp=1.5
  collisions as overlap_censored; the safe runs split into ego-first,
  pedestrian-first, closed overlap and administrative censoring. P3 gives
  pre-termination 0.5/1/1.5 s features (LEAD collisions accelerate more,
  0.87 vs −0.35 m/s² at 0.5 s). P4 shows the coarse connectivity is a
  resolution artifact: the VAD 20 % set is 1 component at 0.5 but 4
  (9,3,2,2) at 0.25 and 9 at 0.125; LEAD is 3/5/15. P5 finds 199/214
  sensor-safe runs still overlap an oriented ego box (median −0.25 m):
  the sensor label is conservative. P6 audits 100 old 2-decimal XMLs and
  the 0.0625 m/s E3-B speeds (actual SD 0.002–0.004). P7 keeps D4/D4b
  out of formal denominators. P8 finds zero missing records in 1809
  valid runs.
* **Experiment 1.** The LEAD 7.0 m/s ridge sits exactly at the go/yield
  transition (P(go) 0.03→0.95 at −0.25); the VAD late band is a stable
  go mode, not a transition; the 8/−1 yield and the 6/7.5 islands are
  the counterexamples.
* **Experiment 2.** The constant-handover-speed physical band is broad
  (correlation 0.025 with the observed cells); using the model's go speed
  (LEAD 7.32, VAD 5.27 m/s) moves the band to the model-specific islands
  (correlation 0.441, MAE 0.323). Early braking is feasible everywhere
  (margin +8…+11 m), so the failures are behaviour (go / late braking),
  not an impossible environment.
* **Experiment 3.** E3-A reconnects 6.5/−0.5 to 7.0/−0.25 at 0.25 through
  6.75 and extends the cluster to 7.25/−0.125; the 7.5 row is 0. E3-B
  resolves the Δt=−1 edge as 7.5/−1 12/25 (48 %) versus 7.625/−1 0/25,
  with a second high cell at 7.625/−0.875 (7/15): the high set is a
  diagonal band in (v_e, Δt), not a single speed point (corrected in the
  V4 round; see §4.3). E3-C confirms all three historical 5-run cells as
  high with 20 fresh runs: 8/0 14/25 (56 %), 8/+0.5 12/25 (48 %), VAD
  6.5/+0.5 16/25 (64 %); the 100 % five-run estimates were optimistic.
  E3-D fills the VAD 7.625–7.875 gap at +1/+1.25 (29/40 = 72.5 %), with
  the +1.5 edge high only at 8.
* **Bottom line.** The high set is the product of the physical conflict
  under the model's own go motion and the model's decision to go / brake
  late. The coarse 0.5-grid connectivity is not evidence of a connected
  high region; the 5-run cells are seed-sensitive in both directions; the
  E3 densification is what makes the structure visible.

## 1. V3-D-Revision (P1–P8)

### P1 — independent behaviour states

Behaviour is extracted as a state sequence from the trace, never from the
collision label: accelerate (A), decelerate/brake (D), full stop (S),
restart after stop (R), steady (H). A run is `go` if it never reaches a
full stop, `stop_restart` if it stops and later exceeds 0.5 m/s, and
`stop_end` if it stops and the trace ends before restart. The sequence is
compressed with its time intervals; first brake/deceleration, sustained
brake (≥60 % of a 0.5 s window), stop position, late stop and restart
margin are recorded per run (`revision_runs.csv`).

| model | go n (coll) | stop+restart n (coll) | stop_end n (coll) |
|---|---|---|---|
| LEAD | 604 (169) | 483 (11) | 7 (6) |
| VAD | 558 (157) | 77 (0) | 0 (0) |

The important correction is that **stopping is not equivalent to safety**:
17 LEAD collisions occur in runs that did reach a full stop (11 restart,
6 end). The old binary "yield" label would have called these safe. VAD has
no stop collisions in 1469 runs; all VAD collisions are go-mode.

### P2 — conflict timing classes

Body extents: ego |s| ≤ 2.80 m, pedestrian |lat| ≤ 1.325 m. Runs are
classified as `ego_first` (ego clears before the pedestrian enters),
`ped_first` (pedestrian clears before the ego enters), `overlap` (both
enter, intervals closed), `overlap_censored` (both enter, one interval
unclosed at termination), or never entered. The classes are independent
of the sensor label; the collision label is used only for the cross-tab.

| model | ego_first n (coll) | ped_first n (coll) | overlap n (coll) | overlap_censored n (coll) |
|---|---|---|---|---|
| LEAD | 274 (0) | 461 (0) | 13 (0) | 346 (186) |
| VAD | 42 (0) | 238 (0) | 150 (0) | 205 (157) |

All 343 vp=1.5 collisions are `overlap_censored`; the safe runs split into
ego-first, pedestrian-first, closed overlap and administrative censoring.

### P3 — fixed post-handover windows

For 0.5/1.0/1.5 s after handover, only samples before termination are
used: Δv, mean acceleration, brake integral, throttle integral and state.
If the run ends before the window, the row is censored (`obs=0`), never
zero-filled. The same table carries the pre-event values up to the
pedestrian lane entry (`revision_runs.csv`).

| model | window s | outcome | n | mean accel (m/s²) | brake int (s) | throttle int (s) |
|---|---|---|---|---|---|---|
| LEAD | 0.5 | coll | 186 | 0.87 | 0.05 | 0.271 |
| LEAD | 0.5 | safe | 907 | -0.352 | 0.1 | 0.232 |
| LEAD | 1.0 | coll | 186 | 0.147 | 0.15 | 0.558 |
| LEAD | 1.0 | safe | 907 | 0.027 | 0.25 | 0.531 |
| LEAD | 1.5 | coll | 186 | 0.629 | 0.25 | 0.779 |
| LEAD | 1.5 | safe | 907 | 0.07 | 0.25 | 0.711 |
| VAD | 0.5 | coll | 157 | -1.072 | 0.0 | 0.246 |
| VAD | 0.5 | safe | 478 | 0.622 | 0.0 | 0.254 |
| VAD | 1.0 | coll | 157 | 0.621 | 0.1 | 0.467 |
| VAD | 1.0 | safe | 478 | 0.613 | 0.1 | 0.452 |
| VAD | 1.5 | coll | 157 | -0.948 | 0.2 | 0.585 |
| VAD | 1.5 | safe | 478 | -1.801 | 0.45 | 0.589 |

The early (0.5 s) acceleration separates the outcomes better than the
brake integral: LEAD collisions have higher mean acceleration than safe
runs (0.87 vs −0.35 m/s² at 0.5 s; 0.15 vs 0.03 at 1.0 s), while VAD
collisions decelerate early in the late band (−1.07 vs +0.62 m/s² at
0.5 s). The P3 table is the
input for the deferred Experiment 5.

### P4 — multi-resolution connectivity

All valid vp=1.5 runs are aggregated on a common grid at 0.5/0.25/0.125;
a bin is high only when its combined Wilson lower bound ≥ τ. Uncertain
bins are not high; unmeasured bins connect nothing. Components use 4- and
8-neighbour adjacency.

```
h=0.500 tau=0.2 lead neigh=4 high_bins=7 uncertain=29 comps=3 sizes=[3, 2, 2] connected=(6, -1)-(7.5, -1):False;(7, -0.25)-(7.5, -1):False
h=0.500 tau=0.2 lead neigh=8 high_bins=7 uncertain=29 comps=1 sizes=[7] connected=(6, -1)-(7.5, -1):False;(7, -0.25)-(7.5, -1):False
h=0.500 tau=0.2 vad neigh=4 high_bins=8 uncertain=30 comps=1 sizes=[8] connected=(6, 0.5)-(7.5, 1):True;(7.5, 1)-(8, 1.5):True
h=0.500 tau=0.2 vad neigh=8 high_bins=8 uncertain=30 comps=1 sizes=[8] connected=(6, 0.5)-(7.5, 1):True;(7.5, 1)-(8, 1.5):True
h=0.500 tau=0.5 lead neigh=4 high_bins=3 uncertain=8 comps=2 sizes=[2, 1] connected=(6, -1)-(7.5, -1):False;(7, -0.25)-(7.5, -1):False
h=0.500 tau=0.5 lead neigh=8 high_bins=3 uncertain=8 comps=1 sizes=[3] connected=(6, -1)-(7.5, -1):False;(7, -0.25)-(7.5, -1):False
h=0.500 tau=0.5 vad neigh=4 high_bins=4 uncertain=8 comps=4 sizes=[1, 1, 1, 1] connected=(6, 0.5)-(7.5, 1):False;(7.5, 1)-(8, 1.5):False
h=0.500 tau=0.5 vad neigh=8 high_bins=4 uncertain=8 comps=2 sizes=[2, 2] connected=(6, 0.5)-(7.5, 1):False;(7.5, 1)-(8, 1.5):True
h=0.500 tau=0.8 lead neigh=4 high_bins=1 uncertain=2 comps=1 sizes=[1] connected=(6, -1)-(7.5, -1):False;(7, -0.25)-(7.5, -1):False
h=0.500 tau=0.8 lead neigh=8 high_bins=1 uncertain=2 comps=1 sizes=[1] connected=(6, -1)-(7.5, -1):False;(7, -0.25)-(7.5, -1):False
h=0.500 tau=0.8 vad neigh=4 high_bins=1 uncertain=3 comps=1 sizes=[1] connected=(6, 0.5)-(7.5, 1):False;(7.5, 1)-(8, 1.5):False
h=0.500 tau=0.8 vad neigh=8 high_bins=1 uncertain=3 comps=1 sizes=[1] connected=(6, 0.5)-(7.5, 1):False;(7.5, 1)-(8, 1.5):False
h=0.250 tau=0.2 lead neigh=4 high_bins=14 uncertain=51 comps=5 sizes=[6, 5, 1, 1, 1] connected=(6, -1)-(7.5, -1):False;(7, -0.25)-(7.5, -1):False
h=0.250 tau=0.2 lead neigh=8 high_bins=14 uncertain=51 comps=5 sizes=[6, 5, 1, 1, 1] connected=(6, -1)-(7.5, -1):False;(7, -0.25)-(7.5, -1):False
h=0.250 tau=0.2 vad neigh=4 high_bins=16 uncertain=50 comps=4 sizes=[9, 3, 2, 2] connected=(6, 0.5)-(7.5, 1):False;(7.5, 1)-(8, 1.5):True
h=0.250 tau=0.2 vad neigh=8 high_bins=16 uncertain=50 comps=4 sizes=[9, 3, 2, 2] connected=(6, 0.5)-(7.5, 1):False;(7.5, 1)-(8, 1.5):True
h=0.250 tau=0.5 lead neigh=4 high_bins=4 uncertain=20 comps=2 sizes=[3, 1] connected=(6, -1)-(7.5, -1):False;(7, -0.25)-(7.5, -1):False
h=0.250 tau=0.5 lead neigh=8 high_bins=4 uncertain=20 comps=2 sizes=[3, 1] connected=(6, -1)-(7.5, -1):False;(7, -0.25)-(7.5, -1):False
h=0.250 tau=0.5 vad neigh=4 high_bins=9 uncertain=11 comps=5 sizes=[4, 2, 1, 1, 1] connected=(6, 0.5)-(7.5, 1):False;(7.5, 1)-(8, 1.5):False
h=0.250 tau=0.5 vad neigh=8 high_bins=9 uncertain=11 comps=4 sizes=[5, 2, 1, 1] connected=(6, 0.5)-(7.5, 1):False;(7.5, 1)-(8, 1.5):True
h=0.250 tau=0.8 lead neigh=4 high_bins=1 uncertain=9 comps=1 sizes=[1] connected=(6, -1)-(7.5, -1):False;(7, -0.25)-(7.5, -1):False
h=0.250 tau=0.8 lead neigh=8 high_bins=1 uncertain=9 comps=1 sizes=[1] connected=(6, -1)-(7.5, -1):False;(7, -0.25)-(7.5, -1):False
h=0.250 tau=0.8 vad neigh=4 high_bins=1 uncertain=12 comps=1 sizes=[1] connected=(6, 0.5)-(7.5, 1):False;(7.5, 1)-(8, 1.5):False
h=0.250 tau=0.8 vad neigh=8 high_bins=1 uncertain=12 comps=1 sizes=[1] connected=(6, 0.5)-(7.5, 1):False;(7.5, 1)-(8, 1.5):False
h=0.125 tau=0.2 lead neigh=4 high_bins=19 uncertain=69 comps=15 sizes=[3, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1] connected=(6, -1)-(7.5, -1):False;(7, -0.25)-(7.5, -1):False
h=0.125 tau=0.2 lead neigh=8 high_bins=19 uncertain=69 comps=14 sizes=[3, 2, 2, 2, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1] connected=(6, -1)-(7.5, -1):False;(7, -0.25)-(7.5, -1):False
h=0.125 tau=0.2 vad neigh=4 high_bins=21 uncertain=55 comps=9 sizes=[13, 1, 1, 1, 1, 1, 1, 1, 1] connected=(6, 0.5)-(7.5, 1):False;(7.5, 1)-(8, 1.5):False
h=0.125 tau=0.2 vad neigh=8 high_bins=21 uncertain=55 comps=9 sizes=[13, 1, 1, 1, 1, 1, 1, 1, 1] connected=(6, 0.5)-(7.5, 1):False;(7.5, 1)-(8, 1.5):False
h=0.125 tau=0.5 lead neigh=4 high_bins=5 uncertain=27 comps=5 sizes=[1, 1, 1, 1, 1] connected=(6, -1)-(7.5, -1):False;(7, -0.25)-(7.5, -1):False
h=0.125 tau=0.5 lead neigh=8 high_bins=5 uncertain=27 comps=5 sizes=[1, 1, 1, 1, 1] connected=(6, -1)-(7.5, -1):False;(7, -0.25)-(7.5, -1):False
h=0.125 tau=0.5 vad neigh=4 high_bins=13 uncertain=13 comps=7 sizes=[7, 1, 1, 1, 1, 1, 1] connected=(6, 0.5)-(7.5, 1):False;(7.5, 1)-(8, 1.5):False
h=0.125 tau=0.5 vad neigh=8 high_bins=13 uncertain=13 comps=7 sizes=[7, 1, 1, 1, 1, 1, 1] connected=(6, 0.5)-(7.5, 1):False;(7.5, 1)-(8, 1.5):False
h=0.125 tau=0.8 lead neigh=4 high_bins=1 uncertain=13 comps=1 sizes=[1] connected=(6, -1)-(7.5, -1):False;(7, -0.25)-(7.5, -1):False
h=0.125 tau=0.8 lead neigh=8 high_bins=1 uncertain=13 comps=1 sizes=[1] connected=(6, -1)-(7.5, -1):False;(7, -0.25)-(7.5, -1):False
h=0.125 tau=0.8 vad neigh=4 high_bins=0 uncertain=20 comps=0 sizes=[] connected=(6, 0.5)-(7.5, 1):False;(7.5, 1)-(8, 1.5):False
h=0.125 tau=0.8 vad neigh=8 high_bins=0 uncertain=20 comps=0 sizes=[] connected=(6, 0.5)-(7.5, 1):False;(7.5, 1)-(8, 1.5):False
```

At 0.5 the LEAD 20 % set has 7 high bins (3 components at 4-neighbour,
1 at 8-neighbour); the VAD has 8 bins (1 component at both). At 0.25 the
LEAD 14 bins form 5 components (6,5,1,1,1); the VAD 16 bins form 4
(9,3,2,2). At 0.125 the LEAD 19 bins split into 15 components at
4-neighbour (14 at 8; sizes 3,2,2,…); the VAD 21 bins into 9 (one
13-cell cluster plus singletons). The 7/−0.25 ridge and the 7.5/−1 peak
are separate at every scale; the VAD 6–7.5 band and the 8/+1.5 cell are
not connected at 0.25, but the 7.5/+1 and 8/+1.5 parts are. The apparent
"connected high band" is therefore resolution-dependent; the E3 cells
increase the high-bin count but do not make the 0.125 graph connected.

### P5 — geometry audit

The V3-C box test flagged 214 sensor-safe runs as geometric overlaps.
Recomputing an **oriented** ego box (heading from the trace, 4.90 × 1.95 m)
and a 0.35 m walker disc leaves 199/214 still ≤ 0 (median −0.254 m;
124 ≤ −0.20 m). The samples show the walker at the front/side corner of
the bumper, not a head-on overlap. The CARLA collision sensor therefore
under-reports shallow corner/flank contacts; the binary maps are
"sensor-confirmed" and conservative, and the continuous clearance/
T_overlap is reported alongside. The audit figure is
`v3d_p5_geometry.png`.

### P6 — parameter audit

For all 1820 runs the route XML, the manifest target and the actual
handover speed are compared. 100 older 1-D runs were written with 2
decimals (≤0.005 s or m/s); C3/E3 write 3–4 decimals. The actual handover
speed distribution per target is in `audits_v3d.json`. For the E3-B
0.0625 m/s steps the adjacent 95 % intervals must be separated before a
speed boundary can be claimed; this is checked in Section 4.

### P7 — statistics

The formal database is 1820 runs (1809 valid); D4 (50) and D4b (10) are
diagnostics and never enter a formal denominator. Wilson 95 % intervals
are used throughout; runs reused from V2/V3 keep their original seeds.
The D4 fixed-seed repeats vary (2/5 at seed 0 for 7.5/−1), so a cell rate
is a probability, not a seed label. E3-C uses fresh seeds 300+.

### P8 — records

All 1809 valid runs have a final summary, a trace, geometry, model and
applied controls, non-null ego/walker poses, monotone timestamps and
collision/handover times inside the trace. No missing record was found.


## 2. Experiment 1 — behaviour transition maps


### 2.1 Region A — LEAD v_e = 7.0 m/s

| x | n | rate | P(go) | P(stop+restart) | P(sustained brake) | first brake s | restart margin s |
|---|---|---|---|---|---|---|---|
| -1.0 | 35 | 0.11 | 0.11 | 0.89 | 0.97 | 0.7 | 5.05 |
| -0.75 | 20 | 0.15 | 0.15 | 0.85 | 0.90 | 0.7 | 6.6 |
| -0.5 | 40 | 0.33 | 0.30 | 0.68 | 0.88 | 0.7 | 6.05 |
| -0.25 | 20 | 0.75 | 0.95 | 0.05 | 1.00 | 0.7 | -1.0 |
| 0.0 | 35 | 0.09 | 1.00 | 0.00 | 1.00 | 0.7 |  |
| 0.25 | 20 | 0.00 | 1.00 | 0.00 | 1.00 | 0.7 |  |
| 0.5 | 20 | 0.00 | 1.00 | 0.00 | 1.00 | 0.7 |  |
| 0.75 | 20 | 0.00 | 1.00 | 0.00 | 1.00 | 0.7 |  |
| 1.0 | 20 | 0.00 | 1.00 | 0.00 | 1.00 | 0.7 |  |
| 1.25 | 30 | 0.00 | 1.00 | 0.00 | 1.00 | 0.7 |  |
| 1.5 | 20 | 0.00 | 1.00 | 0.00 | 1.00 | 0.7 |  |

The behaviour transition and the collision peak coincide: P(go) rises from
0.03 at Δt=−1 to 0.95 at −0.25 and 1.0 at 0, while P(stop+restart) falls
from 0.97 to 0.05 and 0. The collision bars rise 0.03 → 0.15 → 0.30 →
**0.75** at −0.25 and fall to 0.10 at 0 and 0 thereafter. (The region
table bins the 0.125 E3-A cells into 0.25 bins, so its −1.0 row also
contains the 3/5 at −0.875; the 0.5-step cells above are unchanged.) The 0.5-step
grid's two low cells at −0.5 and 0 hid the transition and the peak.

### 2.2 Region B — VAD v_e = 7.5 m/s, late band

| x | n | rate | P(go) | P(stop+restart) | P(sustained brake) | first brake s | restart margin s |
|---|---|---|---|---|---|---|---|
| 0.5 | 20 | 0.45 | 1.00 | 0.00 | 1.00 | 1.4 |  |
| 0.75 | 10 | 1.00 | 1.00 | 0.00 | 1.00 | 1.425 |  |
| 1.0 | 35 | 0.97 | 1.00 | 0.00 | 1.00 | 1.4 |  |
| 1.25 | 15 | 0.67 | 1.00 | 0.00 | 1.00 | 1.55 |  |
| 1.5 | 25 | 0.00 | 1.00 | 0.00 | 1.00 | 1.4 |  |
| 1.75 | 5 | 0.00 | 1.00 | 0.00 | 1.00 | 1.45 |  |
| 2.0 | 5 | 0.00 | 1.00 | 0.00 | 1.00 | 1.4 |  |

The VAD late band is **not** a behaviour transition: P(go) is high across
the whole band and the model almost never stops. The band is a go-mode
physical hazard: the same go decision meets a late pedestrian at the
VAD's slow go speed. The high cells are (6,+0.5), (6.5,+0.5), (6.5,+1),
(7,+1), (7.5,+1) and (8,+1.5); C2 fills (6.5,+0.75) and (8,+1.25);
E3-D fills 7.625/7.75/7.875 at +1 and +1.25 (all high), while the +1.5
edge is high only at 8 (15/20) and mixed at 7.75 (2/5). This is the main
counterexample to "a high cell always needs a behaviour transition".

### 2.3 Region C — Δt = −1, speed sweep

| x | n | rate | P(go) | P(stop+restart) | P(sustained brake) | first brake s | restart margin s |
|---|---|---|---|---|---|---|---|
| 4.0 | 5 | 0.00 | 1.00 | 0.00 | 1.00 | 1.05 |  |
| 4.5 | 10 | 0.00 | 1.00 | 0.00 | 1.00 | 0.85 |  |
| 4.75 | 10 | 0.70 | 0.90 | 0.10 | 1.00 | 0.2 | 4.0 |
| 5.0 | 10 | 0.30 | 0.30 | 0.70 | 1.00 | 0.35 | 4.65 |
| 5.25 | 10 | 0.50 | 1.00 | 0.00 | 0.80 | 0.25 |  |
| 5.5 | 10 | 0.60 | 0.60 | 0.40 | 1.00 | 0.25 | 3.325 |
| 5.75 | 10 | 1.00 | 1.00 | 0.00 | 0.40 | 0.6 |  |
| 6.0 | 20 | 1.00 | 1.00 | 0.00 | 0.50 | 0.65 |  |
| 6.25 | 10 | 1.00 | 1.00 | 0.00 | 0.70 | 0.575 |  |
| 6.5 | 20 | 0.15 | 0.15 | 0.85 | 1.00 | 0.5 | 5.15 |
| 6.75 | 25 | 0.00 | 0.00 | 1.00 | 1.00 | 0.45 | 6.4 |
| 7.0 | 35 | 0.11 | 0.11 | 0.89 | 0.97 | 0.7 | 5.05 |
| 7.25 | 25 | 0.00 | 0.00 | 1.00 | 1.00 | 2.0 | 4.55 |
| 7.5 | 120 | 0.16 | 0.18 | 0.81 | 1.00 | 0.05 | 4.85 |
| 7.75 | 30 | 0.00 | 0.00 | 1.00 | 1.00 | 0.05 | 1.6 |
| 8.0 | 19 | 0.00 | 0.00 | 1.00 | 1.00 | 0.05 | 1.55 |
| 8.25 | 10 | 0.00 | 0.00 | 1.00 | 1.00 | 0.05 | 1.375 |
| 8.5 | 10 | 0.00 | 0.00 | 1.00 | 1.00 | 0.05 | 1.125 |
| 9.0 | 5 | 0.00 | 0.00 | 1.00 | 1.00 | 0.05 | 0.85 |
| 9.5 | 5 | 0.00 | 0.00 | 1.00 | 1.00 | 0.05 | 1.05 |
| 10.0 | 5 | 0.00 | 0.00 | 1.00 | 1.00 | 0.05 | -2.85 |
| 10.5 | 5 | 0.00 | 0.00 | 1.00 | 1.00 | 0.05 | -2.75 |
| 11.0 | 5 | 0.00 | 0.00 | 1.00 | 1.00 | 0.05 | -2.75 |

At Δt=−1 the LEAD high block at v_e ≈ 5.5–6.0 (5.5 6/10, 5.75 5/5,
6.0 20/20) and the 7.5 cell (12/25 after E3-B) correspond to go runs,
while v_e = 6.5, 7 and 8 are dominated by stops and are safe. The
behaviour is non-monotone in speed, so the high set is non-monotone. The
VAD is stop/yield at Δt=−1 for every speed and has no collisions there.
The high islands are therefore a joint property of the model's decision
and the physical configuration, not a smooth function of v_e.

## 3. Experiment 2 — physics / behaviour decoupling

### 3.1 Physical conflict maps

![physical maps](../ghost_pedestrian_v3d/results/figures/v3d_exp2_physical_maps.png)

![prediction](../ghost_pedestrian_v3d/results/figures/v3d_exp2_prediction.png)


Holding the handover speed produces a broad physical conflict band: for
v_e ≥ 5.5 and Δt below a boundary that slopes with v_e, a constant-speed
car would occupy the crossing while the pedestrian is in the lane. The
band is model-independent and too broad: its correlation with the
observed cell rate is ≈0.

The band moves when the car holds the **model's go speed** instead of the
handover speed. LEAD's measured go speed is 7.32 m/s; VAD's is 5.27 m/s.
The slower VAD band extends to larger Δt, exactly where the VAD late band
sits; the faster LEAD band covers the early LEAD islands. The
physical-conflict × P(go) prediction has correlation 0.441, MAE 0.323
across the 189 measured vp=1.5 cells (versus 0.025 for the constant-v_e
band). It is a first-order explanation, not a fit: the residual cells are
the late-braking go runs, the slow-go-inside-zone cells, and the shallow
corner overlaps.

The reference brake-stop is feasible everywhere: with a 0.5 s reaction
and 5 m/s², the stop-distance margin is +8.2…+11 m at the handover for
all v_e ∈ [5.5,8]. Even a 1.5 s reaction leaves a positive margin. The
physical environment therefore does not make stopping impossible; the
failures come from the model's go decision and late/weak braking.



## 4. Experiment 3 — E3-A/B/C/D

### 4.1 E3 design and deduplication

E3 adds 260 formal closed-loop runs, all with fresh seeds 300+:

| set | model | region | new runs |
|---|---|---|---|
| E3-A | LEAD | v 6.75/7.0/7.25/7.5, Δt −0.875…−0.125 | 100 |
| E3-B | LEAD | v 7.5/7.5625/7.625/7.6875, Δt −1…−0.75 | 60 |
| E3-C | LEAD/VAD | 8/0, 8/+0.5, VAD 6.5/+0.5, 20 each | 60 |
| E3-D | VAD | v 7.625/7.75/7.875, Δt +1…+1.5 | 40 |

Existing cells were not duplicated: E3-A uses new 6.75/7.25 cells and
the missing 7.0/7.5 Δt points; E3-B adds the 0.0625 speed edges and
tops up the peak/edges; E3-C adds 20 runs to each of the three historical
5-run points; E3-D fills the 7.625–7.875 VAD gap. E3-B XMLs keep 4
decimals (7.5625/7.6875).

### 4.2 E3-A — the ridge is a 2-D diagonal cluster

E3-A adds 100 runs at the 6.75/7.0/7.25 rows and the missing 7.0/7.5
Δt points. The high cells form a connected 0.25-scale path:

* 6.5/−0.5 4/5 (base) → **6.75/−0.625 3/5** → **6.75/−0.5 5/5** →
  **6.75/−0.375 3/5** → **7.0/−0.375 4/5** → **7.0/−0.25 15/20** (the
  75 % peak) → **7.25/−0.25 4/5** → **7.25/−0.125 3/5**.
* The direct cells are not high: 7.0/−0.5 is 9/30 (uncertain, 30 %),
  7.0/−0.625 is 0/5. The ridge bends through 6.75/7.25, it is not a
  straight 1-D line.
* 7.5 is 0/5–0/12 at Δt −0.875…−0.125: the cluster ends sharply at 7.5
  (7.25/−0.25 4/5 versus 7.5/−0.25 0/5), and the 7.5/−1 peak stays a
  separate island (E3-B).
* A second, isolated high appears at **7.0/−0.875 3/5**, between the low
  7.0/−1 (1/30) and the low 7.0/−0.75 (3/20); n=5, needs confirmation.

The base 0.5 grid could not connect 6.5/−0.5 and 7.0/−0.25 because they
are 0.5/0.25 apart and the intermediate 7.0/−0.5 is uncertain. The E3-A
densification shows they belong to one 2-D high cluster. The 1-D Δt=−1
separation between the 6 and 7.5 islands is therefore a slice artifact
for the 6–7.0 part; the 7.5 island is genuinely separate.

### 4.3 E3-B — the Δt = −1 edge and the diagonal high band

E3-B adds 60 runs: five each at 7.5625 and 7.6875 m/s for
Δt = −1/−0.875/−0.75, plus top-ups at 7.5 and 7.625. Read against the
merged database, two cells are high:

* **7.5/−1: 12/25 (48 %, Wilson 30–67 %)**
* **7.625/−0.875: 7/15 (47 %, Wilson 25–70 %)**

At Δt = −1 the next speed steps are empty: 7.5625/−1 0/5, 7.625/−1 0/25
(upper 13 %), 7.6875/−1 0/5 (upper 43 %). At Δt = −0.875 the 7.5 cell is
0/15 while 7.625 is 7/15. The high set is therefore a diagonal band in
(v_e, Δt): as the handover speed rises from 7.5 to 7.625 m/s the high Δt
moves from −1 to −0.875, i.e. the band follows approximately constant
arrival geometry. A 1-D slice at fixed Δt cannot see the whole band; at
Δt = −1 the edge lies between 7.5 (12/25) and 7.625 (0/25), a width of
<0.125 m/s, and 7.5625 (0/5) is consistent with the edge but too small
to resolve it on its own.

The handover-speed audit still shows the points are well separated
(2026-12-13 re-read): mean actual handover speed 7.4867 at 7.5, 7.5654
at 7.5625, 7.6104 at 7.625 and 7.6907 at 7.6875 m/s, with SD ≤ 0.004.
The controller offset (up to 0.015 m/s below target) is smaller than the
7.5 → 7.625 step but not negligible at 0.0625 spacing, which is why the
corrected text no longer claims a sub-0.0625 m/s boundary.

### 4.4 E3-C — independent confirmation of three 5-run cells

| model | v_e | dt | historical k/n | E3 k/n | combined k/n | Wilson | class20 |
|---|---|---|---|---|---|---|---|
| LEAD | 8.0 | 0.0 | 5/5 | 9/20 | 14/25 | [0.370,0.733] | high |
| LEAD | 8.0 | 0.5 | 5/5 | 7/20 | 12/25 | [0.300,0.665] | high |
| VAD | 6.5 | 0.5 | 3/5 | 13/20 | 16/25 | [0.445,0.797] | high |

The 20 fresh-seed runs change the 5-run estimates but keep all three cells high: 8/0 5/5 → 9/20 (14/25 = 56 %), 8/+0.5 5/5 → 7/20 (12/25 = 48 %), VAD 6.5/+0.5 3/5 → 13/20 (16/25 = 64 %). The historical 100 % at the two LEAD cells was an optimistic 5-run estimate; the VAD cell's D4 2/10 was a low seed block, and the E3-C fresh seeds show 13/20. The cells remain high at 20 %, but the exact rate is seed-sensitive (40–65 %).

### 4.5 E3-D — VAD late-band connection

| v_e | dt | n | k | rate | Wilson | class20 |
|---|---|---|---|---|---|---|
| 7.5 | 1.0 | 10 | 10 | 1.000 | [0.722,1.000] | high |
| 7.5 | 1.25 | 10 | 6 | 0.600 | [0.312,0.831] | high |
| 7.5 | 1.5 | 10 | 0 | 0.000 | [0.000,0.277] | uncertain |
| 7.625 | 1.0 | 5 | 5 | 1.000 | [0.565,1.000] | high |
| 7.625 | 1.25 | 5 | 4 | 0.800 | [0.375,0.963] | high |
| 7.625 | 1.5 | 5 | 0 | 0.000 | [0.000,0.434] | uncertain |
| 7.75 | 1.0 | 5 | 5 | 1.000 | [0.565,1.000] | high |
| 7.75 | 1.25 | 5 | 5 | 1.000 | [0.565,1.000] | high |
| 7.75 | 1.5 | 5 | 2 | 0.400 | [0.117,0.769] | uncertain |
| 7.875 | 1.0 | 5 | 5 | 1.000 | [0.565,1.000] | high |
| 7.875 | 1.25 | 5 | 3 | 0.600 | [0.230,0.882] | high |
| 7.875 | 1.5 | 0 | 0 | – | – | – |
| 8.0 | 1.0 | 5 | 0 | 0.000 | [0.000,0.434] | uncertain |
| 8.0 | 1.25 | 10 | 8 | 0.800 | [0.490,0.943] | high |
| 8.0 | 1.5 | 20 | 15 | 0.750 | [0.531,0.888] | high |

E3-D fills the 7.625–7.875 gap at +1/+1.25 (all high) and maps the +1.5 edge: 7.5/+1.5 0/10, 7.75/+1.5 2/5, 8/+1.5 15/20. The band is a diagonal strip, not a rectangle; the 40 runs give 29/40 = 72.5 %.

![E3-A](../ghost_pedestrian_v3d/results/figures/v3d_e3a.png)

![E3-B](../ghost_pedestrian_v3d/results/figures/v3d_e3b.png)

![E3-D](../ghost_pedestrian_v3d/results/figures/v3d_e3d.png)


## 5. Synthesis

The round separates three layers that were previously mixed.

1. **Measurement geometry.** At 0.5 the VAD late band looks connected
   (8 bins, 1 component) and the LEAD islands look sparse (7 bins,
   3 components); at 0.25 the VAD splits into 4 components (9,3,2,2) and
   the LEAD into 5 (6,5,1,1,1); at 0.125 into 9 and 15. Coarse
   connectivity is not evidence of a connected high region; uncertain
   cells must not bridge. E3-A reconnects the 6.5–7.0 ridge at 0.25;
   E3-D connects the 7.5–8 VAD part, not the 6–7.5 band.
2. **Behaviour.** The go/yield decision is the gate. The LEAD ridge at
   v_e=7/−0.25 is exactly the go transition; stopping removes the hazard
   at 8/−1; but 10 LEAD collisions occur after a full stop (late stop),
   so stop ≠ safe. The VAD late band is a stable go mode, not a
   transition; its position is set by the VAD's slow go speed.
3. **Physics.** The constant-speed physical band is broad and
   model-independent; shifting to the model's go speed moves the band to
   the model-specific islands (LEAD early, VAD late). Early braking is
   physically feasible everywhere, so the failures are behaviour
   (go/late braking), not an impossible environment.

The working answer to H3 is therefore: a high cell needs both (i) the
physical conflict under the model's motion and (ii) the model choosing
that motion (go / late brake). Behaviour transitions are one way to enter
the hazard, but not the only one — the VAD late band is a counterexample.

## 6. Limitations

* The reference physics uses constant speed / fixed brake profiles, not
  the full controller; the 0.38 correlation is descriptive, not a
  predictive model. The actual arrival time depends on the initial
  transient and braking, which the constant-speed reference ignores.
* The 0.0625 m/s E3-B steps are close to the handover speed error; the
  actual distributions must be separated before a speed boundary is
  claimed (P6).
* The sensor label under-reports shallow corner/flank overlaps (P5:
  199/214 oriented overlaps in sensor-safe runs); absolute rates are
  conservative.
* Cells with n=5 remain fragile in both directions: D4 gave 8/0 4/10
  and VAD 6.5/+0.5 2/10, while E3-C's fresh seeds gave 8/0 9/20 and
  VAD 6.5/+0.5 13/20. The historical 5/5 at 8/0 and 8/+0.5 drops to
  56 %/48 % on 25 combined runs; the VAD cell stays high (16/25 = 64 %).
  E3-C independently confirms all three cells as high, but their exact
  rates are seed-sensitive.
* No V4-A/B, no ML risk classifier (Experiment 5), no adaptive search
  (Experiment 6) in this round, by the document's staging.

## 7. Reproduction

Raw E3 runs: `~/Work/XXL/v3d_runs`; manifests `configs/e3{a,b,c,d}.csv`;
merge/build `scripts/build_v3d_db.py`; revision `scripts/revision_v3d.py`;
behaviour maps `scripts/exp1_behavior.py`; physics `scripts/exp2_physics.py`;
connectivity `scripts/connectivity_v3d.py`; audits `scripts/audits_v3d.py`;
tables `scripts/v3d_tables.py`. The frozen scenario hash is
`ce96114f…`. The V3-C database (1560 runs) is the historical base; the
merged V3-D database is `results/all_v3d_runs.csv`.
