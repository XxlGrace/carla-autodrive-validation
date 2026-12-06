# V2-B — 1-D infeasibility validation (E3 / E1 densification)

Protocol: scheme D frozen at `b130736`. B0: `EXPERIMENT_V2_B0_REPORT.md`.
All rates are fixed-protocol empirical failure counts, not road
probabilities.

## 1. Design

| phase | variable | range | step | points | reps | new runs |
|---|---|---|---|---|---|---|
| B1 | v_e | 4.5–8.5 m/s | 0.25 | 17 | 10 (20 at 6/6.5/7/7.5/8) | 350 |
| B2 | Δt | +0.5…+1.5 s | 0.125 | 9 | 10 | 130 |

V2-A accepted runs are reused (5 per point); seeds 5–19 / 5–9 / 0–9 added.
B0 (40 diagnostics) is separate.

## 2. B0 in one paragraph

No systematic protocol error: the route follows lane −1 at 89.9°, the walker
has no fallback, all V2-A collisions are walker collisions, and the
`early_clear` / `scenario_timeout` paths were verified with dedicated
diagnostics. Same-seed repeats are outcome-stable at 6/7/8 m/s but flip at
7.5 m/s (fresh seed-0: 1/3 collisions; with the V2-A reference 2/4). The
seed is not the cause; 7.5 is a closed-loop boundary. Rates are reported
as fixed-protocol empirical frequencies.

## 3. E3 — ego initial speed (10 / 20 repetitions)

LEAD (V2-A + B1), pedestrian collisions / n [Wilson 95%]:

| v_e | k/n | rate | 95% CI |
|---|---|---|---|
| 4.50 | 0/10 | 0.00 | 0.00–0.28 |
| 4.75 | 7/10 | 0.70 | 0.40–0.89 |
| 5.00 | 3/10 | 0.30 | 0.11–0.60 |
| 5.25 | 5/10 | 0.50 | 0.24–0.76 |
| 5.50 | 6/10 | 0.60 | 0.31–0.83 |
| 5.75 | 10/10 | 1.00 | 0.72–1.00 |
| 6.00 | 20/20 | 1.00 | 0.84–1.00 |
| 6.25 | 10/10 | 1.00 | 0.72–1.00 |
| 6.50 | 3/20 | 0.15 | 0.05–0.36 |
| 6.75 | 0/10 | 0.00 | 0.00–0.28 |
| 7.00 | 1/20 | 0.05 | 0.01–0.24 |
| 7.25 | 0/10 | 0.00 | 0.00–0.28 |
| 7.50 | 10/20 | 0.50 | 0.30–0.70 |
| 7.75 | 0/10 | 0.00 | 0.00–0.28 |
| 8.00 | 0/19 | 0.00 | 0.00–0.17 |
| 8.25 | 0/10 | 0.00 | 0.00–0.28 |
| 8.50 | 0/10 | 0.00 | 0.00–0.28 |

VAD: **0 collisions at every point** (0/10 at the base points, 0/20 at
6/6.5/7/7.5/8, 0/10 at the new 0.25 points; every run `safe_pass`).

Structure (Wilson lower bound ≥ τ):

| τ | LEAD high points | components |
|---|---|---|
| 0.2 | 4.75; 5.25–6.25; 7.5 | **3** (4.75, 5.25–6.25, 7.5) |
| 0.5 | 5.75–6.25 | 1 |
| 0.8 | 6.0 | 1 |

The main band has a non-monotonic lower edge: 4.75 (7/10) is a separate
high point at 20 %, cut off from the 5.25–6.25 plateau by the 5.0 dip
(3/10). The 7.5 point (10/20) is high at 20 %; its immediate neighbours
7.25/7.75 (0/10) are statistically uncertain at 20 % (upper 0.28), while
8.0 (0/19, upper 0.17) is low. The 7.5 point also produced one 25 s
timeout (task failure, not a collision).

## 4. E1 — relative appearance time (10 repetitions)

LEAD (negative/zero points keep the V2-A 5 runs; positive points 10):

| Δt | k/n | rate | 95% CI |
|---|---|---|---|
| −1.00 | 3/5 | 0.60 | 0.23–0.88 |
| −0.75…−0.25 | 0/5 | 0.00 | 0.00–0.43 |
| 0.00 | 2/5 | 0.40 | 0.12–0.77 |
| +0.25 | 2/5 | 0.40 | 0.12–0.77 |
| +0.50 | 0/10 | 0.00 | 0.00–0.28 |
| +0.625 | 0/10 | 0.00 | 0.00–0.28 |
| +0.75 | 2/10 | 0.20 | 0.06–0.51 |
| +0.875 | 0/10 | 0.00 | 0.00–0.28 |
| +1.00 | 0/10 | 0.00 | 0.00–0.28 |
| +1.125 | 0/10 | 0.00 | 0.00–0.28 |
| +1.25 | 0/10 | 0.00 | 0.00–0.28 |
| +1.375 | 0/10 | 0.00 | 0.00–0.28 |
| +1.50 | 1/10 | 0.10 | 0.02–0.40 |
| +1.75…+2.00 | 0/5 | 0.00 | 0.00–0.43 |

At the 20 % Wilson threshold only −1.0 remains high for LEAD. The positive
side is sporadic (2/10 at +0.75, 1/10 at +1.5).

VAD (10 repetitions, contiguous late band):

| Δt | k/n | rate | 95% CI |
|---|---|---|---|
| −1.00…+0.25 | 0/5 | 0.00 | 0.00–0.43 |
| +0.50 | 3/10 | 0.30 | 0.11–0.60 |
| +0.625 | 6/10 | 0.60 | 0.31–0.83 |
| +0.75 | 10/10 | 1.00 | 0.72–1.00 |
| +0.875 | 10/10 | 1.00 | 0.72–1.00 |
| +1.00 | 10/10 | 1.00 | 0.72–1.00 |
| +1.125 | 9/10 | 0.90 | 0.60–0.98 |
| +1.25 | 6/10 | 0.60 | 0.31–0.83 |
| +1.375 | 0/10 | 0.00 | 0.00–0.28 |
| +1.50 | 0/10 | 0.00 | 0.00–0.28 |
| +1.75…+2.00 | 0/5 | 0.00 | 0.00–0.43 |

VAD forms one contiguous high-failure band from +0.625 to +1.25 (10/10 at
0.75–1.0), with sharp edges (3/10 at 0.5, 0/10 at 1.375). LEAD is
essentially safe there (sporadic 2/10 at +0.75 and 1/10 at +1.5, otherwise
0). The two models' high-failure sets are disjoint at both 20 % and 50 %.

## 5. E2

Not densified in V2-B. V2-A (5 per point): LEAD collisions at all nine
v_p (peaks 5/5 at 2.25, 2.75, 3.0; dip 2/5 at 2.0); VAD only at 1.0 (2/5).

## 6. Model overlap (Jaccard)

| axis | observed sets (k>0) | high at 20 % | high at 50 % |
|---|---|---|---|
| E1 | LEAD {−1,0,0.25,0.75,1.5}; VAD {0.5…1.25}; **J=0.091** (only +0.75 shared) | LEAD {−1}; VAD {0.625…1.25}; **J=0** | LEAD ∅; VAD {0.75…1.125}; **J=0** |
| E2 | LEAD 9 points; VAD {1.0}; J=0.111 | LEAD 6 points; VAD ∅; J=0 | LEAD 3 points; VAD ∅; J=0 |
| E3 | LEAD {4.75…6.5, 7.0, 7.5}; VAD ∅; J=0 | LEAD {4.75, 5.25–6.25, 7.5}; VAD ∅; J=0 | LEAD {5.75–6.25}; VAD ∅; J=0 |

The observed sets overlap only at the shared E1 +0.75 and E2 1.0 points;
the high-failure sets are completely disjoint in every axis. The failure
region is model-specific at identical initial states and schedules.

## 7. Mechanism

LEAD E3 timelines (V2-A + B1, representative runs; times after handover):

| v | outcome | first brake | ego at line | collision | min dist |
|---|---|---|---|---|---|
| 4.75 | collision | 0.20 | 2.20 | 2.65 | 1.19 |
| 4.75 | safe | 0.20 | 2.05 | — | 1.61 |
| 5.0 | collision | 0.35 | 2.30 | 2.65 | 1.12 |
| 5.0 | safe | 0.35 | 10.15 (stop/wait) | — | 4.37 |
| 5.5 | collision | 0.25 | 2.35 | 2.75 | 1.28 |
| 6.0 | collision (20/20) | 2.50 | 2.35 | 2.65 | 1.22 |
| 6.5 | safe | 0.50 | 11.05 (stop/wait) | — | 4.21 |
| 6.5 | collision | 0.50 | 2.55 | 2.80 | 1.25 |
| 7.0 | safe | 0.70 | 11.05 | — | 6.97 |
| 7.5 | collision | 0.05 | 3.55 | 3.55 | 2.29 |
| 7.5 | safe | 0.05 | 12.90 (stop/wait) | — | 6.71 |
| 7.5 | timeout | 0.05 | never | — | 6.84 |

Three modes: (i) 4.75–5.5, brake immediately but either pass just ahead
of the pedestrian or stop; (ii) 6.0, full throttle at handover raises the
speed to ~8.6 m/s and the first brake comes after the ego is already at
the line; (iii) 6.5–7.0, brake early and stop/wait. At 7.5 the brake is
immediate but the outcome is decided by whether the stop completes before
the pedestrian reaches the lane (collision, safe stop, or 25 s timeout).

B0: same-seed speed traces diverge 0.4–1.5 s after handover; at 6/7/8 the
label does not flip, at 7.5 it does. The rates above are therefore
empirical frequencies at a closed-loop boundary, not deterministic states.

## 8. Caveats

* 10–20 runs per point; the 7.25/7.75 neighbours are uncertain at the 20 %
  threshold. The 7.5 point is a boundary with a wide CI.
* B0 shows the 7.5 outcome flips within the same seed.
* E1's positive points have 10 runs; the negative points keep the V2-A 5.
  VAD's band edges (+0.5 3/10, +1.375 0/10) are still uncertain at the
  20 % threshold; the 10/10 core is +0.75…+1.0.
* E2 is unchanged from V2-A (5 runs per point).
* The 8.0 m/s point has 19 valid runs (one protocol-invalid at seed 5).

## 9. Artifacts

* `results/v2b/runs.csv` (V2-A + B1/B2, 840 rows), `summary.csv`,
  `figures/v2_fig1…6`, `overlap.txt`.
* `results/b0/` (repeatability figure, 40 diagnostic runs).
* `results/manifests/` (V2-A/B0/B1/B2 manifests).
* `docs/EXPERIMENT_V2_B0_REPORT.md`, this report.
