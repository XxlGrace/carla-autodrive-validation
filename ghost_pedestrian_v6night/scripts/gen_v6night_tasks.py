#!/usr/bin/env python3
"""Generate V6_tasks.csv (88 rows) with exact 5-decimal targets.

Columns are self-describing.  All values are NEW independent repeats on top of
V6-B; old_k/old_n are copied from V6-B only for reference and are never used by
the queue or merged into tonight's counts.
"""
import csv
import os
import sys

BASE = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/ghost_pedestrian_v6night"
OLD = BASE + "/reference/all_cells_v6.csv"
OUT = BASE + "/tasks/V6_tasks.csv"
if len(sys.argv) > 1:
    OUT = sys.argv[1]
if len(sys.argv) > 2:
    OLD = sys.argv[2]


def f5(x):
    return "%.5f" % float(x)


def task(tid, group, model, v, vp, dt, init, topup, kind="normal",
         route="", notes=""):
    return {"task": tid, "group": group, "model": model,
            "v": f5(v), "vp": f5(vp), "dt": "%+.5f" % float(dt),
            "initial_valid": init, "topup_valid": topup, "kind": kind,
            "route": route, "notes": notes}


rows = []
# 1. C1 VAD two slices, vp=2, dt=0 and +0.5 (8 points x 20)
for i, (v, dt) in enumerate([(6.0, 0.0), (6.5, 0.0), (7.0, 0.0), (7.5, 0.0),
                             (6.0, 0.5), (6.5, 0.5), (7.0, 0.5), (7.5, 0.5)]):
    rows.append(task("C1_%02d" % (i + 1), "C1", "vad", v, 2.0, dt, 20, 20,
                     notes="VAD vp=2 slice; first batch 20, U topup +20"))
# 2. C2 LEAD isolated point and valley, vp=2, dt=+0.5 (6 points x 20)
for i, v in enumerate([5.5, 6.0, 6.5, 7.0, 7.5, 8.0]):
    rows.append(task("C2_%02d" % (i + 1), "C2", "lead", v, 2.0, 0.5, 20, 20,
                     notes="LEAD isolated point / valley; 20 + U topup 20"))
# D1 time-delta detour, vad vp=2 (5 new points x10 + topup10)
for i, (v, dt) in enumerate([(6.0, 0.25), (6.25, 0.5), (6.75, 0.5),
                             (7.25, 0.5), (7.5, 0.25)]):
    rows.append(task("D1_%02d" % (i + 1), "D1", "vad", v, 2.0, dt, 10, 10,
                     route="D1", notes="dt detour; coarse nodes from C1"))
# D0 original straight line midpoints, vad vp=2 dt=0 (3 x10 + topup10)
for i, v in enumerate([6.25, 6.75, 7.25]):
    rows.append(task("D0_%02d" % (i + 1), "D0", "vad", v, 2.0, 0.0, 10, 10,
                     route="D0", notes="original-line midpoint"))
# D2 LEAD neighbourhood of I=(5.5,2,+0.5) (5 x10 + topup10)
D2 = [("D2_01", 5.75, 2.0, 0.5), ("D2_02", 5.5, 1.75, 0.5),
      ("D2_03", 5.5, 2.25, 0.5), ("D2_04", 5.5, 2.0, 0.25),
      ("D2_05", 5.5, 2.0, 0.75)]
for i, (tid, v, vp, dt) in enumerate(D2):
    rows.append(task(tid, "D2", "lead", v, vp, dt, 10, 10, route="D2",
                     notes="immediate neighbour of I"))
# D3 pedestrian-speed detour, vad dt=0 (9 x10 + topup10)
D3 = [("D3_01", 6.0, 1.75), ("D3_02", 6.0, 1.5), ("D3_03", 6.25, 1.5),
      ("D3_04", 6.5, 1.5), ("D3_05", 6.75, 1.5), ("D3_06", 7.0, 1.5),
      ("D3_07", 7.25, 1.5), ("D3_08", 7.5, 1.5), ("D3_09", 7.5, 1.75)]
for i, (tid, v, vp) in enumerate(D3):
    rows.append(task(tid, "D3", "vad", v, vp, 0.0, 10, 10, route="D3",
                     notes="vp detour; coarse nodes from C1 and vp=1.5 history"))
# C3L LEAD steep speed edge, vp=1.5 dt=-1 (5 x10; no topup)
for i, v in enumerate([7.5, 7.53125, 7.5625, 7.59375, 7.625]):
    rows.append(task("C3L_%02d" % (i + 1), "C3L", "lead", v, 1.5, -1.0,
                     10, 0, route="C3L", notes="LEAD speed edge 0.03125 m/s"))
# C3V VAD time-window boundary, v=7.5 vp=1.5 (6 x10; no topup)
for i, dt in enumerate([-0.75, -0.5, -0.25, 1.375, 1.5, 1.75]):
    rows.append(task("C3V_%02d" % (i + 1), "C3V", "vad", 7.5, 1.5, dt,
                     10, 0, route="C3V", notes="VAD dt boundary"))
# A2 cross-vp validation (3 configs x 2 models x 5; no topup)
for i, (v, vp, dt) in enumerate([(7.5, 1.0, 0.0), (7.5, 2.5, 0.5),
                                 (7.5, 3.0, 0.5)]):
    rows.append(task("A2L_%02d" % (i + 1), "A2", "lead", v, vp, dt, 5, 0,
                     route="A2", notes="cross-vp validation"))
for i, (v, vp, dt) in enumerate([(7.5, 1.0, 0.0), (7.5, 2.5, 0.5),
                                 (7.5, 3.0, 0.5)]):
    rows.append(task("A2V_%02d" % (i + 1), "A2", "vad", v, vp, dt, 5, 0,
                     route="A2", notes="cross-vp validation"))
# E fixed-seed and new-seed cross validation, interleaved EF / ER per config
E_LEAD = [(5.5, 2.0, 0.5), (7.0, 1.5, -0.5), (7.5, 1.5, -1.0)]
E_VAD = [(7.5, 2.0, 0.0), (7.5, 1.5, 1.5), (7.5, 1.5, -0.5)]
for i, (v, vp, dt) in enumerate(E_LEAD):
    rows.append(task("EFL_%02d" % (i + 1), "E", "lead", v, vp, dt, 10, 0,
                     kind="fixed", route="EF",
                     notes="fixed new seed diagnostic; same seed all repeats / retries"))
    rows.append(task("ERL_%02d" % (i + 1), "E", "lead", v, vp, dt, 10, 0,
                     kind="newseed", route="ER",
                     notes="10 new independent seeds"))
for i, (v, vp, dt) in enumerate(E_VAD):
    rows.append(task("EFV_%02d" % (i + 1), "E", "vad", v, vp, dt, 10, 0,
                     kind="fixed", route="EF",
                     notes="fixed new seed diagnostic; same seed all repeats / retries"))
    rows.append(task("ERV_%02d" % (i + 1), "E", "vad", v, vp, dt, 10, 0,
                     kind="newseed", route="ER",
                     notes="10 new independent seeds"))
# D2R outer ring, LEAD (5 x15; no topup)
D2R = [("D2R_01", 5.5, 2.0, 0.0), ("D2R_02", 5.5, 2.0, 1.0),
       ("D2R_03", 5.5, 1.5, 0.5), ("D2R_04", 5.5, 2.5, 0.5),
       ("D2R_05", 5.5, 2.0, -0.5)]
for i, (tid, v, vp, dt) in enumerate(D2R):
    rows.append(task(tid, "D2R", "lead", v, vp, dt, 15, 0, route="D2R",
                     notes="outer ring"))
# D4 second-level midpoints after D1; 0.125 s midpoint, 5 each screening
D4 = [("D4_01", 6.0, 0.125), ("D4_02", 6.0, 0.375), ("D4_03", 6.125, 0.5),
      ("D4_04", 6.375, 0.5), ("D4_05", 6.625, 0.5), ("D4_06", 6.875, 0.5),
      ("D4_07", 7.125, 0.5), ("D4_08", 7.375, 0.5), ("D4_09", 7.5, 0.375),
      ("D4_10", 7.5, 0.125)]
for i, (tid, v, dt) in enumerate(D4):
    rows.append(task(tid, "D4", "vad", v, 2.0, dt, 5, 0, route="D4",
                     notes="D1 second-level midpoint (screening)"))
# X1 LEAD valley fine scan, vp=2 dt=+0.5 (5 x10)
for i, v in enumerate([5.625, 6.25, 6.75, 7.25, 7.75]):
    rows.append(task("X1_%02d" % (i + 1), "X1", "lead", v, 2.0, 0.5,
                     10, 0, route="X1", notes="LEAD valley fine scan"))
# X2 VAD boundary midpoints, v=7.5 vp=1.5 (3 x10)
for i, dt in enumerate([-0.625, -0.375, 1.625]):
    rows.append(task("X2_%02d" % (i + 1), "X2", "vad", 7.5, 1.5, dt,
                     10, 0, route="X2", notes="VAD boundary midpoint"))
assert len(rows) == 88, len(rows)

# old V6-B counts for reference only
old = {}
if os.path.exists(OLD):
    for c in csv.DictReader(open(OLD)):
        k = (c["model"], round(float(c["v"]), 5), round(float(c["vp"]), 5),
             round(float(c["dt"]), 5))
        old[k] = (c.get("k_failure", ""), c.get("n_valid", ""))
for idx, r in enumerate(rows):
    k = (r["model"], round(float(r["v"]), 5), round(float(r["vp"]), 5),
         round(float(r["dt"]), 5))
    r["old_k"], r["old_n"] = old.get(k, ("", ""))
    r["order"] = idx
    r["task_index"] = idx
    r["seed_base"] = 60000 + 1000 * idx

fields = ["task", "group", "model", "v", "vp", "dt", "initial_valid",
          "topup_valid", "kind", "route", "order", "old_k", "old_n",
          "task_index", "seed_base", "notes"]
os.makedirs(os.path.dirname(OUT), exist_ok=True)
with open(OUT, "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=fields)
    w.writeheader()
    w.writerows(rows)
print("wrote", OUT, len(rows), "rows; initial", sum(int(r["initial_valid"]) for r in rows),
      "topup+", sum(int(r["topup_valid"]) for r in rows),
      "cap", sum(int(r["initial_valid"]) + int(r["topup_valid"]) for r in rows))
print({g: sum(1 for r in rows if r["group"] == g) for g in
       ["C1", "C2", "D1", "D0", "D2", "D3", "C3L", "C3V", "A2", "E", "D2R", "D4", "X1", "X2"]})
