#!/usr/bin/env python3
"""V5-C manifests: C1 fix, C2 global 3-D offset grid, C3 VAD phase,
C4A/B LEAD local, C4C connection edges, C5 model comparison."""
import csv
import json
import os
import sys

sys.path.insert(0, "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/"
                   "ghost_pedestrian_v4ab/scripts")
import gen_v4 as G

BASE = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
DB = BASE + "/ghost_pedestrian_v5_3d/results/all_3d_runs.csv"
OUT = BASE + "/ghost_pedestrian_v5c/configs"
ROOT = "/home/lab2439/Work/XXL/v5c_runs"
OFF0 = {1.0: 0.4, 1.25: 0.85, 1.5: 1.15, 1.75: 1.4, 2.0: 1.55,
        2.25: 1.65, 2.5: 1.75, 2.75: 1.85, 3.0: 1.9}
TP = {vp: 3.0 - off for vp, off in OFF0.items()}
SEED0 = 1600


def feasible(vp, dt):
    return dt >= -OFF0[round(vp, 2)] - 1e-9


def current_counts():
    have = {}
    for r in csv.DictReader(open(DB)):
        if r["valid"] != "1":
            continue
        try:
            k = (r["model"], round(float(r["v_target"]), 3),
                 round(float(r["vp"]), 2), round(float(r["delta_t_target"]), 3))
        except Exception:
            continue
        have[k] = have.get(k, 0) + 1
    return have


# ---- set definitions ----
C2_VE = [5.75, 6.25, 6.75, 7.25, 7.75]
C2_VP = [1.25, 1.75, 2.25, 2.75]
C2_DT = [-0.75, -0.25, 0.25, 0.75, 1.25]
C2 = []
for i, ve in enumerate(C2_VE):
    for j, vp in enumerate(C2_VP):
        for k, dt in enumerate(C2_DT):
            if (i + j + k) % 2 == 0:
                for m in ("lead", "vad"):
                    C2.append((m, ve, vp, dt))

C3A = []
for ve in (5.5, 6.0):
    for vp in (1.0, 1.5, 3.0):
        for dt in (0.25, 0.75):
            C3A.append(("vad", ve, vp, dt))
for ve in (6.5, 7.0):
    for vp, dts in ((1.0, (0.25, 0.75)), (1.5, (0.75, 1.25)),
                    (3.0, (0.75, 1.25))):
        for dt in dts:
            C3A.append(("vad", ve, vp, dt))
for ve in (7.5,):
    for vp in (1.0, 1.5, 3.0):
        for dt in (0.75, 1.25):
            C3A.append(("vad", ve, vp, dt))
for ve in (8.0,):
    for vp in (1.0, 1.5, 3.0):
        for dt in (1.25, 1.75):
            C3A.append(("vad", ve, vp, dt))
seen = set(C3A)
C3B = []
for ve in (7.5, 8.0):
    for vp in (1.0, 1.5, 2.0, 2.5, 3.0):
        for dt in (1.75, 2.0, 2.25):
            cell = ("vad", ve, vp, dt)
            if cell not in seen:
                C3B.append(cell)

C4A = []
for ve in (7.375, 7.5, 7.625, 7.75):
    for vp in (1.25, 1.5, 1.75):
        for dt in (-1.0, -0.875, -0.75):
            C4A.append(("lead", ve, vp, dt))

C4B_TARGET = [
    ("lead", 7.0, 1.5, -0.5, 60),
    ("lead", 7.0, 2.0, -0.5, 20),
    ("lead", 8.0, 1.5, -0.5, 20),
    ("lead", 7.5, 1.5, -0.5, 20),
    ("lead", 7.5, 2.0, -1.0, 20),
    ("lead", 7.5, 2.0, -0.5, 20),
]

C1_CELLS = [
    ("lead", 6.5, 2.5, 1.5, 5),
    ("lead", 8.0, 3.0, -1.0, 5),
    ("vad", 8.0, 2.5, -1.0, 5),
]

# C4C / C5 are defined in separate files after data inspection
C4C_DEFAULT = []
C5_TARGET = []


def build_rows(cells, have, seq, tag, target=None, out_rows=None):
    """cells: list of (model, v, vp, dt). target: constant or callable."""
    rows = []
    for m, v, vp, dt in cells:
        key = (m, round(v, 3), round(vp, 2), round(dt, 3))
        if not feasible(vp, dt):
            continue
        n = have.get(key, 0)
        tgt = target(key) if callable(target) else target
        need = max(0, tgt - n)
        for k in range(need):
            seed = SEED0 + seq
            seq += 1
            rid = "v5c_%s_%s_vp%s_v%s_dt%s_s%d_r%d" % (
                tag, m, G.tag(vp, 2), G.tag(v, 3), G.tag(dt, 3), seed, k)
            out = os.path.join(ROOT + "/runs", m, rid)
            rp = os.path.join(ROOT + "/routes", m, rid + ".xml")
            os.makedirs(os.path.dirname(out), exist_ok=True)
            os.makedirs(os.path.dirname(rp), exist_ok=True)
            xml = G.build_xml("GP5C_%s_%s" % (m, rid), out, vp, dt, v,
                              TP[round(vp, 2)], seed, 3.0)
            open(rp, "w").write(xml)
            keycfg = ("v1.2_scheme_d_b130736|%s|v=%.3f|dt=%+.3f|vp=%.2f|"
                      "T=3.000" % (m, v, dt, vp))
            rows.append({
                "model": m, "carla_version": "0.9.16", "run_id": rid,
                "seed": seed, "repeat": k, "variable": "vref",
                "target_value": "%.3f" % v, "v_target": "%.3f" % v,
                "delta_t_target": "%+.3f" % dt, "vp": "%.2f" % vp,
                "tp": "%.3f" % TP[round(vp, 2)], "route_xml": rp,
                "out_dir": out, "t_approach": "3.0", "config_key": keycfg})
    return rows, seq


def write(name, rows):
    if not rows:
        print("%s: 0 rows" % name)
        return
    os.makedirs(OUT, exist_ok=True)
    with open(os.path.join(OUT, name + ".csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)


def main():
    have = current_counts()
    seq = 0
    allrows = []
    # C1: fix incomplete cells
    c1 = []
    tg1 = {(m, round(v, 3), round(vp, 2), round(dt, 3)): tgt
           for m, v, vp, dt, tgt in C1_CELLS}
    c1, seq = build_rows([(a, b, c, d) for (a, b, c, d), t in tg1.items()],
                         have, seq, "c1", target=lambda k: tg1[k])
    write("c1", c1)
    for m, v, vp, dt, tgt in C1_CELLS:
        key = (m, round(v, 3), round(vp, 2), round(dt, 3))
        n = have.get(key, 0)
        got = sum(1 for r in c1 if r["model"] == m
                  and abs(float(r["v_target"]) - v) < 1e-9
                  and abs(float(r["vp"]) - vp) < 1e-9
                  and abs(float(r["delta_t_target"]) - dt) < 1e-9)
        print("C1", m, v, vp, dt, "have", n, "new", got)
    allrows += c1

    # C2
    c2, seq = build_rows(C2, have, seq, "c2", target=5)
    write("c2", c2)
    print("C2 configs", len(set(C2)), "new", len(c2),
          "feasible", sum(1 for x in C2 if feasible(x[2], x[3])))
    allrows += c2

    # C3A, C3B (VAD, 5 each)
    c3a, seq = build_rows(C3A, have, seq, "c3a", target=5)
    c3b, seq = build_rows(C3B, have, seq, "c3b", target=5)
    write("c3a", c3a)
    write("c3b", c3b)
    write("c3", c3a + c3b)
    print("C3A configs", len(set(C3A)), "new", len(c3a),
          "C3B configs", len(set(C3B)), "new", len(c3b))
    allrows += c3a + c3b

    # C4A
    c4a, seq = build_rows(C4A, have, seq, "c4a", target=5)
    write("c4a", c4a)
    print("C4A configs", len(set(C4A)), "feasible",
          sum(1 for x in C4A if feasible(x[2], x[3])), "new", len(c4a))
    allrows += c4a

    # C4B top-ups to target
    tg4 = {(m, round(v, 3), round(vp, 2), round(dt, 3)): tgt
           for m, v, vp, dt, tgt in C4B_TARGET}
    c4b, seq = build_rows([(a, b, c, d) for (a, b, c, d), t in tg4.items()],
                          have, seq, "c4b", target=lambda k: tg4[k])
    write("c4b", c4b)
    for m, v, vp, dt, tgt in C4B_TARGET:
        key = (m, round(v, 3), round(vp, 2), round(dt, 3))
        n = have.get(key, 0)
        got = sum(1 for r in c4b if r["model"] == m
                  and abs(float(r["v_target"]) - v) < 1e-9
                  and abs(float(r["vp"]) - vp) < 1e-9
                  and abs(float(r["delta_t_target"]) - dt) < 1e-9)
        print("C4B", m, v, vp, dt, "have", n, "target", tgt, "new", got)
    allrows += c4b

    write("v5c_all", allrows)
    print("TOTAL new runs", len(allrows), "seeds", SEED0, SEED0 + seq - 1)


if __name__ == "__main__":
    main()
