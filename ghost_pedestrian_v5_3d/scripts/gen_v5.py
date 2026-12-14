#!/usr/bin/env python3
"""V5-0: 3-D grid manifests from the merged V2/V3/V4 database.

Grid: v_e 5.5..8 (0.5), vp 1..3 (0.5), dt -1..+1.5 (0.5), both models.
Feasibility: release must not precede handover, dt >= -OFF0(vp).
Every feasible cell is filled to 5 valid runs; existing runs are reused.
Seeds 800+; ids v5_<model>_vp.._v.._dt.._s.._r..
"""
import csv
import os
import sys

sys.path.insert(0, "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/"
                   "ghost_pedestrian_v4ab/scripts")
import gen_v4 as G

BASE = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
DB = BASE + "/ghost_pedestrian_v4ab/results/all_v4_runs.csv"
ROOT = "/home/lab2439/Work/XXL/v5_3d_runs"
OUT = BASE + "/ghost_pedestrian_v5_3d/configs"
OFF0 = {1.0: 0.4, 1.5: 1.15, 2.0: 1.55, 2.5: 1.75, 3.0: 1.9}
VE = [5.5, 6.0, 6.5, 7.0, 7.5, 8.0]
VP = [1.0, 1.5, 2.0, 2.5, 3.0]
DT = [-1.0, -0.5, 0.0, 0.5, 1.0, 1.5]
TARGET = 5
SEED0 = 800


def feasible(vp, dt):
    return dt >= -OFF0[round(vp, 2)] - 1e-9


def main():
    rows_db = list(csv.DictReader(open(DB)))
    have = {}
    for r in rows_db:
        if r["valid"] != "1":
            continue
        try:
            v = round(float(r["v_target"]), 3)
            vp = round(float(r["vp"]), 2)
            dt = round(float(r["delta_t_target"]), 3)
        except Exception:
            continue
        if v in VE and vp in VP and dt in DT:
            have[(r["model"], v, vp, dt)] = have.get((r["model"], v, vp, dt), 0) + 1

    routes = ROOT + "/routes"
    runs = ROOT + "/runs"
    allrows = []
    stats = []
    seq = 0
    for model in ("lead", "vad"):
        for vp in VP:
            for dt in DT:
                for v in VE:
                    key = (model, v, vp, dt)
                    if not feasible(vp, dt):
                        stats.append((model, v, vp, dt, "infeasible", 0, 0))
                        continue
                    n = have.get(key, 0)
                    need = max(0, TARGET - n)
                    stats.append((model, v, vp, dt, "ok", n, need))
                    for k in range(need):
                        seed = SEED0 + seq
                        seq += 1
                        rid = "v5_%s_vp%s_v%s_dt%s_s%d_r%d" % (
                            model, G.tag(vp, 2), G.tag(v, 2), G.tag(dt, 3),
                            seed, k)
                        out = os.path.join(runs, model, rid)
                        rp = os.path.join(routes, model, rid + ".xml")
                        os.makedirs(os.path.dirname(out), exist_ok=True)
                        os.makedirs(os.path.dirname(rp), exist_ok=True)
                        xml = G.build_xml("GP5_%s_%s" % (model, rid), out,
                                          vp, dt, v, G.TP[round(vp, 2)],
                                          seed, 3.0)
                        open(rp, "w").write(xml)
                        keycfg = ("v1.2_scheme_d_b130736|%s|v=%.3f|dt=%+.3f|"
                                  "vp=%.2f|T=3.000" % (model, v, dt, vp))
                        allrows.append({
                            "model": model, "carla_version": "0.9.16",
                            "run_id": rid, "seed": seed, "repeat": k,
                            "variable": "vref", "target_value": "%.3f" % v,
                            "v_target": "%.3f" % v,
                            "delta_t_target": "%+.3f" % dt,
                            "vp": "%.2f" % vp,
                            "tp": "%.3f" % G.TP[round(vp, 2)],
                            "route_xml": rp, "out_dir": out,
                            "t_approach": "3.0", "config_key": keycfg})
    os.makedirs(OUT, exist_ok=True)
    fields = list(allrows[0].keys())
    with open(OUT + "/v5all.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=fields)
        w.writeheader()
        w.writerows(allrows)
    # A1: vp 1/1.5/3; A2: vp 2/2.5
    a1 = [r for r in allrows if round(float(r["vp"]), 2) in (1.0, 1.5, 3.0)]
    a2 = [r for r in allrows if round(float(r["vp"]), 2) in (2.0, 2.5)]
    for name, rs in (("v5a1", a1), ("v5a2", a2)):
        with open(OUT + "/%s.csv" % name, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=fields)
            w.writeheader()
            w.writerows(rs)
    # pilot: 4 untested cells x both models, one run each
    pick = [(5.5, 1.0, 0.5), (6.0, 3.0, -1.0), (7.0, 2.0, 1.0),
            (8.0, 3.0, 1.5)]
    pilot = []
    for v, vp, dt in pick:
        for m in ("lead", "vad"):
            for r in allrows:
                if (r["model"] == m and abs(float(r["v_target"]) - v) < 1e-9
                        and abs(float(r["vp"]) - vp) < 1e-9
                        and abs(float(r["delta_t_target"]) - dt) < 1e-9
                        and str(r["repeat"]) == "0"):
                    pilot.append(r)
                    break
    with open(OUT + "/pilot.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=fields)
        w.writeheader()
        w.writerows(pilot)
    with open(OUT + "/feasibility_grid.csv", "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["model", "v_e", "vp", "dt", "status", "have", "need"])
        w.writerows(stats)
    print("cells", len(stats), "new runs", len(allrows),
          "A1", len(a1), "A2", len(a2), "pilot", len(pilot))
    print("infeasible", sum(1 for s in stats if s[4] == "infeasible"),
          "untested feasible",
          sum(1 for s in stats if s[4] == "ok" and s[5] == 0))
    print("seeds", SEED0, SEED0 + len(allrows) - 1)


if __name__ == "__main__":
    main()
