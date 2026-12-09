#!/usr/bin/env python3
"""V3-C/D manifests.

C1: LEAD, v_e=7.0 m/s, dt -1.0..+1.5 step 0.25, densify to 20-30/cell.
C2: both models, four late-band cells (90 new).
C3: LEAD, narrow peak around (7.5, -0.75), 3-decimal v/dt (75 new).
D4: closed-loop seed diagnostics, 5 configs x 10 runs (50, not formal).

The frozen scenario (b130736) is untouched; only the route XML writer here
keeps 3 decimals instead of gen_v12_routes' %.2f.
"""
import argparse
import csv
import os
import sys

sys.path.insert(0, "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/"
                   "ghost_pedestrian_v1_2/scripts")
import gen_v12_routes as G

ROOT = "/home/lab2439/Work/XXL/v3c_runs"
T = 3.0
VP = 1.5
TP = 1.85
C1 = [(-1.0, 0), (-0.75, 15), (-0.5, 25), (-0.25, 20), (0.0, 25),
      (0.25, 20), (0.5, 15), (0.75, 15), (1.0, 15), (1.25, 20),
      (1.5, 15)]
C2 = [((6.5, 0.75), 10), ((7.0, 1.25), 10), ((8.0, 1.25), 10),
      ((8.0, 1.5), 15)]
C3 = [((7.375, -1.0), 10), ((7.625, -1.0), 10),
      ((7.375, -0.875), 10), ((7.5, -0.875), 10), ((7.625, -0.875), 10),
      ((7.375, -0.75), 10), ((7.5, -0.75), 5), ((7.625, -0.75), 10)]
D4 = [("lead", (7.375, -1.0)), ("lead", (7.5, -1.0)),
      ("lead", (7.625, -1.0)), ("lead", (8.0, 0.0)),
      ("vad", (6.5, 0.5))]


def tag3(x):
    s = ("%.3f" % float(x)).rstrip("0").rstrip(".")
    if s.startswith("-"):
        s = "m" + s[1:]
    return s.replace(".", "p")


def build_xml(name, out_dir, vp, delta_t, vref, tp, seed, t_approach):
    """Same template as gen_v12_routes, 3-decimal vref/delta_t."""
    weather = "".join(' %s="%s"' % kv for kv in G.WEATHER)
    waypoints = "\n".join(
        '      <position x="%s" y="%s" z="0.0" />' % (x, y)
        for x, y in G.WAYPOINTS)
    return G.TPL.format(weather=weather, waypoints=waypoints, name=name,
                        vp="%.2f" % vp, crossing="%.1f" % G.CROSSING_AHEAD,
                        nose="%.1f" % G.OCCLUDER_NOSE,
                        wstart="%.1f" % G.WALKER_START_OFF,
                        wend="%.1f" % G.WALKER_END_OFF, seed=seed,
                        d0="%.1f" % G.D0, dt="%+.3f" % delta_t,
                        vref="%.3f" % vref, poff="%.2f" % G.P_OFF,
                        tp="%.3f" % tp, ta="%.3f" % t_approach, out=out_dir)


def row_for(model, v, dt, seed, rep, tag, routes, runs):
    rid = "%s_%s_v%s_dt%s_s%d_r%d" % (
        tag, model, tag3(v), tag3(dt), seed, rep)
    out = os.path.join(runs, model, rid)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    rp = os.path.join(routes, model, rid + ".xml")
    os.makedirs(os.path.dirname(rp), exist_ok=True)
    xml = build_xml("GP12_%s_%s" % (model, rid), out, VP, dt, v, TP,
                    seed, T)
    open(rp, "w").write(xml)
    key = ("v1.2_scheme_d_b130736|%s|v=%.3f|dt=%+.3f|vp=%.3f|T=%.3f"
           % (model, v, dt, VP, T))
    return {"model": model, "carla_version": "0.9.16", "run_id": rid,
            "seed": seed, "repeat": rep, "variable": "vref",
            "target_value": "%.3f" % v, "v_target": "%.3f" % v,
            "delta_t_target": "%+.3f" % dt, "vp": "%.2f" % VP,
            "tp": "%.3f" % TP, "route_xml": rp, "out_dir": out,
            "t_approach": "3.0", "config_key": key}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", required=True,
                    choices=["c1", "c2", "c3", "d4"])
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    routes = ROOT + "/routes"
    runs = ROOT + "/runs"
    rows = []
    seq = 0
    if a.mode == "c1":
        for dt, n_new in C1:
            for k in range(n_new):
                seed = 50 + seq; seq += 1
                rows.append(row_for("lead", 7.0, dt, seed, k, "v3c1",
                                    routes, runs))
    elif a.mode == "c2":
        for (v, dt), n_new in C2:
            for m in ("lead", "vad"):
                for k in range(n_new):
                    seed = 50 + seq; seq += 1
                    rows.append(row_for(m, v, dt, seed, k, "v3c2",
                                        routes, runs))
    elif a.mode == "c3":
        for (v, dt), n_new in C3:
            for k in range(n_new):
                seed = 50 + seq; seq += 1
                rows.append(row_for("lead", v, dt, seed, k, "v3c3",
                                    routes, runs))
    else:
        for m, (v, dt) in D4:
            for rep in range(5):
                rows.append(row_for(m, v, dt, 0, 20 + rep, "v3d4",
                                    routes, runs))
            for seed in range(90, 95):
                rows.append(row_for(m, v, dt, seed, 0, "v3d4",
                                    routes, runs))
    with open(a.out, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print("%s: %d rows -> %s" % (a.mode, len(rows), a.out))


if __name__ == "__main__":
    main()
