#!/usr/bin/env python3
"""V3-D / E3 manifests: E3-A (LEAD ridge neighbourhood), E3-B (narrow
peak 2-D extension), E3-C (independent confirmation of three high cells),
E3-D (VAD late-band connection).

All XMLs use 4-decimal vref (E3-B has 0.0625 m/s steps) and 3-decimal dt.
"""
import argparse
import csv
import os
import sys

sys.path.insert(0, "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/"
                   "ghost_pedestrian_v1_2/scripts")
import gen_v12_routes as G

ROOT = "/home/lab2439/Work/XXL/v3d_runs"
T = 3.0
VP = 1.5
TP = 1.85


def tag(x, nd=3):
    s = ("%." + str(nd) + "f") % float(x)
    s = s.rstrip("0").rstrip(".")
    if s.startswith("-"):
        s = "m" + s[1:]
    return s.replace(".", "p")


def build_xml(name, out_dir, vp, delta_t, vref, tp, seed, t_approach):
    weather = "".join(' %s="%s"' % kv for kv in G.WEATHER)
    waypoints = "\n".join(
        '      <position x="%s" y="%s" z="0.0" />' % (x, y)
        for x, y in G.WAYPOINTS)
    return G.TPL.format(
        weather=weather, waypoints=waypoints, name=name,
        vp="%.2f" % vp, crossing="%.1f" % G.CROSSING_AHEAD,
        nose="%.1f" % G.OCCLUDER_NOSE, wstart="%.1f" % G.WALKER_START_OFF,
        wend="%.1f" % G.WALKER_END_OFF, seed=seed, d0="%.1f" % G.D0,
        dt="%+.3f" % delta_t, vref="%.4f" % vref, poff="%.2f" % G.P_OFF,
        tp="%.3f" % tp, ta="%.3f" % t_approach, out=out_dir)


def row_for(model, v, dt, seed, rep, tag_name, routes, runs):
    rid = "%s_%s_v%s_dt%s_s%d_r%d" % (
        tag_name, model, tag(v, 4), tag(dt, 3), seed, rep)
    out = os.path.join(runs, model, rid)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    rp = os.path.join(routes, model, rid + ".xml")
    os.makedirs(os.path.dirname(rp), exist_ok=True)
    xml = build_xml("GP12_%s_%s" % (model, rid), out, VP, dt, v, TP,
                    seed, T)
    open(rp, "w").write(xml)
    key = ("v1.2_scheme_d_b130736|%s|v=%.4f|dt=%+.3f|vp=%.3f|T=%.3f"
           % (model, v, dt, VP, T))
    return {"model": model, "carla_version": "0.9.16", "run_id": rid,
            "seed": seed, "repeat": rep, "variable": "vref",
            "target_value": "%.4f" % v, "v_target": "%.4f" % v,
            "delta_t_target": "%+.3f" % dt, "vp": "%.2f" % VP,
            "tp": "%.3f" % TP, "route_xml": rp, "out_dir": out,
            "t_approach": "3.0", "config_key": key}


E3A = []
for v in (6.75, 7.0, 7.25):
    for dt in (-0.875, -0.75, -0.625, -0.5, -0.375, -0.25, -0.125):
        if (v, dt) in ((7.0, -0.75), (7.0, -0.5), (7.0, -0.25),
                       (7.25, -0.75)):
            continue
        E3A.append(("lead", v, dt, 5))
for dt in (-0.625, -0.375, -0.125):
    E3A.append(("lead", 7.5, dt, 5))
# E3-A total: 35 + 20 + 30 + 15 = 100

E3B = [("lead", 7.5625, dt, 5) for dt in (-1.0, -0.875, -0.75)]
E3B += [("lead", 7.6875, dt, 5) for dt in (-1.0, -0.875, -0.75)]
for v in (7.5, 7.625):
    for dt in (-1.0, -0.875, -0.75):
        E3B.append(("lead", v, dt, 5))
# E3-B total: 30 new + 30 top-up = 60

E3C = [("lead", 8.0, 0.0, 20), ("lead", 8.0, 0.5, 20),
       ("vad", 6.5, 0.5, 20)]
# E3-C total: 60

E3D = []
for v in (7.625, 7.75):
    for dt in (1.0, 1.25, 1.5):
        E3D.append(("vad", v, dt, 5))
for dt in (1.0, 1.25):
    E3D.append(("vad", 7.875, dt, 5))
# E3-D total: 40

SETS = {"e3a": E3A, "e3b": E3B, "e3c": E3C, "e3d": E3D}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", required=True, choices=list(SETS))
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    routes = ROOT + "/routes"
    runs = ROOT + "/runs"
    rows = []
    seq = 0
    for model, v, dt, n_new in SETS[a.mode]:
        for k in range(n_new):
            seed = 300 + seq
            seq += 1
            rows.append(row_for(model, v, dt, seed, k, a.mode,
                                routes, runs))
    with open(a.out, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print("%s: %d rows -> %s" % (a.mode, len(rows), a.out))


if __name__ == "__main__":
    main()
