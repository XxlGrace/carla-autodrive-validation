#!/usr/bin/env python3
"""V4-A/B manifests.

V4-A: v_e=7.5, vp in {1,1.5,2,2.5,3}, dt in {-1,-.5,0,+.5,+1,+1.5}.
  dt=0 and vp=1.5 are already covered by V2-C; new cells vp 1/2/2.5/3
  at the five non-zero dt points (200 runs).
V4-B: dt=0, v_e 5.5..8, vp 1..3.  vp=1.5 and v_e=7.5 already covered;
  new 5 v_e x 4 vp x 2 models x 5 = 200.
V4-B+1: VAD only, dt=+1, v_e 5.5..8 (7.5 already in V4-A), vp 1/2/2.5/3
  (1.5 already in the V3-A grid) = 100.
"""
import argparse
import csv
import os
import sys

sys.path.insert(0, "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/"
                   "ghost_pedestrian_v1_2/scripts")
import gen_v12_routes as G

ROOT = "/home/lab2439/Work/XXL/v4ab_runs"
T = 3.0
TP = {1.0: 2.600, 1.5: 1.850, 2.0: 1.450, 2.5: 1.250, 3.0: 1.100}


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
        dt="%+.3f" % delta_t, vref="%.3f" % vref, poff="%.2f" % G.P_OFF,
        tp="%.3f" % tp, ta="%.3f" % t_approach, out=out_dir)


def row_for(model, v, dt, vp, seed, rep, tag_name, routes, runs):
    rid = "%s_%s_vp%s_v%s_dt%s_s%d_r%d" % (
        tag_name, model, tag(vp, 2), tag(v, 2), tag(dt, 3), seed, rep)
    out = os.path.join(runs, model, rid)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    rp = os.path.join(routes, model, rid + ".xml")
    os.makedirs(os.path.dirname(rp), exist_ok=True)
    tp = TP[round(vp, 2)]
    xml = build_xml("GP12_%s_%s" % (model, rid), out, vp, dt, v, tp,
                    seed, T)
    open(rp, "w").write(xml)
    key = ("v1.2_scheme_d_b130736|%s|v=%.3f|dt=%+.3f|vp=%.2f|T=%.3f"
           % (model, v, dt, vp, T))
    return {"model": model, "carla_version": "0.9.16", "run_id": rid,
            "seed": seed, "repeat": rep, "variable": "vref",
            "target_value": "%.3f" % v, "v_target": "%.3f" % v,
            "delta_t_target": "%+.3f" % dt, "vp": "%.2f" % vp,
            "tp": "%.3f" % tp, "route_xml": rp, "out_dir": out,
            "t_approach": "3.0", "config_key": key}


V4A = [(m, 7.5, dt, vp) for vp in (1.0, 2.0, 2.5, 3.0)
       for dt in (-1.0, -0.5, 0.5, 1.0, 1.5) for m in ("lead", "vad")]
V4B = [(m, v, 0.0, vp) for vp in (1.0, 2.0, 2.5, 3.0)
       for v in (5.5, 6.0, 6.5, 7.0, 8.0) for m in ("lead", "vad")]
V4BADD = [("vad", v, 1.0, vp) for vp in (1.0, 2.0, 2.5, 3.0)
          for v in (5.5, 6.0, 6.5, 7.0, 8.0)]
SETS = {"v4a": V4A, "v4b": V4B, "v4badd": V4BADD}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", required=True, choices=list(SETS))
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    routes = ROOT + "/routes"
    runs = ROOT + "/runs"
    rows = []
    seq = 0
    for model, v, dt, vp in SETS[a.mode]:
        for k in range(5):
            seed = 400 + seq
            seq += 1
            rows.append(row_for(model, v, dt, vp, seed, k, a.mode,
                                routes, runs))
    with open(a.out, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print("%s: %d rows -> %s" % (a.mode, len(rows), a.out))


if __name__ == "__main__":
    main()
