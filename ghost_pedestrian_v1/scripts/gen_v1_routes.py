#!/usr/bin/env python3
"""V1 one-dimensional infeasibility sweeps -- route + manifest generator.

Generates the A-batch grids (E1/E2/E3) for one model.  The same route XML is
valid for both stacks (LEAD / VAD) because both use the leaderboard srunner.

Reference frame (see docs/EXPERIMENT_V1.md):
  t0          first scenario tick (ego at the upstream reference point, i.e.
              the route start, with vref injected)
  d0          ego reference point -> crossing line, along the road (55 m)
  t_e,ref     t0 + d0 / vref
  t_p,plan    t_e,ref + delta_t
  t_release   t_p,plan - Tp(vp)
  P           pedestrian geometric appearance marker: offset p_off (1.75 m,
              the right edge of the ego lane) from the lane centre line
"""
import argparse
import csv
import json
import os

D0 = 55.0
P_OFF = 1.75
WALKER_START_OFF = 4.0
WALKER_END_OFF = -5.0
OCCLUDER_NOSE = 1.2
CROSSING_AHEAD = 55.0
DT_STAR = -1.0          # anchor chosen from the E1 pretest
SEEDS = [0, 1, 2, 3, 4]

# Tp(vp): walker time from release to the P marker, measured on CARLA 0.9.16
# (ghost_pedestrian_v1/scripts/calibrate_tp.py).  Filled from calibration.
TP_TABLE = {}

WEATHER = [
    ("cloudiness", "10.0"), ("precipitation", "0.0"),
    ("precipitation_deposits", "0.0"), ("wetness", "0.0"),
    ("wind_intensity", "0.0"), ("sun_azimuth_angle", "180.0"),
    ("sun_altitude_angle", "45.0"), ("fog_density", "0.0"),
    ("fog_distance", "0.0"),
]

WAYPOINTS = [(150.6, -97.8), (151.4, -78.2), (151.5, -58.2),
             (151.5, -38.2), (151.5, -14.2)]

TPL = """<?xml version="1.0" encoding="UTF-8"?>
<routes>
  <route id="0" town="Town05_Opt">
    <weathers>
      <weather route_percentage="0"{weather} />
    </weathers>
    <waypoints>
{waypoints}
    </waypoints>
    <scenarios>
      <scenario type="GhostPedestrianV4" name="{name}">
        <trigger_point x="150.6" y="-97.8" z="0.0" yaw="80" />
        <ghost_params walker_speed="{vp}" crossing_ahead="{crossing}"
                      occluder_nose="{nose}" walker_start_off="{wstart}"
                      walker_end_off="{wend}" end_after="18" seed="{seed}"
                      save_frames="0" trigger_distance="20"
                      release_mode="schedule" d0="{d0}" delta_t="{dt}"
                      vref="{vref}" p_off="{poff}" tp="{tp}"
                      output_dir="{out}" />
      </scenario>
    </scenarios>
  </route>
</routes>
"""


def tag_num(x):
    s = "%.2f" % float(x)
    return s.replace("-", "m").replace(".", "p")


def build_xml(name, out_dir, vp, delta_t, vref, tp, seed):
    weather = "".join(' %s="%s"' % kv for kv in WEATHER)
    waypoints = "\n".join(
        '      <position x="%s" y="%s" z="0.0" />' % (x, y)
        for x, y in WAYPOINTS)
    return TPL.format(
        weather=weather, waypoints=waypoints, name=name,
        vp="%.2f" % vp, crossing="%.1f" % CROSSING_AHEAD,
        nose="%.1f" % OCCLUDER_NOSE, wstart="%.1f" % WALKER_START_OFF,
        wend="%.1f" % WALKER_END_OFF, seed=seed, d0="%.1f" % D0,
        dt="%+.2f" % delta_t, vref="%.2f" % vref, poff="%.2f" % P_OFF,
        tp="%.3f" % tp, out=out_dir)


def grid(exp):
    if exp == "e1":
        return "delta_t", [round(-2.0 + 0.25 * i, 2) for i in range(17)]
    if exp == "e2":
        return "vp", [round(0.5 + 0.25 * i, 2) for i in range(11)]
    if exp == "e3":
        return "vref", [4.0, 5.0, 6.0, 7.0, 7.5, 8.0, 9.0, 10.0, 11.0, 12.0]
    raise ValueError(exp)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", required=True, choices=["lead", "vad"])
    ap.add_argument("--root", default="/root/autodl-tmp/v1_runs")
    ap.add_argument("--carla-version", default="")
    ap.add_argument("--exps", default="e1,e2,e3")
    ap.add_argument("--seeds", default="0,1,2,3,4")
    ap.add_argument("--repeats", type=int, default=1)
    ap.add_argument("--tp-table", default="")
    ap.add_argument("--dt-star", type=float, default=DT_STAR)
    args = ap.parse_args()

    tp_table = dict(TP_TABLE)
    if args.tp_table and os.path.exists(args.tp_table):
        with open(args.tp_table) as fh:
            for row in csv.DictReader(fh):
                tp_table[round(float(row["vp"]), 2)] = float(row["tp"])
    if not tp_table:
        tp_table = {round(0.5 + 0.25 * i, 2): 2.25 / (0.5 + 0.25 * i)
                    for i in range(11)}

    seeds = [int(s) for s in args.seeds.split(",") if s.strip()]
    base = os.path.join(args.root, args.model)
    routes_dir = os.path.join(base, "routes")
    runs_dir = os.path.join(base, "runs")
    os.makedirs(routes_dir, exist_ok=True)
    os.makedirs(runs_dir, exist_ok=True)

    carla_version = args.carla_version or (
        "0.9.16" if args.model in ("lead", "vad") else "")

    rows = []
    for exp in args.exps.split(","):
        exp = exp.strip()
        if not exp:
            continue
        variable, values = grid(exp)
        for value in values:
            for seed in seeds:
              for repeat in range(args.repeats):
                vp = value if variable == "vp" else 1.5
                vref = value if variable == "vref" else 7.5
                dt = value if variable == "delta_t" else args.dt_star
                tp = tp_table[round(vp, 2)]
                short = {"delta_t": "dt", "vp": "vp", "vref": "vr"}[variable]
                suffix = "_r%d" % repeat if args.repeats > 1 else ""
                run_id = "%s_%s%s_s%d%s" % (exp, short, tag_num(value),
                                            seed, suffix)
                out_dir = os.path.join(runs_dir, run_id)
                name = "GP4_v1_%s" % run_id
                xml = build_xml(name, out_dir, vp, dt, vref, tp, seed)
                route_path = os.path.join(routes_dir, run_id + ".xml")
                with open(route_path, "w") as fh:
                    fh.write(xml)
                rows.append({
                    "exp_id": exp,
                    "model": args.model,
                    "carla_version": carla_version,
                    "run_id": run_id,
                    "seed": seed,
                    "repeat": repeat,
                    "variable": variable,
                    "target_value": "%.3f" % value,
                    "d0": "%.1f" % D0,
                    "vref": "%.2f" % vref,
                    "vp": "%.2f" % vp,
                    "delta_t_target": "%+.3f" % dt,
                    "tp": "%.3f" % tp,
                    "release_plan_s": "%.3f" % (
                        D0 / vref + dt - tp),
                    "p_off": "%.2f" % P_OFF,
                    "weather": json.dumps(dict(WEATHER)),
                    "route_xml": route_path,
                    "out_dir": out_dir,
                })

    man = os.path.join(base, "manifest_%s.csv" % args.model)
    with open(man, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print("wrote %d routes, manifest %s" % (len(rows), man))


if __name__ == "__main__":
    main()
