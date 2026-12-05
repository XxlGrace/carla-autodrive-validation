#!/usr/bin/env python3
"""Generate V1.2 (scheme D) routes and a manifest for E1/E2/E3 point lists.

  # E3: ego speed sweep at fixed dt/vp
  gen_v12_routes.py --model lead --variable vref --points 4,5,6,7,8 \
      --dt -1 --vp 1.5 --tag e3 --reps 3 --out /tmp/e3_lead.csv
  # E1: dt sweep at fixed v=7.5, vp=1.5
  gen_v12_routes.py --model lead --variable dt --points -1,0,1 \
      --v-target 7.5 --vp 1.5 --tag e1 --out /tmp/e1_lead.csv
  # E2: pedestrian speed sweep at fixed v=7.5, dt=0
  gen_v12_routes.py --model lead --variable vp --points 1.0,1.5,2.5 \
      --v-target 7.5 --dt 0 --tag e2 --out /tmp/e2_lead.csv
"""
import argparse
import csv
import os

D0 = 55.0
P_OFF = 1.75
WALKER_START_OFF = 4.0
WALKER_END_OFF = -5.0
OCCLUDER_NOSE = 1.2
CROSSING_AHEAD = 55.0
TP = {1.0: 2.60, 1.5: 1.85, 2.5: 1.25}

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
      <scenario type="GhostPedestrianV12" name="{name}">
        <trigger_point x="150.6" y="-97.8" z="0.0" yaw="80" />
        <ghost_params walker_speed="{vp}" crossing_ahead="{crossing}"
                      occluder_nose="{nose}" walker_start_off="{wstart}"
                      walker_end_off="{wend}" end_after="18" seed="{seed}"
                      save_frames="0" trigger_distance="20"
                      release_mode="schedule" d0="{d0}" delta_t="{dt}"
                      vref="{vref}" p_off="{poff}" tp="{tp}"
                      t_approach="{ta}" handover_mode="pid"
                      walker_blueprint="walker.pedestrian.0022"
                      output_dir="{out}" />
      </scenario>
    </scenarios>
  </route>
</routes>
"""


def tag_num(x):
    return ("%.2f" % float(x)).replace("-", "m").replace(".", "p")


def build_xml(name, out_dir, vp, delta_t, vref, tp, seed, t_approach):
    weather = "".join(' %s="%s"' % kv for kv in WEATHER)
    waypoints = "\n".join(
        '      <position x="%s" y="%s" z="0.0" />' % (x, y)
        for x, y in WAYPOINTS)
    return TPL.format(weather=weather, waypoints=waypoints, name=name,
                      vp="%.2f" % vp, crossing="%.1f" % CROSSING_AHEAD,
                      nose="%.1f" % OCCLUDER_NOSE,
                      wstart="%.1f" % WALKER_START_OFF,
                      wend="%.1f" % WALKER_END_OFF, seed=seed,
                      d0="%.1f" % D0, dt="%+.2f" % delta_t,
                      vref="%.2f" % vref, poff="%.2f" % P_OFF,
                      tp="%.3f" % tp, ta="%.3f" % t_approach, out=out_dir)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", required=True, choices=["lead", "vad"])
    ap.add_argument("--root", default="/home/lab2439/Work/XXL/v12_runs")
    ap.add_argument("--variable", default="vref",
                    choices=["vref", "vp", "dt"])
    ap.add_argument("--points", required=True)
    ap.add_argument("--v-target", type=float, default=7.5)
    ap.add_argument("--dt", type=float, default=-1.0)
    ap.add_argument("--vp", type=float, default=1.5)
    ap.add_argument("--t-approach", type=float, default=3.0)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--reps", type=int, default=1)
    ap.add_argument("--rep-start", type=int, default=0)
    ap.add_argument("--tag", required=True)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    base = os.path.join(args.root, args.model)
    routes_dir = os.path.join(base, "routes")
    runs_dir = os.path.join(base, "runs")
    os.makedirs(routes_dir, exist_ok=True)
    os.makedirs(runs_dir, exist_ok=True)

    short = {"vref": "vr", "vp": "vp", "dt": "dt"}[args.variable]
    rows = []
    for raw in args.points.split(","):
        value = round(float(raw), 2)
        v = args.v_target
        vp = args.vp
        dt = args.dt
        if args.variable == "vref":
            v = value
        elif args.variable == "vp":
            vp = value
        else:
            dt = value
        tp = TP.get(round(vp, 2), 2.25 / vp)
        for rep in range(args.rep_start, args.rep_start + args.reps):
            run_id = "%s_%s%s_s%d_r%d" % (args.tag, short, tag_num(value),
                                          args.seed, rep)
            out_dir = os.path.join(runs_dir, run_id)
            name = "GP12_%s" % run_id
            xml = build_xml(name, out_dir, vp, dt, v, tp, args.seed,
                            args.t_approach)
            route_path = os.path.join(routes_dir, run_id + ".xml")
            with open(route_path, "w") as fh:
                fh.write(xml)
            rows.append({
                "model": args.model, "carla_version": "0.9.16",
                "run_id": run_id, "seed": args.seed, "repeat": rep,
                "variable": args.variable,
                "target_value": "%.3f" % value,
                "v_target": "%.3f" % v,
                "delta_t_target": "%+.2f" % dt,
                "vp": "%.2f" % vp, "tp": "%.3f" % tp,
                "route_xml": route_path, "out_dir": out_dir,
            })
    with open(args.out, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print("wrote %s (%d rows)" % (args.out, len(rows)))


if __name__ == "__main__":
    main()
