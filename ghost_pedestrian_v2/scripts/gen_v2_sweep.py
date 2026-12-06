#!/usr/bin/env python3
"""V2-A sweep generator (scheme D frozen, commit b130736).

37 unique configurations, 5 repetitions per model; seed = repeat id.
Writes one manifest per model plus the grid/config files.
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
T_APPROACH = 3.0
TP = {1.0: 2.60, 1.25: 2.15, 1.5: 1.85, 1.75: 1.60, 2.0: 1.45,
      2.25: 1.35, 2.5: 1.25, 2.75: 1.15, 3.0: 1.10}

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


def ranges():
    e1 = [round(-1.0 + 0.25 * i, 2) for i in range(13)]        # -1.00..2.00
    e2 = [round(1.0 + 0.25 * i, 2) for i in range(9)]          # 1.00..3.00
    e3 = [round(4.0 + 0.5 * i, 2) for i in range(17)]          # 4.0..12.0
    configs = []
    for dt in e1:
        configs.append({"exp": "e1", "variable": "dt", "value": dt,
                        "v": 7.5, "dt": dt, "vp": 1.5,
                        "key": "e1_dt%s" % tag_num(dt)})
    for vp in e2:
        # vp=1.5 is the E1 dt=0 configuration
        configs.append({"exp": "e2", "variable": "vp", "value": vp,
                        "v": 7.5, "dt": 0.0, "vp": vp,
                        "key": "e2_vp%s" % tag_num(vp)})
    for v in e3:
        # v=7.5 is the E1 dt=-1 configuration
        configs.append({"exp": "e3", "variable": "vref", "value": v,
                        "v": v, "dt": -1.0, "vp": 1.5,
                        "key": "e3_vr%s" % tag_num(v)})
    unique = []
    seen = set()
    for c in configs:
        sig = (round(c["v"], 3), round(c["dt"], 3), round(c["vp"], 3))
        if sig in seen:
            continue
        seen.add(sig)
        unique.append(c)
    return configs, unique


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", required=True, choices=["lead", "vad"])
    ap.add_argument("--root", default="/home/lab2439/Work/XXL/v2_runs")
    ap.add_argument("--reps", type=int, default=5)
    ap.add_argument("--out", required=True)
    ap.add_argument("--grid-out", default="")
    args = ap.parse_args()

    allc, unique = ranges()
    base = os.path.join(args.root, args.model)
    routes_dir = os.path.join(base, "routes")
    runs_dir = os.path.join(base, "runs")
    os.makedirs(routes_dir, exist_ok=True)
    os.makedirs(runs_dir, exist_ok=True)

    rows = []
    for c in unique:
        tp = TP[round(c["vp"], 2)]
        for rep in range(args.reps):
            seed = rep
            run_id = "v2_%s_s%d_r%d" % (c["key"], seed, rep)
            out_dir = os.path.join(runs_dir, run_id)
            xml = build_xml("GP12_%s" % run_id, out_dir, c["vp"], c["dt"],
                            c["v"], tp, seed, T_APPROACH)
            route_path = os.path.join(routes_dir, run_id + ".xml")
            with open(route_path, "w") as fh:
                fh.write(xml)
            rows.append({
                "model": args.model, "carla_version": "0.9.16",
                "run_id": run_id, "seed": seed, "repeat": rep,
                "variable": c["variable"], "target_value": "%.3f" % c["value"],
                "v_target": "%.3f" % c["v"],
                "delta_t_target": "%+.2f" % c["dt"],
                "vp": "%.2f" % c["vp"], "tp": "%.3f" % tp,
                "route_xml": route_path, "out_dir": out_dir,
                "exp": c["exp"], "config_key": c["key"],
            })
    with open(args.out, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)

    if args.grid_out:
        with open(args.grid_out, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=["exp", "variable", "value",
                                               "v", "dt", "vp", "key"])
            w.writeheader()
            w.writerows(unique)
    print("wrote %s (%d rows, %d unique configs, %d memberships)"
          % (args.out, len(rows), len(unique), len(allc)))


if __name__ == "__main__":
    main()
