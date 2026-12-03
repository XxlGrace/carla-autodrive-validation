#!/usr/bin/env python3
"""Calibrate Tp(vp): walker time from release to the P marker (lane edge).

Runs the GhostPedestrianV4 scenario in schedule mode with a camera-less agent
(so it is fast) and records `t_p_s - release_time_s` for every pedestrian
speed on the E2 grid.  Writes a CSV suitable for `gen_v1_routes.py
--tp-table`.

Usage:
  python calibrate_tp.py --work /root/autodl-tmp/v1_runs/calib
"""
import argparse
import csv
import json
import os
import subprocess

TPL = """<?xml version="1.0" encoding="UTF-8"?>
<routes>
  <route id="0" town="Town05_Opt">
    <weathers>
      <weather route_percentage="0" cloudiness="10.0" precipitation="0.0"
               precipitation_deposits="0.0" wetness="0.0" wind_intensity="0.0"
               sun_azimuth_angle="180.0" sun_altitude_angle="45.0"
               fog_density="0.0" fog_distance="0.0" />
    </weathers>
    <waypoints>
      <position x="150.6" y="-97.8" z="0.0" />
      <position x="151.4" y="-78.2" z="0.0" />
      <position x="151.5" y="-58.2" z="0.0" />
      <position x="151.5" y="-38.2" z="0.0" />
      <position x="151.5" y="-14.2" z="0.0" />
    </waypoints>
    <scenarios>
      <scenario type="GhostPedestrianV4" name="GP4_calib_vp{tag}">
        <trigger_point x="150.6" y="-97.8" z="0.0" yaw="80" />
        <ghost_params walker_speed="{vp}" crossing_ahead="55" occluder_nose="1.2"
                      walker_start_off="4.0" walker_end_off="-5.0" end_after="18"
                      seed="0" save_frames="0" trigger_distance="20"
                      release_mode="schedule" d0="55" delta_t="-1.0" vref="7.5"
                      p_off="1.75" tp="1.5"
                      output_dir="{out}" />
      </scenario>
    </scenarios>
  </route>
</routes>
"""

VPS = [round(0.5 + 0.25 * i, 2) for i in range(11)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--work", default="/root/autodl-tmp/v1_runs/calib")
    ap.add_argument("--runner", default="/root/autodl-tmp/vad_setup/run_test.sh")
    ap.add_argument("--agent", default="/root/autodl-tmp/vad_setup/calib_agent.py")
    ap.add_argument("--python", default="/root/autodl-tmp/envs/vad-b2d-310/bin/python")
    args = ap.parse_args()
    os.makedirs(args.work, exist_ok=True)
    rows = []
    for vp in VPS:
        tag = ("%.2f" % vp).replace(".", "p")
        out = os.path.join(args.work, "vp" + tag)
        xml = os.path.join(args.work, "vp_%s.xml" % tag)
        with open(xml, "w") as fh:
            fh.write(TPL.format(vp="%.2f" % vp, tag=tag, out=out))
        log = os.path.join(args.work, "calib_%s.log" % tag)
        with open(log, "w") as fh:
            subprocess.run(["bash", args.runner, xml, "calib_" + tag,
                            args.agent, "none"],
                           stdout=fh, stderr=subprocess.STDOUT, timeout=900)
        try:
            d = json.load(open(os.path.join(out, "summary.json")))
            tp = (round(d["t_p_s"] - d["release_time_s"], 3)
                  if d.get("t_p_s") is not None
                  and d.get("release_time_s") is not None else "")
            sp = d.get("walker_speed_at_p_mps", "")
        except Exception as exc:
            tp, sp = "", "ERR:%s" % exc
        rows.append({"vp": "%.2f" % vp, "tp": tp,
                     "walker_speed_at_p": sp})
        print("vp=%.2f tp=%s walker_v=%s" % (vp, tp, sp), flush=True)
        with open(os.path.join(args.work, "tp_table.csv"), "w",
                  newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=["vp", "tp", "walker_speed_at_p"])
            w.writeheader()
            w.writerows(rows)
    print("done")


if __name__ == "__main__":
    main()
