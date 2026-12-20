#!/usr/bin/env python3
"""Recompute offline TTC labels for all valid V6-night runs under:
  - measured_offset (primary: hl 2.4462, hw 0.9184, off_x -0.0063, r 0.2654)
  - measured_no_offset (V6-B historical code geometry, same hl/hw/r, off_x=0)
  - legacy (hl 2.45, hw 0.975, r 0.35, off_x=0)
Writes results/geo_sensitivity_runs.csv (one row per valid logical run).
"""
import csv
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import night_ttc as T

REPO = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
NIGHT = REPO + "/ghost_pedestrian_v6night"
LEDGER = "/home/lab2439/Work/XXL/v6night_runs/run_ledger.csv"
OUT = NIGHT + "/results/geo_sensitivity_runs.csv"

GEOS = {
    "measured_offset": {"hl": 2.4462, "hw": 0.9184, "r": 0.2654, "off_x": -0.0063, "off_y": 0.0},
    "measured_no_offset": {"hl": 2.4462, "hw": 0.9184, "r": 0.2654, "off_x": 0.0, "off_y": 0.0},
    "legacy": {"hl": 2.45, "hw": 0.975, "r": 0.35, "off_x": 0.0, "off_y": 0.0},
}


def f(x, d=None):
    try:
        return float(x)
    except Exception:
        return d


def main():
    rows = list(csv.DictReader(open(LEDGER)))
    seen = set()
    out = []
    for r in rows:
        if r.get("count_valid") != "1":
            continue
        key = (r["task"], int(r["logical_repeat"]))
        if key in seen:
            continue
        seen.add(key)
        out_dir = r["out_dir"]
        trace = T.load_jsonl(os.path.join(out_dir, "trace.jsonl"))
        summary = {}
        try:
            summary = json.load(open(os.path.join(out_dir, "summary.json")))
        except Exception:
            pass
        th = f(summary.get("t_handover_s"))
        if th is None:
            th = f(r.get("t_handover"), 0.0)
        yaw0 = f(summary.get("yaw_at_handover_deg"))
        geom = summary.get("geometry") or {}
        if yaw0 is None:
            yaw0 = f(geom.get("crossing_yaw"), 0.0)
        wyaw = f(((geom.get("walker") or {}).get("walk_yaw")))
        if wyaw is None:
            wyaw = f(geom.get("crossing_yaw"), 0.0)
        coll = str(r.get("collision_pedestrian")) in ("1", "True", "true")
        rec = {"task": r["task"], "group": r["group"], "model": r["model"],
               "v": r["v_target"], "vp": r["vp"], "dt": r["delta_t_target"],
               "run_id": r["run_id"], "logical_repeat": r["logical_repeat"],
               "kind": r["kind"], "collision": int(coll)}
        for gname, geo in GEOS.items():
            ot, ov = T.offline_ttcs(trace, th, math.radians(yaw0),
                                    math.radians(wyaw), **geo)
            s = T.summarize(ot, ov)
            nm = (not coll) and (not math.isinf(s["min_ttc"])) and s["min_ttc"] < 1.0
            rec[gname + "_min_ttc"] = ("inf" if math.isinf(s["min_ttc"])
                                       else "%.6f" % s["min_ttc"])
            rec[gname + "_near_miss"] = int(nm)
            rec[gname + "_failure"] = int(bool(coll) or bool(nm))
        out.append(rec)
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    if out:
        with open(OUT, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=list(out[0].keys()))
            w.writeheader()
            w.writerows(out)
    print("wrote", OUT, len(out), "valid logical runs")


if __name__ == "__main__":
    main()
