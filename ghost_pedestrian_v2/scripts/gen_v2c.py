#!/usr/bin/env python3
"""V2-C final 1-D validation: 60 LEAD runs (C1 40 + C2 20)."""
import argparse
import csv
import os
import sys

sys.path.insert(0, "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/"
                   "ghost_pedestrian_v1_2/scripts")
import gen_v12_routes as G

ROOT = "/home/lab2439/Work/XXL/v2_runs"
T_APPROACH = 3.0
VP = 1.5
TP = 1.85
C1 = (6.75, 7.0, 7.25, 7.75)
C2 = (7.375, 7.625)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default="lead", choices=["lead", "vad"])
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    m = args.model
    routes = os.path.join(ROOT, m, "routes")
    runs = os.path.join(ROOT, m, "runs")
    os.makedirs(routes, exist_ok=True)
    os.makedirs(runs, exist_ok=True)
    rows = []
    for exp, points in (("c1", C1), ("c2", C2)):
        for v in points:
            tag = "v2c_%s_v%s" % (exp, G.tag_num(v))
            for seed in range(20, 30):
                rid = "%s_s%d" % (tag, seed)
                out = os.path.join(runs, rid)
                xml = G.build_xml("GP12_%s" % rid, out, VP, -1.0, v, TP,
                                  seed, T_APPROACH)
                rp = os.path.join(routes, rid + ".xml")
                with open(rp, "w") as fh:
                    fh.write(xml)
                rows.append({
                    "model": m, "carla_version": "0.9.16", "run_id": rid,
                    "seed": seed, "repeat": seed, "variable": "vref",
                    "target_value": "%.3f" % v, "v_target": "%.3f" % v,
                    "delta_t_target": "-1.00", "vp": "1.50",
                    "tp": "1.850", "route_xml": rp, "out_dir": out,
                    "exp": exp, "t_approach": "3.0"})
    with open(args.out, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print("wrote %s (%d rows)" % (args.out, len(rows)))


if __name__ == "__main__":
    main()
