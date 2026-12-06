#!/usr/bin/env python3
"""V2-B manifests: B0 randomness diagnostics, B1 E3 densification,
B2 E1 densification. Reuses the frozen V1.2 route builder."""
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


def row(model, run_id, seed, rep, variable, value, v, dt, vp, tp,
        routes_dir, runs_dir):
    out = os.path.join(runs_dir, run_id)
    xml = G.build_xml("GP12_%s" % run_id, out, vp, dt, v, tp, seed,
                      T_APPROACH)
    rp = os.path.join(routes_dir, run_id + ".xml")
    with open(rp, "w") as fh:
        fh.write(xml)
    return {"model": model, "carla_version": "0.9.16", "run_id": run_id,
            "seed": seed, "repeat": rep, "variable": variable,
            "target_value": "%.3f" % value, "v_target": "%.3f" % v,
            "delta_t_target": "%+.3f" % dt, "vp": "%.2f" % vp,
            "tp": "%.3f" % tp, "route_xml": rp, "out_dir": out}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", required=True, choices=["lead", "vad"])
    ap.add_argument("--mode", required=True, choices=["b0", "b1", "b2"])
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    m = args.model
    routes = os.path.join(ROOT, m, "routes")
    runs = os.path.join(ROOT, m, "runs")
    os.makedirs(routes, exist_ok=True)
    os.makedirs(runs, exist_ok=True)
    rows = []

    if args.mode == "b0":
        for v in (6.0, 7.0, 7.5, 8.0):
            tag = "v2b0_v%s" % G.tag_num(v)
            for rep in (5, 6, 7):            # fixed seed 0, three fresh
                rows.append(row(m, "%s_s0_r%d" % (tag, rep), 0, rep,
                                "vref", v, v, -1.0, VP, TP, routes, runs))
            for seed in (5, 6):              # two fresh seeds
                rows.append(row(m, "%s_s%d_r%d" % (tag, seed, seed), seed,
                                seed, "vref", v, v, -1.0, VP, TP,
                                routes, runs))
    elif args.mode == "b1":
        # existing V2-A points (5 reps already): top up to 10
        for v in (4.5, 5.0, 5.5, 8.5):
            tag = "v2b1_v%s" % G.tag_num(v)
            for seed in range(5, 10):
                rows.append(row(m, "%s_s%d" % (tag, seed), seed, seed,
                                "vref", v, v, -1.0, VP, TP, routes, runs))
        # key points: top up to 20 (seeds 5..19)
        for v in (6.0, 6.5, 7.0, 7.5, 8.0):
            tag = "v2b1_v%s" % G.tag_num(v)
            for seed in range(5, 20):
                rows.append(row(m, "%s_s%d" % (tag, seed), seed, seed,
                                "vref", v, v, -1.0, VP, TP, routes, runs))
        # new 0.25 points: 10 each (seeds 0..9)
        for v in (4.75, 5.25, 5.75, 6.25, 6.75, 7.25, 7.75, 8.25):
            tag = "v2b1_v%s" % G.tag_num(v)
            for seed in range(0, 10):
                rows.append(row(m, "%s_s%d" % (tag, seed), seed, seed,
                                "vref", v, v, -1.0, VP, TP, routes, runs))
    else:
        # existing E1 points +0.5..+1.5 (5 reps): top up to 10
        for dt in (0.5, 0.75, 1.0, 1.25, 1.5):
            tag = "v2b2_dt%s" % G.tag_num(dt)
            for seed in range(5, 10):
                rows.append(row(m, "%s_s%d" % (tag, seed), seed, seed,
                                "dt", dt, 7.5, dt, VP, TP, routes, runs))
        # new 0.125 points: 10 each
        for dt in (0.625, 0.875, 1.125, 1.375):
            tag = "v2b2_dt%s" % G.tag_num(dt)
            for seed in range(0, 10):
                rows.append(row(m, "%s_s%d" % (tag, seed), seed, seed,
                                "dt", dt, 7.5, dt, VP, TP, routes, runs))

    with open(args.out, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print("wrote %s (%d rows)" % (args.out, len(rows)))


if __name__ == "__main__":
    main()
