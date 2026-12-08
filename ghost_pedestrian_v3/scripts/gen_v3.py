#!/usr/bin/env python3
"""V3 (2-D) manifests: v_e x dt grid, 5 reps, reuse of exact V2-C configs.

phase 0: the 4 V3-0 configs, seed 30, both models (8 runs)
phase 1: all 25 new configs, seeds 30-32, both models (150 runs)
phase 2: all 25 new configs, seeds 33-34, both models (100 runs)
Existing V2-C cells (11 per model) are never regenerated.
"""
import argparse
import csv
import os
import sys

sys.path.insert(0, "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/"
                   "ghost_pedestrian_v1_2/scripts")
import gen_v12_routes as G

ROOT = "/home/lab2439/Work/XXL/v3_runs"
MERGED = ("/home/lab2439/Work/XXL/repo/carla-autodrive-validation/"
          "ghost_pedestrian_v2/results/v2c/merged_runs.csv")
T_APPROACH = 3.0
VP = 1.5
TP = 1.85
VS = (5.5, 6.0, 6.5, 7.0, 7.5, 8.0)
DTS = (-1.0, -0.5, 0.0, 0.5, 1.0, 1.5)
V30 = ((5.5, 0.0), (6.0, 1.0), (7.0, -0.5), (8.0, 1.5))


def existing():
    have = set()
    if not os.path.exists(MERGED):
        return have
    for r in csv.DictReader(open(MERGED)):
        if r.get("valid") != "1":
            continue
        try:
            v = round(float(r["v_target"]), 2)
            dt = round(float(r["delta_t_target"]), 2)
            vp = round(float(r["vp"]), 2)
        except Exception:
            continue
        if vp == 1.5:
            have.add((r["model"], v, dt))
    return have


def row_for(model, v, dt, seed, routes, runs):
    tag = "v%s_dt%s" % (G.tag_num(v), G.tag_num(dt))
    rid = "v3_%s_s%d" % (tag, seed)
    out = os.path.join(runs, model, rid)
    os.makedirs(os.path.join(runs, model), exist_ok=True)
    os.makedirs(os.path.join(routes, model), exist_ok=True)
    xml = G.build_xml("GP12_%s_%s" % (model, rid), out, VP, dt, v, TP,
                      seed, T_APPROACH)
    rp = os.path.join(routes, model, rid + ".xml")
    with open(rp, "w") as fh:
        fh.write(xml)
    key = ("v1.2_scheme_d_b130736|%s|v=%.3f|dt=%+.3f|vp=%.3f|T=%.3f"
           % (model, v, dt, VP, T_APPROACH))
    return {"model": model, "carla_version": "0.9.16", "run_id": rid,
            "seed": seed, "repeat": seed, "variable": "vref",
            "target_value": "%.3f" % v, "v_target": "%.3f" % v,
            "delta_t_target": "%+.3f" % dt, "vp": "%.2f" % VP,
            "tp": "%.3f" % TP, "route_xml": rp, "out_dir": out,
            "t_approach": "3.0", "config_key": key}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--phase", type=int, required=True, choices=[0, 1, 2])
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    routes = ROOT + "/routes"
    runs = ROOT + "/runs"
    have = existing()
    rows = []
    if args.phase == 0:
        pairs = V30
        seeds = (30,)
    elif args.phase == 1:
        pairs = [(v, dt) for v in VS for dt in DTS]
        seeds = (30, 31, 32)
    else:
        pairs = [(v, dt) for v in VS for dt in DTS]
        seeds = (33, 34)
    for m in ("lead", "vad"):
        for v, dt in pairs:
            if (m, round(v, 2), round(dt, 2)) in have:
                continue
            for seed in seeds:
                rows.append(row_for(m, v, dt, seed, routes, runs))
    with open(args.out, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print("phase %d: %d rows -> %s" % (args.phase, len(rows), args.out))


if __name__ == "__main__":
    main()
