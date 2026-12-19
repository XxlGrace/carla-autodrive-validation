#!/usr/bin/env python3
"""V6-A validation manifest: 8 configs x 5 repeat runs = 40."""
import csv
import os
import sys

sys.path.insert(0, "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/"
                   "ghost_pedestrian_v4ab/scripts")
import gen_v4 as G

ROOT = "/home/lab2439/Work/XXL/v6a_runs"
OUT = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/" \
      "ghost_pedestrian_v6/configs"
CONFIGS = [
    ("lead", 6.0, 1.5, -1.0),
    ("lead", 7.0, 1.5, -0.5),
    ("lead", 7.5, 1.5, -1.0),
    ("lead", 7.375, 1.5, -1.0),
    ("vad", 7.5, 1.5, 0.5),
    ("vad", 7.5, 1.5, 1.0),
    ("vad", 7.5, 1.5, 1.25),
    ("vad", 7.5, 1.5, 1.5),
]
REPS = 5
SEED0 = 5000
TP = {1.5: 1.850}


def main():
    rows = []
    seq = 0
    for model, v, vp, dt in CONFIGS:
        for k in range(REPS):
            seed = SEED0 + seq
            seq += 1
            rid = "v6a_%s_vp%s_v%s_dt%s_s%d_r%d" % (
                model, G.tag(vp, 2), G.tag(v, 3), G.tag(dt, 3), seed, k)
            out = os.path.join(ROOT + "/runs", model, rid)
            rp = os.path.join(ROOT + "/routes", model, rid + ".xml")
            os.makedirs(os.path.dirname(out), exist_ok=True)
            os.makedirs(os.path.dirname(rp), exist_ok=True)
            xml = G.build_xml("GP6A_%s_%s" % (model, rid), out, vp, dt, v,
                              TP[round(vp, 2)], seed, 3.0)
            open(rp, "w").write(xml)
            keycfg = ("v1.2_scheme_d_b130736|%s|v=%.3f|dt=%+.3f|vp=%.2f|"
                      "T=3.000" % (model, v, dt, vp))
            rows.append({
                "model": model, "carla_version": "0.9.16", "run_id": rid,
                "seed": seed, "repeat": k, "variable": "vref",
                "target_value": "%.3f" % v, "v_target": "%.3f" % v,
                "delta_t_target": "%+.3f" % dt, "vp": "%.2f" % vp,
                "tp": "%.3f" % TP[round(vp, 2)], "route_xml": rp,
                "out_dir": out, "t_approach": "3.0", "config_key": keycfg})
    os.makedirs(OUT, exist_ok=True)
    with open(os.path.join(OUT, "v6a.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print("v6a rows", len(rows))
    models = {}
    for r in rows:
        models[r["model"]] = models.get(r["model"], 0) + 1
    print(models, "seeds", rows[0]["seed"], "-", rows[-1]["seed"])


if __name__ == "__main__":
    main()
