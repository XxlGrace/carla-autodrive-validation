#!/usr/bin/env python3
"""V3-B optional densification: the -0.75 s connection candidates and the
+0.75 s VAD late-phase cells, 5 reps each, both models (60 runs)."""
import argparse
import csv
import os
import sys

sys.path.insert(0, "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/"
                   "ghost_pedestrian_v1_2/scripts")
import gen_v12_routes as G

ROOT = "/home/lab2439/Work/XXL/v3_runs"
T = 3.0
VP = 1.5
TP = 1.85
CELLS = ((-0.75, (6.5, 7.0, 7.25)), (0.75, (6.0, 7.0, 8.0)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    rows = []
    for dt, vs in CELLS:
        for v in vs:
            for m in ("lead", "vad"):
                for seed in range(40, 45):
                    rid = "v3b_%s_v%s_dt%s_s%d" % (
                        m, G.tag_num(v), G.tag_num(dt), seed)
                    out = os.path.join(ROOT, "runs", m, rid)
                    os.makedirs(os.path.dirname(out), exist_ok=True)
                    rp = os.path.join(ROOT, "routes", m, rid + ".xml")
                    os.makedirs(os.path.dirname(rp), exist_ok=True)
                    xml = G.build_xml("GP12_%s_%s" % (m, rid), out, VP, dt,
                                      v, TP, seed, T)
                    open(rp, "w").write(xml)
                    key = ("v1.2_scheme_d_b130736|%s|v=%.3f|dt=%+.3f|"
                           "vp=%.3f|T=%.3f" % (m, v, dt, VP, T))
                    rows.append({
                        "model": m, "carla_version": "0.9.16",
                        "run_id": rid, "seed": seed, "repeat": seed,
                        "variable": "vref", "target_value": "%.3f" % v,
                        "v_target": "%.3f" % v,
                        "delta_t_target": "%+.3f" % dt, "vp": "%.2f" % VP,
                        "tp": "%.3f" % TP, "route_xml": rp,
                        "out_dir": out, "t_approach": "3.0",
                        "config_key": key})
    with open(a.out, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print("wrote %s (%d rows)" % (a.out, len(rows)))


if __name__ == "__main__":
    main()
