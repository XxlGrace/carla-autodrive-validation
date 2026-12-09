#!/usr/bin/env python3
"""D1-D3 aggregate statistics for the V3-C report."""
import csv
import json
import math
import os
import statistics as st

BASE = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
OUT = BASE + "/ghost_pedestrian_v3c/results"
VS = (5.5, 6.0, 6.5, 7.0, 7.5, 8.0)
DTS = (-1.0, -0.5, 0.0, 0.5, 1.0, 1.5)
MODELS = ("lead", "vad")


def f(x, d=None):
    try:
        return float(x)
    except Exception:
        return d


def med(xs):
    xs = [x for x in xs if x is not None]
    return round(float(st.median(xs)), 3) if xs else None


def q(xs, p):
    xs = sorted(x for x in xs if x is not None)
    if not xs:
        return None
    k = (len(xs) - 1) * p
    lo, hi = int(math.floor(k)), int(math.ceil(k))
    return round(xs[lo] + (xs[hi] - xs[lo]) * (k - lo), 3)


def main():
    F = [r for r in csv.DictReader(open(os.path.join(OUT,
                                                     "behaviour_features.csv")))
         if r["valid"] == "1" and abs(f(r["vp"], 0) - 1.5) < 1e-9]
    T = {(r["run_id"], r["config_key"]): r
         for r in csv.DictReader(open(os.path.join(OUT, "event_timing.csv")))}
    R0 = {(r["run_id"], r["config_key"]): r
          for r in csv.DictReader(open(os.path.join(
              OUT, "all_compatible_runs.csv")))}
    for r in F:
        t = T.get((r["run_id"], r["config_key"]), {})
        r0 = R0.get((r["run_id"], r["config_key"]), {})
        for k in ("T_overlap_s", "G_s", "overlap_censored", "relation"):
            r[k] = t.get(k, "")
        r["rear_clearance_m"] = r0.get("rear_clearance_m", "")
    out = {"n_runs": len(F), "models": {}, "dose_bins": {},
           "window_bins": {}, "timing": {}, "narrow_cells": {},
           "vp_scan": []}

    for m in MODELS:
        out["models"][m] = {}
        for lab, sel in (("collision", lambda r: r["outcome"] ==
                         "pedestrian_collision"),
                         ("safe", lambda r: r["outcome"] == "safe_pass")):
            R = [r for r in F if r["model"] == m and sel(r)]
            n = len(R)
            out["models"][m][lab] = {
                "n": n,
                "v_zone": med([f(r["v_at_zone_entry"]) for r in R]),
                "dose_zone": med([f(r["brake_integral_to_zone"])
                                  for r in R]),
                "brake_onset": med([f(r["brake_onset_s"]) for r in R]),
                "stop_frac": round(sum(1 for r in R if r["stop_s"]) /
                                   float(n), 3) if n else None,
                "stop_margin": med([f(r["stop_front_to_line_m"])
                                    for r in R]),
                "rear_clear": med([f(r["rear_clearance_m"]) for r in R]),
                "window": med([f(r["reaction_window_s"]) for r in R]),
            }
        for lo, hi in ((0, .5), (.5, 1), (1, 2), (2, 10)):
            for cat, sel in (("all", lambda r: True),
                             ("collision", lambda r: r["outcome"] ==
                              "pedestrian_collision")):
                R = [r for r in F if r["model"] == m and sel(r)
                     and f(r["brake_integral_to_zone"]) is not None
                     and lo <= f(r["brake_integral_to_zone"]) < hi]
                key = "%s-%s" % (lo, hi)
                out["dose_bins"].setdefault(key, {})[m + "_" + cat] = {
                    "n": len(R),
                    "k": sum(1 for r in R if r["outcome"] ==
                             "pedestrian_collision")}
        for lo, hi in ((-6, -1), (-1, -.5), (-.5, 0), (0, .5), (.5, 1),
                       (1, 1.5), (1.5, 2.5), (2.5, 5), (5, 13)):
            R = [r for r in F if r["model"] == m
                 and f(r["reaction_window_s"]) is not None
                 and lo <= f(r["reaction_window_s"]) < hi]
            out["window_bins"].setdefault("%s-%s" % (lo, hi), {})[m] = {
                "n": len(R),
                "k": sum(1 for r in R if r["outcome"] ==
                         "pedestrian_collision")}

    for lab, sel in (("collision", lambda r: r["outcome"] ==
                     "pedestrian_collision"),
                     ("safe", lambda r: r["outcome"] == "safe_pass")):
        R = [r for r in F if sel(r)]
        out["timing"][lab] = {
            "n": len(R),
            "overlap_pos": sum(1 for r in R if f(r["T_overlap_s"], 0) > 0),
            "overlap_med_pos": med([f(r["T_overlap_s"]) for r in R
                                    if f(r["T_overlap_s"], 0) > 0]),
            "censored": sum(1 for r in R
                            if str(r["overlap_censored"]) == "1"),
            "gap_n": sum(1 for r in R if f(r["G_s"]) is not None),
            "gap_med": med([f(r["G_s"]) for r in R]),
            "relation": {k: sum(1 for r in R if r["relation"] == k)
                         for k in ("overlap", "disjoint", "ego_only",
                                   "ped_only", "none")},
            "box_min": q([f(r["min_box_clearance_m"]) for r in R], 0.01),
            "box_med": med([f(r["min_box_clearance_m"]) for r in R]),
        }

    for v, dt in ((7.375, -1.0), (7.5, -1.0), (7.625, -1.0)):
        R = [r for r in F if r["model"] == "lead"
             and abs(f(r["v"]) - v) < 1e-9
             and abs(f(r["dt"]) - dt) < 1e-9]
        out["narrow_cells"]["%.3f_%+.3f" % (v, dt)] = {
            "n": len(R),
            "k": sum(1 for r in R if r["outcome"] == "pedestrian_collision"),
            "window": med([f(r["reaction_window_s"]) for r in R]),
            "stop_frac": round(sum(1 for r in R if r["stop_s"]) /
                               float(len(R)), 3) if R else None,
            "dose": med([f(r["brake_integral_to_zone"]) for r in R]),
        }

    C = list(csv.DictReader(open(os.path.join(OUT, "all_2d_cells.csv"))))
    for r in C:
        if (r["space"] == "vp_dt"
                and abs(f(r["v"]) - 7.5) < 1e-9
                and abs(f(r["dt"])) < 1e-9):
            out["vp_scan"].append({
                "model": r["model"], "vp": r["vp"],
                "n": r["n_valid"], "k": r["k_ped"]})
    out["vp_scan"].sort(key=lambda x: (x["model"], float(x["vp"])))

    # base-grid Jaccard: P0 baseline vs all (C1 adds base-column runs)
    Rall = list(csv.DictReader(open(os.path.join(
        OUT, "all_compatible_runs.csv"))))
    def wils(k, n, z=1.96):
        if n <= 0:
            return float("nan"), float("nan")
        p = k / float(n)
        dd = 1 + z * z / n
        c = (p + z * z / (2 * n)) / dd
        h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / dd
        return max(0.0, c - h), min(1.0, c + h)

    def jac(rows):
        out2 = {}
        for lvl in ("observed", "high20", "high50", "high80"):
            ss = {}
            for m in MODELS:
                s2 = set()
                for v in VS:
                    for dt in DTS:
                        rr = [r for r in rows if r["model"] == m
                              and r["valid"] == "1"
                              and abs(f(r["vp"], 0) - 1.5) < 1e-9
                              and abs(f(r["v_target"]) - v) < 1e-9
                              and abs(f(r["delta_t_target"]) - dt) < 1e-9]
                        if not rr:
                            continue
                        n = len(rr)
                        k = sum(1 for r in rr
                                if r["collision_any"] == "1")
                        kp = sum(1 for r in rr
                                 if r["collision_pedestrian"] == "1")
                        lo, hi = wils(kp, n)
                        if lvl == "observed" and k > 0:
                            s2.add((v, dt))
                        elif lvl != "observed":
                            tau = float(lvl[4:]) / 100.0
                            if lo >= tau:
                                s2.add((v, dt))
                ss[m] = s2
            inter, union = ss["lead"] & ss["vad"], ss["lead"] | ss["vad"]
            out2[lvl] = {"lead": len(ss["lead"]), "vad": len(ss["vad"]),
                         "inter": len(inter), "union": len(union),
                         "J": (None if not union else
                               round(len(inter) / float(len(union)), 4))}
        return out2

    out["jaccard_p0"] = jac([r for r in Rall
                             if r["source"] in ("v2c", "v3a", "v3b")])
    out["jaccard_all"] = jac(Rall)

    with open(os.path.join(OUT, "v3c_d_stats.json"), "w") as fh:
        json.dump(out, fh, indent=2)
    with open(os.path.join(OUT, "v3c_d_stats.txt"), "w") as fh:
        fh.write(json.dumps(out, indent=2) + "\n")
    print(json.dumps(out, indent=2)[:3000])


if __name__ == "__main__":
    main()
