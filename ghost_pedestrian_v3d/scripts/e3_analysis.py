#!/usr/bin/env python3
"""Experiment 3 analysis: E3-A/B/C/D tables, local maps, confirmation."""
import csv
import json
import math
import os
import statistics as st

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

B = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/ghost_pedestrian_v3d"
R = B + "/results"
FIG = R + "/figures"


def f(x, d=None):
    try:
        return float(x)
    except Exception:
        return d


def wilson(k, n, z=1.96):
    if n <= 0:
        return float("nan"), float("nan")
    p = k / float(n)
    dd = 1 + z * z / n
    c = (p + z * z / (2 * n)) / dd
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / dd
    return max(0.0, c - h), min(1.0, c + h)


def md(headers, rows):
    s = ["| " + " | ".join(headers) + " |",
         "|" + "|".join("---" for _ in headers) + "|"]
    for r in rows:
        s.append("| " + " | ".join(str(x) for x in r) + " |")
    return "\n".join(s)


def cls(lo, hi, tau=0.2):
    if math.isnan(lo):
        return "undefined"
    if lo >= tau:
        return "high"
    if hi < tau:
        return "low"
    return "uncertain"


def main():
    cells = list(csv.DictReader(open(R + "/all_v3d_cells.csv")))
    runs = list(csv.DictReader(open(R + "/all_v3d_runs.csv")))
    rev = list(csv.DictReader(open(R + "/revision_runs.csv")))
    C = {}
    for r in cells:
        if abs(f(r["vp"]) - 1.5) > 1e-9:
            continue
        C[(r["model"], round(f(r["v"]), 4), round(f(r["dt"]), 3))] = r
    L = ["# E3 tables\n"]

    def cell_rows(m, vs, dts):
        rows = []
        for v in vs:
            for dt in dts:
                r = C.get((m, round(v, 4), round(dt, 3)))
                if not r:
                    rows.append([v, dt, 0, 0, "–", "–", "–"])
                    continue
                rows.append([v, dt, r["n_valid"], r["k_ped"],
                             "%.3f" % f(r["rate_ped"]) if r["n_valid"] != "0"
                             else "–",
                             "[%s,%s]" % (r["lo_ped"][:5], r["hi_ped"][:5])
                             if r["n_valid"] != "0" else "–",
                             r["class20"]])
        return rows

    # E3-A
    L.append("## E3-A local cells\n")
    L.append(md(["v_e", "dt", "n", "k", "rate", "Wilson", "class20"],
                cell_rows("lead", (6.5, 6.75, 7.0, 7.25, 7.5),
                          (-0.875, -0.75, -0.625, -0.5, -0.375, -0.25,
                           -0.125))))
    L.append("")
    # E3-B
    L.append("## E3-B local cells\n")
    L.append(md(["v_e", "dt", "n", "k", "rate", "Wilson", "class20"],
                cell_rows("lead", (7.5, 7.5625, 7.625, 7.6875),
                          (-1.0, -0.875, -0.75))))
    L.append("")
    # E3-C
    L.append("## E3-C independent confirmation\n")
    rows = []
    for m, v, dt in (("lead", 8.0, 0.0), ("lead", 8.0, 0.5),
                     ("vad", 6.5, 0.5)):
        r = C.get((m, round(v, 4), round(dt, 3)))
        if not r:
            continue
        allr = [x for x in runs if x["model"] == m
                and abs(f(x["v_target"]) - v) < 1e-9
                and abs(f(x["delta_t_target"]) - dt) < 1e-9
                and x["valid"] == "1"]
        e3 = [x for x in allr if x["run_id"].startswith("e3c")]
        hist = [x for x in allr if not x["run_id"].startswith("e3c")]
        ke = sum(1 for x in e3 if x["collision_pedestrian"] == "1")
        kh = sum(1 for x in hist if x["collision_pedestrian"] == "1")
        lo, hi = wilson(ke, len(e3))
        rows.append([m.upper(), v, dt, "%s/%s" % (kh, len(hist)),
                     "%s/%s" % (ke, len(e3)),
                     "%s/%s" % (r["k_ped"], r["n_valid"]),
                     "[%s,%s]" % (r["lo_ped"][:5], r["hi_ped"][:5]),
                     r["class20"]])
    L.append(md(["model", "v_e", "dt", "historical k/n", "E3 k/n",
                 "combined k/n", "Wilson", "class20"], rows))
    L.append("")
    # E3-D
    L.append("## E3-D local cells (VAD)\n")
    L.append(md(["v_e", "dt", "n", "k", "rate", "Wilson", "class20"],
                cell_rows("vad", (7.5, 7.625, 7.75, 7.875, 8.0),
                          (1.0, 1.25, 1.5))))
    L.append("")

    # figures: local scatter maps
    def local_map(m, vs, dts, title, fname):
        fig, ax = plt.subplots(figsize=(6.6, 4.8))
        for v in vs:
            for dt in dts:
                r = C.get((m, round(v, 4), round(dt, 3)))
                if not r or r["n_valid"] == "0":
                    continue
                rate = f(r["rate_ped"])
                ax.scatter([v], [dt], s=40 + 12 * int(r["n_valid"]),
                           c=[rate], cmap="RdYlGn_r", vmin=0, vmax=1,
                           edgecolors="black", linewidths=.4)
                ax.text(v, dt, "%s/%s" % (r["k_ped"], r["n_valid"]),
                        ha="center", va="center", fontsize=6.5)
        ax.set_xlim(min(vs) - .13, max(vs) + .13)
        ax.set_ylim(min(dts) - .13, max(dts) + .13)
        ax.set_xlabel("v_e (m/s)")
        ax.set_ylabel("Δt (s)")
        ax.set_title(title, fontsize=9)
        ax.grid(alpha=.2)
        fig.tight_layout()
        fig.savefig(FIG + "/" + fname, dpi=170)
        plt.close(fig)

    local_map("lead", (6.5, 6.75, 7.0, 7.25, 7.5),
              (-0.875, -0.75, -0.625, -0.5, -0.375, -0.25, -0.125),
              "E3-A: LEAD ridge neighbourhood", "v3d_e3a.png")
    local_map("lead", (7.5, 7.5625, 7.625, 7.6875),
              (-1.0, -0.875, -0.75), "E3-B: LEAD narrow peak",
              "v3d_e3b.png")
    local_map("vad", (7.5, 7.625, 7.75, 7.875, 8.0),
              (1.0, 1.25, 1.5), "E3-D: VAD late band", "v3d_e3d.png")

    # E3-B handover speed distributions
    e3b = [x for x in runs if x["run_id"].startswith("e3b")
           and x["valid"] == "1" and f(x.get("v_at_handover")) is not None]
    groups = {}
    for x in e3b:
        groups.setdefault(round(f(x["v_target"]), 4), []).append(
            f(x["v_at_handover"]))
    rows = []
    for v in sorted(groups):
        xs = groups[v]
        rows.append([v, len(xs), round(float(np.mean(xs)), 4),
                     round(float(np.std(xs, ddof=1)), 4) if len(xs) > 1 else 0])
    L.append("## E3-B actual handover speeds\n")
    L.append(md(["v_target", "n", "mean", "sd"], rows))
    L.append("")
    if groups:
        fig, ax = plt.subplots(figsize=(6.2, 4.2))
        ax.boxplot([groups[v] for v in sorted(groups)],
                   labels=["%g" % v for v in sorted(groups)])
        ax.set_ylabel("actual handover speed (m/s)")
        ax.set_title("E3-B handover speed distributions", fontsize=9)
        ax.grid(alpha=.2)
        fig.tight_layout()
        fig.savefig(FIG + "/v3d_e3b_speeds.png", dpi=170)
        plt.close(fig)

    open(R + "/e3_tables.md", "w").write("\n".join(L) + "\n")
    json.dump({"cells": len(C)}, open(R + "/e3_summary.json", "w"), indent=2)
    print("wrote", R + "/e3_tables.md")


if __name__ == "__main__":
    main()
