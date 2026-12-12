#!/usr/bin/env python3
"""Experiment 1: behaviour transition maps (P1) and collision maps.

Uses revision_runs (state sequences) and all_v3d_cells.  No interpolation:
each bin/cell is an empirical aggregate; empty bins are blank.
"""
import csv
import json
import math
import os
import statistics as st

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

BASE = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
OUT = BASE + "/ghost_pedestrian_v3d/results"
FIG = OUT + "/figures"
VS = np.arange(5.5, 8.001, 0.25)
DTS = np.arange(-1.0, 1.5001, 0.25)
MODELS = ("lead", "vad")
NAME = {"lead": "LEAD", "vad": "VAD-Base"}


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


def med(xs):
    xs = [x for x in xs if x is not None]
    return round(float(st.median(xs)), 3) if xs else None


def main():
    rev = [r for r in csv.DictReader(open(os.path.join(OUT, "revision_runs.csv")))
           if r["valid"] == "1" and abs(f(r["vp"], 0) - 1.5) < 1e-9]
    # bins 0.25 x 0.25
    bins = {}
    for r in rev:
        v = round(f(r["v"]) * 4) / 4.0
        dt = round(f(r["dt"]) * 4) / 4.0
        bins.setdefault((r["model"], round(v, 2), round(dt, 2)),
                        []).append(r)
    rows = []
    for (m, v, dt), rs in sorted(bins.items()):
        n = len(rs)
        k = sum(1 for r in rs if r["outcome"] == "pedestrian_collision")
        ngo = sum(1 for r in rs if r["behavior_class"] == "go")
        nsr = sum(1 for r in rs if r["behavior_class"] == "stop_restart")
        nse = sum(1 for r in rs if r["behavior_class"] == "stop_end")
        nsus = sum(1 for r in rs
                   if f(r.get("max_brake_frac_0p5"), 0) >= 0.6)
        rows.append({
            "model": m, "v": v, "dt": dt, "n": n, "k": k,
            "rate": k / float(n), "go": ngo / float(n),
            "stop_restart": nsr / float(n), "stop_end": nse / float(n),
            "sustained_brake": nsus / float(n),
            "first_brake": med([f(r.get("first_brake_s")) for r in rs]),
            "first_decel": med([f(r.get("first_decel_s")) for r in rs]),
            "restart_margin": med([f(r.get("restart_margin_s")) for r in rs]),
            "stop_front": med([f(r.get("stop_front_to_line_m")) for r in rs]),
            "frac_decel": med([f(r.get("frac_decel")) for r in rs]),
        })
    with open(os.path.join(OUT, "exp1_bins.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader(); w.writerows(rows)

    def grid(m, key):
        a = np.full((len(DTS), len(VS)), np.nan)
        for r in rows:
            if r["model"] != m:
                continue
            i = int(round((r["dt"] - DTS[0]) / 0.25))
            j = int(round((r["v"] - VS[0]) / 0.25))
            if 0 <= i < len(DTS) and 0 <= j < len(VS):
                a[i, j] = r[key]
        return a

    metrics = (("rate", "collision rate", "RdYlGn_r", (0, 1)),
               ("go", "P(go) = no full stop", "viridis", (0, 1)),
               ("stop_restart", "P(stop + restart)", "Blues", (0, 1)),
               ("sustained_brake", "P(sustained brake ≥60% / 0.5 s)",
                "magma", (0, 1)))
    fig, axes = plt.subplots(2, 4, figsize=(16, 8), constrained_layout=True)
    for i, m in enumerate(MODELS):
        for j, (key, title, cmap, lim) in enumerate(metrics):
            ax = axes[i][j]
            rr = [r for r in rows if r["model"] == m]
            sc = ax.scatter([r["v"] for r in rr], [r["dt"] for r in rr],
                            c=[r[key] for r in rr], cmap=cmap,
                            vmin=lim[0], vmax=lim[1],
                            s=[18 + 3.0 * r["n"] for r in rr],
                            edgecolors="black", linewidths=.3)
            for r in rr:
                ax.text(r["v"], r["dt"], "%d" % r["n"], ha="center",
                        va="center", fontsize=5.0, color="black")
            ax.set_xlim(5.35, 8.15)
            ax.set_ylim(-1.15, 1.65)
            ax.set_title("%s — %s" % (NAME[m], title), fontsize=8.5)
            ax.set_xlabel("v_e (m/s)")
            ax.set_ylabel("Δt (s)")
            ax.grid(alpha=.2)
            fig.colorbar(sc, ax=ax, fraction=.04, pad=.02)
    fig.savefig(FIG + "/v3d_exp1_maps.png", dpi=165)
    fig.savefig(FIG + "/v3d_exp1_maps.png", dpi=165)
    plt.close(fig)

    # region lines
    def line(m, sel, xkey, title, fname):
        rr = [r for r in rows if r["model"] == m and sel(r)]
        rr.sort(key=lambda r: r[xkey])
        if not rr:
            return
        xs = [r[xkey] for r in rr]
        fig, ax = plt.subplots(figsize=(7.8, 4.2))
        ax.bar(xs, [r["rate"] for r in rr], width=0.08 if xkey == "dt"
               else 0.16, color="#d62728", alpha=.55, label="collision rate")
        ax.plot(xs, [r["go"] for r in rr], "-o", ms=3, color="#1f77b4",
                label="P(go)")
        ax.plot(xs, [r["stop_restart"] for r in rr], "-s", ms=3,
                color="#2ca02c", label="P(stop+restart)")
        ax.plot(xs, [r["sustained_brake"] for r in rr], "-^", ms=3,
                color="#9467bd", label="P(sustained brake)")
        ax.set_ylim(-.03, 1.03)
        ax.set_xlabel("Δt (s)" if xkey == "dt" else "v_e (m/s)")
        ax.set_ylabel("fraction / rate")
        ax.grid(alpha=.2); ax.legend(fontsize=7, ncol=2)
        ax.set_title(title, fontsize=9)
        fig.tight_layout()
        fig.savefig(FIG + "/" + fname, dpi=170)
        plt.close(fig)

    line("lead", lambda r: abs(r["v"] - 7.0) < 1e-9, "dt",
         "Region A — LEAD v_e=7.0: collision and behaviour along Δt",
         "v3d_exp1_regionA.png")
    line("vad", lambda r: abs(r["v"] - 7.5) < 1e-9 and r["dt"] >= 0.5, "dt",
         "Region B — VAD v_e=7.5: late-band collision and behaviour",
         "v3d_exp1_regionB.png")
    line("lead", lambda r: abs(r["dt"] + 1.0) < 1e-9, "v",
         "Region C — LEAD Δt=−1: collision and behaviour along v_e",
         "v3d_exp1_regionC_lead.png")
    line("vad", lambda r: abs(r["dt"] + 1.0) < 1e-9, "v",
         "Region C — VAD Δt=−1: collision and behaviour along v_e",
         "v3d_exp1_regionC_vad.png")
    print("exp1 bins", len(rows))


if __name__ == "__main__":
    main()
