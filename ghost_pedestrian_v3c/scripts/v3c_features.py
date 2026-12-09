#!/usr/bin/env python3
"""D1-D3 behaviour/timing analysis and D4 seed diagnostics."""
import argparse
import csv
import json
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

VS = (5.5, 6.0, 6.5, 7.0, 7.5, 8.0)
DTS = (-1.0, -0.5, 0.0, 0.5, 1.0, 1.5)
MODELS = ("lead", "vad")
NAME = {"lead": "LEAD", "vad": "VAD-Base"}
CATS = ("collision", "yield_stop", "direct", "timeout", "other")
CC = {"collision": "#d62728", "yield_stop": "#1f77b4",
      "direct": "#2ca02c", "timeout": "#7f7f7f", "other": "#c7c7c7"}


def f(x, d=None):
    try:
        return float(x)
    except Exception:
        return d


def med(xs):
    xs = [x for x in xs if x is not None]
    return float(np.median(xs)) if xs else float("nan")


def category(r):
    o = r.get("outcome")
    if o == "pedestrian_collision":
        return "collision"
    if o == "scenario_timeout":
        return "timeout"
    if o in ("safe_pass", "early_clear"):
        return "yield_stop" if r.get("stop_s") not in (None, "") else "direct"
    return "other"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--features", required=True)
    ap.add_argument("--timing", required=True)
    ap.add_argument("--figdir", required=True)
    ap.add_argument("--outdir", required=True)
    ap.add_argument("--d4", default="")
    ap.add_argument("--runs", default="")
    ap.add_argument("--tag", default="v3c")
    a = ap.parse_args()
    os.makedirs(a.figdir, exist_ok=True)
    F = [r for r in csv.DictReader(open(a.features))
         if r.get("valid") == "1" and abs(f(r.get("vp"), 0) - 1.5) < 1e-9]
    T = {(r["run_id"], r["config_key"]): r
         for r in csv.DictReader(open(a.timing))}
    RD = {}
    if a.runs and os.path.exists(a.runs):
        for r in csv.DictReader(open(a.runs)):
            RD[(r["run_id"], r["config_key"])] = r
    for r in F:
        rr = RD.get((r["run_id"], r["config_key"]), {})
        r["rear_clearance_m"] = rr.get("rear_clearance_m", "")
        r["min_distance_m"] = rr.get("min_distance_m", "")
        t = T.get((r["run_id"], r["config_key"]), {})
        r["T_overlap_s"] = t.get("T_overlap_s")
        r["G_s"] = t.get("G_s")
        r["overlap_censored"] = t.get("overlap_censored")
        r["relation"] = t.get("relation")
        r["cat"] = category(r)

    # cell aggregates
    keys = {}
    for r in F:
        k = (r["model"], round(f(r["v"]), 3), round(f(r["dt"]), 3))
        keys.setdefault(k, []).append(r)
    cells = []
    for (m, v, dt), rs in sorted(keys.items()):
        n = len(rs)
        rec = {"model": m, "v": "%.3f" % v, "dt": "%+.3f" % dt, "n": n}
        for c in CATS:
            rec[c] = sum(1 for r in rs if r["cat"] == c)
        for key in ("v_at_zone_entry", "brake_integral_to_zone",
                    "brake_frac_to_zone", "last_brake_front_to_line_m",
                    "min_abs_front_to_line_m", "v0", "v_at_front_cross",
                    "reaction_window_s"):
            rec["med_" + key] = med([f(r.get(key)) for r in rs])
        rec["frac_stop"] = round(sum(1 for r in rs
                                     if r.get("stop_s") not in
                                     (None, "")) / float(n), 3)
        ns = [r for r in rs if r.get("stop_s") in (None, "")]
        rec["n_nostop"] = len(ns)
        rec["k_nostop"] = sum(1 for r in ns
                              if r["cat"] == "collision")
        rec["hazard_nostop"] = (round(rec["k_nostop"] / float(len(ns)), 3)
                                if ns else None)
        rec["n_stop"] = n - len(ns)
        rec["k_stop"] = sum(1 for r in rs if r.get("stop_s") not in
                            (None, "") and r["cat"] == "collision")
        rec["med_T_overlap"] = med([f(r.get("T_overlap_s")) for r in rs])
        rec["n_overlap_obs"] = sum(1 for r in rs
                                   if r.get("overlap_censored") == "0"
                                   and r.get("T_overlap_s") not in
                                   (None, ""))
        rec["n_censored"] = sum(1 for r in rs
                                if r.get("overlap_censored") == "1")
        rec["med_G"] = med([f(r.get("G_s")) for r in rs])
        rec["med_stop_front_to_line_m"] = med(
            [f(r.get("stop_front_to_line_m")) for r in rs
             if r.get("stop_s") not in (None, "")])
        rec["med_stop_duration_s"] = med(
            [f(r.get("stop_duration_s")) for r in rs
             if r.get("stop_s") not in (None, "")])
        rec["frac_restart"] = (round(sum(
            1 for r in rs if r.get("stop_s") not in (None, "")
            and r.get("restart_s") not in (None, ""))
            / float(max(1, sum(1 for r in rs if r.get("stop_s")
                               not in (None, "")))), 3))
        rec["med_ego_clear_s"] = med([f(r.get("ego_clear_s")) for r in rs])
        rec["med_rear_clearance_m"] = med(
            [f(r.get("rear_clearance_m")) for r in rs])
        rec["frac_ped_censored"] = round(sum(
            1 for r in rs if str(r.get("ped_clear_observed")) == "0")
            / float(n), 3)
        cells.append(rec)
    with open(os.path.join(a.outdir, a.tag + "_behaviour_cells.csv"), "w",
              newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(cells[0].keys()))
        w.writeheader(); w.writerows(cells)

    def get(m, v, dt):
        for r in cells:
            if (r["model"] == m and abs(f(r["v"]) - v) < 1e-6
                    and abs(f(r["dt"]) - dt) < 1e-6):
                return r
        return None

    def grid(key):
        a_ = np.full((len(DTS), len(VS)), np.nan)
        for i, dt in enumerate(DTS):
            for j, v in enumerate(VS):
                r = get(m, v, dt)
                if r and r["n"]:
                    a_[i, j] = f(r[key])
        return a_

    # fig11 behaviour maps
    metrics = (("med_v_at_zone_entry", "median speed at zone entry (m/s)",
                "viridis", None),
               ("med_brake_integral_to_zone", "median brake dose to zone (s)",
                "magma", None),
               ("frac_stop", "fraction of runs that stop", "Blues", (0, 1)),
               ("med_stop_front_to_line_m",
                "median stop margin (m before line)", "cividis", None))
    fig, axes = plt.subplots(2, 4, figsize=(16.5, 7))
    for i, m in enumerate(MODELS):
        for k, (key, title, cmap, lim) in enumerate(metrics):
            ax = axes[i][k]
            arr = grid(key)
            im = ax.imshow(arr, cmap=cmap, interpolation="nearest",
                           aspect="auto",
                           vmin=None if lim is None else lim[0],
                           vmax=None if lim is None else lim[1])
            for y, dt in enumerate(DTS):
                for x, v in enumerate(VS):
                    r = get(m, v, dt)
                    if r and r["n"]:
                        val = f(r[key])
                        txt = ("%.2f" % val) if not math.isnan(val) else "–"
                        ax.text(x, y, txt, ha="center", va="center",
                                fontsize=6,
                                color="white" if key in
                                ("med_v_at_zone_entry", "med_brake_integral_to_zone")
                                and not math.isnan(val) else "black")
            ax.set_xlim(-.5, len(VS) - .5)
            ax.set_ylim(len(DTS) - .5, -.5)
            ax.set_xticks(range(len(VS)))
            ax.set_xticklabels(["%g" % v for v in VS], fontsize=7)
            ax.set_yticks(range(len(DTS)))
            ax.set_yticklabels(["%+g" % d for d in DTS], fontsize=7)
            ax.set_title("%s — %s" % (NAME[m], title), fontsize=8.5)
            ax.set_xlabel("v_e (m/s)")
            ax.set_ylabel("Δt (s)")
            fig.colorbar(im, ax=ax, fraction=.04, pad=.02)
    fig.tight_layout()
    fig.savefig(os.path.join(a.figdir, a.tag + "_fig11_behaviour.png"),
                dpi=170)
    plt.close(fig)

    # fig17 cell rate vs reaction window (mechanism collapse)
    fig, axes = plt.subplots(1, 2, figsize=(12.5, 4.6))
    ax = axes[0]
    for m, mk, col in (("lead", "o", "#1f77b4"), ("vad", "^", "#d62728")):
        rr = [r for r in cells if r["model"] == m and int(r["n"]) >= 5
              and r.get("med_reaction_window_s") not in (None, "")]
        xs = [f(r["med_reaction_window_s"]) for r in rr]
        ys = [r["collision"] / float(r["n"]) for r in rr]
        ss = [10 + 3.0 * int(r["n"]) for r in rr]
        ax.scatter(xs, ys, s=ss, c=col, marker=mk, alpha=.65,
                   edgecolors="black", linewidths=.3, label=NAME[m])
    rr = [r for r in F if r.get("reaction_window_s") not in (None, "")]
    bins = np.arange(-4, 5.01, 0.5)
    for m, col in (("lead", "#1f77b4"), ("vad", "#d62728")):
        S = [r for r in rr if r["model"] == m]
        xs = [f(r["reaction_window_s"]) for r in S]
        ys = [1 if r["outcome"] == "pedestrian_collision" else 0 for r in S]
        idx = np.digitize(xs, bins) - 1
        cx, cy = [], []
        for b in range(len(bins) - 1):
            sel = [y for i, y in zip(idx, ys) if i == b]
            if len(sel) >= 10:
                cx.append((bins[b] + bins[b + 1]) / 2)
                cy.append(sum(sel) / float(len(sel)))
        ax.plot(cx, cy, "-", color=col, lw=1.6, alpha=.8,
                label="%s runs (bin ≥10)" % NAME[m])
    ax.axvline(0, color="gray", ls="--", lw=.8)
    ax.set_xlabel("ego front cross − pedestrian lane entry (s)")
    ax.set_ylabel("pedestrian collision rate")
    ax.set_ylim(-.03, 1.03)
    ax.grid(alpha=.2)
    ax.legend(fontsize=6.5)
    ax.set_title("Cell rate vs reaction window", fontsize=9)
    ax = axes[1]
    for lab, col in (("pedestrian_collision", "#d62728"),
                     ("safe_pass", "#2ca02c")):
        xs = [f(r["reaction_window_s"]) for r in rr
              if r["outcome"] == lab
              and r.get("reaction_window_s") not in (None, "")]
        ax.hist(xs, bins=np.arange(-6, 12.01, .25), color=col, alpha=.55,
                label=lab, density=True)
    ax.set_xlabel("reaction window (s)")
    ax.set_ylabel("density")
    ax.set_title("Run-level window distribution", fontsize=9)
    ax.legend(fontsize=7)
    ax.grid(alpha=.2)
    fig.tight_layout()
    fig.savefig(os.path.join(a.figdir, a.tag + "_fig17_window.png"), dpi=170)
    plt.close(fig)

    # fig19 mechanism phase diagram: window vs speed at zone entry
    fig, ax = plt.subplots(figsize=(7.6, 4.8))
    for lab, col in (("pedestrian_collision", "#d62728"),
                     ("safe_pass", "#2ca02c")):
        xs = [f(r["reaction_window_s"]) for r in F
              if r["outcome"] == lab and r.get("reaction_window_s")
              not in (None, "") and r.get("v_at_zone_entry") not in
              (None, "")]
        ys = [f(r["v_at_zone_entry"]) for r in F
              if r["outcome"] == lab and r.get("reaction_window_s")
              not in (None, "") and r.get("v_at_zone_entry") not in
              (None, "")]
        ax.scatter(xs, ys, s=11, c=col, alpha=.55,
                   label=lab, edgecolors="none")
    ax.axvline(0, color="gray", ls="--", lw=.8)
    ax.set_xlabel("reaction window (s)")
    ax.set_ylabel("speed at conflict-zone entry (m/s)")
    ax.set_xlim(-4, 6)
    ax.set_ylim(0, 9)
    ax.grid(alpha=.2)
    ax.legend(fontsize=7)
    ax.set_title("Mechanism phase diagram (runs that enter the zone)",
                 fontsize=9)
    fig.tight_layout()
    fig.savefig(os.path.join(a.figdir, a.tag + "_fig19_phase.png"), dpi=170)
    plt.close(fig)

    # fig12 outcome composition
    fig, axes = plt.subplots(2, 6, figsize=(13, 4.8), sharey=True)
    for i, m in enumerate(MODELS):
        for k, dt in enumerate(DTS):
            ax = axes[i][k]
            bottoms = np.zeros(len(VS))
            for c in CATS:
                vals = []
                for v in VS:
                    r = get(m, v, dt)
                    vals.append(0 if not r or not r["n"]
                                else r[c] / float(r["n"]))
                ax.bar(range(len(VS)), vals, bottom=bottoms, color=CC[c],
                       width=.8)
                bottoms += np.array(vals)
            ax.set_xticks(range(len(VS)))
            ax.set_xticklabels(["%g" % v for v in VS], fontsize=6)
            ax.set_ylim(0, 1)
            ax.set_title("%s Δt=%+g" % (NAME[m], dt), fontsize=8)
            ax.grid(alpha=.2, axis="y")
            if k == 0:
                ax.set_ylabel("outcome fraction")
    handles = [plt.Rectangle((0, 0), 1, 1, color=CC[c]) for c in CATS]
    fig.legend(handles, CATS, ncol=5, fontsize=7, loc="lower center")
    fig.tight_layout(rect=(0, .07, 1, 1))
    fig.savefig(os.path.join(a.figdir, a.tag + "_fig12_outcomes.png"),
                dpi=170)
    plt.close(fig)

    # fig13 conflict timing
    fig, axes = plt.subplots(1, 3, figsize=(13, 4.2))
    for m, mk in (("lead", "o"), ("vad", "^")):
        rr = [r for r in F if r["model"] == m
              and r.get("T_overlap_s") not in (None, "")]
        for cat, color in (("collision", "#d62728"), ("yield_stop", "#1f77b4"),
                           ("direct", "#2ca02c")):
            xs, ys, cens = [], [], []
            for r in rr:
                if r["cat"] != cat:
                    continue
                g = r.get("G_s")
                xs.append(0.0 if g in (None, "") else f(g))
                ys.append(f(r["T_overlap_s"]))
                cens.append(r.get("overlap_censored") == "1")
            axes[0].scatter([x + (0.02 if m == "vad" else 0) for x in xs],
                            ys, s=12, c=color, marker=mk, alpha=.6,
                            label="%s %s" % (NAME[m], cat),
                            edgecolors=["black" if c else "none"
                                        for c in cens], linewidths=.4)
    axes[0].set_xlabel("gap G (s); 0 = overlapping")
    axes[0].set_ylabel("T_overlap (s)")
    axes[0].set_title("Conflict timing: overlap vs gap")
    axes[0].legend(fontsize=6, ncol=2)
    axes[0].grid(alpha=.2)
    for cat, color in (("collision", "#d62728"), ("yield_stop", "#1f77b4"),
                       ("direct", "#2ca02c")):
        xs = [f(r["T_overlap_s"]) for r in F if r["cat"] == cat
              and r.get("T_overlap_s") not in (None, "")]
        axes[1].hist(xs, bins=np.arange(0, 2.05, .05), color=color,
                     alpha=.55, label=cat)
    axes[1].set_xlabel("T_overlap (s)")
    axes[1].set_title("Overlap distribution")
    axes[1].legend(fontsize=7)
    for cat, color in (("collision", "#d62728"), ("yield_stop", "#1f77b4")):
        xs = [f(r["stop_front_to_line_m"]) for r in F
              if r["cat"] == cat
              and r.get("stop_front_to_line_m") not in (None, "")]
        axes[2].hist(xs, bins=np.arange(-2, 26, 1), color=color,
                     alpha=.55, label=cat)
    axes[2].set_xlabel("front bumper to line at stop (m, + = before)")
    axes[2].set_title("Stop margin (stopped runs only)")
    axes[2].legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(os.path.join(a.figdir, a.tag + "_fig13_timing.png"), dpi=170)
    plt.close(fig)

    # D4
    if a.d4 and os.path.exists(a.d4):
        D = [r for r in csv.DictReader(open(a.d4)) if r.get("valid") == "1"]
        groups = {}
        for r in D:
            k = (r["model"], "%.3f" % f(r["v_target"]),
                 "%+.3f" % f(r["delta_t_target"]))
            groups.setdefault(k, []).append(r)
        out = []
        for k, rs in sorted(groups.items()):
            s0 = [r for r in rs if str(r["seed"]) == "0"]
            so = [r for r in rs if str(r["seed"]) != "0"]
            rec = {"model": k[0], "v": k[1], "dt": k[2],
                   "n": len(rs),
                   "seed0_n": len(s0),
                   "seed0_k": sum(1 for r in s0 if
                                  r["collision_pedestrian"] == "1"),
                   "other_seed_n": len(so),
                   "other_seed_k": sum(1 for r in so if
                                       r["collision_pedestrian"] == "1")}
            out.append(rec)
        fields = ["model", "v", "dt", "n", "seed0_n", "seed0_k",
                  "other_seed_n", "other_seed_k"]
        with open(os.path.join(a.outdir, a.tag + "_d4_cells.csv"), "w",
                  newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=fields)
            w.writeheader(); w.writerows(out)
        fig, ax = plt.subplots(figsize=(7.4, 4.2))
        labels = ["%s\n%s %s" % (r["model"], r["v"], r["dt"]) for r in out]
        x = np.arange(len(out))
        ax.bar(x - .18, [r["seed0_k"] / float(r["seed0_n"]) for r in out],
               width=.36, color="#1f77b4", label="seed 0 ×5")
        ax.bar(x + .18, [r["other_seed_k"] / float(r["other_seed_n"])
                         for r in out], width=.36, color="#d62728",
               label="5 other seeds")
        ax.set_xticks(x); ax.set_xticklabels(labels, fontsize=6.5)
        ax.set_ylabel("pedestrian collision rate")
        ax.set_ylim(0, 1.05); ax.grid(alpha=.2, axis="y")
        ax.legend(fontsize=7)
        ax.set_title("D4 closed-loop seed sensitivity", fontsize=9)
        fig.tight_layout()
        fig.savefig(os.path.join(a.figdir, a.tag + "_fig14_d4.png"), dpi=170)
        plt.close(fig)
        print("d4 groups", len(out))
    print("behaviour cells", len(cells), "->", a.outdir)


if __name__ == "__main__":
    main()
