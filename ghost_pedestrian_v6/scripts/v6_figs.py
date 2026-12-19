#!/usr/bin/env python3
"""V6-A/B figures: TTC examples, validation, re-built 1D/2D/3D failure maps."""
import csv
import json
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D

from v6_ttc import reconstruct_arrays, f, load_trace, process_run

BASE = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/ghost_pedestrian_v6"
R = BASE + "/results"
FIG = R + "/figures"
os.makedirs(FIG, exist_ok=True)
LEAD_C = "#1f77b4"
VAD_C = "#ff7f0e"
RATE_CMAP = "RdYlGn_r"
plt.rcParams.update({"font.size": 9, "figure.facecolor": "white",
                     "savefig.facecolor": "white"})


def save(fig, name):
    fig.savefig(os.path.join(FIG, name + ".png"), dpi=280, bbox_inches="tight")
    fig.savefig(os.path.join(FIG, name + ".pdf"), bbox_inches="tight")
    fig.savefig(os.path.join(FIG, name + ".svg"), bbox_inches="tight")
    plt.close(fig)
    print("wrote", name)


def load(name):
    return list(csv.DictReader(open(os.path.join(R, name))))


def cells():
    out = {}
    for c in load("all_cells_v6.csv"):
        k = (c["model"], round(f(c["v"]), 3), round(f(c["vp"]), 2),
             round(f(c["dt"]), 3))
        out[k] = c
    return out


CELLS = cells()
RUNS = [r for r in load("all_runs_v6.csv") if str(r.get("valid")) == "1"]


def fig1():
    # choose examples: collision (lead 7.5,1.5,-1 with collision), near-miss,
    # non-failure with small positive TTC
    coll = next((r for r in RUNS if r["model"] == "lead"
                 and str(r.get("collision")) in ("1", "True")
                 and abs(f(r["v_target"]) - 7.5) < 1e-9
                 and abs(f(r["delta_t_target"]) + 1) < 1e-9
                 and abs(f(r["vp"]) - 1.5) < 1e-9), None)
    nms = [r for r in RUNS if str(r.get("near_miss")) == "1"]
    nms.sort(key=lambda r: abs(f(r.get("min_ttc_s"), 1) - 0.75))
    nm = nms[0] if nms else None
    # non-failure: prefer a VAD run with finite min_ttc > 1.5
    nf = next((r for r in RUNS if r["model"] == "vad"
               and str(r.get("failure")) == "0"
               and f(r.get("min_ttc_s")) is not None
               and 1.5 < f(r.get("min_ttc_s")) < 4.0), None)
    if nf is None:
        nf = next((r for r in RUNS if str(r.get("failure")) == "0"
                   and f(r.get("min_ttc_s")) is not None), None)
    picks = [("Collision", coll, "#d62728"), ("Near-miss", nm, "#ff7f0e"),
             ("Non-failure", nf, "#2ca02c")]
    fig, axes = plt.subplots(2, 3, figsize=(13, 6.4))
    for j, (lab, r, col) in enumerate(picks):
        ax = axes[0][j]
        if r is None:
            ax.set_title(lab + " (none)")
            continue
        od = r["out_dir"]
        tr = load_trace(os.path.join(od, "trace.jsonl"))
        s = json.load(open(os.path.join(od, "summary.json")))
        th = f(s.get("t_handover_s"))
        o, res = process_run(r)
        # trajectories
        w = [fr for fr in tr if f(fr.get("t"), 0) >= th - 1e-9]
        ax.plot([fr["ego_x"] for fr in w], [fr["ego_y"] for fr in w],
                color=LEAD_C if r["model"] == "lead" else VAD_C, lw=2,
                label="ego " + r["model"].upper())
        ax.plot([fr["walker_x"] for fr in w], [fr["walker_y"] for fr in w],
                color="#444", lw=1.4, ls="--", label="pedestrian")
        t0 = w[0]
        ax.scatter([t0["ego_x"]], [t0["ego_y"]], marker="o", s=30,
                   color=LEAD_C if r["model"] == "lead" else VAD_C)
        ax.scatter([t0["walker_x"]], [t0["walker_y"]], marker="s", s=20,
                   color="#444")
        if str(r.get("collision")) in ("1", "True"):
            ax.scatter([w[-1]["ego_x"]], [w[-1]["ego_y"]], marker="X", s=60,
                       color="red")
        ax.set_aspect("equal", adjustable="datalim")
        ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
        ax.set_title("%s — %s\n(%.2f, %.1f, %+.2f) minTTC=%s"
                     % (lab, r["model"].upper(), f(r["v_target"]),
                        f(r["vp"]), f(r["delta_t_target"]),
                        ("%.2f s" % f(r["min_ttc_s"])) if f(r.get("min_ttc_s")) is not None else "inf"),
                     fontsize=8.5)
        ax.grid(alpha=.25)
        ax.legend(fontsize=6.5)
        # TTC curve
        ax2 = axes[1][j]
        if res is not None:
            ts = res["ts"]
            tt = [min(v, 6.0) if not math.isinf(v) else 6.0 for v in res["ttc"]]
            ax2.plot(ts, tt, color=col, lw=1.6)
            ax2.axhline(1.0, color="k", ls=":", lw=1)
            ax2.fill_between([min(ts), max(ts)], 0, 1.0, color="#fdd0d0",
                             alpha=.35, lw=0)
            ax2.set_ylim(0, 6.2)
            ax2.set_xlabel("t (s)"); ax2.set_ylabel("TTC (s), cap 6")
            ax2.set_title("reconstructed TTC (handover→end)", fontsize=8.5)
            ax2.grid(alpha=.25)
    fig.suptitle("V6-A: TTC examples (collision / near-miss / non-failure; "
                 "red band TTC<1 s)", fontsize=11)
    fig.tight_layout()
    save(fig, "fig1_ttc_examples")


def fig2():
    rows = load("v6a_per_run.csv")
    summ = json.load(open(os.path.join(R, "v6a_summary.json")))
    fig, axes = plt.subplots(1, 2, figsize=(11.5, 4.8))
    ax = axes[0]
    xs, ys, cs, ms = [], [], [], []
    for r in rows:
        a = r["ref_min_ttc"]; b = r["off_min_ttc"]
        if a == "inf" or b == "inf":
            continue
        xs.append(float(a)); ys.append(float(b))
        cs.append("#d62728" if r["collision"] == "1" else ("#ff7f0e" if r["ref_near_miss"] == "1" else "#2ca02c"))
        ms.append("^" if r["model"] == "vad" else "o")
    for x, y, c, m in zip(xs, ys, cs, ms):
        ax.scatter([x], [y], c=c, marker=m, s=46, edgecolors="k", linewidths=.3)
    lim = max(xs + ys + [1.5]) * 1.05
    ax.plot([0, lim], [0, lim], "k--", lw=.8)
    ax.set_xlabel("reference min TTC from full state (s)")
    ax.set_ylabel("reconstructed min TTC offline (s)")
    ax.set_title("V6-A: min TTC, offline vs reference (%d finite of %d)"
                 % (len(xs), len(rows)), fontsize=9)
    ax.grid(alpha=.25)
    ax = axes[1]
    errs = [float(r["min_ttc_abs_err"]) for r in rows if r["min_ttc_abs_err"] != "inf"]
    ax.hist(errs, bins=12, color="#6baed6", edgecolor="k")
    ax.set_xlabel("|min TTC error| (s)")
    ax.set_ylabel("runs")
    ax.set_title("min TTC error (MAE %.4f s, max %.4f s); failure agreement %d/%d"
                 % (summ["min_ttc_abs_err_mean"], summ["min_ttc_abs_err_max"],
                    summ["failure_agreement"], summ["n_runs"]), fontsize=8.5)
    ax.grid(axis="y", alpha=.25)
    fig.tight_layout()
    save(fig, "fig2a_validation")


def fig3():
    def plot_line(ax, rows, xkey, xlabel, title):
        for m, col, mk in (("lead", LEAD_C, "o"), ("vad", VAD_C, "s")):
            rr = [r for r in rows if r["model"] == m]
            if not rr:
                continue
            xs = [float(r[xkey]) for r in rr]
            ax.plot(xs, [float(r["p_col"]) for r in rr], "-", color=col,
                    alpha=.55, lw=1.2, label=m.upper() + " collision")
            ax.plot(xs, [float(r["p_fail"]) for r in rr], "-", color=col,
                    lw=2.0, marker=mk, ms=4, label=m.upper() + " failure")
        ax.set_xlabel(xlabel); ax.set_title(title, fontsize=9)
        ax.set_ylim(-0.03, 1.05); ax.grid(alpha=.25)
        ax.legend(fontsize=6)
    fig, axes = plt.subplots(1, 3, figsize=(15, 4.4))
    plot_line(axes[0], load("E1_dt.csv"), "dt", "Δt (s)", "E1: v_e=7.5, v_p=1.5")
    plot_line(axes[1], load("E2_vp.csv"), "v_p", "v_p (m/s)", "E2: v_e=7.5, Δt=0")
    plot_line(axes[2], load("E3_ve.csv"), "v_e", "v_e (m/s)", "E3: v_p=1.5, Δt=−1")
    fig.suptitle("V6-B: 1-D failure curves — collision vs failure (collision or TTC<1 s)",
                 fontsize=11)
    fig.tight_layout()
    save(fig, "fig3_1d_curves")


def matrix(rows, xkey, ykey, valkey="fail_class20", fill="p"):
    pass


def plane_fig(name, rows, xkey, ykey, xvals, yvals, title, fname):
    fig, axes = plt.subplots(2, 2, figsize=(11.5, 8.2))
    for i, m in enumerate(("lead", "vad")):
        for j, (rate, cls) in enumerate((("p_col", "col_class20"),
                                         ("p_fail", "fail_class20"))):
            ax = axes[i][j]
            M = np.full((len(yvals), len(xvals)), np.nan)
            T = [["" for _ in xvals] for _ in yvals]
            for r in rows:
                if r["model"] != m:
                    continue
                x = round(f(r[xkey]), 3); y = round(f(r[ykey]), 3)
                if x in xvals and y in yvals:
                    ii, jj = yvals.index(y), xvals.index(x)
                    M[ii, jj] = float(r[rate])
                    T[ii][jj] = "%s/%s" % (r["k_col"] if cls == "col_class20" else r["k_fail"], r["n"])
            im = ax.imshow(M, cmap=RATE_CMAP, vmin=0, vmax=1, aspect="auto",
                           origin="lower")
            for ii in range(len(yvals)):
                for jj in range(len(xvals)):
                    if not math.isnan(M[ii, jj]):
                        ax.text(jj, ii, T[ii][jj], ha="center", va="center",
                                fontsize=6.5)
            ax.set_xticks(range(len(xvals))); ax.set_xticklabels(xvals, fontsize=7)
            ax.set_yticks(range(len(yvals))); ax.set_yticklabels(yvals, fontsize=7)
            ax.set_xlabel(xkey); ax.set_ylabel(ykey)
            ax.set_title("%s — %s" % (m.upper(), "collision" if j == 0 else "failure (col or TTC<1s)"),
                         fontsize=9)
            fig.colorbar(im, ax=ax, fraction=.045, pad=.02)
    fig.suptitle(title, fontsize=11)
    fig.tight_layout()
    save(fig, fname)


def fig4():
    plane_fig("v3", load("plane_v3_vp1p5.csv"), "v_e", "dt",
              [5.5, 6.0, 6.5, 7.0, 7.5, 8.0],
              [-1.0, -0.5, 0.0, 0.5, 1.0, 1.5],
              "V3 plane v_p=1.5 m/s: collision vs failure", "fig4a_plane_v3")
    # V4-A has many cells incl. 0.25 grid: use base grid v_e/vp/dt sets
    rows = load("plane_v4a_v7p5.csv")
    xvals = sorted({round(f(r["v_p"]), 2) for r in rows})
    yvals = sorted({round(f(r["dt"]), 3) for r in rows})
    plane_fig("v4a", rows, "v_p", "dt", xvals, yvals,
              "V4-A plane v_e=7.5 m/s: collision vs failure", "fig4b_plane_v4a")
    rows = load("plane_v4b_dt0.csv")
    xvals = sorted({round(f(r["v_p"]), 2) for r in rows})
    yvals = sorted({round(f(r["v_e"]), 3) for r in rows if abs(f(r["v_e"]) - round(f(r["v_e"]) * 2) / 2) < 1e-9})
    # keep base v_e values only to avoid clutter
    xvals = [1.0, 1.5, 2.0, 2.5, 3.0]
    yvals = [5.5, 6.0, 6.5, 7.0, 7.5, 8.0]
    plane_fig("v4b", rows, "v_p", "v_e", xvals, yvals,
              "V4-B plane Δt=0: collision vs failure", "fig4c_plane_v4b")


def fig5():
    # 3-D base confirmed high sets old vs new (at 20%)
    fig = plt.figure(figsize=(13.5, 6.4))
    for i, metric in enumerate(("col", "fail")):
        for j, m in enumerate(("lead", "vad")):
            ax = fig.add_subplot(2, 2, i * 2 + j + 1, projection="3d")
            base = [c for c in CELLS.values() if c["model"] == m
                    and c["on_base_grid"] == "1" and int(c["n_valid"]) > 0]
            for c in base:
                hi = c[metric + "_class20"]
                col = {"high": "#d62728", "uncertain": "#e6c229",
                       "low": "#2ca02c"}[hi]
                ax.scatter([f(c["v"])], [f(c["vp"])], [f(c["dt"])], c=col,
                           s=36 if hi == "high" else 12, alpha=.9,
                           edgecolors="k" if hi == "high" else "none",
                           linewidths=.25, depthshade=False)
            ax.set_xlabel("v_e"); ax.set_ylabel("v_p"); ax.set_zlabel("dt")
            ax.set_title("%s — %s (20%%)" % (m.upper(), "collision" if metric == "col" else "failure"),
                         fontsize=9)
            ax.view_init(elev=22, azim=-58)
    fig.suptitle("V6-B: 3-D base-grid Wilson classes (red high / yellow uncertain / green low)",
                 fontsize=10)
    fig.tight_layout()
    save(fig, "fig5_3d_classes")


def fig6():
    base = [c for c in CELLS.values() if c["on_base_grid"] == "1"
            and int(c["n_valid"]) > 0]
    fig = plt.figure(figsize=(15, 5.0))
    ax = fig.add_subplot(1, 3, 1, projection="3d")
    for m, mk in (("lead", "o"), ("vad", "s")):
        cc = [c for c in base if c["model"] == m]
        dp = [f(c["p_failure"]) - f(c["p_collision"]) for c in cc]
        sc = ax.scatter([f(c["v"]) for c in cc], [f(c["vp"]) for c in cc],
                        [f(c["dt"]) for c in cc], c=dp, cmap="magma_r",
                        vmin=0, vmax=1, marker=mk, s=34, edgecolors="k",
                        linewidths=.2, depthshade=False)
    ax.set_xlabel("v_e"); ax.set_ylabel("v_p"); ax.set_zlabel("dt")
    ax.set_title("Δp = p_failure − p_collision = p_near-miss", fontsize=9)
    ax.view_init(elev=22, azim=-58)
    fig.colorbar(sc, ax=ax, fraction=.03, pad=.1)
    # marginals
    for k, (name, xkey, xlab) in enumerate((("nearmiss_by_dt.csv", "dt", "Δt (s)"),
                                             ("nearmiss_by_vp.csv", "vp", "v_p (m/s)"))):
        ax = fig.add_subplot(1, 3, 2 + k)
        rows = load(name)
        xs = [float(r[xkey]) for r in rows]
        ax.bar(range(len(xs)), [float(r["p_near_miss"]) for r in rows],
               color="#8c6bb1", alpha=.85, label="p_near-miss")
        ax.plot(range(len(xs)), [float(r["p_collision"]) for r in rows],
                "ko-", ms=3, lw=1, label="p_collision")
        ax.set_xticks(range(len(xs)))
        ax.set_xticklabels(["%g" % x for x in xs], fontsize=7.5)
        ax.set_xlabel(xlab); ax.set_ylabel("rate (base grid, pooled)")
        ax.set_title("Near-miss by " + xlab, fontsize=9)
        ax.legend(fontsize=6.5); ax.grid(axis="y", alpha=.25)
    fig.suptitle("V6-B: near-miss contribution (Δp) and marginals", fontsize=11)
    fig.tight_layout()
    save(fig, "fig6_nearmiss")


def fig7():
    rows = load("overlap_table_v6.csv")
    rules = ["collision", "ttc<0.5", "ttc<1.0", "ttc<1.5"]
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.4))
    ax = axes[0]
    width = 0.2
    for k, rule in enumerate(rules):
        vals = []
        xs = []
        for i, tau in enumerate((0.2, 0.5, 0.8)):
            r = [z for z in rows if z["rule"] == rule and abs(float(z["tau"]) - tau) < 1e-9]
            if r and r[0]["jaccard"] != "undef":
                xs.append(i + (k - 1.5) * width); vals.append(float(r[0]["jaccard"]))
        ax.bar(xs, vals, width=width * .9, label=rule)
    ax.set_xticks([0, 1, 2]); ax.set_xticklabels(["τ=20%", "τ=50%", "τ=80%"])
    ax.set_ylabel("Jaccard(LEAD high, VAD high)")
    ax.set_title("Model failure-domain overlap (common base cells)", fontsize=9)
    ax.legend(fontsize=7); ax.grid(axis="y", alpha=.25)
    ax = axes[1]
    for k, rule in enumerate(rules):
        vals = []
        xs = []
        for i, tau in enumerate((0.2, 0.5, 0.8)):
            r = [z for z in rows if z["rule"] == rule and abs(float(z["tau"]) - tau) < 1e-9]
            if r:
                xs.append(i + (k - 1.5) * width)
                vals.append(float(r[0]["both_high"]))
        ax.bar(xs, vals, width=width * .9, label=rule)
    ax.set_xticks([0, 1, 2]); ax.set_xticklabels(["τ=20%", "τ=50%", "τ=80%"])
    ax.set_ylabel("number of common cells both high")
    ax.set_title("Common high-failure cells (both models)", fontsize=9)
    ax.legend(fontsize=7); ax.grid(axis="y", alpha=.25)
    fig.suptitle("V6-B: model specificity under collision / TTC failure criteria",
                 fontsize=11)
    fig.tight_layout()
    save(fig, "fig7_overlap")


def fig8():
    lr = load("lead_ridge_v6.csv")
    vs = load("vad_scan_v6.csv")
    fig, axes = plt.subplots(1, 2, figsize=(12.5, 4.6))
    ax = axes[0]
    xs = [float(r["v_e"]) for r in lr]
    ax.plot(xs, [float(r["p_col"]) for r in lr], "o-", color="#6baed6",
            label="collision")
    ax.plot(xs, [float(r["p_fail"]) for r in lr], "s-", color=LEAD_C,
            label="failure")
    for r in lr:
        if int(r["n"]) >= 20:
            pass
    ax.axvline(7.5, color="0.7", ls=":", lw=1)
    ax.set_xlabel("v_e (m/s)")
    ax.set_ylabel("rate")
    ax.set_title("LEAD ridge v_p=1.5, Δt=−1: collision vs failure", fontsize=9)
    ax.legend(fontsize=7); ax.grid(alpha=.25)
    ax = axes[1]
    xs = [float(r["dt"]) for r in vs]
    ax.plot(xs, [float(r["p_col"]) for r in vs], "o-", color="#6baed6",
            label="collision")
    ax.plot(xs, [float(r["p_fail"]) for r in vs], "s-", color=VAD_C,
            label="failure")
    ax.set_xlabel("Δt (s)"); ax.set_ylabel("rate")
    ax.set_title("VAD phase scan v_e=7.5, v_p=1.5", fontsize=9)
    ax.legend(fontsize=7); ax.grid(alpha=.25)
    fig.suptitle("V6-B: non-monotonic peak and danger band under the new criterion",
                 fontsize=11)
    fig.tight_layout()
    save(fig, "fig8_ridge")


def fig9():
    c4a = load("c4a_local_v6.csv")
    c4b = load("c4b_v6.csv")
    c4c = load("c4c_v6.csv")
    fig, axes = plt.subplots(1, 3, figsize=(15.5, 4.5))
    # C4A failure rates matrix
    V = [7.375, 7.5, 7.625, 7.75]; VPg = [1.25, 1.5, 1.75]
    DTg = [-1.0, -0.875, -0.75]
    cols = [(vp, dt) for vp in VPg for dt in DTg]
    M = np.full((len(V), len(cols)), np.nan)
    T = [["" for _ in cols] for _ in V]
    for r in c4a:
        v = round(float(r["v_e"]), 3); vp = round(float(r["v_p"]), 2); dt = round(float(r["dt"]), 3)
        if (vp, dt) in cols:
            i = V.index(v); j = cols.index((vp, dt))
            if r["p_fail"] != "":
                M[i, j] = float(r["p_fail"]); T[i][j] = "%s/%s" % (r["k_fail"], r["n"])
    ax = axes[0]
    im = ax.imshow(M, cmap=RATE_CMAP, vmin=0, vmax=1, aspect="auto")
    for i in range(len(V)):
        for j in range(len(cols)):
            ax.text(j, i, T[i][j] if T[i][j] else "×", ha="center", va="center", fontsize=7)
    ax.set_xticks(range(len(cols)))
    ax.set_xticklabels(["%.2f/%+.3f" % (vp, dt) for vp, dt in cols], fontsize=5.5, rotation=90)
    ax.set_yticks(range(len(V))); ax.set_yticklabels(V, fontsize=7)
    ax.set_title("C4-A LEAD local grid — failure rate", fontsize=9)
    fig.colorbar(im, ax=ax, fraction=.045, pad=.02)
    ax = axes[1]
    xs = ["%s/%s/%s" % (r["v_e"], r["v_p"], r["dt"]) for r in c4b]
    ax.bar(range(len(c4b)), [float(r["p_fail"]) for r in c4b], color="#74c476")
    ax.plot(range(len(c4b)), [float(r["p_col"]) for r in c4b], "ko-", ms=4)
    ax.set_xticks(range(len(c4b))); ax.set_xticklabels(xs, fontsize=6, rotation=45)
    ax.set_ylabel("rate"); ax.set_ylim(0, 1.05)
    ax.set_title("C4-B top-ups: failure (bars) vs collision (dots)", fontsize=9)
    ax.grid(axis="y", alpha=.25)
    ax = axes[2]
    xs = ["%s\n%s" % (r["model"].upper(), r["v_e"]) for r in c4c]
    ax.bar(range(len(c4c)), [float(r["p_fail"]) for r in c4c], color="#9e9ac8")
    ax.plot(range(len(c4c)), [float(r["p_col"]) for r in c4c], "ko-", ms=4)
    ax.set_xticks(range(len(c4c))); ax.set_xticklabels(xs, fontsize=6.5)
    ax.set_ylabel("rate"); ax.set_ylim(0, 1.05)
    ax.set_title("C4-C connection midpoints", fontsize=9)
    ax.grid(axis="y", alpha=.25)
    fig.suptitle("V6-B: V5-C local structures under the new failure criterion",
                 fontsize=11)
    fig.tight_layout()
    save(fig, "fig9_local_paths")


def fig_slices():
    # regenerate base-grid slices under failure criterion (grid views)
    VE = [5.5, 6.0, 6.5, 7.0, 7.5, 8.0]; VP = [1.0, 1.5, 2.0, 2.5, 3.0]
    DT = [-1.0, -0.5, 0.0, 0.5, 1.0, 1.5]
    def get(m, v, vp, dt):
        return CELLS.get((m, round(v, 3), round(vp, 2), round(dt, 3)))
    for axis, vals in (("vp", VP), ("ve", VE), ("dt", DT)):
        n = len(vals)
        fig, axs = plt.subplots(2, n, figsize=(2.35 * n + 1.0, 5.6),
                                squeeze=False)
        im = None
        for i, m in enumerate(("lead", "vad")):
            for j, val in enumerate(vals):
                ax = axs[i][j]
                if axis == "vp":
                    rows, cols = VE, DT
                    M = np.array([[f(get(m, v, val, dt)["p_failure"]) if get(m, v, val, dt) and int(get(m, v, val, dt)["n_valid"]) else np.nan for dt in cols] for v in rows])
                    T = [[("%s/%s" % (get(m, v, val, dt)["k_failure"], get(m, v, val, dt)["n_valid"])) if get(m, v, val, dt) and int(get(m, v, val, dt)["n_valid"]) else "–" for dt in cols] for v in rows]
                    xl, yl = "Δt", "v_e"; cl = ["%+g" % x for x in cols]; rl = ["%.1f" % x for x in rows]
                elif axis == "ve":
                    rows, cols = VP, DT
                    M = np.array([[f(get(m, val, vp, dt)["p_failure"]) if get(m, val, vp, dt) and int(get(m, val, vp, dt)["n_valid"]) else np.nan for dt in cols] for vp in rows])
                    T = [[("%s/%s" % (get(m, val, vp, dt)["k_failure"], get(m, val, vp, dt)["n_valid"])) if get(m, val, vp, dt) and int(get(m, val, vp, dt)["n_valid"]) else "–" for dt in cols] for vp in rows]
                    xl, yl = "Δt", "v_p"; cl = ["%+g" % x for x in cols]; rl = ["%.1f" % x for x in rows]
                else:
                    rows, cols = VE, VP
                    M = np.array([[f(get(m, v, vp, val)["p_failure"]) if get(m, v, vp, val) and int(get(m, v, vp, val)["n_valid"]) else np.nan for vp in cols] for v in rows])
                    T = [[("%s/%s" % (get(m, v, vp, val)["k_failure"], get(m, v, vp, val)["n_valid"])) if get(m, v, vp, val) and int(get(m, v, vp, val)["n_valid"]) else "–" for vp in cols] for v in rows]
                    xl, yl = "v_p", "v_e"; cl = ["%.1f" % x for x in cols]; rl = ["%.1f" % x for x in rows]
                im = ax.imshow(M, cmap=RATE_CMAP, vmin=0, vmax=1, aspect="auto")
                ax.set_xticks(range(len(cl))); ax.set_xticklabels(cl, fontsize=5.5, rotation=90)
                ax.set_yticks(range(len(rl))); ax.set_yticklabels(rl, fontsize=6)
                for a in range(M.shape[0]):
                    for b in range(M.shape[1]):
                        ax.text(b, a, T[a][b], ha="center", va="center", fontsize=5.2)
                ax.set_title("%s — %s=%s" % (m.upper(), {"vp": "v_p", "ve": "v_e", "dt": "Δt"}[axis], ("%g" % val)), fontsize=7.5)
                if i == 1:
                    ax.set_xlabel(xl, fontsize=6.5)
                if j == 0:
                    ax.set_ylabel(yl, fontsize=6.5)
        fig.colorbar(im, ax=list(axs.ravel()), fraction=.012, pad=.01,
                     label="failure rate (collision or TTC<1 s)")
        fig.suptitle("V6-B base-grid failure slices along %s" % axis, fontsize=11)
        fig.savefig(os.path.join(FIG, "figS_slices_fail_%s.png" % axis), dpi=250, bbox_inches="tight")
        plt.close(fig)
        print("wrote slices", axis)


if __name__ == "__main__":
    import sys
    todo = sys.argv[1:] or ["fig1", "fig2", "fig3", "fig4", "fig5", "fig6",
                            "fig7", "fig8", "fig9", "slices"]
    for t in todo:
        try:
            {"fig1": fig1, "fig2": fig2, "fig3": fig3, "fig4": fig4,
             "fig5": fig5, "fig6": fig6, "fig7": fig7, "fig8": fig8,
             "fig9": fig9, "slices": fig_slices}[t]()
        except Exception as e:
            import traceback
            traceback.print_exc()
            print("FIG ERROR", t, e)
