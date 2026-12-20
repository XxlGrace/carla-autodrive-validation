#!/usr/bin/env python3
"""Paper-candidate figures (PNG + vector PDF) for V6 overnight results."""
import csv
import json
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
NIGHT = REPO + "/ghost_pedestrian_v6night"
RES = NIGHT + "/results"
FIG = RES + "/figures"
os.makedirs(FIG, exist_ok=True)
plt.rcParams.update({
    "font.size": 9, "axes.titlesize": 10, "axes.labelsize": 9,
    "legend.fontsize": 7.5, "xtick.labelsize": 8, "ytick.labelsize": 8,
    "pdf.fonttype": 42, "ps.fonttype": 42, "figure.dpi": 150,
})
COL = {"H": "#c0392b", "L": "#2471a3", "U": "#7f8c8d", "N": "#bdc3c7"}
MK = {"H": "o", "L": "s", "U": "o", "N": "x"}


def read_csv(name):
    with open(os.path.join(RES, name), newline="") as fh:
        return list(csv.DictReader(fh))


def load_tasks():
    with open(NIGHT + "/tasks/V6_tasks.csv") as fh:
        rows = list(csv.DictReader(fh))
    return {r["task"]: r for r in rows}


def node_xy(stat, dx=0.0):
    p = stat.get("p")
    lo = stat.get("lo"); hi = stat.get("hi")
    lab = stat.get("label", "N")
    n = stat.get("n", 0)
    if p is None:
        return None, None, None, lab, n
    return float(p), float(p) - float(lo) if lo is not None else 0.0, \
        float(hi) - float(p) if hi is not None else 0.0, lab, n


def plot_nodes(ax, xs, tasks_, stats, labels=None, xlabel="", title="",
               connect=True, annotate=True, jitter=0.0):
    pts = []
    for i, t in enumerate(tasks_):
        s = stats.get(t, {"n": 0, "label": "N"})
        p, el, eu, lab, n = node_xy(s)
        x = xs[i] if xs is not None else i
        if p is None:
            ax.plot([x], [0.0], marker="x", color=COL["N"], ms=6, ls="none")
            ax.text(x, 0.02, "n=0\nN", ha="center", va="bottom", fontsize=6, color="#7f8c8d")
            pts.append((x, None))
            continue
        ax.errorbar([x], [p], yerr=[[el], [eu]], fmt=MK.get(lab, "o"),
                    color=COL.get(lab, "k"), mfc="white" if lab == "U" else COL.get(lab, "k"),
                    mec=COL.get(lab, "k"), capsize=2.5, ms=6.5, lw=1.2, zorder=3)
        if annotate:
            txt = "%d/%d\n%s" % (s.get("k", 0), n, lab)
            ax.annotate(txt, (x, p), textcoords="offset points", xytext=(0, 8),
                        ha="center", va="bottom", fontsize=5.8, color="#222222")
        pts.append((x, p))
    if connect:
        xs_c = [p[0] for p in pts if p[1] is not None]
        ys_c = [p[1] for p in pts if p[1] is not None]
        order = np.argsort(xs_c)
        ax.plot(np.array(xs_c)[order], np.array(ys_c)[order], color="#34495e",
                lw=1.0, alpha=0.65, zorder=1)
    ax.axhline(0.20, color="#e67e22", ls="--", lw=0.9, alpha=0.8)
    ax.set_ylim(-0.04, 1.08)
    ax.set_ylabel("failure rate (collision or TTC<1 s)")
    ax.set_xlabel(xlabel)
    ax.set_title(title)
    ax.grid(True, axis="y", alpha=0.25)
    if labels:
        ax.set_xticks(range(len(labels)))
        ax.set_xticklabels(labels, rotation=35, ha="right", fontsize=7)
    return pts


def legend_handles():
    from matplotlib.lines import Line2D
    return [
        Line2D([0], [0], marker="o", color=COL["H"], ls="none", label="H (Wilson lower >=0.20)"),
        Line2D([0], [0], marker="o", color=COL["L"], ls="none", label="L (Wilson upper <0.20)"),
        Line2D([0], [0], marker="o", mfc="white", color=COL["U"], ls="none", label="U (uncertain)"),
        Line2D([0], [0], marker="x", color=COL["N"], ls="none", label="unmeasured"),
    ]


def save(fig, stem):
    fig.tight_layout()
    fig.savefig(os.path.join(FIG, stem + ".png"), dpi=220, bbox_inches="tight")
    fig.savefig(os.path.join(FIG, stem + ".pdf"), bbox_inches="tight")
    plt.close(fig)


def main():
    tasks = load_tasks()
    summ = json.load(open(RES + "/summary.json"))
    stats = {}
    for t, s in summ["task_stats"].items():
        stats[t] = {"n": s["n"], "k": s["k"], "p": s["p"], "lo": s["lo"],
                    "hi": s["hi"], "label": s["label"], "settled": s["settled"]}

    # ---------- Fig 1: VAD original line + time-difference detour ----------
    fig, axes = plt.subplots(1, 3, figsize=(15.5, 4.6))
    # panel a: original line dt=0 and D0 midpoints
    line_t = ["C1_01", "D0_01", "C1_02", "D0_02", "C1_03", "D0_03", "C1_04"]
    xs = [float(tasks[t]["v"]) for t in line_t]
    ax = axes[0]
    plot_nodes(ax, xs, line_t, stats, xlabel="v_e target (m/s), v_p=2, dt=0",
               title="(a) VAD original line (dt=0) + D0 midpoints", connect=True)
    ax.legend(handles=legend_handles(), loc="best", frameon=False)
    # panel b: dt=+0.5 coarse line
    ax = axes[1]
    t2 = ["C1_05", "C1_06", "C1_07", "C1_08"]
    xs2 = [float(tasks[t]["v"]) for t in t2]
    plot_nodes(ax, xs2, t2, stats, xlabel="v_e target (m/s), v_p=2, dt=+0.5",
               title="(b) VAD time-difference line (dt=+0.5)", connect=True)
    # panel c: D1 path sequence including coarse C1 nodes
    ax = axes[2]
    d1 = ["C1_01", "D1_01", "C1_05", "D1_02", "C1_06", "D1_03",
          "C1_07", "D1_04", "C1_08", "D1_05", "C1_04"]
    plot_nodes(ax, list(range(len(d1))), d1, stats,
               xlabel="D1 path order S -> (dt=+0.5) -> T",
               title="(c) D1 time-difference detour (v_p=2)", connect=True,
               labels=d1)
    conc = summ["route_conclusions"].get("D1", {})
    ax.text(0.02, 0.96, "D1: %s\nH/L/U/N=%s/%s/%s/%s" % (
        conc.get("conclusion", ""), conc.get("nH"), conc.get("nL"),
        conc.get("nU"), conc.get("nN")), transform=ax.transAxes, va="top",
        fontsize=7, bbox=dict(fc="white", ec="#cccccc", alpha=0.85))
    fig.suptitle("VAD valley: original line, time-difference line and D1 detour (new independent runs; error bars: Wilson 95%)",
                 fontsize=10)
    save(fig, "fig1_vad_dt_routes")

    # ---------- Fig 2: D3 pedestrian-speed detour ----------
    fig, axes = plt.subplots(1, 2, figsize=(12.5, 4.8))
    d3 = ["C1_01", "D3_01", "D3_02", "D3_03", "D3_04", "D3_05",
          "D3_06", "D3_07", "D3_08", "D3_09", "C1_04"]
    ax = axes[0]
    # plane (v_e, v_p)
    for t in d3:
        s = stats.get(t, {"n": 0, "label": "N"})
        v = float(tasks[t]["v"]); vp = float(tasks[t]["vp"])
        if s["n"] == 0:
            ax.plot(v, vp, marker="x", color=COL["N"], ms=7)
        else:
            ax.errorbar(v, vp, fmt=MK.get(s["label"], "o"), color=COL.get(s["label"], "k"),
                        mfc="white" if s["label"] == "U" else COL.get(s["label"], "k"),
                        mec=COL.get(s["label"], "k"), ms=7.5, capsize=2)
            ax.annotate("%s\n%d/%d %s" % (t, s["k"], s["n"], s["label"]), (v, vp),
                        textcoords="offset points", xytext=(4, 4), fontsize=5.8)
    ax.plot([float(tasks[t]["v"]) for t in d3], [float(tasks[t]["vp"]) for t in d3],
            color="#34495e", lw=1.0, alpha=0.6, zorder=0)
    ax.set_xlabel("v_e target (m/s)"); ax.set_ylabel("v_p target (m/s)")
    ax.set_title("(a) D3 route in (v_e, v_p) plane at dt=0")
    ax.grid(True, alpha=0.25)
    ax.legend(handles=legend_handles(), loc="best", frameon=False)
    ax = axes[1]
    plot_nodes(ax, list(range(len(d3))), d3, stats,
               xlabel="D3 path order S -> v_p=1.5 -> T",
               title="(b) D3 pedestrian-speed detour failure rate", connect=True,
               labels=d3)
    conc = summ["route_conclusions"].get("D3", {})
    ax.text(0.02, 0.96, "D3: %s\nH/L/U/N=%s/%s/%s/%s" % (
        conc.get("conclusion", ""), conc.get("nH"), conc.get("nL"),
        conc.get("nU"), conc.get("nN")), transform=ax.transAxes, va="top",
        fontsize=7, bbox=dict(fc="white", ec="#cccccc", alpha=0.85))
    fig.suptitle("VAD pedestrian-speed detour D3 (v_p=1.5 route; error bars: Wilson 95%)", fontsize=10)
    save(fig, "fig2_vad_vp_route")

    # ---------- Fig 3: LEAD isolated point local slices ----------
    fig, axes = plt.subplots(1, 3, figsize=(15.5, 4.6))
    # (a) v_e axis at vp=2 dt=+0.5
    ax = axes[0]
    xline = ["C2_01", "X1_01", "C2_02", "X1_02", "C2_03", "X1_03",
             "C2_04", "X1_04", "C2_05", "X1_05", "C2_06"]
    xs = [float(tasks[t]["v"]) for t in xline]
    plot_nodes(ax, xs, xline, stats, xlabel="v_e target (m/s), v_p=2, dt=+0.5",
               title="(a) LEAD valley at v_p=2, dt=+0.5 (C2 + X1)", connect=True)
    ax.legend(handles=legend_handles(), loc="best", frameon=False)
    # (b) v_p axis at v=5.5, dt=+0.5
    ax = axes[1]
    vp_nodes = ["D2R_03", "D2_02", "C2_01", "D2_03", "D2R_04"]
    vp_vals = [float(tasks[t]["vp"]) for t in vp_nodes]
    plot_nodes(ax, vp_vals, vp_nodes, stats,
               xlabel="v_p target (m/s), v_e=5.5, dt=+0.5",
               title="(b) v_p slice through I=(5.5,2,+0.5)", connect=True)
    # (c) dt axis at v=5.5, vp=2
    ax = axes[2]
    dt_nodes = ["D2R_05", "D2R_01", "D2_04", "C2_01", "D2_05", "D2R_02"]
    dt_vals = [float(tasks[t]["dt"]) for t in dt_nodes]
    plot_nodes(ax, dt_vals, dt_nodes, stats,
               xlabel="dt target (s), v_e=5.5, v_p=2",
               title="(c) dt slice through I=(5.5,2,+0.5)", connect=True)
    fig.suptitle("LEAD isolated point and neighbourhood slices (new independent runs; error bars: Wilson 95%)", fontsize=10)
    save(fig, "fig3_lead_isolated_slices")

    # ---------- Fig 4: dual-model boundary curves ----------
    c3l = read_csv("C3L_resolution.csv")
    c3v = read_csv("C3V_resolution.csv")
    fig, axes = plt.subplots(2, 2, figsize=(11.5, 8.2))
    # top-left C3L failure rate
    ax = axes[0, 0]
    if c3l:
        xs = [float(r["target_v"]) for r in c3l]
        ys = [float(r["k_failure"]) / int(r["n"]) for r in c3l]
        errs = []
        for r in c3l:
            k = int(r["k_failure"]); n = int(r["n"])
            lo, hi = wilson_local(k, n)
            errs.append([[k / n - lo], [hi - k / n]])
        ax.errorbar(xs, ys, yerr=np.array(errs).T[0], fmt="none", ecolor="#555", capsize=3)
        for r, x, y in zip(c3l, xs, ys):
            lab = r["label"]
            ax.plot(x, y, marker=MK[lab], color=COL[lab], ms=7,
                    mfc="white" if lab == "U" else COL[lab])
            ax.annotate("%s\n%d/%d" % (lab, int(r["k_failure"]), int(r["n"])),
                        (x, y), textcoords="offset points", xytext=(0, 9), ha="center", fontsize=6.5)
        ax.set_xlabel("target v_e (m/s)"); ax.set_ylabel("failure rate")
        ax.set_title("(a) C3L: LEAD speed boundary (v_p=1.5, dt=-1)")
        ax.set_ylim(-0.05, 1.12); ax.grid(True, alpha=0.25)
    ax.legend(handles=legend_handles(), loc="lower right", frameon=False)
    # bottom-left actual handover median/IQR
    ax = axes[1, 0]
    if c3l:
        xs = [float(r["target_v"]) for r in c3l]
        med = [float(r["v_hand_median"]) if r["v_hand_median"] else np.nan for r in c3l]
        lo = [float(r["v_hand_q1"]) if r["v_hand_q1"] else np.nan for r in c3l]
        hi = [float(r["v_hand_q3"]) if r["v_hand_q3"] else np.nan for r in c3l]
        ax.errorbar(xs, med, yerr=[np.array(med) - np.array(lo), np.array(hi) - np.array(med)],
                    fmt="o-", color="#8e44ad", capsize=3)
        ax.plot(xs, xs, "--", color="#7f8c8d", lw=1)
        ax.set_xlabel("target v_e (m/s)"); ax.set_ylabel("v at handover (m/s)")
        ax.set_title("(b) C3L actual handover speed: median & IQR (dashed: identity)")
        ax.text(0.02, 0.96, "resolution flag: %s" % summ["c3l_resolution"]["resolution_flag"],
                transform=ax.transAxes, va="top", fontsize=7.5,
                bbox=dict(fc="white", ec="#cccccc"))
        ax.grid(True, alpha=0.25)
    # top-right C3V failure rate
    ax = axes[0, 1]
    if c3v:
        xs = [float(r["dt"]) for r in c3v]
        ys = [float(r["k_failure"]) / int(r["n"]) for r in c3v]
        errs = []
        for r in c3v:
            k = int(r["k_failure"]); n = int(r["n"])
            lo, hi = wilson_local(k, n)
            errs.append([[k / n - lo], [hi - k / n]])
        ax.errorbar(xs, ys, yerr=np.array(errs).T[0], fmt="none", ecolor="#555", capsize=3)
        for r, x, y in zip(c3v, xs, ys):
            k = int(r["k_failure"]); n = int(r["n"])
            lab = label_local(k, n)
            ax.plot(x, y, marker=MK[lab], color=COL[lab], ms=7,
                    mfc="white" if lab == "U" else COL[lab])
            ax.annotate("%s\n%d/%d" % (lab, k, n), (x, y), textcoords="offset points",
                        xytext=(0, 9), ha="center", fontsize=6.5)
        ax.set_xlabel("dt target (s)"); ax.set_ylabel("failure rate")
        ax.set_title("(c) C3V: VAD time-window boundary (v_e=7.5, v_p=1.5)")
        ax.set_ylim(-0.05, 1.12); ax.grid(True, alpha=0.25)
    ax.legend(handles=legend_handles(), loc="lower left", frameon=False)
    # bottom-right release/timing diagnostics
    ax = axes[1, 1]
    if c3v:
        xs = [float(r["dt"]) for r in c3v]
        rl = [float(r["release_lag_mean_abs"]) if r["release_lag_mean_abs"] else 0 for r in c3v]
        pe = [float(r["p_error_mean_abs"]) if r["p_error_mean_abs"] else 0 for r in c3v]
        ax.plot(xs, rl, "o-", label="|release_lag| mean (s)")
        ax.plot(xs, pe, "s--", label="|p_time_error| mean (s)")
        ax.axhline(0.10, color="#e67e22", ls=":", label="protocol tolerance 0.10 s")
        ax.set_xlabel("dt target (s)"); ax.set_ylabel("mean abs timing error (s)")
        ax.set_title("(d) C3V actual release / pedestrian-arrival timing errors")
        ax.legend(fontsize=7, frameon=False); ax.grid(True, alpha=0.25)
    fig.suptitle("Dual-model boundary curves and actual timing/readback resolution", fontsize=10)
    save(fig, "fig4_model_boundary_curves")

    # ---------- Fig 5: typical trajectories ----------
    meta = read_csv("trajectory_examples_meta.csv")
    traces = read_csv("trajectory_examples_traces.csv")
    if meta and traces:
        case_ids = []
        for r in meta:
            if r["case_id"] not in case_ids:
                case_ids.append(r["case_id"])
        ncase = min(4, len(case_ids))
        fig, axes = plt.subplots(2, ncase, figsize=(4.2 * ncase, 8.0))
        if ncase == 1:
            axes = np.array([[axes[0]], [axes[1]]])
        by_run = {}
        for r in traces:
            by_run.setdefault((r["case_id"], r["outcome"]), []).append(r)
        for j, cid in enumerate(case_ids[:ncase]):
            ax = axes[0, j]
            ax2 = axes[1, j]
            for mrow in [m for m in meta if m["case_id"] == cid]:
                key = (cid, mrow["outcome"])
                rs = by_run.get(key, [])
                if not rs:
                    continue
                col = "#c0392b" if mrow["outcome"] == "failure" else "#2471a3"
                ls = "-" if mrow["outcome"] == "failure" else "--"
                ex = [float(x["ego_x"]) for x in rs if x["ego_x"] not in ("", None)]
                ey = [float(x["ego_y"]) for x in rs if x["ego_y"] not in ("", None)]
                wx = [float(x["walker_x"]) for x in rs if x["walker_x"] not in ("", None)]
                wy = [float(x["walker_y"]) for x in rs if x["walker_y"] not in ("", None)]
                ax.plot(ex, ey, ls, color=col, lw=1.7, label="ego %s" % mrow["outcome"])
                ax.plot(wx, wy, ls, color="#27ae60", lw=1.4, alpha=0.85,
                        label="walker %s" % mrow["outcome"])
                if ex and ey:
                    ax.plot(ex[0], ey[0], "o", color=col, ms=4)
                # bottom: ego speed vs time relative to handover
                tt = []
                vv = []
                th = float(mrow["t_handover_s"]) if mrow["t_handover_s"] not in ("", None) else 0.0
                for x in rs:
                    if x["t"] in ("", None) or x["ego_speed"] in ("", None):
                        continue
                    tr = float(x["t"]) - th
                    if tr < -0.5:
                        continue
                    tt.append(tr)
                    vv.append(float(x["ego_speed"]))
                if tt:
                    ax2.plot(tt, vv, ls, color=col, lw=1.6,
                             label="ego speed %s" % mrow["outcome"])
                label_txt = "%s: minTTC=%s s, %s" % (
                    mrow["outcome"], mrow["min_ttc_s"],
                    "collision" if mrow["collision"] == "1" else
                    ("near-miss" if mrow["off_failure"] == "1" else "safe"))
                ax.text(0.02, 0.98 if mrow["outcome"] == "failure" else 0.91,
                        label_txt, transform=ax.transAxes, va="top", fontsize=6.2, color=col)
            m0 = [m for m in meta if m["case_id"] == cid][0]
            ax.set_title("%s | v=%s v_p=%s dt=%s" % (m0["model"], m0["v"], m0["vp"], m0["dt"]),
                         fontsize=8.5)
            ax.set_xlabel("world x (m) [zoom near crossing]")
            ax.set_ylabel("world y (m)")
            ax.grid(True, alpha=0.25)
            # zoom to crossing region
            allx = [float(x["ego_x"]) for x in traces if x["case_id"] == cid and x["ego_x"] not in ("", None)]
            allx += [float(x["walker_x"]) for x in traces if x["case_id"] == cid and x["walker_x"] not in ("", None)]
            ally = [float(x["ego_y"]) for x in traces if x["case_id"] == cid and x["ego_y"] not in ("", None)]
            ally += [float(x["walker_y"]) for x in traces if x["case_id"] == cid and x["walker_y"] not in ("", None)]
            if allx and ally:
                ax.set_xlim(min(allx) - 0.8, max(allx) + 0.8)
                ax.set_ylim(min(ally) - 8.0, max(ally) + 8.0)
            ax2.set_xlabel("time - t_handover (s)")
            ax2.set_ylabel("ego speed (m/s)")
            ax2.grid(True, alpha=0.25)
            ax2.set_title("ego speed (failure vs safe)", fontsize=8)
            if j == 0:
                ax.legend(fontsize=5.8, loc="lower left", frameon=True)
                ax2.legend(fontsize=6, loc="best", frameon=False)
        fig.suptitle("Typical closed-loop trajectories (top: zoomed crossing view; bottom: ego speed)", fontsize=10)
        save(fig, "fig5_typical_trajectories")
    else:
        fig, ax = plt.subplots(figsize=(6, 3))
        ax.text(0.5, 0.5, "No config with both failure and safe new runs was available.", ha="center")
        ax.axis("off"); save(fig, "fig5_typical_trajectories")

    # ---------- Fig 6: threshold sensitivity heatmaps ----------
    f3 = read_csv("F3_criteria_threshold.csv")
    criteria_order = [("collision", ""), ("collision_or_ttc_lt", "0.5"),
                      ("collision_or_ttc_lt", "0.75"), ("collision_or_ttc_lt", "1.0"),
                      ("collision_or_ttc_lt", "1.25"), ("collision_or_ttc_lt", "1.5")]
    row_labels = ["collision only", "TTC<0.50", "TTC<0.75", "TTC<1.00 (primary)", "TTC<1.25", "TTC<1.50"]
    alphas = ["0.20", "0.50", "0.80"]
    panels = [("v6b_frozen", "measured_no_offset_v6b", "V6-B frozen (measured)"),
              ("v6b_frozen", "legacy", "V6-B frozen (legacy geometry)"),
              ("tonight_new", "measured_offset", "V6 tonight new (measured + offset)")]
    fig, axes = plt.subplots(1, 3, figsize=(15, 5.0))
    for ax, (ds, geom, title) in zip(axes, panels):
        M = np.full((len(criteria_order), 3), np.nan)
        T = [["" for _ in range(3)] for _ in range(len(criteria_order))]
        for i, (crit, thr) in enumerate(criteria_order):
            for j, alpha in enumerate(alphas):
                for r in f3:
                    if (r["dataset"] == ds and r["geometry"] == geom and
                            r["criterion"] == crit and
                            (str(r["ttc_threshold_s"]) == thr or
                             (crit == "collision" and r["ttc_threshold_s"] == "")) and
                            r["alpha_threshold"] == alpha):
                        M[i, j] = float(r["n_H"])
                        T[i][j] = "%d" % int(r["n_H"])
                        break
        im = ax.imshow(M, cmap="YlOrRd", aspect="auto", vmin=0,
                       vmax=max(1, np.nanmax(M)) if not np.all(np.isnan(M)) else 1)
        ax.set_xticks(range(3)); ax.set_xticklabels(["%d%%" % int(float(a) * 100) for a in alphas])
        ax.set_yticks(range(len(row_labels))); ax.set_yticklabels(row_labels, fontsize=7.5)
        ax.set_xlabel("probability threshold alpha (H if Wilson lower >= alpha)")
        ax.set_title(title)
        for i in range(M.shape[0]):
            for j in range(M.shape[1]):
                if not np.isnan(M[i, j]):
                    ax.text(j, i, T[i][j], ha="center", va="center", fontsize=8,
                            color="black" if M[i, j] < 0.65 * np.nanmax(M) else "white")
        fig.colorbar(im, ax=ax, fraction=0.046, pad=0.04, label="number of H cells")
    fig.suptitle("Criterion x probability-threshold sensitivity: number of Wilson-confirmed high cells", fontsize=10)
    save(fig, "fig6_threshold_sensitivity")

    # ---------- Fig 7: TTC offline vs reference audit ----------
    au = read_csv("ttc_audit.csv")
    pts_x, pts_y, cols = [], [], []
    for r in au:
        if r["count_valid"] != "1" or r["ttc_quality"] != "ok":
            continue
        a = r["min_ttc_off"]; b = r["min_ttc_ref"]
        if a in ("", None) or b in ("", None):
            continue
        if a == "inf" or b == "inf":
            continue
        x, y = float(a), float(b)
        if x > 1.5 or y > 1.5:
            continue
        pts_x.append(x); pts_y.append(y)
        cols.append("#c0392b" if int(r["off_failure"]) == 1 else "#2471a3")
    fig, ax = plt.subplots(figsize=(5.6, 4.8))
    if pts_x:
        ax.scatter(pts_x, pts_y, s=12, c=cols, alpha=0.65, edgecolors="none")
    ax.plot([0, 1.5], [0, 1.5], "k--", lw=1)
    ax.axvspan(0.9, 1.1, color="#f1c40f", alpha=0.18, label="threshold boundary [0.9, 1.1] s")
    ax.axvline(1.0, color="#7f8c8d", ls=":", lw=1); ax.axhline(1.0, color="#7f8c8d", ls=":", lw=1)
    ax.set_xlim(0, 1.5); ax.set_ylim(0, 1.5)
    ax.set_xlabel("offline reconstructed min TTC (s)")
    ax.set_ylabel("truth-state reference min TTC (s)")
    ax.set_title("TTC audit: offline vs reference min TTC (valid new runs, <=1.5 s)")
    ax.legend(fontsize=7, frameon=False); ax.grid(True, alpha=0.2)
    save(fig, "fig7_ttc_audit")
    print("figures written to", FIG)


def wilson_local(k, n, z=1.96):
    if n <= 0:
        return (float("nan"), float("nan"))
    p = k / float(n)
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return max(0.0, c - h), min(1.0, c + h)


def label_local(k, n, alpha=0.20):
    if n <= 0:
        return "N"
    lo, hi = wilson_local(k, n)
    if lo >= alpha:
        return "H"
    if hi < alpha:
        return "L"
    return "U"


if __name__ == "__main__":
    main()
