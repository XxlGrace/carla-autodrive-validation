#!/usr/bin/env python3
"""V5-C publication figures. Usage: v5c_figs.py [fig1 fig2 ...]"""
import csv
import json
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
import matplotlib.colors as mcolors
import numpy as np

from v5c_common import (CFG, DT, OFF0, OUT, VE, VP, base_key, f, is_high,
                        is_potential, load_cells, NAN)
from v5c_style import (CLASS_C, INT, LEAD_C, PUB, RATE_CMAP, SLI, SUP,
                       VAD_C, VIEW, cells_by_model, save, style3d)

PUB = OUT + "/figures/publication"
SLI = OUT + "/figures/slices"
INT = OUT + "/figures/interactive"
SUP = OUT + "/figures/supplementary"
for d in (PUB, SLI, INT, SUP):
    os.makedirs(d, exist_ok=True)

CELLS = load_cells()
NEIGH = {
    "6": [(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)],
    "18": [(a, b, c) for a in (-1, 0, 1) for b in (-1, 0, 1) for c in (-1, 0, 1)
           if 0 < abs(a) + abs(b) + abs(c) <= 2],
    "26": [(a, b, c) for a in (-1, 0, 1) for b in (-1, 0, 1) for c in (-1, 0, 1)
           if (a, b, c) != (0, 0, 0)],
}


def comps(nodes, neigh):
    left = set(nodes)
    out = []
    while left:
        seed = left.pop()
        comp = {seed}
        stack = [seed]
        while stack:
            a = stack.pop()
            for d in neigh:
                b = (a[0] + d[0], a[1] + d[1], a[2] + d[2])
                if b in left:
                    left.remove(b)
                    comp.add(b)
                    stack.append(b)
        out.append(comp)
    return out


def base_index(k):
    return (VE.index(round(k[1], 3)), VP.index(round(k[2], 2)),
            DT.index(round(k[3], 3)))


def infeasible_base(m):
    out = []
    for v in VE:
        for vp in VP:
            for dt in DT:
                if dt < -OFF0[round(vp, 2)] - 1e-9:
                    out.append((v, vp, dt))
    return out


# ---------------- Figure 1: 3-D collision rate ----------------
def fig1():
    fig = plt.figure(figsize=(13.2, 6.0))
    sc = None
    for j, m in enumerate(("lead", "vad")):
        ax = fig.add_subplot(1, 2, j + 1, projection="3d")
        base = [c for c in CELLS.values() if c["model"] == m and c["n"] > 0
                and c["on_base_grid"] == "1"]
        ref = [c for c in CELLS.values() if c["model"] == m and c["n"] > 0
               and c["on_base_grid"] == "0"]
        sc = ax.scatter([c["v"] for c in base], [c["vp"] for c in base],
                        [c["dt"] for c in base], c=[c["rate"] for c in base],
                        cmap=RATE_CMAP, vmin=0, vmax=1,
                        s=[22 + 7 * min(c["n"], 20) for c in base],
                        edgecolors="k", linewidths=.3, depthshade=False)
        if ref:
            ax.scatter([c["v"] for c in ref], [c["vp"] for c in ref],
                       [c["dt"] for c in ref], c=[c["rate"] for c in ref],
                       cmap=RATE_CMAP, vmin=0, vmax=1, marker="D", s=20,
                       edgecolors="k", linewidths=.25, depthshade=False)
        inf = infeasible_base(m)
        ax.scatter([x[0] for x in inf], [x[1] for x in inf],
                   [x[2] for x in inf], marker="x", c="0.45", s=26)
        style3d(ax, m.upper() + " (%d base + %d refined cells)" % (len(base), len(ref)))
    cax = fig.add_axes([0.92, 0.25, 0.012, 0.5])
    cb = fig.colorbar(sc, cax=cax)
    cb.set_label("collision rate (0–100 %)")
    handles = [Line2D([], [], marker="o", ls="", color="0.4", label="base grid (0.5)"),
               Line2D([], [], marker="D", ls="", color="0.4", markersize=5,
                      label="refined point"),
               Line2D([], [], marker="x", ls="", color="0.45", label="infeasible")]
    fig.legend(handles=handles, loc="lower center", ncol=3, frameon=False)
    fig.suptitle("V5-C measured 3-D collision rate (no interpolation)", y=.99)
    fig.subplots_adjust(left=.02, right=.89, bottom=.07, top=.92, wspace=.04)
    save(fig, "fig1_3d_rate")
    # interactive HTML
    import plotly.graph_objects as go
    from plotly.subplots import make_subplots
    hf = make_subplots(rows=1, cols=2,
                       specs=[[{"type": "scene"}, {"type": "scene"}]],
                       subplot_titles=("LEAD", "VAD"))
    for j, m in enumerate(("lead", "vad")):
        cs = [c for c in CELLS.values() if c["model"] == m and c["n"] > 0]
        txt = ["v_e=%.2f vp=%.2f dt=%+.2f<br>%d/%d (%.0f%%) Wilson [%.2f, %.2f]<br>%s<br>%s"
               % (c["v"], c["vp"], c["dt"], c["k"], c["n"], 100 * c["rate"],
                  c["lo"], c["hi"], c["class20"], c["sources"]) for c in cs]
        hf.add_trace(go.Scatter3d(
            x=[c["v"] for c in cs], y=[c["vp"] for c in cs],
            z=[c["dt"] for c in cs], mode="markers",
            marker=dict(size=[4 + 2.2 * min(c["n"], 20) for c in cs],
                        color=[c["rate"] for c in cs], colorscale="RdYlGn_r",
                        cmin=0, cmax=1, line=dict(width=.4, color="black"),
                        symbol=["circle" if c["on_base_grid"] == "1" else "diamond"
                                for c in cs]),
            text=txt, hoverinfo="text", name=m.upper()), row=1, col=j + 1)
    for j in (1, 2):
        hf.update_scenes(xaxis_title="v_e (m/s)", yaxis_title="v_p (m/s)",
                         zaxis_title="dt (s)", row=1, col=j)
    hf.update_layout(title="V5-C 3-D collision rate (hover for k/n, Wilson)",
                     height=650, margin=dict(l=0, r=0, t=50, b=0))
    hf.write_html(os.path.join(INT, "fig1_3d_rate.html"),
                  include_plotlyjs=True)
    print("fig1 done")


# ---------------- Figure 2: high regions and components ----------------
def fig2():
    taus = (0.2, 0.5, 0.8)
    fig = plt.figure(figsize=(12.5, 15.5))
    cmap = plt.get_cmap("tab10")
    for i, tau in enumerate(taus):
        for j, m in enumerate(("lead", "vad")):
            ax = fig.add_subplot(3, 2, i * 2 + j + 1, projection="3d")
            base = [c for c in CELLS.values() if c["model"] == m
                    and c["n"] > 0 and c["on_base_grid"] == "1"]
            nodes = {base_index(base_key(m, c["v"], c["vp"], c["dt"]))
                     for c in base if is_high(c, tau)}
            cc = sorted(comps(nodes, NEIGH["26"]), key=len, reverse=True)
            comp_id = {}
            for ci, comp in enumerate(cc):
                for n in comp:
                    comp_id[n] = ci
            # edges inside components (26-neigh)
            ex, ey, ez = [], [], []
            for n in nodes:
                for d in NEIGH["26"]:
                    b = (n[0] + d[0], n[1] + d[1], n[2] + d[2])
                    if b in nodes and b > n:
                        ex += [VE[n[0]], VE[b[0]], np.nan]
                        ey += [VP[n[1]], VP[b[1]], np.nan]
                        ez += [DT[n[2]], DT[b[2]], np.nan]
            if ex:
                ax.plot(ex, ey, ez, color="0.55", lw=.6, zorder=1)
            oth = [c for c in base if base_index(base_key(m, c["v"], c["vp"], c["dt"])) not in nodes]
            if oth:
                ax.scatter([c["v"] for c in oth], [c["vp"] for c in oth],
                           [c["dt"] for c in oth], c="0.85", s=10,
                           depthshade=False)
            for ci, comp in enumerate(cc):
                xs = [VE[a] for a, b, c in comp]
                ys = [VP[b] for a, b, c in comp]
                zs = [DT[c] for a, b, c in comp]
                ax.scatter(xs, ys, zs, color=cmap(ci % 10), s=58,
                           edgecolors="k", linewidths=.35, depthshade=False,
                           label=("C%d (%d)" % (ci + 1, len(comp)) if ci < 6 else None))
            inf = infeasible_base(m)
            ax.scatter([x[0] for x in inf], [x[1] for x in inf],
                       [x[2] for x in inf], marker="x", c="0.45", s=18)
            for label, pt in (("A", (6.0, 1.5, -1.0)), ("B", (7.5, 1.5, -1.0))):
                if pt in [(c["v"], c["vp"], c["dt"]) for c in base]:
                    ax.text(pt[0], pt[1], pt[2], label, fontsize=10,
                            fontweight="bold")
            counts = []
            for rule in ("6", "18", "26"):
                ncomp = len(comps(nodes, NEIGH[rule]))
                counts.append("%s:%d" % (rule, ncomp))
            style3d(ax, "%s  τ=%.0f%%  high=%d  comps[%s]"
                    % (m.upper(), 100 * tau, len(nodes), " ".join(counts)))
            ax.set_zlim(-1.1, 1.6)
            if len(cc) > 1:
                ax.legend(fontsize=6, loc="upper left", frameon=False)
    fig.suptitle("V5-C base-grid confirmed high nodes, 26-neighbour links and "
                 "component counts (6/18/26 neighbourhoods)", y=.995)
    fig.subplots_adjust(left=.03, right=.97, bottom=.03, top=.96, hspace=.12,
                        wspace=.05)
    save(fig, "fig2a_components_3d")

    # voxel view at tau=0.2
    fig = plt.figure(figsize=(12.5, 5.6))
    for j, m in enumerate(("lead", "vad")):
        ax = fig.add_subplot(1, 2, j + 1, projection="3d")
        arr = np.zeros((len(VE), len(VP), len(DT)), dtype=bool)
        for v in VE:
            for vp in VP:
                for dt in DT:
                    c = CELLS.get((m, v, vp, dt))
                    if c and c["n"] > 0 and is_high(c, 0.2):
                        arr[VE.index(v), VP.index(vp), DT.index(dt)] = True
        fc = np.zeros(arr.shape + (4,))
        fc[:] = mcolors.to_rgba("#d62728", 0.55)
        ax.voxels(arr, facecolors=fc, edgecolors="0.3", linewidth=.3)
        ax.set_xticks(np.arange(len(VE)) + .5); ax.set_xticklabels(VE)
        ax.set_yticks(np.arange(len(VP)) + .5); ax.set_yticklabels(VP)
        ax.set_zticks(np.arange(len(DT)) + .5); ax.set_zticklabels(DT)
        ax.set_xlabel("v_e (m/s)"); ax.set_ylabel("v_p (m/s)")
        ax.set_zlabel("Δt (s)")
        ax.set_title("%s  τ=20%% (voxel = sampled cell)" % m.upper())
        ax.view_init(elev=VIEW[0], azim=VIEW[1])
    fig.suptitle("V5-C high-failure voxels (display of sampled cells, not a verified continuum)")
    fig.subplots_adjust(left=.03, right=.98, bottom=.05, top=.9, wspace=.05)
    save(fig, "fig2b_voxels_3d")
    print("fig2 done")


# ---------------- Figure 3: slices ----------------
def slice_matrix(m, axis, val):
    M, N, R, C = [], [], [], []
    if axis == "vp":
        rows, cols = VE, DT
        for v in rows:
            mr, nr = [], []
            for dt in cols:
                c = CELLS.get((m, v, val, dt))
                mr.append(c["rate"] if c and c["n"] else NAN)
                nr.append(c["n"] if c else 0)
            M.append(mr); N.append(nr)
        xl, yl = "Δt (s)", "v_e (m/s)"
        cl = ["%+g" % x for x in cols]; rl = ["%.1f" % x for x in rows]
    elif axis == "ve":
        rows, cols = VP, DT
        for vp in rows:
            mr, nr = [], []
            for dt in cols:
                c = CELLS.get((m, val, vp, dt))
                mr.append(c["rate"] if c and c["n"] else NAN)
                nr.append(c["n"] if c else 0)
            M.append(mr); N.append(nr)
        xl, yl = "Δt (s)", "v_p (m/s)"
        cl = ["%+g" % x for x in cols]; rl = ["%.1f" % x for x in rows]
    else:
        rows, cols = VE, VP
        for v in rows:
            mr, nr = [], []
            for vp in cols:
                c = CELLS.get((m, v, vp, val))
                mr.append(c["rate"] if c and c["n"] else NAN)
                nr.append(c["n"] if c else 0)
            M.append(mr); N.append(nr)
        xl, yl = "v_p (m/s)", "v_e (m/s)"
        cl = ["%.1f" % x for x in cols]; rl = ["%.1f" % x for x in rows]
    return np.array(M, float), np.array(N, int), rl, cl, xl, yl


def fig3():
    # small multiples per axis
    axes_conf = [("vp", VP, "v_p=%.1f m/s"),
                 ("ve", VE, "v_e=%.1f m/s"),
                 ("dt", DT, "Δt=%+.1f s")]
    for axis, vals, fmt in axes_conf:
        n = len(vals)
        fig, axs = plt.subplots(2, n, figsize=(2.35 * n + 1.0, 5.6),
                                squeeze=False)
        im = None
        for i, m in enumerate(("lead", "vad")):
            for j, val in enumerate(vals):
                ax = axs[i][j]
                M, N, rl, cl, xl, yl = slice_matrix(m, axis, val)
                im = ax.imshow(M, cmap=RATE_CMAP, vmin=0, vmax=1, aspect="auto")
                ax.set_xticks(range(len(cl))); ax.set_xticklabels(cl, fontsize=5.5,
                                                                 rotation=90)
                ax.set_yticks(range(len(rl))); ax.set_yticklabels(rl, fontsize=6)
                for a in range(M.shape[0]):
                    for b in range(M.shape[1]):
                        if math.isnan(M[a, b]):
                            ax.text(b, a, "–", ha="center", va="center",
                                    fontsize=5.5, color="0.45")
                        else:
                            ax.text(b, a, "%d/%d" % (round(M[a, b] * N[a, b]), N[a, b]),
                                    ha="center", va="center", fontsize=5.2)
                ax.set_title(("%s — " % m.upper()) + (fmt % val), fontsize=7.5)
                if i == 1:
                    ax.set_xlabel(xl, fontsize=6.5)
                if j == 0:
                    ax.set_ylabel(yl, fontsize=6.5)
        cax = fig.add_axes([0.92, 0.25, 0.012, 0.5])
        cb = fig.colorbar(im, cax=cax)
        cb.set_label("collision rate")
        fig.suptitle("V5-C base-grid slices along %s (k/n annotated; – untested)"
                     % {"vp": "v_p", "ve": "v_e", "dt": "Δt"}[axis],
                     fontsize=11)
        fig.subplots_adjust(left=.05, right=.9, bottom=.08, top=.9,
                            wspace=.28, hspace=.3)
        fig.savefig(os.path.join(SLI, "fig3_grid_%s.png" % axis), dpi=300,
                    bbox_inches="tight")
        fig.savefig(os.path.join(SLI, "fig3_grid_%s.pdf" % axis),
                    bbox_inches="tight")
        plt.close(fig)

    # stacked layers (bar3d tiles)
    for axis, vals, fmt, ax_names in (
            ("vp", VP, "v_p=%.1f", ("Δt (s)", "v_e (m/s)", "v_p layer")),
            ("ve", VE, "v_e=%.1f", ("Δt (s)", "v_p (m/s)", "v_e layer")),
            ("dt", DT, "Δt=%+.1f", ("v_p (m/s)", "v_e (m/s)", "Δt layer"))):
        fig = plt.figure(figsize=(13.5, 6.6))
        for j, m in enumerate(("lead", "vad")):
            ax = fig.add_subplot(1, 2, j + 1, projection="3d")
            for li, val in enumerate(vals):
                M, N, rl, cl, _, _ = slice_matrix(m, axis, val)
                # rows = y axis, cols = x axis; z = layer index
                for a in range(M.shape[0]):
                    for b in range(M.shape[1]):
                        z0 = li * 1.0
                        if math.isnan(M[a, b]):
                            if axis == "vp":
                                vv, vvp, ddt = VE[a], val, DT[b]
                            elif axis == "ve":
                                vv, vvp, ddt = val, VP[a], DT[b]
                            else:
                                vv, vvp, ddt = VE[a], VP[b], val
                            infeas = ddt < -OFF0[round(vvp, 2)] - 1e-9
                            col = mcolors.to_rgba("#8c8c8c" if infeas else "#e6e6e6",
                                                   .95 if infeas else .7)
                        else:
                            col = plt.get_cmap(RATE_CMAP)(M[a, b])
                        ax.bar3d(b, a, z0, 0.92, 0.92, 0.08, color=col,
                                 edgecolor="white", linewidth=.2, shade=False)
            ax.set_xticks([0.5 + i for i in range(len(cl))])
            ax.set_xticklabels(cl, fontsize=7)
            ax.set_yticks([0.5 + i for i in range(len(rl))])
            ax.set_yticklabels(rl, fontsize=7)
            ax.set_zticks([i * 1.0 + 0.5 for i in range(len(vals))])
            ax.set_zticklabels([fmt % v for v in vals], fontsize=7)
            ax.set_xlabel(ax_names[0]); ax.set_ylabel(ax_names[1])
            ax.set_zlabel(ax_names[2])
            ax.set_title(m.upper())
            ax.view_init(elev=24, azim=-52)
            ax.xaxis.pane.set_alpha(.05); ax.yaxis.pane.set_alpha(.05)
            ax.zaxis.pane.set_alpha(.05)
        sm = plt.cm.ScalarMappable(cmap=RATE_CMAP,
                                   norm=mcolors.Normalize(0, 1))
        cax = fig.add_axes([0.92, 0.25, 0.012, 0.5])
        cb = fig.colorbar(sm, cax=cax)
        cb.set_label("collision rate")
        fig.suptitle("V5-C stacked slices along %s (untested = light grey)"
                     % {"vp": "v_p", "ve": "v_e", "dt": "Δt"}[axis], y=.98)
        fig.subplots_adjust(left=.01, right=.9, bottom=.03, top=.92)
        save(fig, "fig3_stacked_%s" % axis)
    print("fig3 done")


# ---------------- Figure 4: VAD danger phase ----------------
def read_csv(name, base=OUT):
    p = os.path.join(base, name)
    return list(csv.DictReader(open(p))) if os.path.exists(p) else []


def parse_floats(s):
    return [float(x.replace("+", "")) for x in s.split()] if s.strip() else []


def fig4():
    rows = read_csv("c3_danger.csv")
    if not rows:
        print("fig4 skipped (no c3_danger.csv)")
        return
    fig = plt.figure(figsize=(7.4, 6.4))
    ax = fig.add_subplot(111, projection="3d")
    vad_base = [c for c in CELLS.values() if c["model"] == "vad"
                and c["on_base_grid"] == "1" and c["n"] > 0]
    ax.scatter([c["v"] for c in vad_base], [c["vp"] for c in vad_base],
               [c["dt"] for c in vad_base], c="0.86", s=9, depthshade=False)
    xs, ys, zs = [], [], []
    for r in rows:
        v, vp = float(r["v_e"]), float(r["vp"])
        pm = float(r["p_max"])
        bnd = int(r["boundary"])
        hi = int(r["peak_high"])
        for dt in parse_floats(r["argmax_dt"]):
            xs.append(v); ys.append(vp); zs.append(dt)
            ax.scatter([v], [vp], [dt], c=[pm], cmap=RATE_CMAP, vmin=0,
                       vmax=1, s=96, marker="^" if bnd else "o",
                       edgecolors="#b30000" if hi else "0.45",
                       linewidths=1.6 if hi else .8, depthshade=False)
    # guide lines only between measured pairs at the same v_p
    for vp in VP:
        rr = sorted([r for r in rows if abs(float(r["vp"]) - vp) < 1e-9],
                    key=lambda r: float(r["v_e"]))
        if len(rr) >= 2:
            gx = [float(r["v_e"]) for r in rr]
            gz = [sum(parse_floats(r["argmax_dt"])) /
                  len(parse_floats(r["argmax_dt"])) for r in rr]
            ax.plot(gx, [vp] * len(gx), gz, ls="--", lw=1.0, color="0.45")
    style3d(ax, "VAD danger phase Δt*(v_e, v_p)")
    ax.set_zlim(-0.2, 1.9)
    sm = plt.cm.ScalarMappable(cmap=RATE_CMAP,
                               norm=mcolors.Normalize(0, 1))
    cb = fig.colorbar(sm, ax=ax, fraction=.03, pad=.1)
    cb.set_label("p* (rate at Δt*)")
    handles = [Line2D([], [], marker="o", ls="", color="0.5",
                      markeredgecolor="#b30000", markeredgewidth=1.5,
                      label="argmax, Wilson-confirmed high"),
               Line2D([], [], marker="o", ls="", color="0.5",
                      markeredgecolor="0.45", label="argmax, not confirmed"),
               Line2D([], [], marker="^", ls="", color="0.5",
                      markeredgecolor="0.45", label="argmax at scan boundary"),
               Line2D([], [], ls="--", color="0.45",
                      label="guide line between measured pairs (same v_p)")]
    fig.legend(handles=handles, loc="lower center", ncol=2, frameon=False,
               fontsize=7)
    fig.subplots_adjust(left=.02, right=.88, bottom=.16, top=.95)
    save(fig, "fig4a_danger_phase_surface")

    # p_max surface (2-D heatmap)
    mat = np.full((len(VE), len(VP)), np.nan)
    highm = np.zeros_like(mat, dtype=bool)
    bndm = np.zeros_like(mat, dtype=bool)
    for r in rows:
        i = VE.index(round(float(r["v_e"]), 1))
        j = VP.index(round(float(r["vp"]), 2))
        mat[i, j] = float(r["p_max"])
        highm[i, j] = bool(int(r["peak_high"]))
        bndm[i, j] = bool(int(r["boundary"]))
    fig, ax = plt.subplots(figsize=(6.0, 4.8))
    im = ax.imshow(mat, cmap=RATE_CMAP, vmin=0, vmax=1, aspect="auto",
                   origin="lower")
    for i in range(len(VE)):
        for j in range(len(VP)):
            if math.isnan(mat[i, j]):
                ax.text(j, i, "not tested", ha="center", va="center",
                        fontsize=7, color="0.5")
            else:
                ax.text(j, i, "%.2f%s" % (mat[i, j], "*" if bndm[i, j] else ""),
                        ha="center", va="center", fontsize=8,
                        color="black" if highm[i, j] else "0.45",
                        fontweight="bold" if highm[i, j] else "normal")
    ax.set_xticks(range(len(VP))); ax.set_xticklabels(VP)
    ax.set_yticks(range(len(VE))); ax.set_yticklabels(VE)
    ax.set_xlabel("v_p (m/s)"); ax.set_ylabel("v_e (m/s)")
    ax.set_title("VAD maximum rate p*(v_e, v_p)\n"
                 "(gray = peak not Wilson-confirmed; * = boundary argmax)",
                 fontsize=9)
    fig.colorbar(im, ax=ax, fraction=.045, pad=.02)
    fig.tight_layout()
    save(fig, "fig4b_max_rate")

    # window widths (empirical and Wilson) and intervals
    emp = np.full_like(mat, np.nan)
    wil = np.full_like(mat, np.nan)
    for r in rows:
        i = VE.index(round(float(r["v_e"]), 1))
        j = VP.index(round(float(r["vp"]), 2))
        emp[i, j] = float(r["emp_width"])
        wil[i, j] = float(r["wilson_width"])
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.6), sharey=True)
    for ax, M, ttl in ((axes[0], emp, "empirical rate ≥ 20 % window"),
                       (axes[1], wil, "Wilson-high window")):
        im = ax.imshow(M, cmap="Blues", aspect="auto", origin="lower",
                       vmin=0, vmax=2.0)
        for i in range(len(VE)):
            for j in range(len(VP)):
                if not math.isnan(M[i, j]):
                    ax.text(j, i, "%.2f" % M[i, j], ha="center", va="center",
                            fontsize=7)
        ax.set_xticks(range(len(VP))); ax.set_xticklabels(VP)
        ax.set_yticks(range(len(VE))); ax.set_yticklabels(VE)
        ax.set_xlabel("v_p (m/s)")
        ax.set_title(ttl, fontsize=9)
    axes[0].set_ylabel("v_e (m/s)")
    fig.colorbar(im, ax=axes, fraction=.03, pad=.02,
                 label="discrete-grid width estimate (s)")
    fig.suptitle("VAD danger-window width (s, discrete 0.25 s grid estimate)",
                 fontsize=10)
    save(fig, "fig4c_window_width")

    # interval plot
    order = sorted(rows, key=lambda r: (float(r["v_e"]), float(r["vp"])))
    fig, ax = plt.subplots(figsize=(8.6, 8.0))
    for i, r in enumerate(order):
        y = len(order) - 1 - i
        emp_dt = parse_floats(r["dt_tested"])
        for dt in emp_dt:
            ax.plot([dt], [y], marker=".", color="0.75", ms=3)
        for lab, col, off in ((r["emp_window"], "#9ecae1", 0.18),
                              (r["wilson_window"], "#08519c", -0.18)):
            for iv in lab.split():
                a, b = [float(x.replace("[", "").replace("]", ""))
                        for x in iv.split(",")]
                ax.plot([a, b], [y + off, y + off], lw=3.2, color=col,
                        solid_capstyle="butt")
        for dt in parse_floats(r["argmax_dt"]):
            ax.plot([dt], [y], marker="o", ms=5, color="#d62728" if
                    int(r["peak_high"]) else "white", markeredgecolor="#b30000"
                    if r["peak_high"] == "1" else "0.4")
    ax.set_yticks(range(len(order)))
    ax.set_yticklabels(["v_e=%.1f, v_p=%.2f" % (float(r["v_e"]), float(r["vp"]))
                        for r in reversed(order)], fontsize=6.5)
    ax.set_xlabel("Δt (s)")
    ax.set_title("VAD danger windows: empirical (light) vs Wilson-high (dark); "
                 "dots = tested Δt, circles = argmax", fontsize=9)
    ax.grid(axis="x", alpha=.25)
    fig.tight_layout()
    save(fig, "fig4d_window_intervals")
    print("fig4 done")


# ---------------- Figure 5: LEAD local peak B ----------------
def fig5():
    # local grid from c4a_grid.csv or computed
    rows = read_csv("c4a_grid.csv")
    if not rows:
        print("fig5 skipped (no c4a_grid.csv)")
        return
    V = [7.375, 7.5, 7.625, 7.75]
    VPg = [1.25, 1.5, 1.75]
    DTg = [-1.0, -0.875, -0.75]
    grid = {(round(float(r["v_e"]), 3), round(float(r["vp"]), 2),
             round(float(r["dt"]), 3)): r for r in rows}
    fig = plt.figure(figsize=(14.0, 6.4))
    ax = fig.add_axes([0.0, 0.04, 0.43, 0.9], projection="3d")
    base = [c for c in CELLS.values() if c["model"] == "lead"
            and c["on_base_grid"] == "1" and c["n"] > 0
            and 6.9 <= c["v"] <= 8.1 and 1.0 <= c["vp"] <= 2.6
            and -1.05 <= c["dt"] <= 0.6]
    sc = ax.scatter([c["v"] for c in base], [c["vp"] for c in base],
                    [c["dt"] for c in base], c=[c["rate"] for c in base],
                    cmap=RATE_CMAP, vmin=0, vmax=1,
                    s=[26 + 7 * min(c["n"], 20) for c in base],
                    edgecolors="k", linewidths=.3, depthshade=False)
    fine = [r for r in rows if int(r["n"]) > 0]
    ax.scatter([float(r["v_e"]) for r in fine], [float(r["vp"]) for r in fine],
               [float(r["dt"]) for r in fine], c=[float(r["rate"]) if r["rate"] else 0
                                                  for r in fine],
               cmap=RATE_CMAP, vmin=0, vmax=1, marker="D", s=42,
               edgecolors="k", linewidths=.3, depthshade=False)
    c4b = read_csv("c4b_cells.csv")
    if c4b:
        ax.scatter([float(r["v"]) for r in c4b], [float(r["vp"]) for r in c4b],
                   [float(r["dt"]) for r in c4b],
                   c=[float(r["rate"]) for r in c4b], cmap=RATE_CMAP, vmin=0,
                   vmax=1, marker="s", s=70, edgecolors="k", linewidths=.4,
                   depthshade=False)
    for r in rows:
        if r["feasible"] == "0":
            ax.scatter([float(r["v_e"])], [float(r["vp"])], [float(r["dt"])],
                       marker="x", c="0.45", s=26)
    ax.text(7.5, 1.5, -1.0, "B", fontsize=12, fontweight="bold")
    ax.text(6.0, 1.5, -1.0, "A", fontsize=12, fontweight="bold", color="0.4")
    style3d(ax, "LEAD local region around B")
    ax.set_xlim(6.9, 8.1); ax.set_ylim(0.95, 2.65); ax.set_zlim(-1.1, 0.6)
    cax = fig.add_axes([0.44, 0.22, 0.011, 0.56])
    cb = fig.colorbar(sc, cax=cax)
    cb.set_label("collision rate")
    handles = [Line2D([], [], marker="o", ls="", color="0.5", label="base grid"),
               Line2D([], [], marker="D", ls="", color="0.5", markersize=5,
                      label="C4A fine grid (0.125/0.25/0.125)"),
               Line2D([], [], marker="s", ls="", color="0.5", label="C4B top-up cell"),
               Line2D([], [], marker="x", ls="", color="0.45", label="infeasible")]
    ax.legend(handles=handles, fontsize=6.5, loc="upper left", frameon=False)
    # panel 2: matrix of the local grid
    ax2 = fig.add_axes([0.575, 0.15, 0.355, 0.76])
    cols = [(vp, dt) for vp in VPg for dt in DTg]
    M = np.full((len(V), len(cols)), np.nan)
    for i, v in enumerate(V):
        for j, (vp, dt) in enumerate(cols):
            r = grid.get((v, vp, dt))
            if r and int(r["n"]) > 0:
                M[i, j] = float(r["rate"])
    im = ax2.imshow(M, cmap=RATE_CMAP, vmin=0, vmax=1, aspect="auto")
    for i, v in enumerate(V):
        for j, (vp, dt) in enumerate(cols):
            r = grid.get((v, vp, dt))
            if r is None or r["n"] == "0":
                ax2.text(j, i, "×" if r and r["feasible"] == "0" else "–",
                         ha="center", va="center", fontsize=8,
                         color="0.35" if r and r["feasible"] == "0" else "0.5")
            else:
                ax2.text(j, i, "%s/%s" % (r["n"] and r["k"], r["n"]),
                         ha="center", va="center", fontsize=7)
    ax2.axhline(1.5, color="k", lw=2.2)
    ax2.axhline(2.5, color="k", lw=1.0)
    ax2.set_xticks(range(len(cols)))
    ax2.set_xticklabels(["v_p%.2f\n%+.3f" % (vp, dt) for vp, dt in cols],
                        fontsize=6)
    ax2.set_yticks(range(len(V)))
    ax2.set_yticklabels(["%.3f" % v for v in V])
    ax2.set_ylabel("v_e (m/s)")
    ax2.set_title("C4A LEAD local grid (k/n; × infeasible)", fontsize=9)
    ax2.grid(axis="x", color="k", alpha=.15)
    cax2 = fig.add_axes([0.945, 0.22, 0.011, 0.56])
    fig.colorbar(im, cax=cax2)
    save(fig, "fig5_lead_B_zoom")
    print("fig5 done")


# ---------------- Figure 6: model comparison ----------------
def fig6():
    common = []
    keys = {k for k in CELLS if CELLS[k]["n"] > 0}
    seen = set()
    for k in sorted(keys):
        m, v, vp, dt = k
        if (v, vp, dt) in seen:
            continue
        cl = CELLS.get(("lead", v, vp, dt))
        cv = CELLS.get(("vad", v, vp, dt))
        if cl and cv and cl["n"] > 0 and cv["n"] > 0:
            seen.add((v, vp, dt))
            common.append((v, vp, dt, cl, cv))
    fig = plt.figure(figsize=(18, 6.0))
    cats = [("both high", "#9467bd", "D"), ("LEAD only high", LEAD_C, "o"),
            ("VAD only high", VAD_C, "^"), ("neither high", "0.82", "."),
            ("one high, other uncertain", "#f0c040", "s")]
    def cat_of(cl, cv):
        hl, hv = is_high(cl), is_high(cv)
        if hl and hv:
            return 0
        if hl and not hv:
            return 4 if cv["hi"] >= 0.2 else 1
        if hv and not hl:
            return 4 if cl["hi"] >= 0.2 else 2
        return 3
    for pi in range(3):
        ax = fig.add_subplot(1, 3, pi + 1, projection="3d")
        if pi < 2:
            m = "leaf" if pi == 0 else "vad"
            hi_cells = [(v, vp, dt) for v, vp, dt, cl, cv in common
                        if is_high(cl if m == "leaf" else cv)]
            col = LEAD_C if m == "leaf" else VAD_C
            oth = [(v, vp, dt) for v, vp, dt, cl, cv in common
                   if (v, vp, dt) not in set(hi_cells)]
            ax.scatter([p[0] for p in oth], [p[1] for p in oth],
                       [p[2] for p in oth], c="0.85", s=10, depthshade=False)
            ax.scatter([p[0] for p in hi_cells], [p[1] for p in hi_cells],
                       [p[2] for p in hi_cells], c=col, s=52,
                       edgecolors="k", linewidths=.3, depthshade=False)
            style3d(ax, ("LEAD high cells (%d)" if m == "leaf"
                         else "VAD high cells (%d)") % len(hi_cells))
        else:
            groups = [[], [], [], [], []]
            for v, vp, dt, cl, cv in common:
                groups[cat_of(cl, cv)].append((v, vp, dt))
            for gi, (lab, col, mk) in enumerate(cats):
                if not groups[gi]:
                    continue
                ax.scatter([p[0] for p in groups[gi]], [p[1] for p in groups[gi]],
                           [p[2] for p in groups[gi]], c=col, marker=mk,
                           s=46 if gi != 3 else 12, edgecolors="k",
                           linewidths=.25, depthshade=False, label=lab)
            style3d(ax, "Overlay (%d common cells)" % len(common))
            ax.legend(fontsize=6.5, loc="upper left", frameon=False)
    fig.suptitle("V5-C model comparison on common measured cells "
                 "(Wilson lower ≥ 20 % for 'high')", y=.99)
    fig.subplots_adjust(left=.01, right=.99, bottom=.05, top=.91, wspace=.02)
    save(fig, "fig6a_overlay")

    fig = plt.figure(figsize=(7.4, 6.2))
    ax = fig.add_subplot(111, projection="3d")
    ds = [cl["rate"] - cv["rate"] for v, vp, dt, cl, cv in common]
    sc = ax.scatter([p[0] for p in common], [p[1] for p in common],
                    [p[2] for p in common], c=ds, cmap="coolwarm", vmin=-1,
                    vmax=1, s=48, edgecolors="k", linewidths=.25,
                    depthshade=False)
    style3d(ax, "D = p_LEAD − p_VAD (common measured cells)")
    cb = fig.colorbar(sc, ax=ax, fraction=.03, pad=.1)
    cb.set_label("D (blue = VAD higher, red = LEAD higher)")
    save(fig, "fig6b_difference")
    # interactive overlay + difference
    try:
        import plotly.graph_objects as go
        from plotly.subplots import make_subplots
        hf = make_subplots(rows=1, cols=3,
                           specs=[[{"type": "scene"}] * 3],
                           subplot_titles=("LEAD high", "VAD high",
                                           "D = p_LEAD - p_VAD"))
        for pi, (m, ttl) in enumerate((("lead", "LEAD"), ("vad", "VAD"))):
            hi = [(v, vp, dt) for v, vp, dt, cl, cv in common
                  if is_high(cl if m == "lead" else cv)]
            hf.add_trace(go.Scatter3d(
                x=[p[0] for p in hi], y=[p[1] for p in hi],
                z=[p[2] for p in hi], mode="markers",
                marker=dict(size=5, color=LEAD_C if m == "lead" else VAD_C,
                            line=dict(width=.3, color="black")),
                text=["%s: v_e=%.2f vp=%.2f dt=%+.2f" % (ttl, p[0], p[1], p[2])
                      for p in hi], hoverinfo="text", name=ttl + " high"),
                row=1, col=pi + 1)
        txt = ["v_e=%.2f vp=%.2f dt=%+.2f<br>LEAD %d/%d (%.2f)<br>VAD %d/%d (%.2f)<br>D=%+.2f"
               % (v, vp, dt, cl["k"], cl["n"], cl["rate"], cv["k"], cv["n"],
                  cv["rate"], cl["rate"] - cv["rate"])
               for v, vp, dt, cl, cv in common]
        hf.add_trace(go.Scatter3d(
            x=[p[0] for p in common], y=[p[1] for p in common],
            z=[p[2] for p in common], mode="markers",
            marker=dict(size=5, color=ds, colorscale="RdBu_r", cmin=-1,
                        cmax=1, line=dict(width=.3, color="black")),
            text=txt, hoverinfo="text", name="D"), row=1, col=3)
        for j in (1, 2, 3):
            hf.update_scenes(xaxis_title="v_e", yaxis_title="vp",
                             zaxis_title="dt", row=1, col=j)
        hf.update_layout(title="V5-C model comparison (hover for k/n, rate, D)",
                         height=620)
        hf.write_html(os.path.join(INT, "fig6_overlay.html"),
                      include_plotlyjs=True)
    except Exception as e:
        print("fig6 html skipped", e)
    print("fig6 done")


# ---------------- Figure 7: resolution & discovery ----------------
def fig7():
    cov = read_csv("resolution_coverage.csv")
    yld = read_csv("refinement_yields.csv")
    fig, axes = plt.subplots(1, 2, figsize=(13, 4.6))
    designs = ["1-D lines", "all 2-D planes", "3-D coarse (V5)", "3-D refined (V5-C)"]
    x = np.arange(len(designs))
    ax = axes[0]
    for k, (ref, col) in enumerate((("base_coarse", "#6baed6"),
                                    ("all_refined", "#08306b"))):
        vals = []
        for d in designs:
            r = [z for z in cov if z["reference"] == ref and z["design"] == d]
            vals.append(float(r[0]["R"]) if r else 0)
        ax.bar(x + (k - 0.5) * 0.36, vals, width=.34, color=col,
               label=ref.replace("_", " "))
    ax.set_xticks(x); ax.set_xticklabels(["1-D", "2-D", "3-D coarse", "3-D refined"],
                                         fontsize=8)
    ax.set_ylim(0, 1.05); ax.set_ylabel("fraction of high cells covered")
    ax.set_title("Coverage of 3-D high cells (τ=20 %)", fontsize=9)
    ax.legend(fontsize=7); ax.grid(axis="y", alpha=.25)
    ax = axes[1]
    if yld:
        sets = [r["set"] for r in yld]
        hv = [int(r["high_cells"]) for r in yld]
        per = [float(r["high_per_100_runs"]) for r in yld]
        ax.barh(range(len(sets)), per, color="#74c476")
        ax.set_yticks(range(len(sets)))
        ax.set_yticklabels(["%s (%d high / %s runs)" % (s, h, n) for s, h, n in
                            zip(sets, hv, [r["valid_runs"] for r in yld])],
                           fontsize=7)
        ax.set_xlabel("new high cells per 100 valid runs")
        ax.set_title("Refined-stage yield (descriptive; budgets differ)",
                     fontsize=9)
        ax.grid(axis="x", alpha=.25)
    fig.suptitle("V5-C discovery capability by dimensionality and resolution",
                 fontsize=10)
    fig.tight_layout()
    save(fig, "fig7_resolution_coverage")
    print("fig7 done")


# ---------------- Supplementary: C2 offset grid ----------------
def figS1():
    rows = read_csv("c2_cells.csv")
    if not rows:
        return
    fig = plt.figure(figsize=(13, 5.8))
    labs = [("not_high", "0.8", "o", "not high"),
            ("extension", "#2ca02c", "o", "extension (corner high)"),
            ("isolated_high_zero_corners", "#d62728", "D", "isolated high (all corners 0)"),
            ("isolated_high_weak_corners", "#ff7f0e", "D", "isolated high (weak corners)"),
            ("hole", "#9467bd", "s", "hole (corners high, center 0)")]
    for j, m in enumerate(("lead", "vad")):
        ax = fig.add_subplot(1, 2, j + 1, projection="3d")
        rr = [r for r in rows if r["model"] == m]
        for key, col, mk, lab in labs:
            ss = [r for r in rr if r["label"] == key]
            if not ss:
                continue
            ax.scatter([float(r["v"]) for r in ss], [float(r["vp"]) for r in ss],
                       [float(r["dt"]) for r in ss],
                       c=[float(r["rate"]) for r in ss] if key != "not_high" else col,
                       cmap=RATE_CMAP, vmin=0, vmax=1, marker=mk,
                       s=38 if key == "not_high" else 70, edgecolors="k",
                       linewidths=.3, depthshade=False, label=lab)
        style3d(ax, m.upper() + " — C2 offset grid (n=%d)" % len(rr))
        ax.legend(fontsize=6, loc="upper left", frameon=False)
    fig.suptitle("V5-C2 offset-grid cells: classification against the 8 base-grid corners",
                 y=.99)
    fig.subplots_adjust(left=.02, right=.98, bottom=.05, top=.92, wspace=.02)
    save(fig, "figS1_c2_offset_map")
    print("figS1 done")


FIGS = {"fig1": fig1, "fig2": fig2, "fig3": fig3, "fig4": fig4, "fig5": fig5,
        "fig6": fig6, "fig7": fig7, "figS1": figS1}

if __name__ == "__main__":
    todo = sys.argv[1:] or list(FIGS)
    for name in todo:
        try:
            FIGS[name]()
        except Exception as e:
            import traceback
            traceback.print_exc()
            print("FIG ERROR", name, e)
