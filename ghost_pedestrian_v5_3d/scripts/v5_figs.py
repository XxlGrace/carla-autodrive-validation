#!/usr/bin/env python3
"""V5-B figures: 3-D maps, 34 slices, danger ridge, motion, overlap, coverage."""
import csv
import json
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
import numpy as np

from v5_common import (DT, NEIGH, OUT, VE, VP, cell_index, comps, f,
                       is_high, load_cells, load_runs, NAN)

FIG = OUT + "/figures"
CELLS = load_cells()
RUNS = load_runs()
MODELS = ("lead", "vad")
COL = {"lead": "#1f77b4", "vad": "#d62728"}


def cell(m, v, vp, dt):
    return CELLS[(m, round(v, 3), round(vp, 2), round(dt, 3))]


def rate(c):
    return c["rate"] if c["n"] > 0 else NAN


def scatter3d(ax, m, mode):
    xs, ys, zs, cs, ss, tt = [], [], [], [], [], []
    for v in VE:
        for vp in VP:
            for dt in DT:
                c = cell(m, v, vp, dt)
                if c["n"] == 0:
                    continue
                xs.append(v); ys.append(vp); zs.append(dt)
                if mode == "rate":
                    cs.append(rate(c))
                else:
                    cs.append({"high": "#d62728", "uncertain": "#ff7f0e",
                               "low": "#2ca02c"}.get(c["class20"], "#7f7f7f"))
                ss.append(18 + 6 * c["n"])
                tt.append("%s\nv_e=%.1f vp=%.1f dt=%+.1f\n%d/%d %s"
                          % (m, v, vp, dt, c["k"], c["n"], c["class20"]))
    if mode == "rate":
        sc = ax.scatter(xs, ys, zs, c=cs, s=ss, cmap="RdYlGn_r", vmin=0,
                        vmax=1, edgecolors="k", linewidths=.3)
        return sc
    ax.scatter(xs, ys, zs, c=cs, s=ss, edgecolors="k", linewidths=.3)
    ux, uy, uz = [], [], []
    for v in VE:
        for vp in VP:
            for dt in DT:
                c = cell(m, v, vp, dt)
                if c["n"] == 0 and c["feas"]:
                    ux.append(v); uy.append(vp); uz.append(dt)
    ax.scatter(ux, uy, uz, c="0.75", s=5, alpha=.6, marker=".")
    return None


def infeasible(ax, m):
    xs, ys, zs = [], [], []
    for v in VE:
        for vp in VP:
            for dt in DT:
                c = cell(m, v, vp, dt)
                if not c["feas"]:
                    xs.append(v); ys.append(vp); zs.append(dt)
    ax.scatter(xs, ys, zs, marker="x", c="0.55", s=28, alpha=.8)


def save3d(mode, fname):
    fig = plt.figure(figsize=(12.6, 5.6))
    ax = fig.add_subplot(111, projection="3d")
    sc = None
    for m in MODELS:
        pass
    ax.remove()
    for i, m in enumerate(MODELS):
        ax = fig.add_subplot(1, 2, i + 1, projection="3d")
        sc = scatter3d(ax, m, mode)
        infeasible(ax, m)
        ax.set_xlabel("v_e (m/s)", fontsize=8)
        ax.set_ylabel("v_p (m/s)", fontsize=8)
        ax.set_zlabel("Δt (s)", fontsize=8)
        ax.set_title(m.upper(), fontsize=9)
        ax.tick_params(labelsize=7)
        ax.view_init(elev=22, azim=-58)
    if sc is not None:
        cax = fig.add_axes([0.925, 0.22, 0.012, 0.55])
        cb = fig.colorbar(sc, cax=cax)
        cb.set_label("collision rate")
    else:
        fig.legend(handles=[Line2D([], [], marker="o", ls="", color="#d62728",
                                   label="high (Wilson lower >= 20%)"),
                            Line2D([], [], marker="o", ls="", color="#ff7f0e",
                                   label="uncertain"),
                            Line2D([], [], marker="o", ls="", color="#2ca02c",
                                   label="low"),
                            Line2D([], [], marker="x", ls="", color="0.55",
                                   label="infeasible")],
                   loc="lower center", ncol=4, fontsize=7)
    fig.suptitle("V5 3-D %s" % ("collision rate" if mode == "rate"
                                else "Wilson classification"), fontsize=10)
    fig.subplots_adjust(left=.03, right=.90, bottom=.08, top=.90, wspace=.04)
    fig.savefig(FIG + "/" + fname, dpi=160)
    plt.close(fig)
    print("wrote", fname)


save3d("rate", "v5_3d_rate.png")
save3d("class", "v5_3d_class.png")


def slice_matrix(m, axis, value):
    if axis == "vp":
        return (np.array([[rate(cell(m, v, value, dt)) for dt in DT]
                          for v in VE]),
                [cell(m, v, value, dt)["n"] for v in VE for dt in DT],
                VE, DT, "Δt (s)", "v_e (m/s)")
    if axis == "ve":
        return (np.array([[rate(cell(m, value, vp, dt)) for dt in DT]
                          for vp in VP]),
                [cell(m, value, vp, dt)["n"] for vp in VP for dt in DT],
                VP, DT, "Δt (s)", "v_p (m/s)")
    return (np.array([[rate(cell(m, v, vp, value)) for vp in VP]
                      for v in VE]),
            [cell(m, v, vp, value)["n"] for v in VE for vp in VP],
            VE, VP, "v_p (m/s)", "v_e (m/s)")


def slice_fig(m, axis, value, fname):
    M, ns, rows, cols, xl, yl = slice_matrix(m, axis, value)
    fig, ax = plt.subplots(figsize=(5.6, 4.4))
    im = ax.imshow(M, cmap="RdYlGn_r", vmin=0, vmax=1, aspect="auto")
    ax.set_xticks(range(len(cols)))
    fmt = (lambda c: "%+g" % c) if axis in ("vp", "ve") else (lambda c: "%.1f" % c)
    ax.set_xticklabels([fmt(c) for c in cols], fontsize=8)
    ax.set_yticks(range(len(rows)))
    if axis == "vp":
        ax.set_yticklabels(["%.1f" % r for r in rows], fontsize=8)
    elif axis == "ve":
        ax.set_yticklabels(["%.1f" % r for r in rows], fontsize=8)
    else:
        ax.set_yticklabels(["%.1f" % r for r in rows], fontsize=8)
    ax.set_xlabel(xl, fontsize=9)
    ax.set_ylabel(yl, fontsize=9)
    label = {"vp": "v_p=%.1f m/s" % value, "ve": "v_e=%.1f m/s" % value,
             "dt": "Δt=%+.1f s" % value}[axis]
    ax.set_title("%s — %s" % (m.upper(), label), fontsize=10)
    for i in range(M.shape[0]):
        for j in range(M.shape[1]):
            v = M[i, j]
            if math.isnan(v):
                ax.text(j, i, "–", ha="center", va="center", fontsize=7,
                        color="0.4")
            else:
                ax.text(j, i, "%d/%d" % (round(v * ns[i * len(cols) + j]),
                                         ns[i * len(cols) + j]),
                        ha="center", va="center", fontsize=6.5)
    fig.colorbar(im, ax=ax, fraction=.045, pad=.02)
    fig.tight_layout()
    fig.savefig(FIG + "/" + fname, dpi=150)
    plt.close(fig)


for m in MODELS:
    for vp in VP:
        slice_fig(m, "vp", vp, "v5_slice_vp%g_%s.png" % (vp, m))
    for v in VE:
        slice_fig(m, "ve", v, "v5_slice_ve%g_%s.png" % (v, m))
    for dt in DT:
        slice_fig(m, "dt", dt, "v5_slice_dt%s_%s.png" % (
            ("p" if dt >= 0 else "m") + ("%g" % abs(dt)).replace(".", "p"), m))
print("slices done")

# danger ridge
fig, axes = plt.subplots(1, 2, figsize=(11, 4.6), sharey=True)
for ax, m in zip(axes, MODELS):
    cmap = plt.get_cmap("viridis")
    for k, v in enumerate(VE):
        xs, ys = [], []
        for vp in VP:
            rs = [dt for dt in DT if cell(m, v, vp, dt)["n"] > 0]
            if not rs:
                continue
            mx = max(rate(cell(m, v, vp, dt)) for dt in rs)
            if mx < 0.2:
                continue
            for dt in rs:
                if abs(rate(cell(m, v, vp, dt)) - mx) < 1e-9:
                    xs.append(vp + (k - 2.5) * 0.045); ys.append(dt)
        ax.scatter(xs, ys, s=46, color=cmap(k / (len(VE) - 1.0)),
                   label="v_e=%.1f" % v, edgecolors="k", linewidths=.3,
                   alpha=.9)
    ax.set_xlabel("v_p (m/s)")
    ax.set_ylabel("argmax Δt (s)")
    ax.set_title("%s (cells with max rate >= 20%%)" % m.upper(), fontsize=9)
    ax.set_yticks(DT)
    ax.grid(alpha=.2)
    ax.legend(fontsize=7, ncol=2)
fig.suptitle("V5 danger-phase ridge: Δt* = argmax rate (all ties shown)",
             fontsize=10)
fig.tight_layout()
fig.savefig(FIG + "/v5_danger_ridge.png", dpi=170)
plt.close(fig)

# slice movement
fig, axes = plt.subplots(2, 3, figsize=(12, 6.4))
for j, axis in enumerate(("vp", "ve", "dt")):
    vals = {"vp": VP, "ve": VE, "dt": DT}[axis]
    for m in MODELS:
        ns, cents = [], []
        for val in vals:
            M, _, _, _, _, _ = slice_matrix(m, axis, val)
            high = [(i, k) for i in range(M.shape[0]) for k in range(M.shape[1])
                    if not math.isnan(M[i, k]) and M[i, k] >= 0.2]
            ns.append(len(high))
            cents.append(np.mean([k for i, k in high]) if high else NAN)
        axes[0][j].plot(range(len(vals)), ns, "o-", color=COL[m], label=m.upper())
        axes[1][j].plot(range(len(vals)), cents, "o-", color=COL[m],
                        label=m.upper())
    axes[0][j].set_xticks(range(len(vals)))
    axes[0][j].set_xticklabels(["%g" % x for x in vals], fontsize=8)
    axes[0][j].set_title("n(rate>=20%%) vs %s" % axis, fontsize=9)
    axes[1][j].set_xticks(range(len(vals)))
    axes[1][j].set_xticklabels(["%g" % x for x in vals], fontsize=8)
    axes[1][j].set_title("centroid column vs %s" % axis, fontsize=9)
    for a in (axes[0][j], axes[1][j]):
        a.grid(alpha=.2)
        a.legend(fontsize=7)
fig.suptitle("V5 slice movement", fontsize=10)
fig.tight_layout()
fig.savefig(FIG + "/v5_slice_movement.png", dpi=170)
plt.close(fig)

# overlap difference
rows = list(csv.DictReader(open(OUT + "/overlap_cells.csv")))
fig = plt.figure(figsize=(6.4, 5.4))
ax = fig.add_subplot(111, projection="3d")
xs = [float(r["v_e"]) for r in rows]
ys = [float(r["vp"]) for r in rows]
zs = [float(r["dt"]) for r in rows]
cs = [float(r["D"]) for r in rows]
sc = ax.scatter(xs, ys, zs, c=cs, cmap="coolwarm", vmin=-1, vmax=1, s=42,
                edgecolors="k", linewidths=.3)
ax.set_xlabel("v_e (m/s)")
ax.set_ylabel("v_p (m/s)")
ax.set_zlabel("Δt (s)")
ax.set_title("V5 model difference D = p_LEAD - p_VAD", fontsize=9)
fig.colorbar(sc, ax=ax, fraction=.04, pad=.02)
ax.view_init(elev=22, azim=-58)
fig.tight_layout()
fig.savefig(FIG + "/v5_overlap_diff.png", dpi=170)
plt.close(fig)

# connected components (confirmed high, 26-neighbourhood)
fig = plt.figure(figsize=(12.6, 5.6))
for j, m in enumerate(MODELS):
    ax = fig.add_subplot(1, 2, j + 1, projection="3d")
    bx, by, bz = [], [], []
    for k, c in CELLS.items():
        if c["model"] == m and c["n"] > 0:
            i = cell_index(k)
            bx.append(VE[i[0]]); by.append(VP[i[1]]); bz.append(DT[i[2]])
    ax.scatter(bx, by, bz, c="0.85", s=8, depthshade=False)
    nodes = {cell_index(k) for k, c in CELLS.items()
             if c["model"] == m and is_high(c)}
    cc = sorted(comps(nodes, NEIGH["26"]), key=len, reverse=True)
    cmap = plt.get_cmap("tab10")
    for i, comp in enumerate(cc):
        xs = [VE[a] for a, b, c in comp]
        ys = [VP[b] for a, b, c in comp]
        zs = [DT[c] for a, b, c in comp]
        ax.scatter(xs, ys, zs, color=cmap(i % 10), s=64,
                   edgecolors="k", linewidths=.3,
                   label="C%d (%d)" % (i + 1, len(comp)) if i < 8 else None)
    ia = cell_index((m, 6.0, 1.5, -1.0))
    ib = cell_index((m, 7.5, 1.5, -1.0))
    for label, node in (("A", ia), ("B", ib)):
        ax.text(VE[node[0]], VP[node[1]], DT[node[2]], label,
                fontsize=9, weight="bold", color="black")
    ax.set_xlabel("v_e (m/s)", fontsize=8)
    ax.set_ylabel("v_p (m/s)", fontsize=8)
    ax.set_zlabel("Δt (s)", fontsize=8)
    ax.set_title("%s — %d components (26-neigh, tau=20%%)" % (m.upper(), len(cc)),
                 fontsize=9)
    ax.tick_params(labelsize=7)
    ax.view_init(elev=22, azim=-58)
    ax.legend(fontsize=6, loc="upper left")
fig.suptitle("V5 confirmed high-failure components", fontsize=10)
fig.subplots_adjust(left=.03, right=.98, bottom=.06, top=.90, wspace=.04)
fig.savefig(FIG + "/v5_components.png", dpi=160)
plt.close(fig)

# model overlay of high cells
fig = plt.figure(figsize=(6.8, 5.8))
ax = fig.add_subplot(111, projection="3d")
both, lo, vo, none = [], [], [], []
for v in VE:
    for vp in VP:
        for dt in DT:
            cl, cv = cell("lead", v, vp, dt), cell("vad", v, vp, dt)
            if cl["n"] == 0 or cv["n"] == 0:
                continue
            p = (v, vp, dt)
            if is_high(cl) and is_high(cv):
                both.append(p)
            elif is_high(cl):
                lo.append(p)
            elif is_high(cv):
                vo.append(p)
            else:
                none.append(p)
for pts, col, mk, lab, ss in (
        (none, "0.8", "o", "neither high", 10),
        (both, "#9467bd", "D", "both high", 46),
        (lo, "#1f77b4", "o", "LEAD only", 42),
        (vo, "#d62728", "^", "VAD only", 42)):
    if pts:
        ax.scatter([p[0] for p in pts], [p[1] for p in pts],
                   [p[2] for p in pts], c=col, marker=mk, s=ss,
                   edgecolors="k", linewidths=.25, label=lab)
ax.set_xlabel("v_e (m/s)"); ax.set_ylabel("v_p (m/s)"); ax.set_zlabel("Δt (s)")
ax.set_title("V5 high-failure overlap (Wilson lower >= 20%)", fontsize=9)
ax.legend(fontsize=7)
ax.view_init(elev=22, azim=-58)
fig.tight_layout()
fig.savefig(FIG + "/v5_overlay.png", dpi=170)
plt.close(fig)

# coverage bars
rows = list(csv.DictReader(open(OUT + "/coverage_comparison.csv")))
fig, axes = plt.subplots(1, 2, figsize=(11, 4.2), sharey=True)
schemes = ["1-D lines", "all 2-D planes", "3-D reference"]
for ax, m in zip(axes, MODELS):
    for tau, col in ((0.2, "#1f77b4"), (0.5, "#ff7f0e")):
        rr = [r for r in rows if r["model"] == m and abs(float(r["tau"]) - tau) < 1e-9]
        R = [float(r["R"]) for s in schemes for r in rr if r["scheme"] == s]
        Ri = [float(r["R_ident"]) for s in schemes for r in rr if r["scheme"] == s]
        x = np.arange(len(schemes))
        ax.bar(x + (0.18 if tau == 0.5 else -0.18), R, width=.34, color=col,
               alpha=.85, label="covered τ=%.1f" % tau)
        ax.bar(x + (0.18 if tau == 0.5 else -0.18), Ri, width=.34, color=col,
               alpha=.45, hatch="//", label="identified τ=%.1f" % tau)
    ax.set_xticks(np.arange(len(schemes)))
    ax.set_xticklabels(schemes, fontsize=8)
    ax.set_ylim(0, 1.05)
    ax.set_title(m.upper(), fontsize=9)
    ax.grid(alpha=.2, axis="y")
    ax.legend(fontsize=6.5)
fig.suptitle("V5 low-dimensional coverage of 3-D high cells", fontsize=10)
fig.tight_layout()
fig.savefig(FIG + "/v5_coverage.png", dpi=170)
plt.close(fig)

# trajectories
PICKS = [("lead", 6.0, 1.5, -1.0), ("lead", 7.5, 1.5, -0.5),
         ("vad", 7.5, 1.5, 1.0), ("vad", 8.0, 3.0, 0.0)]
fig, axes = plt.subplots(2, 2, figsize=(11, 6.4))
for ax, (m, v, vp, dt) in zip(axes.flat, PICKS):
    rs = [r for r in RUNS if r["model"] == m and r["valid"] == "1"
          and r["grid"] == "1" and abs(f(r["v_target"]) - v) < 1e-9
          and abs(f(r["vp"]) - vp) < 1e-9
          and abs(f(r["delta_t_target"]) - dt) < 1e-9]
    rs.sort(key=lambda r: (r.get("collision_pedestrian") != "1",
                           r["run_id"]))
    if not rs:
        ax.set_title("no run", fontsize=8)
        continue
    r = rs[0]
    ts, vs = [], []
    try:
        for ln in open(r["trace_path"]):
            d = json.loads(ln)
            ts.append(d["t"]); vs.append(d["ego_speed"])
    except Exception as e:
        ax.set_title("trace missing", fontsize=8)
        continue
    ax.plot(ts, vs, lw=1.1, color=COL[m])
    th = f(r.get("t_handover"))
    if th is not None:
        ax.axvline(th, color="0.5", ls="--", lw=.8)
    ct = f(r.get("collision_first_time"))
    if r.get("collision_pedestrian") == "1" and ct is not None:
        ax.axvline(ct, color="red", ls=":", lw=.9)
    ax.set_title("%s v_e=%.1f vp=%.1f dt=%+.1f — %s" %
                 (m.upper(), v, vp, dt, r.get("termination_reason")),
                 fontsize=8)
    ax.set_xlabel("t (s)", fontsize=8)
    ax.set_ylabel("ego speed (m/s)", fontsize=8)
    ax.grid(alpha=.2)
fig.suptitle("V5 representative trajectories", fontsize=10)
fig.tight_layout()
fig.savefig(FIG + "/v5_trajectories.png", dpi=170)
plt.close(fig)

# interactive HTML
try:
    import plotly.graph_objects as go
    from plotly.subplots import make_subplots
    fig = make_subplots(rows=1, cols=2,
                        specs=[[{"type": "scene"}, {"type": "scene"}]],
                        subplot_titles=("LEAD", "VAD"))
    for j, m in enumerate(MODELS):
        xs, ys, zs, cs, ss, tt = [], [], [], [], [], []
        for v in VE:
            for vp in VP:
                for dt in DT:
                    c = cell(m, v, vp, dt)
                    if c["n"] == 0:
                        continue
                    xs.append(v); ys.append(vp); zs.append(dt)
                    cs.append(rate(c)); ss.append(6 + 2 * c["n"])
                    tt.append("v_e=%.1f<br>vp=%.1f<br>dt=%+.1f<br>%d/%d (%.2f)<br>%s"
                              % (v, vp, dt, c["k"], c["n"], rate(c),
                                 c["class20"]))
        fig.add_trace(go.Scatter3d(x=xs, y=ys, z=zs, mode="markers",
                                   marker=dict(size=ss, color=cs,
                                               colorscale="RdYlGn_r",
                                               cmin=0, cmax=1,
                                               line=dict(width=.5,
                                                         color="black")),
                                   text=tt, hoverinfo="text",
                                   name=m.upper()), row=1, col=j + 1)
    fig.update_scenes(xaxis_title="v_e", yaxis_title="vp",
                      zaxis_title="dt", row=1, col=1)
    fig.update_scenes(xaxis_title="v_e", yaxis_title="vp",
                      zaxis_title="dt", row=1, col=2)
    fig.update_layout(title="V5 3-D collision rate (hover for counts)",
                      height=620)
    fig.write_html(OUT + "/v5_3d_rate.html", include_plotlyjs=True)
    print("wrote html")
except Exception as e:
    print("html failed", e)
print("FIGS DONE")
