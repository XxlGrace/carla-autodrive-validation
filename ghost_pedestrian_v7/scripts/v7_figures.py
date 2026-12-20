#!/usr/bin/env python3
"""V7 final figures from analysis payload."""
import os, sys, csv, json, math, collections, pickle
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch, Rectangle
from mpl_toolkits.mplot3d import Axes3D  # noqa

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
V7 = REPO + "/ghost_pedestrian_v7"
OUT = V7 + "/results"; FIG = OUT + "/figures"
os.makedirs(FIG, exist_ok=True)
plt.rcParams.update({"font.size": 8.0, "axes.titlesize": 9.0, "axes.labelsize": 8.0,
                     "legend.fontsize": 6.5, "pdf.fonttype": 42, "ps.fonttype": 42,
                     "figure.dpi": 150})
COL = {"H": "#c0392b", "L": "#2471a3", "U": "#7f8c8d", "N": "#bdc3c7"}
MK = {"H": "o", "L": "s", "U": "o", "N": "x"}
COL2 = {"both_H": "#8e44ad", "LEAD_only_H": "#c0392b", "VAD_only_H": "#2471a3",
        "opposite_HL": "#e67e22", "L_present": "#27ae60", "UU_other": "#bdc3c7"}

def wilson(k, n, z=1.96):
    if n <= 0: return (float("nan"), float("nan"))
    p = k/float(n); d = 1 + z*z/n; c = (p + z*z/(2*n))/d
    h = z*math.sqrt(p*(1-p)/n + z*z/(4*n*n))/d
    return max(0.0, c-h), min(1.0, c+h)

def base_marker(ax, p, label, sl=1, alpha=1.0, edge=True, size_scale=1.0):
    c = COL[label]; m = MK[label]
    s = (85 if label == "H" else (75 if label == "L" else 42)) * size_scale
    ax.scatter([p[0]], [p[1]], marker=m, s=s,
               facecolor=(c if label != "U" else "none"), edgecolor=c,
               linewidth=0.9 if label == "U" else 0.35, alpha=alpha, zorder=2)
    if edge and label in ("H", "L"):
        ax.scatter([p[0]], [p[1]], marker=m, s=s, facecolor="none", edgecolor="black",
                   linewidth=0.9, zorder=4)

def legend_handles(extra_src=True):
    h = [Line2D([0], [0], marker="o", color=COL["H"], ls="none", ms=7, label="H (Wilson lo >= 0.20)"),
         Line2D([0], [0], marker="s", color=COL["L"], ls="none", ms=6, label="L (Wilson hi < 0.20)"),
         Line2D([0], [0], marker="o", mfc="white", mec=COL["U"], color=COL["U"], ls="none", ms=7, label="U (uncertain)"),
         Line2D([0], [0], marker="x", color="#444444", ls="none", ms=6, label="infeasible (v_p=1, dt<0)")]
    if extra_src:
        h += [Line2D([0], [0], marker="o", color=COL["H"], ls="none", ms=7, alpha=0.35, label="V6-B base (historical)"),
              Line2D([0], [0], marker="o", color=COL["H"], mec="black", ls="none", ms=7, label="V7 unified (20 repeats)")]
    return h

def add_fig_legend(fig, handles=None, ncol=6, y=-0.01):
    fig.legend(handles=handles or legend_handles(), loc="lower center", ncol=ncol,
               bbox_to_anchor=(0.5, y), frameon=True, fontsize=6.2)

def load_payload():
    with open(OUT + "/.v7_analysis_payload.pkl", "rb") as fh:
        return pickle.load(fh)

def slice_axes(rows, m, filter_axis, filter_val, xi, yi, xlabel, ylabel, ax, title,
               show_base=True, show_v7=True, show_night=False, annotate=True, base_alpha=0.38, legend=False):
    base = rows["base"]; night = rows["night"]; cs = rows["coord_stats"]
    # base points (use unified label if V7 overrides at same coord? for layered slice show base historical faint, V7 bold)
    for k, b in base.items():
        if k[0] != m: continue
        if abs(k[filter_axis] - filter_val) > 1e-9: continue
        p = (k[xi], k[yi])
        if show_base:
            ax.scatter([p[0]], [p[1]], marker=MK[b["label"]],
                       s=(70 if b["label"] == "H" else 60 if b["label"] == "L" else 32) if not show_v7 else (45 if b["label"] == "H" else 38 if b["label"] == "L" else 24),
                       facecolor=(COL[b["label"]] if b["label"] != "U" else "none"),
                       edgecolor=COL[b["label"]], linewidth=0.7 if b["label"] == "U" else 0.25,
                       alpha=base_alpha, zorder=2)
            if annotate and b["label"] in ("H", "L") and not show_v7:
                ax.annotate("%d/%d" % (b["k"], b["n"]), p, textcoords="offset points", xytext=(0, 6),
                            ha="center", fontsize=5.0, color="#333333")
    # infeasible
    for k in rows["infeas"]:
        if k[0] != m or abs(k[filter_axis] - filter_val) > 1e-9: continue
        ax.scatter([k[xi]], [k[yi]], marker="x", c="#444444", s=32, zorder=1)
    # V7 points
    if show_v7:
        for k, st in cs.items():
            if k[0] != m or st["n_valid"] <= 0: continue
            if abs(k[filter_axis] - filter_val) > 1e-9: continue
            p = (k[xi], k[yi]); lab = st["label"]
            ax.scatter([p[0]], [p[1]], marker=MK[lab],
                       s=(95 if lab == "H" else 85 if lab == "L" else 52),
                       facecolor=(COL[lab] if lab != "U" else "white"), edgecolor="black",
                       linewidth=0.9, zorder=5)
            # inner color border to keep label hue strong
            ax.scatter([p[0]], [p[1]], marker=MK[lab], s=(70 if lab == "H" else 62 if lab == "L" else 40),
                       facecolor=(COL[lab] if lab != "U" else "none"), edgecolor=COL[lab],
                       linewidth=1.0, zorder=6)
            if annotate:
                ax.annotate("%d/%d" % (st["k_failure"], st["n_valid"]), p, textcoords="offset points",
                            xytext=(0, 8), ha="center", fontsize=5.2, color="#111111", zorder=7)
    # night overlay
    if show_night:
        for k, nl in night.items():
            if k[0] != m or abs(k[filter_axis] - filter_val) > 1e-9: continue
            p = (k[xi], k[yi]); lab = nl["label"]
            ax.scatter([p[0]], [p[1]], marker=MK[lab], s=150, facecolor="none",
                       edgecolor=COL[lab], linewidth=1.8, zorder=8)
            ax.scatter([p[0]], [p[1]], marker=MK[lab], s=175, facecolor="none",
                       edgecolor="#e67e22", linewidth=0.8, zorder=7)
            if annotate:
                ax.annotate("N:%d/%d" % (nl["k"], nl["n"]), p, textcoords="offset points",
                            xytext=(0, -16), ha="center", fontsize=4.8, color="#b9770e", zorder=9)
    ax.set_title(title); ax.set_xlabel(xlabel); ax.set_ylabel(ylabel)
    ax.margins(0.07)
    ax.grid(True, alpha=0.22)
    if legend:
        pass  # legends drawn at figure level to avoid covering data

def fig01_base_3d(rows):
    fig = plt.figure(figsize=(12.5, 5.6))
    for j, m in enumerate(("lead", "vad")):
        ax = fig.add_subplot(1, 2, j+1, projection="3d")
        for k, b in sorted(rows["base"].items()):
            if k[0] != m: continue
            lab = b["label"]
            ax.scatter([k[1]], [k[2]], [k[3]], marker=MK[lab], c=COL[lab],
                       s=42 if lab == "H" else 34 if lab == "L" else 18,
                       facecolors=COL[lab] if lab != "U" else "none", edgecolors=COL[lab],
                       linewidths=0.8 if lab == "U" else 0.3, alpha=0.9, depthshade=False)
        for k in sorted(rows["infeas"]):
            if k[0] != m: continue
            ax.scatter([k[1]], [k[2]], [k[3]], marker="x", c="#444444", s=26, alpha=0.7, depthshade=False)
        ax.set_xlabel("v_e (m/s)"); ax.set_ylabel("v_p (m/s)"); ax.set_zlabel("Δt (s)")
        ax.view_init(elev=20, azim=-55)
        ax.set_title("%s: V6-B base grid (168 feasible cells)" % m.upper())
        ax.legend(handles=legend_handles(extra_src=False), loc="upper left", fontsize=6, frameon=True)
    fig.suptitle("V7 Fig.1 | V6-B base grid, layered first: historical labels, 20% joint-failure threshold (collision or circular TTC < 1 s)", fontsize=9)
    fig.tight_layout(); fig.savefig(FIG + "/fig01_base_3d.png", dpi=220, bbox_inches="tight"); fig.savefig(FIG + "/fig01_base_3d.pdf", bbox_inches="tight"); plt.close(fig)

def fig02_base_slices(rows):
    defs = [("v_e=7.5", 1, 7.5, 2, 3, "v_p (m/s)", "Δt (s)"),
            ("v_p=1.5", 2, 1.5, 1, 3, "v_e (m/s)", "Δt (s)"),
            ("Δt=0.0", 3, 0.0, 1, 2, "v_e (m/s)", "v_p (m/s)")]
    fig, axes = plt.subplots(2, 3, figsize=(14.5, 8.8))
    for i, m in enumerate(("lead", "vad")):
        for j, (name, fa, fv, xi, yi, xl, yl) in enumerate(defs):
            slice_axes(rows, m, fa, fv, xi, yi, xl, yl, axes[i, j],
                       "%s | fixed slice %s (V6-B base)" % (m.upper(), name),
                       show_base=True, show_v7=False, show_night=False, annotate=True,
                       legend=(j == 0))
    fig.suptitle("V7 Fig.2 | V6-B base fixed-coordinate slices, labels k/n inside H/L markers (Wilson 95%, alpha=0.20)", fontsize=9.3)
    fig.tight_layout(rect=[0, 0.05, 1, 1]); add_fig_legend(fig, y=0.005); fig.savefig(FIG + "/fig02_base_slices.png", dpi=220, bbox_inches="tight"); fig.savefig(FIG + "/fig02_base_slices.pdf", bbox_inches="tight"); plt.close(fig)

def fig03_night_overlay(rows):
    defs = [("Δt=+0.5", 3, 0.5, 1, 2, "v_e (m/s)", "v_p (m/s)"),
            ("v_p=1.5", 2, 1.5, 1, 3, "v_e (m/s)", "Δt (s)")]
    fig, axes = plt.subplots(2, 2, figsize=(12.2, 8.8))
    for i, m in enumerate(("lead", "vad")):
        for j, (name, fa, fv, xi, yi, xl, yl) in enumerate(defs):
            slice_axes(rows, m, fa, fv, xi, yi, xl, yl, axes[i, j],
                       "%s | %s slice + V6-Night independent overlay" % (m.upper(), name),
                       show_base=True, show_v7=False, show_night=True, annotate=True, legend=(j == 0))
    fig.suptitle("V7 Fig.3 | V6-Night independent overlay layer (orange outer ring; thick ring = night label); flips vs base shown; E/diagnostic runs excluded", fontsize=9.1)
    fig.tight_layout(rect=[0, 0.05, 1, 1]); add_fig_legend(fig, y=0.005); fig.savefig(FIG + "/fig03_night_overlay.png", dpi=220, bbox_inches="tight"); fig.savefig(FIG + "/fig03_night_overlay.pdf", bbox_inches="tight"); plt.close(fig)

def fig04_unified_3d(rows):
    cs = rows["coord_stats"]; base = rows["base"]; uni_labels = rows["uni_labels"]
    fig = plt.figure(figsize=(12.5, 5.7))
    for j, m in enumerate(("lead", "vad")):
        ax = fig.add_subplot(1, 2, j+1, projection="3d")
        # base faded except where V7 re-measured (use v7 label there)
        for k in sorted(rows["uni_coords"][m]):
            lab = uni_labels[m][k]
            is_v7 = k in rows["uni_coords"][m] and (m,) + k in cs and cs[(m,) + k]["n_valid"] > 0
            if not is_v7:
                ax.scatter([k[0]], [k[1]], [k[2]], marker=MK[lab], c=COL[lab],
                           s=26 if lab != "U" else 13, facecolors=COL[lab] if lab != "U" else "none",
                           edgecolors=COL[lab], linewidths=0.6 if lab == "U" else 0.25, alpha=0.30, depthshade=False)
        for k in sorted(rows["uni_coords"][m]):
            ck = (m,) + k
            if ck in cs and cs[ck]["n_valid"] > 0:
                lab = cs[ck]["label"]
                ax.scatter([k[0]], [k[1]], [k[2]], marker=MK[lab],
                           s=70 if lab == "H" else 62 if lab == "L" else 38,
                           facecolors=COL[lab] if lab != "U" else "white", edgecolors="black",
                           linewidths=0.8, alpha=0.95, depthshade=False)
                ax.scatter([k[0]], [k[1]], [k[2]], marker=MK[lab],
                           s=48 if lab == "H" else 42 if lab == "L" else 26,
                           facecolors=COL[lab] if lab != "U" else "none", edgecolors=COL[lab],
                           linewidths=0.9, alpha=0.95, depthshade=False)
        for k in sorted(rows["infeas"]):
            if k[0] != m: continue
            ax.scatter([k[1]], [k[2]], [k[3]], marker="x", c="#444444", s=24, alpha=0.65, depthshade=False)
        g = rows["graphs"][("V7_unified", m)]
        ax.set_xlabel("v_e (m/s)"); ax.set_ylabel("v_p (m/s)"); ax.set_zlabel("Δt (s)")
        ax.view_init(elev=20, azim=-55)
        ax.set_title("%s: unified exploration map (%d H cells, %d H components; %d L, %d U)" % (
            m.upper(), len(g["H"]), len(g["compH"]), len(g["L"]), len(g["U"])))
        ax.legend(handles=legend_handles(extra_src=True), loc="upper left", fontsize=5.7, frameon=True)
    fig.suptitle("V7 Fig.4 | Unified-geometry exploration map: base grid (faded) + V7 B/C observations (bold black edge, 20 repeats each; circular TTC primary)", fontsize=9.0)
    fig.tight_layout(); fig.savefig(FIG + "/fig04_unified_3d.png", dpi=220, bbox_inches="tight"); fig.savefig(FIG + "/fig04_unified_3d.pdf", bbox_inches="tight"); plt.close(fig)

def fig05_unified_slices(rows):
    defs = [("v_e=7.5", 1, 7.5, 2, 3, "v_p (m/s)", "Δt (s)"),
            ("v_p=1.5", 2, 1.5, 1, 3, "v_e (m/s)", "Δt (s)"),
            ("Δt=+0.5", 3, 0.5, 1, 2, "v_e (m/s)", "v_p (m/s)")]
    fig, axes = plt.subplots(2, 3, figsize=(14.5, 9.0))
    for i, m in enumerate(("lead", "vad")):
        for j, (name, fa, fv, xi, yi, xl, yl) in enumerate(defs):
            slice_axes(rows, m, fa, fv, xi, yi, xl, yl, axes[i, j],
                       "%s | fixed slice %s (base + V7 unified)" % (m.upper(), name),
                       show_base=True, show_v7=True, show_night=False, annotate=True, legend=(j == 0))
    fig.suptitle("V7 Fig.5 | Unified-geometry exploration slices: faded = V6-B historical; bold black edge = V7 20-repeat observation; k/n labels", fontsize=9.2)
    fig.tight_layout(rect=[0, 0.05, 1, 1]); add_fig_legend(fig, y=0.005); fig.savefig(FIG + "/fig05_unified_slices.png", dpi=220, bbox_inches="tight"); fig.savefig(FIG + "/fig05_unified_slices.pdf", bbox_inches="tight"); plt.close(fig)

def profile_panel(ax, rows, m, axis_idx, fix, xlabel, title, categorical=False):
    base = rows["base"]; cs = rows["coord_stats"]; night = rows["night"]
    ax.axhline(0.2, color="#e67e22", ls="--", lw=0.8, alpha=0.8)
    pts = []
    for k, b in base.items():
        if k[0] != m: continue
        if all(abs(k[a] - v) < 1e-9 for a, v in fix.items()):
            pts.append((k[axis_idx], b["k"], b["n"], b["label"], "base", b["p"]))
    for k, st in cs.items():
        if k[0] != m or st["n_valid"] <= 0: continue
        if all(abs(k[a] - v) < 1e-9 for a, v in fix.items()):
            pts.append((k[axis_idx], st["k_failure"], st["n_valid"], st["label"], "v7", st["p_failure"]))
    npts = []
    for k, nl in night.items():
        if k[0] != m: continue
        if all(abs(k[a] - v) < 1e-9 for a, v in fix.items()):
            npts.append((k[axis_idx], nl["k"], nl["n"], nl["label"], "night", nl["p"]))
    v7coords = {p[0] for p in pts if p[4] == "v7"}
    pts = [p for p in pts if not (p[4] == "base" and p[0] in v7coords)]
    v7coords_used = {p[0] for p in pts}
    npts = [p for p in npts if p[0] not in v7coords_used]
    allp = sorted(pts + npts, key=lambda z: z[0])
    xs = sorted({round(p[0], 5) for p in allp})
    xmap = {x: i for i, x in enumerate(xs)}
    def xp(x): return float(xmap[round(x, 5)]) if categorical else x
    for x, k, n, lab, src, p in allp:
        xx = xp(x); lo, hi = wilson(k, n)
        if src == "night":
            ax.errorbar([xx], [p], yerr=[[p-lo], [hi-p]], fmt="none", ecolor="#e67e22", capsize=2.2, lw=0.9, ls="--", zorder=1)
            ax.plot(xx, p, marker=MK[lab], mfc="white", mec="#e67e22", color=COL[lab], ms=7.5, mew=1.2, zorder=4)
            ax.annotate("N %d/%d" % (k, n), (xx, p), textcoords="offset points", xytext=(3, -11), fontsize=4.9, color="#b9770e")
        else:
            ax.errorbar([xx], [p], yerr=[[p-lo], [hi-p]], fmt="none", ecolor="#555555" if src == "v7" else "#999999",
                        capsize=2.2, lw=0.9 if src == "v7" else 0.6, zorder=1)
            if src == "v7":
                ax.plot(xx, p, marker=MK[lab], color=COL[lab], ms=8, mec="black", mew=0.8, zorder=5)
                ax.scatter([xx], [p], marker=MK[lab], s=95, facecolor=COL[lab] if lab != "U" else "white", edgecolor=COL[lab], lw=1.0, zorder=4)
            else:
                ax.plot(xx, p, marker=MK[lab], color=COL[lab], ms=6, alpha=0.65, zorder=3)
                ax.scatter([xx], [p], marker=MK[lab], s=45, facecolor=COL[lab] if lab != "U" else "white", edgecolor=COL[lab], alpha=0.5, zorder=2)
            ax.annotate("%d/%d" % (k, n), (xx, p), textcoords="offset points", xytext=(0, 8), ha="center", fontsize=5.0)
    if categorical:
        ax.set_xticks(range(len(xs)))
        ax.set_xticklabels([("%.5g" % x) for x in xs], rotation=35, ha="right", fontsize=6.2)
        ax.set_xlim(-0.6, len(xs)-0.4)
    ax.set_ylim(-0.04, 1.10); ax.set_xlabel(xlabel); ax.set_ylabel("failure probability (Wilson 95%)")
    ax.set_title(title); ax.grid(True, alpha=0.22)
    return allp

def fig06_profiles(rows):
    fig, axes = plt.subplots(2, 3, figsize=(15.4, 9.0), gridspec_kw={"width_ratios": [1.35, 1, 1]})
    # ---- LEAD row ----
    profile_panel(axes[0, 0], rows, "lead", 1, {2: 1.5, 3: -1.0},
                  "v_e target (m/s), ordered categorical axis (fine B2/night points separated)",
                  "LEAD | speed profile v_p=1.5, Δt=-1.0 (most explanatory)", categorical=True)
    slice_axes(rows, "lead", 2, 1.5, 1, 3, "v_e (m/s)", "Δt (s)", axes[0, 1],
               "LEAD | slice v_p=1.5 (profile row Δt=-1.0; adjacent Δt=-0.5)",
               show_base=True, show_v7=True, show_night=False, annotate=False)
    axes[0, 1].axhline(-1.0, color="#111111", ls="-", lw=1.0, alpha=0.8)
    axes[0, 1].axhline(-0.5, color="#111111", ls=":", lw=1.0, alpha=0.8)
    slice_axes(rows, "lead", 3, -1.0, 1, 2, "v_e (m/s)", "v_p (m/s)", axes[0, 2],
               "LEAD | slice Δt=-1.0 (profile line v_p=1.5; adjacent v_p=2.0)",
               show_base=True, show_v7=True, show_night=False, annotate=False)
    axes[0, 2].axhline(1.5, color="#111111", ls="-", lw=1.0, alpha=0.8)
    axes[0, 2].axhline(2.0, color="#111111", ls=":", lw=1.0, alpha=0.8)
    # ---- VAD row ----
    profile_panel(axes[1, 0], rows, "vad", 3, {1: 7.5, 2: 1.5},
                  "Δt target (s)",
                  "VAD | time profile v_e=7.5, v_p=1.5 (most explanatory)")
    slice_axes(rows, "vad", 2, 1.5, 1, 3, "v_e (m/s)", "Δt (s)", axes[1, 1],
               "VAD | slice v_p=1.5 (profile row v_e=7.5; adjacent v_e=7.0, 8.0)",
               show_base=True, show_v7=True, show_night=False, annotate=False)
    for yv, ls in ((7.5, "-"), (7.0, ":"), (8.0, ":")):
        axes[1, 1].plot([yv, yv], [-1.0, 1.8], color="#111111", ls=ls, lw=1.0, alpha=0.8)
    slice_axes(rows, "vad", 1, 7.5, 2, 3, "v_p (m/s)", "Δt (s)", axes[1, 2],
               "VAD | slice v_e=7.5 (profile column v_p=1.5; adjacent v_p=2.0)",
               show_base=True, show_v7=True, show_night=False, annotate=False)
    axes[1, 2].axvline(1.5, color="#111111", ls="-", lw=1.0, alpha=0.8)
    axes[1, 2].axvline(2.0, color="#111111", ls=":", lw=1.0, alpha=0.8)
    for ax in axes.flat:
        ax.margins(0.06)
    fig.suptitle("V7 Fig.6 | One explanatory profile per model + adjacent slices (base faded; V7 bold black edge; V6-Night hollow orange; Wilson 95% bars; k/n annotations)", fontsize=9.1)
    fig.tight_layout(rect=[0, 0.07, 1, 1])
    handles = legend_handles() + [
        Line2D([0], [0], marker="o", mfc="white", mec="#e67e22", color=COL["U"], ls="none", ms=7, mew=1.2, label="V6-Night independent overlay (hollow orange)")]
    add_fig_legend(fig, handles=handles, ncol=6, y=0.005)
    fig.savefig(FIG + "/fig06_profiles_adjacent.png", dpi=220, bbox_inches="tight")
    fig.savefig(FIG + "/fig06_profiles_adjacent.pdf", bbox_inches="tight"); plt.close(fig)

def fig07_paths(rows):
    pd = rows["path_draw"]; cs = rows["coord_stats"]
    fig = plt.figure(figsize=(13.0, 10.2))
    for i, m in enumerate(("lead", "vad")):
        g = rows["graphs"][("V7_unified", m)]; labels = rows["uni_labels"][m]
        coords = rows["uni_coords"][m]
        d = pd.get(m)
        # left: 3D graph
        ax = fig.add_subplot(2, 2, 2*i+1, projection="3d")
        for a, b in g["edges_ax"]:
            la, lb = labels.get(a), labels.get(b)
            if la == "U" or lb == "U":
                ax.plot([a[0], b[0]], [a[1], b[1]], [a[2], b[2]], color="#b0b7bd", lw=0.4, ls=":", alpha=0.45)
            elif la == "H" and lb == "H":
                ax.plot([a[0], b[0]], [a[1], b[1]], [a[2], b[2]], color="#c0392b", lw=0.55, alpha=0.42)
        for p in coords:
            lab = labels.get(p)
            ax.scatter([p[0]], [p[1]], [p[2]], marker=MK[lab], s=22 if lab == "H" else 20 if lab == "L" else 12,
                       c=COL[lab], facecolors=COL[lab] if lab != "U" else "none", edgecolors=COL[lab],
                       alpha=0.75, depthshade=False)
        if d:
            if d.get("offP"):
                ax.plot([p[0] for p in d["offP"]], [p[1] for p in d["offP"]], [p[2] for p in d["offP"]],
                        color="#e67e22", lw=1.7, ls="--", alpha=0.95)
            if d["pathP"]:
                ax.plot([p[0] for p in d["pathP"]], [p[1] for p in d["pathP"]], [p[2] for p in d["pathP"]],
                        color="#1f77b4", lw=2.3, alpha=0.95)
                for p in d["pathP"]:
                    if labels.get(p) == "U":
                        ax.scatter([p[0]], [p[1]], [p[2]], marker="o", s=120, facecolors="none", edgecolors="#1f77b4", linewidths=1.8, depthshade=False)
            if d["pathH"]:
                ax.plot([p[0] for p in d["pathH"]], [p[1] for p in d["pathH"]], [p[2] for p in d["pathH"]],
                        color="#c0392b", lw=2.4, alpha=0.95)
            for p, mk in ((d["S"], "*"), (d["T"], "*")):
                ax.scatter([p[0]], [p[1]], [p[2]], marker="*", s=280, c="#f1c40f", edgecolors="black", linewidths=0.7, depthshade=False)
            if d.get("u_point"):
                up = d["u_point"]
                ax.scatter([up[0]], [up[1]], [up[2]], marker="D", s=75, facecolors="none", edgecolors="#1f77b4", linewidths=1.6, depthshade=False)
        ax.set_xlabel("v_e"); ax.set_ylabel("v_p"); ax.set_zlabel("Δt")
        ax.view_init(elev=20, azim=-55)
        status = "H path: %s | possible path: %s | off-plane possible: %s" % (
            "yes" if d and d["pathH"] else "no", "yes" if d and d["pathP"] else "no",
            ("yes (%d U)" % sum(1 for x in d["offP"] if labels.get(x) == "U")) if d and d.get("offP") else "no")
        ax.set_title("%s | conservative H/Possible graph (%s H comps); %s" % (m.upper(), len(g["compH"]), status), fontsize=8.2)
        # right: plane / bottleneck panel
        ax2 = fig.add_subplot(2, 2, 2*i+2)
        if d:
            S, T = d["S"], d["T"]
            shared_axes = [a for a in range(3) if abs(S[a]-T[a]) < 1e-9]
            axis_names = ["v_e", "v_p", "Δt"]
            if shared_axes:
                fix_ax = shared_axes[0]
                other = [a for a in range(3) if a != fix_ax]
                fv = S[fix_ax]
                for p in coords:
                    if abs(p[fix_ax] - fv) > 1e-9: continue
                    lab = labels.get(p)
                    ax2.scatter([p[other[0]]], [p[other[1]]],
                                marker=MK[lab], s=70 if lab == "H" else 60 if lab == "L" else 42,
                                facecolor=COL[lab] if lab != "U" else "none", edgecolor=COL[lab], alpha=0.75, zorder=2)
                    if lab == "U" and p == d.get("u_point"):
                        ax2.scatter([p[other[0]]], [p[other[1]]], marker="D", s=90, facecolors="none", edgecolors="#1f77b4", linewidths=1.8, zorder=8)
                        ax2.annotate("U %s\n%s %s" % (d.get("u_task", ""), d.get("u_kn", ""), "5.5,1.5,1.0" if m == "vad" else "5.5,2,0"),
                                     (p[other[0]], p[other[1]]), textcoords="offset points", xytext=(8, 8), fontsize=5.5,
                                     color="#1f4e79", zorder=9, bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="none", alpha=0.8))
                for axid, val, pp in d["plane_routes"]:
                    ax2.plot([p[other[0]] for p in pp], [p[other[1]] for p in pp], color="#27ae60", lw=2.3, ls="-", zorder=4)
                if d["pathP"]:
                    ax2.plot([p[other[0]] for p in d["pathP"]], [p[other[1]] for p in d["pathP"]],
                             color="#1f77b4", lw=1.2, ls="--", zorder=3, alpha=0.6)
                if d.get("offP"):
                    ax2.plot([p[other[0]] for p in d["offP"]], [p[other[1]] for p in d["offP"]],
                             color="#e67e22", lw=1.2, ls=":", zorder=3, alpha=0.7)
                ax2.scatter([S[other[0]]], [S[other[1]]], marker="*", s=280, c="#f1c40f", edgecolors="black", zorder=6)
                ax2.scatter([T[other[0]]], [T[other[1]]], marker="*", s=280, c="#f1c40f", edgecolors="black", zorder=6)
                ax2.annotate("S %.3g,%.3g,%.3g" % S, (S[other[0]], S[other[1]]), textcoords="offset points",
                             xytext=(6, 7), fontsize=5.7, color="#111111", zorder=9,
                             bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none", alpha=0.75))
                ax2.annotate("T %.3g,%.3g,%.3g" % T, (T[other[0]], T[other[1]]), textcoords="offset points",
                             xytext=(6, -12), fontsize=5.7, color="#111111", zorder=9,
                             bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none", alpha=0.75))
                inpl = ([("%s=%g" % (axis_names[axid], val)) for axid, val, _ in d["plane_routes"]] or ["none"])
                offdesc = ("off-plane possible: %d U, %d edges" % (sum(1 for x in d["offP"] if labels.get(x) == "U"), len(d["offP"]))) if d.get("offP") else "off-plane possible: none"
                ax2.set_title("%s | same-plane view at %s=%g (in-plane possible: %s; %s)" % (
                    m.upper(), axis_names[fix_ax], fv, ", ".join(inpl), offdesc), fontsize=8.0)
                ax2.set_xlabel(axis_names[other[0]] + " (m/s or s)"); ax2.set_ylabel(axis_names[other[1]] + " (m/s or s)")
            else:
                comps = sorted([len(c) for c in g["compH"]], reverse=True)
                ax2.bar(range(len(comps)), comps, color="#c0392b", alpha=0.75)
                ax2.set_title("%s | endpoints share no coordinate; conservative H component sizes" % m.upper(), fontsize=8.4)
                ax2.set_xlabel("H component index (sorted)"); ax2.set_ylabel("number of H nodes")
                ax2.text(0.02, 0.95, "ends:\nS=%s (%s)\nT=%s (%s)\npossible route: %s\nH route: %s" % (
                    S, labels.get(S), T, labels.get(T), "yes" if d["pathP"] else "no", "yes" if d["pathH"] else "no"),
                    transform=ax2.transAxes, va="top", fontsize=6.5)
        ax2.grid(True, alpha=0.22)
    fig.suptitle("V7 Fig.7 | Same-endpoint path evidence: conservative H edges red, possible H+U path blue (U nodes ringed/diamond), in-plane possible route green, off-plane possible route orange dashed/dotted", fontsize=8.9)
    fig.tight_layout(rect=[0, 0.055, 1, 1])
    handles = legend_handles(extra_src=False) + [
        Line2D([0], [0], color="#c0392b", lw=2.2, label="conservative H edge / H route"),
        Line2D([0], [0], color="#1f77b4", lw=2.2, label="possible H+U route (blue; U ringed)"),
        Line2D([0], [0], color="#27ae60", lw=2.2, label="in-plane possible route"),
        Line2D([0], [0], color="#e67e22", lw=2.0, ls="--", label="off-plane possible route"),
        Line2D([0], [0], color="#b0b7bd", lw=1.0, ls=":", label="U/possible edge")]
    add_fig_legend(fig, handles=handles, ncol=8, y=0.005)
    fig.savefig(FIG + "/fig07_paths.png", dpi=220, bbox_inches="tight")
    fig.savefig(FIG + "/fig07_paths.pdf", bbox_inches="tight"); plt.close(fig)

def fig08_model_diff(rows):
    defs = [("v_e=7.5", 1, 7.5, 2, 3, "v_p (m/s)", "Δt (s)"),
            ("v_p=1.5", 2, 1.5, 1, 3, "v_e (m/s)", "Δt (s)"),
            ("Δt=+0.5", 3, 0.5, 1, 2, "v_e (m/s)", "v_p (m/s)")]
    fig, axes = plt.subplots(1, 3, figsize=(15.0, 5.1))
    base = rows["base"]; cs = rows["coord_stats"]
    for j, (name, fa, fv, xi, yi, xl, yl) in enumerate(defs):
        ax = axes[j]
        seen = set()
        # all base coords + V7 coords in slice, unified labels
        pts = set()
        for k in base:
            if abs(k[fa] - fv) < 1e-9: pts.add(k[1:])
        for k in cs:
            if cs[k]["n_valid"] > 0 and abs(k[fa] - fv) < 1e-9: pts.add(k[1:])
        for p in sorted(pts):
            lk = ("lead",) + p; vk = ("vad",) + p
            def lab_p(k):
                if k in cs and cs[k]["n_valid"] > 0: return cs[k]["label"]
                if k in base: return base[k]["label"]
                return None
            ll, vl = lab_p(lk), lab_p(vk)
            if ll is None or vl is None: continue
            x, y = p[xi-1], p[yi-1]
            if ll == "H" and vl == "H": cat = "both_H"; mk = "*"; sz = 140; c = COL2[cat]
            elif ll == "H" and vl == "L" or ll == "L" and vl == "H": cat = "opposite_HL"; mk = "D"; sz = 82; c = COL2[cat]
            elif ll == "H": cat = "LEAD_only_H"; mk = "o"; sz = 62; c = COL2[cat]
            elif vl == "H": cat = "VAD_only_H"; mk = "s"; sz = 62; c = COL2[cat]
            elif ll == "L" or vl == "L": cat = "L_present"; mk = "v"; sz = 42; c = COL2[cat]
            else: cat = "UU_other"; mk = "."; sz = 26; c = COL2[cat]
            v7here = (lk in cs and cs[lk]["n_valid"] > 0) or (vk in cs and cs[vk]["n_valid"] > 0)
            ax.scatter([x], [y], marker=mk, c=c, s=sz, edgecolors="black" if v7here else "none",
                       linewidths=0.8 if v7here else 0, zorder=5 if v7here else 3, alpha=0.95)
        ax.set_title("fixed slice %s" % name); ax.set_xlabel(xl); ax.set_ylabel(yl); ax.grid(True, alpha=0.22)
    ds = rows["diff_summary"]
    legend = [Line2D([0], [0], marker="*", color=COL2["both_H"], ls="none", ms=10, label="both H"),
              Line2D([0], [0], marker="D", color=COL2["opposite_HL"], ls="none", ms=7, label="opposite H/L"),
              Line2D([0], [0], marker="o", color=COL2["LEAD_only_H"], ls="none", ms=7, label="LEAD H only"),
              Line2D([0], [0], marker="s", color=COL2["VAD_only_H"], ls="none", ms=7, label="VAD H only"),
              Line2D([0], [0], marker="v", color=COL2["L_present"], ls="none", ms=7, label="L present (no H)"),
              Line2D([0], [0], marker=".", color=COL2["UU_other"], ls="none", ms=8, label="U/U or other"),
              Line2D([0], [0], marker="o", color="#888888", mec="black", ls="none", ms=7, label="has V7 20-repeat data")]
    hs = "both_H=%d, union_H=%d, Jaccard=%.3f, aligned=%d" % (ds["both_H"], ds["union_H"], ds["jaccard"] or 0, ds["aligned_coords"])
    fig.suptitle("V7 Fig.8 | Two-model aligned difference map (unified labels where V7 re-measured): " + hs, fontsize=9.1)
    fig.tight_layout(rect=[0, 0.06, 1, 1]); add_fig_legend(fig, handles=legend, ncol=7, y=0.005); fig.savefig(FIG + "/fig08_model_diff.png", dpi=220, bbox_inches="tight"); fig.savefig(FIG + "/fig08_model_diff.pdf", bbox_inches="tight"); plt.close(fig)

def fig09_ttc_sensitivity(rows):
    cs = rows["coord_stats"]
    pts = [(k, st) for k, st in sorted(cs.items()) if st["n_valid"] > 0 and st["n_rect_diff_runs"] > 0]
    pts.sort(key=lambda kst: (-kst[1]["p_failure"], kst[0]))
    fig, ax = plt.subplots(figsize=(8.6, max(4.5, 0.36*len(pts)+1.6)))
    ys = np.arange(len(pts))
    h = 0.36
    pc = [st["p_failure"] for k, st in pts]; pr = [st["p_rect_failure"] for k, st in pts]
    ax.barh(ys - h/2, pc, height=h, color="#c0392b", alpha=0.85, label="circle TTC (primary)")
    ax.barh(ys + h/2, pr, height=h, color="#2471a3", alpha=0.85, label="rectangle TTC (sensitivity)")
    labels = []
    for j, (k, st) in enumerate(pts):
        labels.append("%s  v=%.5g, vp=%.5g, dt=%+.5g" % (k[0].upper(), k[1], k[2], k[3]))
        ax.text(max(st["p_failure"], st["p_rect_failure"]) + 0.015, j,
                "circ %d/%d %s | rect %d/%d %s" % (st["k_failure"], st["n_valid"], st["label"],
                                                  st["k_rect_failure"], st["n_valid"], st["label_rect"]),
                va="center", fontsize=6.0)
    ax.set_yticks(ys); ax.set_yticklabels(labels, fontsize=6.3)
    ax.invert_yaxis(); ax.set_xlim(0, 1.42); ax.axvline(0.2, color="#e67e22", ls="--", lw=0.8)
    ax.set_xlabel("failure probability (n=20 per point; only points with >=1 run where circle/rect failure differs)")
    ax.set_title("V7 Fig.9 | TTC criterion sensitivity: circle vs rectangle-rectangle SAT TTC\nNo V7 point changes H/L/U label; %d points have run-level differences" % len(pts), fontsize=8.8)
    ax.legend(loc="lower right", fontsize=6.5, frameon=True); ax.grid(True, axis="x", alpha=0.25)
    fig.tight_layout(); fig.savefig(FIG + "/fig09_ttc_sensitivity.png", dpi=220, bbox_inches="tight"); fig.savefig(FIG + "/fig09_ttc_sensitivity.pdf", bbox_inches="tight"); plt.close(fig)

def main():
    rows = load_payload()
    fig01_base_3d(rows); fig02_base_slices(rows); fig03_night_overlay(rows)
    fig04_unified_3d(rows); fig05_unified_slices(rows); fig06_profiles(rows)
    fig07_paths(rows); fig08_model_diff(rows); fig09_ttc_sensitivity(rows)
    print("figures written to", FIG)

if __name__ == "__main__":
    main()
