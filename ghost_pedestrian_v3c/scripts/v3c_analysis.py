#!/usr/bin/env python3
"""V3-C maps: merged 2-D database, thresholds, slices, components, Jaccard,
run-level scatter, C1/C2/C3 local densification."""
import argparse
import csv
import json
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
import numpy as np

VS = (5.5, 6.0, 6.5, 7.0, 7.5, 8.0)
DTS = (-1.0, -0.5, 0.0, 0.5, 1.0, 1.5)
MODELS = ("lead", "vad")
NAME = {"lead": "LEAD", "vad": "VAD-Base"}
CLASS_COLOR = {"high": "#d62728", "low": "#2ca02c",
               "uncertain": "#ff7f0e", "undefined": "#e6e6e6"}
C1_DTS = tuple(round(-1.0 + 0.25 * i, 3) for i in range(11))
C2_VS = (6.0, 6.5, 7.0, 7.5, 8.0)
C2_DTS = (0.5, 0.75, 1.0, 1.25, 1.5)
C3_VS = (7.25, 7.375, 7.5, 7.625, 7.75)
C3_DTS = (-1.0, -0.875, -0.75, -0.625, -0.5)


def f(x, d=None):
    try:
        return float(x)
    except Exception:
        return d


def load_cells(path):
    cells = {}
    for r in csv.DictReader(open(path)):
        try:
            key = (r["model"], round(float(r["v"]), 3),
                   round(float(r["dt"]), 3))
        except Exception:
            continue
        if abs(f(r["vp"], 0) - 1.5) > 1e-9:
            continue
        cells[key] = r
    return cells


def mat(cells, m, vs, dts, key):
    a = np.full((len(dts), len(vs)), np.nan)
    for i, dt in enumerate(dts):
        for j, v in enumerate(vs):
            r = cells.get((m, round(v, 3), round(dt, 3)))
            if r and r["n_valid"] != "0":
                a[i, j] = f(r[key])
    return a


def annot(cells, m, ax, vs, dts, kk="k_ped", nk="n_valid", fs=6.5):
    for i, dt in enumerate(dts):
        for j, v in enumerate(vs):
            r = cells.get((m, round(v, 3), round(dt, 3)))
            if not r or r["n_valid"] == "0":
                ax.text(j, i, "–", ha="center", va="center", fontsize=fs,
                        color="#888")
            else:
                ax.text(j, i, "%s/%s" % (r[kk], r[nk]), ha="center",
                        va="center", fontsize=fs, color="black")


def grid_axes(ax, vs, dts, xlabel="v_e (m/s)", ylabel="Δt (s)"):
    ax.set_xlim(-0.5, len(vs) - 0.5)
    ax.set_ylim(len(dts) - 0.5, -0.5)
    ax.set_xticks(range(len(vs)))
    ax.set_xticklabels(["%g" % v for v in vs], fontsize=7)
    ax.set_yticks(range(len(dts)))
    ax.set_yticklabels(["%+g" % d for d in dts], fontsize=7)
    ax.set_xlabel(xlabel)
    ax.set_ylabel(ylabel)
    ax.set_xticks(np.arange(-0.5, len(vs), 1), minor=True)
    ax.set_yticks(np.arange(-0.5, len(dts), 1), minor=True)
    ax.grid(which="minor", color="white", lw=0.6)
    ax.tick_params(which="minor", length=0)


def class_key(tau):
    return "class20" if tau == 0.2 else (
        "class50" if tau == 0.5 else "class80")


def components(cells, m, vs, dts, tau, level="high", neigh=4):
    pts = set()
    for i, dt in enumerate(dts):
        for j, v in enumerate(vs):
            r = cells.get((m, round(v, 3), round(dt, 3)))
            if not r or r["n_valid"] == "0":
                continue
            c = r[class_key(tau)]
            if c == "high" or (level == "possible" and c == "uncertain"):
                pts.add((i, j))
    adj = [(-1, 0), (1, 0), (0, -1), (0, 1)]
    if neigh == 8:
        adj += [(-1, -1), (-1, 1), (1, -1), (1, 1)]
    seen, comps = set(), []
    for p in pts:
        if p in seen:
            continue
        stack, comp = [p], []
        seen.add(p)
        while stack:
            i, j = stack.pop()
            comp.append((i, j))
            for di, dj in adj:
                q = (i + di, j + dj)
                if q in pts and q not in seen:
                    seen.add(q)
                    stack.append(q)
        comps.append(comp)
    comps.sort(key=len, reverse=True)
    return comps


def sets_for(cells, m, vs, dts, level):
    s = set()
    for v in vs:
        for dt in dts:
            r = cells.get((m, round(v, 3), round(dt, 3)))
            if not r or r["n_valid"] == "0":
                continue
            if level == "observed" and int(r["k_any"]) > 0:
                s.add((v, dt))
            elif level.startswith("high"):
                if r[class_key(float(level[4:]) / 100.0)] == "high":
                    s.add((v, dt))
    return s


def jaccard(cells, vs, dts):
    out = {}
    for level in ("observed", "high20", "high50", "high80"):
        a = sets_for(cells, "lead", vs, dts, level)
        b = sets_for(cells, "vad", vs, dts, level)
        inter, union = a & b, a | b
        out[level] = {"lead": len(a), "vad": len(b), "inter": len(inter),
                      "union": len(union),
                      "J": (None if not union
                            else round(len(inter) / float(len(union)), 4)),
                      "lead_only": len(a - b), "vad_only": len(b - a)}
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cells", required=True)
    ap.add_argument("--runs", required=True)
    ap.add_argument("--figdir", required=True)
    ap.add_argument("--outdir", required=True)
    ap.add_argument("--tag", default="v3c")
    a = ap.parse_args()
    os.makedirs(a.figdir, exist_ok=True)
    cells = load_cells(a.cells)
    pre = a.tag

    # fig1 pedestrian-collision maps
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.7))
    for ax, m in zip(axes, MODELS):
        im = ax.imshow(mat(cells, m, VS, DTS, "rate_ped"), vmin=0, vmax=1,
                       cmap="RdYlGn_r", interpolation="nearest",
                       aspect="auto")
        annot(cells, m, ax, VS, DTS)
        grid_axes(ax, VS, DTS)
        ax.set_title("%s — pedestrian collision rate (k/n)" % NAME[m])
    fig.colorbar(im, ax=axes, fraction=0.03, pad=0.02,
                 label="empirical rate (no interpolation)")
    fig.savefig(os.path.join(a.figdir, pre + "_fig1_rate.png"), dpi=170)
    plt.close(fig)

    # fig2 any collision / failure
    fig, axes = plt.subplots(2, 2, figsize=(10.5, 8))
    for i, m in enumerate(MODELS):
        for k, (key, kk, title) in enumerate(
                (("rate_any", "k_any", "any collision"),
                 ("rate_fail", "k_fail", "task failure"))):
            ax = axes[i][k]
            im = ax.imshow(mat(cells, m, VS, DTS, key), vmin=0, vmax=1,
                           cmap="RdYlGn_r", interpolation="nearest",
                           aspect="auto")
            annot(cells, m, ax, VS, DTS, kk=kk)
            grid_axes(ax, VS, DTS)
            ax.set_title("%s — %s" % (NAME[m], title))
    fig.colorbar(im, ax=axes, fraction=0.03, pad=0.02, label="rate")
    fig.tight_layout()
    fig.savefig(os.path.join(a.figdir, pre + "_fig2_any_fail.png"), dpi=170)
    plt.close(fig)

    # fig3 tri-state class maps
    fig, axes = plt.subplots(2, 3, figsize=(13, 7))
    for i, m in enumerate(MODELS):
        for k, tau in enumerate((0.2, 0.5, 0.8)):
            ax = axes[i][k]
            for y, dt in enumerate(DTS):
                for x, v in enumerate(VS):
                    r = cells.get((m, v, dt))
                    c = (r[class_key(tau)] if r and r["n_valid"] != "0"
                         else "undefined")
                    ax.add_patch(plt.Rectangle((x - .5, y - .5), 1, 1,
                                               color=CLASS_COLOR[c]))
                    if r and r["n_valid"] != "0":
                        ax.text(x, y, "%s/%s" % (r["k_ped"], r["n_valid"]),
                                ha="center", va="center", fontsize=6,
                                color="white" if c in ("high", "low")
                                else "black")
            grid_axes(ax, VS, DTS)
            ax.set_title("%s — Wilson class at %.0f%%" % (NAME[m],
                                                          tau * 100),
                         fontsize=9)
    handles = [Patch(color=CLASS_COLOR[c], label=c) for c in
               ("high", "low", "uncertain", "undefined")]
    fig.legend(handles=handles, ncol=4, fontsize=8, loc="lower center")
    fig.tight_layout(rect=(0, 0.05, 1, 1))
    fig.savefig(os.path.join(a.figdir, pre + "_fig3_class.png"), dpi=170)
    plt.close(fig)

    # fig4 velocity slices
    fig, axes = plt.subplots(2, 3, figsize=(11, 6.5), sharex=True,
                             sharey=True)
    for k, dt in enumerate(DTS):
        ax = axes[k // 3][k % 3]
        for m in MODELS:
            xs, ys, lo, hi = [], [], [], []
            for v in VS:
                r = cells.get((m, v, dt))
                if not r or r["n_valid"] == "0":
                    continue
                xs.append(v); ys.append(f(r["rate_ped"]))
                lo.append(f(r["lo_ped"])); hi.append(f(r["hi_ped"]))
            ax.errorbar(xs, ys, yerr=[[y - l for y, l in zip(ys, lo)],
                                      [h - y for y, h in zip(ys, hi)]],
                        fmt="-o", ms=3, capsize=2,
                        color="#1f77b4" if m == "lead" else "#d62728",
                        label=NAME[m])
        ax.axhline(0.2, color="gray", lw=0.8, ls="--")
        ax.set_title("Δt = %+g s" % dt)
        ax.grid(alpha=0.2)
        ax.set_ylim(-0.03, 1.03)
        if k >= 3:
            ax.set_xlabel("v_e (m/s)")
        if k % 3 == 0:
            ax.set_ylabel("pedestrian collision rate")
    axes[0][0].legend(fontsize=7)
    fig.suptitle("Velocity slices at each Δt (Wilson 95%)")
    fig.tight_layout()
    fig.savefig(os.path.join(a.figdir, pre + "_fig4_slices.png"), dpi=170)
    plt.close(fig)

    # fig5 class comparison at 20%
    COMBO = {("high", "high"): ("both high", "#9467bd"),
             ("high", "low"): ("LEAD high, VAD low", "#1f77b4"),
             ("high", "uncertain"): ("LEAD high, VAD unc.", "#aec7e8"),
             ("low", "high"): ("VAD high, LEAD low", "#d62728"),
             ("uncertain", "high"): ("VAD high, LEAD unc.", "#ff9896"),
             ("low", "low"): ("both low", "#2ca02c")}
    fig, ax = plt.subplots(figsize=(6.6, 5.2))
    for y, dt in enumerate(DTS):
        for x, v in enumerate(VS):
            rl, rv = cells.get(("lead", v, dt)), cells.get(("vad", v, dt))
            cl = rl["class20"] if rl and rl["n_valid"] != "0" else "undefined"
            cv = rv["class20"] if rv and rv["n_valid"] != "0" else "undefined"
            label, color = COMBO.get((cl, cv), ("other", "#c7c7c7"))
            ax.add_patch(plt.Rectangle((x - .5, y - .5), 1, 1, color=color))
            ax.text(x, y, "%s/%s" % (cl[:3], cv[:3]), ha="center",
                    va="center", fontsize=5.5)
    grid_axes(ax, VS, DTS)
    ax.set_title("Model class comparison at 20% (LEAD/VAD)")
    handles = [Patch(color=c, label=l) for l, c in COMBO.values()]
    handles.append(Patch(color="#c7c7c7", label="other"))
    ax.legend(handles=handles, fontsize=5.8, loc="center left",
              bbox_to_anchor=(1.02, 0.5))
    fig.tight_layout()
    fig.savefig(os.path.join(a.figdir, pre + "_fig5_overlap.png"), dpi=170)
    plt.close(fig)

    # components + Jaccard
    lines = []
    for tau in (0.2, 0.5, 0.8):
        for m in MODELS:
            for level in ("high", "possible"):
                for neigh in (4, 8):
                    comps = components(cells, m, VS, DTS, tau, level, neigh)
                    conn = False
                    for c in comps:
                        vv = {round(VS[j], 2) for i, j in c}
                        if (any(abs(x - 6.0) < 1e-6 for x in vv)
                                and any(abs(x - 7.5) < 1e-6 for x in vv)):
                            conn = True
                    lines.append(
                        "tau=%.1f %s %s neigh=%d comps=%d max=%d "
                        "connected_6_7.5=%s sizes=%s"
                        % (tau, m, level, neigh, len(comps),
                           max([len(c) for c in comps], default=0), conn,
                           ",".join(str(len(c)) for c in comps)))
    # densified 1-D row: LEAD v=7.0, 0.25 s steps
    for tau in (0.2, 0.5):
        row = sorted([(f(r["dt"]), r) for (m, v, dt), r in cells.items()
                      if m == "lead" and abs(v - 7.0) < 1e-9
                      and r["n_valid"] != "0"], key=lambda x: x[0])
        hi = [(d, r) for d, r in row if r[class_key(tau)] == "high"]
        segs, cur = [], []
        for d, r in hi:
            if not cur or abs(d - cur[-1][0]) <= 0.26:
                cur.append((d, r))
            else:
                segs.append(cur); cur = [(d, r)]
        if cur:
            segs.append(cur)
        lines.append("C1 row tau=%.1f high_dt=%s segments=%s"
                     % (tau, ",".join("%+.2f" % d for d, _ in hi),
                        ";".join("%+.2f..%+.2f(n=%s)" % (
                            c[0][0], c[-1][0],
                            sum(int(r["n_valid"]) for _, r in c))
                            for c in segs)))
    # C3 local components (0.125 grid)
    for tau in (0.2, 0.5):
        pts = set()
        for (m, v, dt), r in cells.items():
            if (m == "lead" and 7.25 - 1e-9 <= v <= 7.75 + 1e-9
                    and -1.0 - 1e-9 <= dt <= -0.5 + 1e-9
                    and r["n_valid"] != "0"
                    and r[class_key(tau)] == "high"):
                pts.add((round(v / 0.125), round(dt / 0.125)))
        seen, comps = set(), []
        for p in pts:
            if p in seen:
                continue
            stack, comp = [p], []
            seen.add(p)
            while stack:
                q = stack.pop(); comp.append(q)
                for dq in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    z = (q[0] + dq[0], q[1] + dq[1])
                    if z in pts and z not in seen:
                        seen.add(z); stack.append(z)
            comps.append(comp)
        lines.append("C3 tau=%.1f high_cells=%d comps=%d sizes=%s"
                     % (tau, len(pts), len(comps),
                        ",".join(str(len(c)) for c in comps)))
    jac = jaccard(cells, VS, DTS)
    for k, v in jac.items():
        lines.append("Jaccard %s LEAD=%d VAD=%d inter=%d union=%d J=%s "
                     "lead_only=%d vad_only=%d"
                     % (k, v["lead"], v["vad"], v["inter"], v["union"],
                        "undefined" if v["J"] is None else "%.4f" % v["J"],
                        v["lead_only"], v["vad_only"]))
    with open(os.path.join(a.outdir, pre + "_components.txt"), "w") as fh:
        fh.write("\n".join(lines) + "\n")
    with open(os.path.join(a.outdir, pre + "_jaccard.json"), "w") as fh:
        json.dump(jac, fh, indent=2)

    # fig6 component map at 20%
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.5))
    cmap = plt.get_cmap("tab10")
    for ax, m in zip(axes, MODELS):
        comps = components(cells, m, VS, DTS, 0.2, "high", 4)
        for ci, c in enumerate(comps):
            for y, x in c:
                ax.add_patch(plt.Rectangle((x - .5, y - .5), 1, 1,
                                           color=cmap(ci % 10), alpha=.88))
                ax.text(x, y, "%d" % (ci + 1), ha="center", va="center",
                        fontsize=7, color="white")
        grid_axes(ax, VS, DTS)
        ax.set_title("%s — high components at 20%%, 4-neigh" % NAME[m])
    fig.tight_layout()
    fig.savefig(os.path.join(a.figdir, pre + "_fig6_components.png"), dpi=170)
    plt.close(fig)

    # fig7 run-level scatter
    runs = [r for r in csv.DictReader(open(a.runs))
            if r.get("valid") == "1" and abs(f(r.get("vp"), 0) - 1.5) < 1e-9]
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.8), sharey=True)
    rng = np.random.default_rng(7)
    for ax, m in zip(axes, MODELS):
        rr = [r for r in runs if r["model"] == m]
        for hit, color, lab in ((0, "#2ca02c", "no pedestrian collision"),
                                (1, "#d62728", "pedestrian collision")):
            xs = [f(r["delta_t_target"]) + rng.uniform(-.06, .06)
                  for r in rr if int(r["collision_pedestrian"]) == hit]
            ys = [f(r["v_target"]) + rng.uniform(-.06, .06)
                  for r in rr if int(r["collision_pedestrian"]) == hit]
            ax.scatter(xs, ys, s=9, c=color, alpha=.65, label=lab,
                       edgecolors="none")
        ax.set_xlim(-1.25, 1.75)
        ax.set_ylim(5.2, 8.3)
        ax.set_xlabel("Δt (s)")
        ax.set_title("%s — all runs (n=%d)" % (NAME[m], len(rr)))
        ax.grid(alpha=.2)
        ax.legend(fontsize=7, loc="upper right")
    axes[0].set_ylabel("v_e (m/s)")
    fig.tight_layout()
    fig.savefig(os.path.join(a.figdir, pre + "_fig7_scatter.png"), dpi=170)
    plt.close(fig)

    # fig8 C1: v=7.0 phase scan
    rows = [r for r in csv.DictReader(open(a.cells))
            if r["model"] == "lead" and abs(f(r["v"]) - 7.0) < 1e-9]
    rows = sorted(rows, key=lambda r: f(r["dt"]))
    if rows:
        xs = [f(r["dt"]) for r in rows]
        ys = [f(r["rate_ped"]) for r in rows]
        lo = [f(r["lo_ped"]) for r in rows]
        hi = [f(r["hi_ped"]) for r in rows]
        ns = [int(r["n_valid"]) for r in rows]
        fig, axes = plt.subplots(1, 2, figsize=(11.5, 4.4))
        ax = axes[0]
        ax.errorbar(xs, ys, yerr=[[y - l for y, l in zip(ys, lo)],
                                  [h - y for y, h in zip(ys, hi)]],
                    fmt="-o", color="#1f77b4", capsize=3, ms=4)
        for x, y, n in zip(xs, ys, ns):
            ax.annotate("n=%d" % n, (x, y), textcoords="offset points",
                        xytext=(0, 8), ha="center", fontsize=6,
                        color="#444")
        ax.axhline(0.2, color="gray", ls="--", lw=.8)
        ax.set_xlabel("Δt (s)")
        ax.set_ylabel("pedestrian collision rate")
        ax.set_title("LEAD v_e=7.0 m/s — Δt phase scan (Wilson 95%)")
        ax.set_ylim(-0.03, 1.03)
        ax.grid(alpha=.2)
        # mechanism: speed at zone entry and brake dose
        beh = {}
        bp = os.path.join(a.outdir, pre + "_behaviour_cells.csv")
        if os.path.exists(bp):
            for r in csv.DictReader(open(bp)):
                if (r["model"] == "lead" and abs(f(r["v"]) - 7.0) < 1e-9):
                    beh[round(f(r["dt"]), 3)] = r
        xs2 = [x for x in xs if x in beh]
        vv = [f(beh[x]["med_v_at_zone_entry"]) for x in xs2]
        bd = [f(beh[x]["med_brake_integral_to_zone"]) for x in xs2]
        ax2 = axes[1]
        ax2.plot(xs2, vv, "-o", color="#2ca02c", ms=3,
                 label="median v at zone entry")
        ax2.set_xlabel("Δt (s)")
        ax2.set_ylabel("v at zone entry (m/s)", color="#2ca02c")
        ax2.tick_params(axis="y", colors="#2ca02c")
        ax2.grid(alpha=.2)
        ax3 = ax2.twinx()
        ax3.plot(xs2, bd, "-s", color="#9467bd", ms=3,
                 label="median brake dose to zone")
        ax3.set_ylabel("brake dose to zone (s)", color="#9467bd")
        ax3.tick_params(axis="y", colors="#9467bd")
        ax2.set_title("LEAD v_e=7.0 — behaviour along Δt")
        fig.tight_layout()
        fig.savefig(os.path.join(a.figdir, pre + "_fig8_c1.png"), dpi=170)
        plt.close(fig)

    # fig18 C1 mode decomposition: rate = P(go) * hazard|go
    bp = os.path.join(a.outdir, pre + "_behaviour_cells.csv")
    if os.path.exists(bp):
        B = [r for r in csv.DictReader(open(bp))
             if r["model"] == "lead" and abs(f(r["v"]) - 7.0) < 1e-9
             and int(r["n"]) > 0]
        B.sort(key=lambda r: f(r["dt"]))
        if B:
            xs = [f(r["dt"]) for r in B]
            pgo = [int(r["n_nostop"]) / float(r["n"]) for r in B]
            haz = [f(r["hazard_nostop"]) if r.get("hazard_nostop") not in
                   (None, "") else 0.0 for r in B]
            rate = [f(r["collision"]) / float(r["n"]) for r in B]
            fig, ax = plt.subplots(figsize=(7.8, 4.6))
            ax.bar(xs, pgo, width=0.18, color="#aec7e8",
                   label="P(no full stop) = go")
            ax.plot(xs, haz, "-o", color="#d62728", ms=4,
                    label="P(collision | go)")
            ax.plot(xs, rate, "-s", color="black", ms=4,
                    label="observed rate")
            ax.plot(xs, [p * h for p, h in zip(pgo, haz)], "--",
                    color="#2ca02c", lw=1.2, label="product")
            ax.set_xlabel("Δt (s)")
            ax.set_ylabel("probability")
            ax.set_ylim(-0.03, 1.03)
            ax.grid(alpha=.2)
            ax.legend(fontsize=7)
            ax.set_title("LEAD v_e=7.0 — rate = P(go) × P(collision|go)")
            fig.tight_layout()
            fig.savefig(os.path.join(a.figdir, pre + "_fig18_c1_mode.png"),
                        dpi=170)
            plt.close(fig)

    # fig9 C2 local maps
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.6))
    for ax, m in zip(axes, MODELS):
        im = ax.imshow(mat(cells, m, C2_VS, C2_DTS, "rate_ped"), vmin=0,
                       vmax=1, cmap="RdYlGn_r", interpolation="nearest",
                       aspect="auto")
        annot(cells, m, ax, C2_VS, C2_DTS)
        grid_axes(ax, C2_VS, C2_DTS)
        ax.set_title("%s — late-band densification (k/n)" % NAME[m])
    fig.colorbar(im, ax=axes, fraction=0.03, pad=0.02, label="rate")
    fig.savefig(os.path.join(a.figdir, pre + "_fig9_c2.png"), dpi=170)
    plt.close(fig)

    # fig10 C3 local peak
    fig, ax = plt.subplots(figsize=(6.8, 4.8))
    im = ax.imshow(mat(cells, "lead", C3_VS, C3_DTS, "rate_ped"), vmin=0,
                   vmax=1, cmap="RdYlGn_r", interpolation="nearest",
                   aspect="auto")
    annot(cells, "lead", ax, C3_VS, C3_DTS, fs=7)
    grid_axes(ax, C3_VS, C3_DTS, xlabel="v_e (m/s, 0.125 steps)")
    ax.set_title("LEAD — narrow peak around (7.5, −1), k/n")
    fig.colorbar(im, ax=ax, fraction=0.04, pad=0.02, label="rate")
    fig.savefig(os.path.join(a.figdir, pre + "_fig10_c3.png"), dpi=170)
    plt.close(fig)

    # fig16 bubble map of every measured cell (no interpolation)
    fig, axes = plt.subplots(1, 2, figsize=(11.5, 4.8), sharey=True)
    for ax, m in zip(axes, MODELS):
        rr = [r for r in cells.values() if r["model"] == m
              and int(r["n_valid"]) > 0]
        xs = [f(r["dt"]) for r in rr]
        ys = [f(r["v"]) for r in rr]
        cs = [f(r["rate_ped"]) for r in rr]
        ss = [12 + 4.0 * int(r["n_valid"]) for r in rr]
        im = ax.scatter(xs, ys, s=ss, c=cs, cmap="RdYlGn_r", vmin=0,
                        vmax=1, edgecolors="black", linewidths=.3,
                        alpha=.85)
        ax.set_xlim(-1.25, 1.8)
        ax.set_ylim(5.2, 8.3)
        ax.set_xlabel("Δt (s)")
        ax.grid(alpha=.2)
        ax.set_title("%s — every measured cell (area ∝ n)" % NAME[m])
    axes[0].set_ylabel("v_e (m/s)")
    fig.colorbar(im, ax=axes, fraction=.03, pad=.02, label="rate")
    fig.savefig(os.path.join(a.figdir, pre + "_fig16_bubbles.png"), dpi=170)
    plt.close(fig)

    # summary
    summary = {"jaccard": jac, "cells": len(cells)}
    with open(os.path.join(a.outdir, pre + "_summary.json"), "w") as fh:
        json.dump(summary, fh, indent=2)
    print("\n".join(lines))
    print("figures ->", a.figdir)


if __name__ == "__main__":
    main()
