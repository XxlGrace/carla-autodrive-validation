#!/usr/bin/env python3
"""V2-A 1-D infeasibility report: rates + Wilson CI, any-collision/failure,
outcome matrix, threshold/connected components, min distance, collision speed,
representative trajectories."""
import argparse
import csv
import json
import math
import os
from collections import defaultdict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

COLOR = {"lead": "#1f77b4", "vad": "#d62728"}
NAME = {"lead": "LEAD", "vad": "VAD-Base"}
VAR = {"dt": "Δt (s)", "vp": "v_p (m/s)", "vref": "v_e (m/s)"}
TITLE = {"dt": "E1 — relative appearance time", "vp": "E2 — pedestrian speed",
         "vref": "E3 — ego initial speed"}
OUT_COLOR = {"safe_pass": "#2ca02c", "early_clear": "#17becf",
             "pedestrian_collision": "#d62728",
             "other_collision": "#ff7f0e", "scenario_timeout": "#7f7f7f",
             "technical_invalid": "#222222"}
OUT_SHORT = {"safe_pass": "safe", "early_clear": "early",
             "pedestrian_collision": "ped", "other_collision": "other",
             "scenario_timeout": "timeout", "technical_invalid": "invalid"}


def fnum(x, d=None):
    try:
        return float(x)
    except Exception:
        return d


def wilson(k, n, z=1.96):
    if n <= 0:
        return (0.0, 1.0)
    p = k / float(n)
    dd = 1 + z * z / n
    c = (p + z * z / (2 * n)) / dd
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4.0 * n * n)) / dd
    return max(0.0, c - h), min(1.0, c + h)


def load_trace(out):
    tr = []
    p = os.path.join(out, "trace.jsonl")
    if not os.path.exists(p):
        return tr
    for line in open(p):
        try:
            tr.append(json.loads(line))
        except Exception:
            pass
    return tr


def memberships(rows):
    """Physical-config grouping (V2-C rule).

    E1: v=7.5, vp=1.5, any dt (this includes the E3 7.5 group at dt=-1).
    E2: v=7.5, dt=0, any vp (includes the E1 dt=0 group at vp=1.5).
    E3: dt=-1, vp=1.5, any v (includes the E1 dt=-1 group at v=7.5).
    """
    e1, e2, e3 = [], [], []
    for r in rows:
        v = fnum(r.get("v_target"))
        dt = fnum(r.get("delta_t_target"))
        vp = fnum(r.get("vp"))
        if v is None or dt is None or vp is None:
            continue
        if abs(v - 7.5) < 1e-6 and abs(vp - 1.5) < 1e-6:
            rr = dict(r); rr["_x"] = dt; e1.append(rr)
        if abs(v - 7.5) < 1e-6 and abs(dt) < 1e-6:
            rr = dict(r); rr["_x"] = vp; e2.append(rr)
        if abs(dt + 1.0) < 1e-6 and abs(vp - 1.5) < 1e-6:
            rr = dict(r); rr["_x"] = v; e3.append(rr)
    return {"dt": e1, "vp": e2, "vref": e3}


def group_stats(rs):
    g = defaultdict(list)
    for r in rs:
        if r.get("valid") != "1":
            continue
        g[round(r["_x"], 3)].append(r)
    out = []
    for x in sorted(g):
        rr = g[x]
        n = len(rr)
        kp = sum(1 for r in rr if r.get("collision_pedestrian") == "1")
        ka = sum(1 for r in rr if r.get("collision_any") == "1")
        kf = sum(1 for r in rr
                 if r.get("termination_reason") not in ("safe_pass",
                                                        "early_clear"))
        out.append({"x": x, "n": n, "kp": kp, "ka": ka, "kf": kf,
                    "lo_p": wilson(kp, n)[0], "hi_p": wilson(kp, n)[1],
                    "lo_a": wilson(ka, n)[0], "hi_a": wilson(ka, n)[1]})
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", required=True)
    ap.add_argument("--figdir", required=True)
    args = ap.parse_args()
    rows = list(csv.DictReader(open(args.runs)))
    os.makedirs(args.figdir, exist_ok=True)
    mem = memberships(rows)

    # ------------------------------------------------ rates + Wilson (ped)
    fig, axes = plt.subplots(1, 3, figsize=(11, 3.9))
    for ax, key in zip(axes, ("dt", "vp", "vref")):
        for m in ("lead", "vad"):
            rs = [r for r in mem[key] if r["model"] == m]
            st = group_stats(rs)
            if not st:
                continue
            xs = [s["x"] for s in st]
            ys = [s["kp"] / s["n"] for s in st]
            lo = [s["lo_p"] for s in st]
            hi = [s["hi_p"] for s in st]
            ax.errorbar(xs, ys, yerr=[[y - l for y, l in zip(ys, lo)],
                                      [h - y for y, h in zip(ys, hi)]],
                        fmt="-o", ms=4, capsize=3, color=COLOR[m],
                        label=NAME[m])
            for s in st:
                if s["kp"]:
                    ax.annotate("%d/%d" % (s["kp"], s["n"]),
                                (s["x"], s["kp"] / s["n"]),
                                textcoords="offset points", xytext=(0, 7),
                                ha="center", fontsize=6, color=COLOR[m])
        ax.set_xlabel(VAR[key])
        ax.set_title(TITLE[key])
        ax.set_ylim(-0.03, 1.03)
        ax.grid(alpha=0.25)
        ax.legend(fontsize=7)
    axes[0].set_ylabel("pedestrian collision rate")
    fig.suptitle("Pedestrian collision rate — V2-A/B/C (up to 30 runs per point)")
    fig.tight_layout()
    fig.savefig(os.path.join(args.figdir, "v2_fig1_ped_rate.png"), dpi=170)
    plt.close(fig)

    # --------------------------------------------- any + task failure rate
    fig, axes = plt.subplots(1, 3, figsize=(11, 3.9))
    for ax, key in zip(axes, ("dt", "vp", "vref")):
        for m, ls in (("lead", "-"), ("vad", "--")):
            rs = [r for r in mem[key] if r["model"] == m]
            st = group_stats(rs)
            if not st:
                continue
            xs = [s["x"] for s in st]
            ax.plot(xs, [s["ka"] / s["n"] for s in st], ls, marker="o",
                    ms=3.5, color=COLOR[m], label="%s any" % NAME[m])
            ax.plot(xs, [s["kf"] / s["n"] for s in st], ls, marker="s",
                    ms=3, color=COLOR[m], alpha=0.55,
                    label="%s failure" % NAME[m])
        ax.set_xlabel(VAR[key])
        ax.set_title(TITLE[key])
        ax.set_ylim(-0.03, 1.03)
        ax.grid(alpha=0.25)
        ax.legend(fontsize=6)
    axes[0].set_ylabel("rate")
    fig.suptitle("Any-collision and task-failure rate "
                 "(failure = collision or timeout)")
    fig.tight_layout()
    fig.savefig(os.path.join(args.figdir, "v2_fig2_any_failure.png"), dpi=170)
    plt.close(fig)

    # ------------------------------------------------------- outcome matrix
    maxrep = 1
    for key in ("dt", "vp", "vref"):
        for m in ("lead", "vad"):
            rs = [r for r in mem[key] if r["model"] == m]
            maxrep = max(maxrep, len({int(fnum(r.get("repeat"), 0) or 0)
                                      for r in rs}) * 2)
    fig, axes = plt.subplots(1, 3, figsize=(11.5, max(4.2, 0.16 * maxrep + 2)))
    for ax, key in zip(axes, ("dt", "vp", "vref")):
        xs = sorted({round(r["_x"], 3) for r in mem[key]})
        ylab = []
        yi = 0
        for m in ("lead", "vad"):
            reps = sorted({int(fnum(r.get("repeat"), 0) or 0)
                           for r in mem[key] if r["model"] == m})
            for rep in reps:
                for x, val in enumerate(xs):
                    rr = [r for r in mem[key] if r["model"] == m
                          and abs(r["_x"] - val) < 1e-6
                          and int(fnum(r.get("repeat"), 0) or 0) == rep]
                    if not rr:
                        continue
                    term = rr[0].get("termination_reason", "")
                    if rr[0].get("valid") != "1":
                        term = "technical_invalid"
                    ax.add_patch(Rectangle((x - 0.43, yi - 0.43), 0.86, 0.86,
                                           color=OUT_COLOR.get(term, "white"),
                                           ec="black", lw=0.4))
                ylab.append("%s r%s" % (NAME[m], rep))
                yi += 1
        ax.set_xticks(range(len(xs)))
        ax.set_xticklabels(["%g" % v for v in xs], rotation=45, fontsize=6)
        ax.set_yticks(range(len(ylab)))
        ax.set_yticklabels(ylab, fontsize=5.5)
        ax.set_xlim(-0.55, len(xs) - 0.45)
        ax.set_ylim(len(ylab) - 0.5, -0.5)
        ax.set_xlabel(VAR[key], fontsize=8)
        ax.set_title(TITLE[key], fontsize=9)
    fig.suptitle("Per-run outcome matrix (V2-A/B/C, physical-config grouping)")
    fig.tight_layout()
    fig.savefig(os.path.join(args.figdir, "v2_fig3_matrix.png"), dpi=170)
    plt.close(fig)

    # --------------------------------------- thresholds + components
    fig, axes = plt.subplots(1, 3, figsize=(11, 3.9))
    for ax, key in zip(axes, ("dt", "vp", "vref")):
        for m in ("lead", "vad"):
            rs = [r for r in mem[key] if r["model"] == m]
            st = group_stats(rs)
            if not st:
                continue
            xs = [s["x"] for s in st]
            dy = -0.025 if m == "lead" else 0.025
            for tau, mk in ((0.2, "o"), (0.5, "s"), (0.8, "^")):
                lo = [s["lo_p"] for s in st]
                hi = [s["hi_p"] for s in st]
                cols = ["#d62728" if l >= tau else
                        ("#2ca02c" if h < tau else "#ff7f0e")
                        for l, h in zip(lo, hi)]
                for c in ("#d62728", "#2ca02c", "#ff7f0e"):
                    sel = [x for x, cc in zip(xs, cols) if cc == c]
                    if sel:
                        ax.scatter(sel, [tau + dy] * len(sel), marker=mk,
                                   s=20, color=c, label=None)
            # empirical rate line for context
            ax.plot(xs, [s["kp"] / s["n"] for s in st], color=COLOR[m],
                    lw=0.8, alpha=0.6)
        ax.set_xlabel(VAR[key])
        ax.set_yticks([0.2, 0.5, 0.8])
        ax.set_yticklabels(["20%", "50%", "80%"])
        ax.set_ylim(0.0, 1.0)
        ax.grid(alpha=0.25)
        ax.set_title(TITLE[key])
    axes[0].set_ylabel("threshold τ")
    fig.suptitle("Wilson-CI classification at 20/50/80 % "
                 "(red high, green low, orange uncertain)")
    fig.tight_layout()
    fig.savefig(os.path.join(args.figdir, "v2_fig4_threshold.png"), dpi=170)
    plt.close(fig)

    # ------------------------------------- min distance and collision speed
    fig, axes = plt.subplots(2, 3, figsize=(11, 6.2), sharex="col")
    for j, key in enumerate(("dt", "vp", "vref")):
        for m in ("lead", "vad"):
            rs = [r for r in mem[key] if r["model"] == m and
                  r.get("valid") == "1" and fnum(r.get("min_distance_m"))
                  is not None]
            by = defaultdict(list)
            for r in rs:
                by[round(r["_x"], 3)].append(fnum(r["min_distance_m"]))
            xs = sorted(by)
            axes[0][j].plot(xs, [min(by[x]) for x in xs], marker="v", ms=3,
                            color=COLOR[m], label="%s min" % NAME[m])
            axes[0][j].plot(xs, [sum(by[x]) / len(by[x]) for x in xs],
                            marker="o", ms=3, ls="--", color=COLOR[m],
                            label="%s mean" % NAME[m])
            cs = defaultdict(list)
            for r in rs:
                v = fnum(r.get("collision_speed"))
                if v is not None:
                    cs[round(r["_x"], 3)].append(v)
            if cs:
                axes[1][j].plot(sorted(cs),
                                [sum(cs[x]) / len(cs[x]) for x in sorted(cs)],
                                marker="x", color=COLOR[m],
                                label="%s collision speed" % NAME[m])
        axes[0][j].set_title(TITLE[key], fontsize=8)
        axes[0][j].set_ylabel("min ego-walker distance (m)")
        axes[0][j].grid(alpha=0.25)
        axes[0][j].legend(fontsize=6)
        axes[1][j].set_xlabel(VAR[key])
        axes[1][j].set_ylabel("collision speed (m/s)")
        axes[1][j].grid(alpha=0.25)
        axes[1][j].legend(fontsize=6)
    fig.tight_layout()
    fig.savefig(os.path.join(args.figdir, "v2_fig5_distance_speed.png"),
                dpi=170)
    plt.close(fig)

    # --------------------------------------------- representative traces (E3)
    vals = (5.0, 6.0, 6.5, 7.0, 7.5)
    fig, axes = plt.subplots(2, len(vals), figsize=(2.3 * len(vals), 5.4),
                             sharey=True, squeeze=False)
    for j, v in enumerate(vals):
        for i, m in enumerate(("lead", "vad")):
            ax = axes[i][j]
            rs = [r for r in mem["vref"] if r["model"] == m
                  and abs(r["_x"] - v) < 1e-6 and r.get("valid") == "1"]
            if not rs:
                ax.set_title("%s v=%g (no valid run)" % (NAME[m], v),
                             fontsize=7)
                continue
            kp = sum(1 for r in rs if r.get("collision_pedestrian") == "1")
            want_coll = kp * 2 >= len(rs)
            rs.sort(key=lambda r: (0 if (r.get("collision_pedestrian") == "1")
                                   == want_coll else 1,
                                   int(fnum(r.get("repeat"), 0) or 0)))
            r = rs[0]
            tr = load_trace(r["out_dir"])
            if not tr:
                continue
            th = fnum(r.get("t_handover"))
            tt = [x["t"] - th for x in tr]
            ax.plot(tt, [x["ego_speed"] for x in tr], color=COLOR[m], lw=1.2)
            for key2, c, ls in (("release_actual", "orange", ":"),
                                ("p_actual", "purple", "-.")):
                tval = fnum(r.get(key2))
                if tval is not None:
                    ax.axvline(tval - th, color=c, ls=ls, lw=0.8)
            term = r.get("termination_reason")
            if term.endswith("collision"):
                ct = fnum(r.get("collision_first_time"))
                if ct is not None:
                    ax.axvline(ct - th, color="red", lw=1.2)
            elif term in ("safe_pass", "early_clear"):
                ax.axvline(fnum(r.get("termination_time")) - th,
                           color="green", lw=1.0)
            ax.set_title("%s v=%g  %d/%d ped" % (
                NAME[m], v, kp, len(rs)), fontsize=7)
            ax.grid(alpha=0.2)
            if i == 1:
                ax.set_xlabel("t - handover (s)", fontsize=7)
            if j == 0:
                ax.set_ylabel("ego speed (m/s)", fontsize=7)
    fig.suptitle("Representative E3 traces at the 5–7.5 m/s edge "
                 "(majority outcome)")
    fig.tight_layout()
    fig.savefig(os.path.join(args.figdir, "v2_fig6_traces.png"), dpi=170)
    plt.close(fig)

    # ---------------------------------------------------------- summary CSV
    out_rows = []
    for key in ("dt", "vp", "vref"):
        for m in ("lead", "vad"):
            rs = [r for r in mem[key] if r["model"] == m]
            for st in group_stats(rs):
                out_rows.append({
                    "exp": key, "model": m, "x": "%.3f" % st["x"],
                    "n": st["n"], "k_ped": st["kp"], "k_any": st["ka"],
                    "k_fail": st["kf"],
                    "rate_ped": "%.4f" % (st["kp"] / st["n"]),
                    "wilson_ped_lo": "%.4f" % st["lo_p"],
                    "wilson_ped_hi": "%.4f" % st["hi_p"],
                    "rate_any": "%.4f" % (st["ka"] / st["n"]),
                    "wilson_any_lo": "%.4f" % st["lo_a"],
                    "wilson_any_hi": "%.4f" % st["hi_a"],
                    "rate_fail": "%.4f" % (st["kf"] / st["n"]),
                })
    with open(os.path.join(args.figdir, "v2_summary.csv"), "w",
              newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(out_rows[0].keys()))
        w.writeheader()
        w.writerows(out_rows)

    # ---------------------------------------------------------- text tables
    print("exp model x n kp k_any k_fail")
    for key in ("dt", "vp", "vref"):
        for m in ("lead", "vad"):
            for s in group_stats([r for r in mem[key] if r["model"] == m]):
                print("%-4s %-4s %-6.2f %d %d %d %d"
                      % (key, m, s["x"], s["n"], s["kp"], s["ka"], s["kf"]))
    print("figures written to", args.figdir)


if __name__ == "__main__":
    main()
