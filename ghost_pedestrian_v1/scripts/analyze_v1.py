#!/usr/bin/env python3
"""Aggregate V1/V1.1 runs.csv into summary.csv and figures.

V1.1 figures per variable:
  1. pedestrian collision rate with Wilson error bars (both models);
  2. pedestrian vs any-object collision rate (per model);
  3. per-seed outcome matrix;
  4. CI-based three-state classification at several thresholds.
Plus one trajectory comparison (LEAD E3 by default).
"""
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

VAR_LABEL = {
    "delta_t": "relative appearance time difference  $\\Delta t$ (s)",
    "vp": "pedestrian speed $v_p$ (m/s)",
    "vref": "ego reference speed $v_{ref}$ (m/s)",
}
EXP_TITLE = {
    "delta_t": "E1 - appearance timing",
    "vp": "E2 - pedestrian speed",
    "vref": "E3 - ego initial speed",
}
COLORS = {"lead": "#1f77b4", "vad": "#d62728"}
SEED_COLORS = ["#1f77b4", "#ff7f0e", "#2ca02c", "#9467bd", "#8c564b",
               "#e377c2", "#7f7f7f", "#bcbd22", "#17becf"]


def wilson(k, n, z=1.96):
    if n <= 0:
        return (float("nan"), float("nan"))
    p = k / float(n)
    d = 1.0 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4.0 * n * n)) / d
    return (max(0.0, c - h), min(1.0, c + h))


def fnum(x, default=None):
    try:
        return float(x)
    except Exception:
        return default


def load_json(path):
    try:
        return json.load(open(path))
    except Exception:
        return {}


def outcome(x):
    if x["valid"] != "1":
        return "invalid"
    if x["collision_pedestrian"] == "1":
        return "ped"
    if x["collision_other"] == "1":
        return "other"
    if x["passed"] == "1":
        return "pass"
    return "not_passed"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--figdir", required=True)
    ap.add_argument("--tau", type=float, default=0.5)
    ap.add_argument("--traj-model", default="lead")
    ap.add_argument("--traj-var", default="vref")
    ap.add_argument("--traj-targets", default="5.0,6.0,7.0")
    args = ap.parse_args()

    rows = list(csv.DictReader(open(args.runs)))
    os.makedirs(args.figdir, exist_ok=True)
    groups = defaultdict(list)
    for r in rows:
        try:
            tv = round(float(r["target_value"]), 3)
        except Exception:
            continue
        groups[(r["model"], r["variable"], tv)].append(r)

    out_rows = []
    for (model, var, target), rs in sorted(
            groups.items(), key=lambda kv: (kv[0][1], kv[0][0], kv[0][2])):
        valid = [x for x in rs if x["valid"] == "1"]
        n = len(valid)
        kp = sum(1 for x in valid if x["collision_pedestrian"] == "1")
        ko = sum(1 for x in valid if x["collision_other"] == "1")
        ka = sum(1 for x in valid
                 if x.get("collision_any") == "1"
                 or x["collision_pedestrian"] == "1"
                 or x["collision_other"] == "1")
        nps = sum(1 for x in valid
                  if x["passed"] == "0"
                  and x["collision_pedestrian"] != "1"
                  and x["collision_other"] != "1")
        lo_p, hi_p = wilson(kp, n) if n else (float("nan"),) * 2
        lo_a, hi_a = wilson(ka, n) if n else (float("nan"),) * 2
        lag = [abs(fnum(x["release_lag_s"], 0.0)) for x in rs
               if fnum(x["release_lag_s"]) is not None]
        perr = [abs(fnum(x["p_time_error_s"], 0.0)) for x in rs
                if fnum(x["p_time_error_s"]) is not None]
        wall = [fnum(x["wall_s"]) for x in rs if fnum(x["wall_s"])]
        out_rows.append({
            "model": model, "variable": var, "target_value": target,
            "planned": len(rs), "n": n,
            "k_ped": kp, "rate_ped": "%.4f" % (kp / n) if n else "",
            "wilson_ped_lo": "%.4f" % lo_p if n else "",
            "wilson_ped_hi": "%.4f" % hi_p if n else "",
            "k_other": ko, "rate_other": "%.4f" % (ko / n) if n else "",
            "k_any": ka, "rate_any": "%.4f" % (ka / n) if n else "",
            "wilson_any_lo": "%.4f" % lo_a if n else "",
            "wilson_any_hi": "%.4f" % hi_a if n else "",
            "not_passed_no_collision": nps,
            "invalid": len(rs) - n,
            "mean_abs_release_lag_s": ("%.3f" % (sum(lag) / len(lag))
                                       if lag else ""),
            "max_abs_p_time_error_s": ("%.3f" % max(perr) if perr else ""),
            "mean_wall_s": ("%.0f" % (sum(wall) / len(wall))
                            if wall else ""),
        })

    with open(args.out, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(out_rows[0].keys()))
        w.writeheader()
        w.writerows(out_rows)
    print("wrote", args.out)

    def pts(model, var, key):
        rs = [r for r in out_rows if r["variable"] == var and r["model"] == model]
        rs.sort(key=lambda r: r["target_value"])
        return rs

    # ---------------------------------------------------------- figure 1
    for var in sorted({r["variable"] for r in out_rows}):
        models = sorted({r["model"] for r in out_rows if r["variable"] == var})
        fig, ax = plt.subplots(figsize=(7.2, 4.4))
        ax.set_title("%s - pedestrian collision rate" % EXP_TITLE.get(var, var))
        ax.set_xlabel(VAR_LABEL.get(var, var))
        ax.set_ylabel("pedestrian collision rate $k/n$")
        ax.set_ylim(-0.03, 1.03)
        ax.set_yticks([0, 0.2, 0.4, 0.6, 0.8, 1.0])
        ax.set_yticklabels(["0%", "20%", "40%", "60%", "80%", "100%"])
        ax.grid(alpha=0.25)
        for m in models:
            ps = pts(m, var, "rate_ped")
            ps = [r for r in ps if r["n"]]
            xs = [float(r["target_value"]) for r in ps]
            ys = [float(r["rate_ped"]) for r in ps]
            lo = [float(r["wilson_ped_lo"]) for r in ps]
            hi = [float(r["wilson_ped_hi"]) for r in ps]
            ax.errorbar(xs, ys, yerr=[[y - l for y, l in zip(ys, lo)],
                                      [h - y for y, h in zip(ys, hi)]],
                        fmt="-o", ms=4, capsize=3,
                        color=COLORS.get(m), label=m)
            for x, y, r in zip(xs, ys, ps):
                ax.annotate("%d/%d" % (r["k_ped"], r["n"]), (x, y),
                            textcoords="offset points", xytext=(0, 8),
                            ha="center", fontsize=6.5,
                            color=COLORS.get(m))
        ax.axhline(args.tau, color="gray", ls="--", lw=1)
        ax.legend(loc="best", fontsize=8)
        fig.tight_layout()
        for ext in ("png", "pdf"):
            fig.savefig(os.path.join(args.figdir, "%s_ped_rate.%s" % (var, ext)),
                        dpi=170)
        plt.close(fig)

    # ---------------------------------------------------------- figure 2
    for var in sorted({r["variable"] for r in out_rows}):
        models = sorted({r["model"] for r in out_rows if r["variable"] == var})
        fig, axes = plt.subplots(1, len(models), figsize=(10.5, 4.2),
                                 sharey=True, squeeze=False)
        for i, m in enumerate(models):
            ax = axes[0][i]
            ax.set_title("%s - %s" % (m.upper(),
                                      EXP_TITLE.get(var, var)))
            ax.set_xlabel(VAR_LABEL.get(var, var))
            if i == 0:
                ax.set_ylabel("rate $k/n$")
            ax.set_ylim(-0.03, 1.03)
            ax.set_yticks([0, 0.2, 0.4, 0.6, 0.8, 1.0])
            ax.set_yticklabels(["0%", "20%", "40%", "60%", "80%", "100%"])
            ax.grid(alpha=0.25)
            ps = [r for r in pts(m, var, "rate_any") if r["n"]]
            xs = [float(r["target_value"]) for r in ps]
            for key, lo_k, hi_k, color, label in (
                    ("rate_ped", "wilson_ped_lo", "wilson_ped_hi",
                     "#1f77b4", "pedestrian only"),
                    ("rate_any", "wilson_any_lo", "wilson_any_hi",
                     "#d62728", "any collision")):
                ys = [float(r[key]) for r in ps]
                lo = [float(r[lo_k]) for r in ps]
                hi = [float(r[hi_k]) for r in ps]
                ax.errorbar(xs, ys,
                            yerr=[[y - l for y, l in zip(ys, lo)],
                                  [h - y for y, h in zip(ys, hi)]],
                            fmt="-o", ms=3.5, capsize=2.5,
                            color=color, label=label)
            ax.legend(loc="best", fontsize=7)
        fig.tight_layout()
        for ext in ("png", "pdf"):
            fig.savefig(os.path.join(args.figdir,
                                     "%s_any_vs_ped.%s" % (var, ext)), dpi=170)
        plt.close(fig)

    # ---------------------------------------------------------- figure 3
    for var in sorted({r["variable"] for r in out_rows}):
        models = sorted({r["model"] for r in out_rows if r["variable"] == var})
        fig, axes = plt.subplots(1, len(models), figsize=(11, 3.6),
                                 squeeze=False)
        for i, m in enumerate(models):
            ax = axes[0][i]
            ax.set_title("%s - per-seed outcome" % m.upper())
            rs = [r for r in rows if r["variable"] == var and r["model"] == m]
            targets = sorted({round(float(r["target_value"]), 3) for r in rs})
            seeds = sorted({int(float(r.get("seed") or 0)) for r in rs})
            for si, seed in enumerate(seeds):
                for target in targets:
                    cell = [r for r in rs if int(float(r.get("seed") or 0)) == seed
                            and round(float(r["target_value"]), 3) == target]
                    if not cell:
                        continue
                    o = outcome(cell[0])
                    color = {"ped": "#d62728", "other": "#ff7f0e",
                             "pass": "#2ca02c", "not_passed": "#7f7f7f",
                             "invalid": "#dddddd"}[o]
                    ax.add_patch(Rectangle((target, si), 0.0, 0.0, alpha=0))
                    ax.scatter([target], [si], s=120, marker="s",
                               color=color, edgecolors="black", linewidths=0.3)
            ax.set_yticks(seeds)
            ax.set_yticklabels(["seed %d" % s for s in seeds])
            ax.set_xticks(targets)
            ax.set_xticklabels(["%g" % t for t in targets], rotation=45,
                               fontsize=7)
            ax.set_xlabel(VAR_LABEL.get(var, var))
            ax.set_ylim(-0.7, len(seeds) - 0.3)
            ax.grid(alpha=0.2, axis="x")
        fig.tight_layout()
        for ext in ("png", "pdf"):
            fig.savefig(os.path.join(args.figdir,
                                     "%s_seed_matrix.%s" % (var, ext)), dpi=170)
        plt.close(fig)

    # ---------------------------------------------------------- figure 4
    for var in sorted({r["variable"] for r in out_rows}):
        models = sorted({r["model"] for r in out_rows if r["variable"] == var})
        fig, axes = plt.subplots(1, len(models), figsize=(10.5, 4.4),
                                 sharey=True, squeeze=False)
        for i, m in enumerate(models):
            ax = axes[0][i]
            ax.set_title("%s - CI classification at tau=%.2f" % (m.upper(),
                                                                 args.tau))
            ps = [r for r in pts(m, var, "rate_ped") if r["n"]]
            xs = [float(r["target_value"]) for r in ps]
            ys = [float(r["rate_ped"]) for r in ps]
            lo = [float(r["wilson_ped_lo"]) for r in ps]
            hi = [float(r["wilson_ped_hi"]) for r in ps]
            colors = []
            for l, h in zip(lo, hi):
                if l >= args.tau:
                    colors.append("#d62728")       # high evidence
                elif h < args.tau:
                    colors.append("#2ca02c")       # low evidence
                else:
                    colors.append("#ff7f0e")       # uncertain
            ax.errorbar(xs, ys, yerr=[[y - l for y, l in zip(ys, lo)],
                                      [h - y for y, h in zip(ys, hi)]],
                        fmt="none", ecolor="gray", capsize=3)
            ax.scatter(xs, ys, c=colors, s=30, zorder=3)
            ax.axhline(args.tau, color="gray", ls="--", lw=1)
            ax.set_ylim(-0.03, 1.03)
            ax.set_yticks([0, 0.2, 0.4, 0.6, 0.8, 1.0])
            ax.set_yticklabels(["0%", "20%", "40%", "60%", "80%", "100%"])
            ax.set_xlabel(VAR_LABEL.get(var, var))
            if i == 0:
                ax.set_ylabel("pedestrian collision rate")
            ax.grid(alpha=0.25)
        fig.tight_layout()
        for ext in ("png", "pdf"):
            fig.savefig(os.path.join(args.figdir,
                                     "%s_threshold.%s" % (var, ext)), dpi=170)
        plt.close(fig)

    # ---------------------------------------------------- threshold table
    print("\nCI classification (pedestrian rate):")
    for tau in (0.3, 0.5, 0.7, 0.9):
        for m in sorted({r["model"] for r in out_rows}):
            classes = []
            for var in sorted({r["variable"] for r in out_rows}):
                ps = [r for r in pts(m, var, "rate_ped") if r["n"]]
                ps.sort(key=lambda r: r["target_value"])
                high = [r for r in ps if float(r["wilson_ped_lo"]) >= tau]
                comps = 0
                prev = None
                for r in ps:
                    if r in high:
                        if prev is None or prev not in high:
                            comps += 1
                    prev = r
                un = sum(1 for r in ps
                         if not (float(r["wilson_ped_lo"]) >= tau)
                         and not (float(r["wilson_ped_hi"]) < tau))
                classes.append("%s: high=%d/%d uncertain=%d comps=%d"
                               % (var, len(high), len(ps), un, comps))
            print("  tau=%.1f %s  %s" % (tau, m, " | ".join(classes)))

    # ------------------------------------------------------- trajectories
    tmod, tvar = args.traj_model, args.traj_var
    targets = [float(x) for x in args.traj_targets.split(",") if x.strip()]
    picks = []
    for t in targets:
        cand = [r for r in rows if r["model"] == tmod and r["variable"] == tvar
                and r.get("out_dir")
                and abs(float(r["target_value"]) - t) < 1e-6
                and r["summary_ok"] == "1"]
        cand.sort(key=lambda r: (int(float(r.get("seed") or 0)),
                                 int(float(r.get("repeat") or 0))))
        if cand:
            picks.append(cand[0])
    if picks:
        fig, axes = plt.subplots(4, 1, figsize=(7.4, 9.0), sharex=True)
        for r in picks:
            out = r["out_dir"]
            tr = []
            if os.path.exists(os.path.join(out, "trace.jsonl")):
                for line in open(os.path.join(out, "trace.jsonl")):
                    try:
                        tr.append(json.loads(line))
                    except Exception:
                        pass
            if not tr:
                continue
            d = load_json(os.path.join(out, "summary.json"))
            geom = d.get("geometry") or {}
            try:
                cx, cy = geom["crossing"][0], geom["crossing"][1]
                yaw = math.radians(geom.get("crossing_yaw", 0.0))
                fx, fy = math.cos(yaw), math.sin(yaw)
            except Exception:
                fx = fy = None
            ts = [x["t"] for x in tr]
            label = "%s=%g (%s, %s)" % (
                r["variable"], float(r["target_value"]),
                r["seed"], (d.get("termination_reason") or "?"))
            axes[0].plot(ts, [x.get("ego_speed", 0) for x in tr], label=label)
            if fx is not None:
                s = [((x.get("ego_x", 0) - cx) * fx
                      + (x.get("ego_y", 0) - cy) * fy) for x in tr]
                axes[1].plot(ts, s, label=label)
            axes[2].plot(ts, [x.get("ped_lateral") for x in tr], label=label)
            axes[3].plot(ts, [x.get("brake", 0) for x in tr], ls="--")
            axes[3].plot(ts, [x.get("throttle", 0) for x in tr], ls=":")
        axes[0].set_ylabel("ego speed (m/s)")
        axes[1].set_ylabel("signed distance to line (m)")
        axes[2].set_ylabel("pedestrian lateral offset (m)")
        axes[3].set_ylabel("brake (--) / throttle (:.)")
        axes[3].set_xlabel("simulation time (s)")
        for ax in axes:
            ax.grid(alpha=0.25)
        axes[0].legend(fontsize=7)
        fig.suptitle("%s %s - closed-loop trajectories" % (tmod.upper(), tvar))
        fig.tight_layout()
        for ext in ("png", "pdf"):
            fig.savefig(os.path.join(args.figdir, "%s_%s_traj.%s"
                                     % (tmod, tvar, ext)), dpi=170)
        plt.close(fig)
        print("trajectory figure written")


if __name__ == "__main__":
    main()
