#!/usr/bin/env python3
"""Aggregate V1 runs.csv -> summary.csv + per-variable probability/strip plots."""
import argparse
import csv
import math
import os
from collections import defaultdict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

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


def wilson(k, n, z=1.96):
    if n <= 0:
        return (float("nan"), float("nan"))
    p = k / float(n)
    d = 1.0 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4.0 * n * n)) / d
    return (max(0.0, c - h), min(1.0, c + h))


def fnum(x):
    try:
        return float(x)
    except Exception:
        return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--figdir", required=True)
    ap.add_argument("--tau", type=float, default=0.5)
    args = ap.parse_args()

    rows = list(csv.DictReader(open(args.runs)))
    os.makedirs(args.figdir, exist_ok=True)
    groups = defaultdict(list)
    for r in rows:
        key = (r["model"], r["variable"], round(float(r["target_value"]), 3))
        groups[key].append(r)

    out_rows = []
    for (model, var, target), rs in sorted(
            groups.items(), key=lambda kv: (kv[0][1], kv[0][0], kv[0][2])):
        valid = [x for x in rs if x["valid"] == "1"]
        n = len(valid)
        k = sum(1 for x in valid if x["collision_pedestrian"] == "1")
        rate = k / float(n) if n else float("nan")
        lo, hi = wilson(k, n) if n else (float("nan"), float("nan"))
        not_passed = sum(1 for x in valid if x["passed"] == "0")
        invalid = len(rs) - n
        lags = [abs(fnum(x["release_lag_s"])) for x in rs
                if fnum(x["release_lag_s"]) is not None]
        perr = [abs(fnum(x["p_time_error_s"])) for x in rs
                if fnum(x["p_time_error_s"]) is not None]
        v0 = [fnum(x["speed_at_t0_mps"]) for x in rs]
        v0 = [v for v in v0 if v is not None]
        md = [fnum(x["min_distance_m"]) for x in valid]
        md = [v for v in md if v is not None]
        walls = [fnum(x["wall_s"]) for x in rs]
        walls = [v for v in walls if v is not None]
        out_rows.append({
            "model": model, "variable": var, "target_value": target,
            "planned": len(rs), "n": n, "k": k, "rate": "%.4f" % rate,
            "wilson_lo": "%.4f" % lo, "wilson_hi": "%.4f" % hi,
            "high_failure": int(rate >= args.tau) if n else "",
            "not_passed": not_passed, "invalid": invalid,
            "mean_abs_release_lag_s": ("%.3f" % (sum(lags) / len(lags))
                                       if lags else ""),
            "max_abs_p_time_error_s": ("%.3f" % max(perr) if perr else ""),
            "mean_speed_at_t0_mps": ("%.3f" % (sum(v0) / len(v0))
                                     if v0 else ""),
            "mean_min_distance_m": ("%.3f" % (sum(md) / len(md))
                                    if md else ""),
            "mean_wall_s": ("%.1f" % (sum(walls) / len(walls))
                            if walls else ""),
        })

    with open(args.out, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(out_rows[0].keys()))
        w.writeheader()
        w.writerows(out_rows)
    print("wrote", args.out)

    for var in sorted({r["variable"] for r in out_rows}):
        models = sorted({r["model"] for r in out_rows if r["variable"] == var})
        fig, (ax, ax2) = plt.subplots(
            2, 1, figsize=(7.2, 6.4), sharex=True,
            gridspec_kw={"height_ratios": [2.2, 1.4]})
        ax.set_title("%s" % EXP_TITLE.get(var, var))
        ax.set_ylabel("pedestrian collision rate $k/n$")
        ax.set_ylim(-0.03, 1.03)
        ax.grid(alpha=0.25)
        for m in models:
            pts = sorted([r for r in out_rows
                          if r["variable"] == var and r["model"] == m],
                         key=lambda r: r["target_value"])
            xs = [r["target_value"] for r in pts]
            ys = [r["rate"] for r in pts]
            lo = [r["wilson_lo"] for r in pts]
            hi = [r["wilson_hi"] for r in pts]
            ax.plot(xs, ys, "-o", ms=4, color=COLORS.get(m, None), label=m)
            ax.fill_between(xs, lo, hi, color=COLORS.get(m, "gray"),
                            alpha=0.15, linewidth=0)
            for x, y, r in zip(xs, ys, pts):
                ax.annotate("%d/%d" % (r["k"], r["n"]), (x, y),
                            textcoords="offset points", xytext=(0, 7),
                            ha="center", fontsize=6.5,
                            color=COLORS.get(m, "black"))
        ax.axhline(args.tau, color="gray", ls="--", lw=1)
        ax.legend(loc="best", fontsize=8)

        ax2.set_ylabel("per-run outcome")
        ax2.set_yticks([0, 1, 2, 3])
        ax2.set_yticklabels(["collision", "passed", "not passed", "invalid"],
                            fontsize=8)
        ax2.set_ylim(-0.5, 3.5)
        ax2.grid(alpha=0.25, axis="x")
        for m in models:
            rs = [r for r in rows if r["variable"] == var and r["model"] == m]
            jitter = 0.0
            for r in sorted(rs, key=lambda r: float(r["target_value"])):
                x = float(r["target_value"]) + jitter
                jitter = (jitter + 0.02) if jitter < 0.08 else 0.0
                if r["valid"] != "1":
                    y = 3
                elif r["collision_pedestrian"] == "1":
                    y = 0
                elif r["passed"] == "1":
                    y = 1
                else:
                    y = 2
                ax2.scatter([x], [y], s=16, alpha=0.7,
                            color=COLORS.get(m, "gray"),
                            marker="o" if m == "lead" else "s")
        ax2.set_xlabel(VAR_LABEL.get(var, var))
        fig.tight_layout()
        for ext in ("png", "pdf"):
            fig.savefig(os.path.join(args.figdir, "%s.%s" % (var, ext)),
                        dpi=170)
        plt.close(fig)
        print("figure", os.path.join(args.figdir, var + ".png"))


if __name__ == "__main__":
    main()
