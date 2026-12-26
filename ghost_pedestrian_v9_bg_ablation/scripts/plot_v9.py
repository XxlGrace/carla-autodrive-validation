#!/usr/bin/env python3
"""Plot V9 ON/OFF paper-TTC failure rates with Wilson 95% intervals and k/n labels."""
import argparse, csv, os, sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches

CASES = ["A1", "A2", "A3", "B1", "B2"]
COLORS = {"ON": "#1f77b4", "OFF": "#d62728"}
MARKERS = {"ON": "o", "OFF": "s"}

def fnum(x, d=0.0):
    try: return float(x)
    except Exception: return d

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--by-case", required=True)
    ap.add_argument("--outdir", required=True)
    a = ap.parse_args()
    rows = list(csv.DictReader(open(a.by_case)))
    idx = {(r["case_id"], r["traffic_condition"]): r for r in rows}
    os.makedirs(a.outdir, exist_ok=True)
    fig, axes = plt.subplots(1, 2, figsize=(10.6, 4.4), sharey=True,
                             gridspec_kw={"width_ratios": [3, 2]})
    groups = [("VAD: v_e=7.5 m/s, v_p=1.5 m/s", ["A1", "A2", "A3"],
               ["Δt=-0.75 s", "Δt=-0.25 s", "Δt=+1.75 s"]),
              ("LEAD: v_p=1.5 m/s, Δt=-1.0 s", ["B1", "B2"],
               ["v=7.53125 m/s", "v=7.56250 m/s"])]
    for ax, (title, cases, labels) in zip(axes, groups):
        xs = list(range(len(cases)))
        width = 0.32
        for ci, cond in enumerate(("ON", "OFF")):
            vals, los, his, ann = [], [], [], []
            for cid in cases:
                r = idx[(cid, cond)]
                p = 100.0 * fnum(r["failure_rate"])
                lo = 100.0 * fnum(r["wilson95_low"])
                hi = 100.0 * fnum(r["wilson95_high"])
                vals.append(p); los.append(p - lo); his.append(hi - p)
                ann.append("%d/%d" % (int(float(r["k_failure_ttc"])), int(float(r["n"]))))
            off = (-width / 2.0) if cond == "ON" else (width / 2.0)
            pos = [x + off for x in xs]
            ax.bar(pos, vals, width=width, color=COLORS[cond], alpha=0.72,
                   edgecolor="black", linewidth=0.8, label=cond, zorder=2)
            ax.errorbar(pos, vals, yerr=[los, his], fmt="none", ecolor="black",
                        elinewidth=1.0, capsize=3.5, zorder=3)
            for x, v, txt, hi_e in zip(pos, vals, ann, his):
                y = min(99.0, v + hi_e + 3.0)
                ax.text(x, y, txt, ha="center", va="bottom", fontsize=8.5)
        ax.axhline(20.0, color="gray", linestyle="--", linewidth=1.0,
                   label="α = 20%")
        ax.set_xticks(xs)
        ax.set_xticklabels(labels, fontsize=9)
        ax.set_title(title, fontsize=10)
        ax.set_ylim(0, 108)
        ax.set_ylabel("Observed failure rate (%)" if ax is axes[0] else "")
        ax.grid(axis="y", alpha=0.25)
        ax.set_axisbelow(True)
    handles = [mpatches.Patch(facecolor=COLORS["ON"], edgecolor="black", label="ON · default"),
               mpatches.Patch(facecolor=COLORS["OFF"], edgecolor="black", label="OFF · no background"),
               plt.Line2D([0], [0], color="gray", linestyle="--", label="α = 20%")]
    fig.legend(handles=handles, loc="upper center", ncol=3, frameon=False,
               bbox_to_anchor=(0.5, 1.02), fontsize=9)
    fig.text(0.5, -0.01,
             "Bars: observed paper-TTC failure rate (min TTC < 1.0 s, strict). Error bars: Wilson 95% CI. Labels: k/n.",
             ha="center", fontsize=8)
    fig.tight_layout(rect=[0, 0.03, 1, 0.95])
    out_pdf = os.path.join(a.outdir, "bg_comparison.pdf")
    out_png = os.path.join(a.outdir, "bg_comparison.png")
    fig.savefig(out_pdf, bbox_inches="tight")
    fig.savefig(out_png, dpi=180, bbox_inches="tight")
    print("wrote", out_pdf, out_png)

if __name__ == "__main__":
    main()
