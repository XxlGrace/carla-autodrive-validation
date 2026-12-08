#!/usr/bin/env python3
"""V3-B local densification: the -0.75 s LEAD channel and the +0.75 s VAD
band, combined with the V3-A grid."""
import argparse
import csv
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

CLASS_COLOR = {"high": "#d62728", "low": "#2ca02c",
               "uncertain": "#ff7f0e", "undefined": "#dddddd"}
REGIONS = {
    "lead_channel": (("6.5", "7", "7.25", "7.5"),
                     ("-1", "-0.75", "-0.5")),
    "vad_band": (("6", "6.5", "7", "7.5", "8"),
                 ("+0.5", "+0.75", "+1", "+1.5")),
}


def f(x, d=None):
    try:
        return float(x)
    except Exception:
        return d


def wilson(k, n, z=1.96):
    if n <= 0:
        return (float("nan"), float("nan"))
    p = k / float(n)
    dd = 1 + z * z / n
    c = (p + z * z / (2 * n)) / dd
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / dd
    return max(0.0, c - h), min(1.0, c + h)


def klass(k, n, tau=0.2):
    if n <= 0:
        return "undefined", float("nan"), float("nan")
    lo, hi = wilson(k, n)
    if lo >= tau:
        return "high", lo, hi
    if hi < tau:
        return "low", lo, hi
    return "uncertain", lo, hi


ap = argparse.ArgumentParser()
ap.add_argument("--b", required=True)
ap.add_argument("--grid", required=True)
ap.add_argument("--figdir", required=True)
ap.add_argument("--outdir", required=True)
a = ap.parse_args()
cells = {}
for r in csv.DictReader(open(a.grid)):
    cells[(r["model"], round(float(r["v"]), 2),
           round(float(r["dt"]), 2))] = {"k": int(r["k_ped"]),
                                         "n": int(r["n_valid"])}
for r in csv.DictReader(open(a.b)):
    if r.get("valid") != "1":
        continue
    key = (r["model"], round(float(r["v_target"]), 2),
           round(float(r["delta_t_target"]), 2))
    d = cells.setdefault(key, {"k": 0, "n": 0})
    if "k" not in d:
        d["k"] = 0
        d["n"] = 0
    d["k"] += 1 if r["collision_pedestrian"] == "1" else 0
    d["n"] += 1

# B table
brows = list(csv.DictReader(open(a.b)))
bkeys = sorted({(r["model"], round(float(r["v_target"]), 2),
                 round(float(r["delta_t_target"]), 2)) for r in brows})
out = []
for m, v, dt in bkeys:
    d = cells[(m, v, dt)]
    cl, lo, hi = klass(d["k"], d["n"])
    out.append({"model": m, "v": "%.3f" % v, "dt": "%+.3f" % dt,
                "n": d["n"], "k": d["k"], "class20": cl,
                "lo": "" if math.isnan(lo) else "%.4f" % lo,
                "hi": "" if math.isnan(hi) else "%.4f" % hi})
with open(os.path.join(a.outdir, "v3b_cells.csv"), "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=list(out[0].keys()))
    w.writeheader()
    w.writerows(out)
print("B cells")
for r in out:
    print("  %-4s v=%s dt=%s %s/%s %s" % (r["model"], r["v"], r["dt"],
                                          r["k"], r["n"], r["class20"]))

# local class maps
fig, axes = plt.subplots(2, 2, figsize=(10.5, 7))
for i, m in enumerate(("lead", "vad")):
    for j, (rname, (vs, dts)) in enumerate(REGIONS.items()):
        ax = axes[i][j]
        for yi, dts_s in enumerate(dts):
            for xi, vs_s in enumerate(vs):
                v = float(vs_s); dt = float(dts_s)
                d = cells.get((m, v, dt))
                if d and d["n"] > 0:
                    cl, _, _ = klass(d["k"], d["n"])
                    ax.add_patch(plt.Rectangle((xi - 0.5, yi - 0.5), 1, 1,
                                               color=CLASS_COLOR[cl]))
                    ax.text(xi, yi, "%d/%d" % (d["k"], d["n"]),
                            ha="center", va="center", fontsize=7,
                            color="white" if cl in ("high", "low") else
                            "black")
                else:
                    ax.add_patch(plt.Rectangle((xi - 0.5, yi - 0.5), 1, 1,
                                               color="#eeeeee"))
                    ax.text(xi, yi, "–", ha="center", va="center",
                            fontsize=7)
        ax.set_xlim(-0.5, len(vs) - 0.5)
        ax.set_ylim(len(dts) - 0.5, -0.5)
        ax.set_xticks(range(len(vs)))
        ax.set_xticklabels(vs)
        ax.set_yticks(range(len(dts)))
        ax.set_yticklabels(dts)
        ax.set_xlabel("v_e (m/s)")
        ax.set_ylabel("Δt (s)")
        ax.set_title("%s — %s" % (m.upper(), rname))
fig.suptitle("V3-B local cells (k/n, 20% class)")
fig.tight_layout()
fig.savefig(os.path.join(a.figdir, "v3b_local.png"), dpi=170)
plt.close(fig)
print("local figure written")
