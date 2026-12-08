#!/usr/bin/env python3
"""V3 key-cell trajectories: the high/low contrast cells and the VAD late
band.  One panel per cell; collision and safe runs of the same cell."""
import argparse
import csv
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

NAME = {"lead": "LEAD", "vad": "VAD"}
CELLS = [
    ("lead", 6.0, -1.0), ("lead", 6.0, 0.0),
    ("lead", 8.0, -1.0), ("lead", 8.0, 0.0),
    ("lead", 7.5, -1.0), ("lead", 7.5, 0.0),
    ("lead", 6.0, 1.0), ("lead", 7.5, 1.0),
    ("vad", 6.0, 1.0), ("vad", 7.0, 1.0),
    ("vad", 8.0, 1.0), ("vad", 8.0, 1.5),
]


def f(x, d=None):
    try:
        return float(x)
    except Exception:
        return d


def load(r):
    d = json.load(open(os.path.join(r["out_dir"], "summary.json")))
    tr = []
    for line in open(os.path.join(r["out_dir"], "trace.jsonl")):
        try:
            tr.append(json.loads(line))
        except Exception:
            pass
    return d, tr


ap = argparse.ArgumentParser()
ap.add_argument("--runs", required=True)
ap.add_argument("--grid", required=True)
ap.add_argument("--figdir", required=True)
a = ap.parse_args()
rows = [r for r in csv.DictReader(open(a.runs)) if r.get("valid") == "1"]
grid = {(r["model"], round(float(r["v"]), 2),
         round(float(r["dt"]), 2)): r for r in csv.DictReader(open(a.grid))}
os.makedirs(a.figdir, exist_ok=True)
fig, axes = plt.subplots(3, 4, figsize=(12, 8.5), sharex=True)
for ax, (m, v, dt) in zip(axes.flat, CELLS):
    rs = [r for r in rows if r["model"] == m
          and abs(f(r["v_target"]) - v) < 1e-6
          and abs(f(r["delta_t_target"]) - dt) < 1e-6]
    g = grid.get((m, v, dt))
    k = g["k_ped"] if g else "?"
    n = g["n_valid"] if g else "?"
    ax.set_title("%s v=%g dt=%+g  (%s/%s)" % (NAME[m], v, dt, k, n),
                 fontsize=7)
    picks = {}
    for r in rs:
        picks.setdefault(r["termination_reason"], r)
    for term, r in picks.items():
        try:
            d, tr = load(r)
        except Exception:
            continue
        th = d.get("t_handover_s")
        if not tr or th is None:
            continue
        t = [x["t"] - th for x in tr]
        ax.plot(t, [x["ego_speed"] for x in tr], lw=1.1,
                label=term.split("_")[0])
    ax.axvline(0, color="black", lw=0.5, ls=":")
    ax.grid(alpha=0.2)
    ax.set_ylim(-0.3, 10)
    ax.legend(fontsize=5)
for ax in axes[-1]:
    ax.set_xlabel("t - handover (s)")
for ax in axes[:, 0]:
    ax.set_ylabel("ego speed (m/s)")
fig.suptitle("Key 2-D cells: speed traces (one per outcome)")
fig.tight_layout()
fig.savefig(os.path.join(a.figdir, "v3_fig8_key_traces.png"), dpi=170)
plt.close(fig)
print("key traces written")
