#!/usr/bin/env python3
"""Shared publication-style helpers for V5-C figures."""
import csv
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from v5c_common import DT, OFF0, OUT, VE, VP, f, is_high, load_cells, NAN

PUB = OUT + "/figures/publication"
SLI = OUT + "/figures/slices"
SUP = OUT + "/figures/supplementary"
INT = OUT + "/figures/interactive"
for d in (PUB, SLI, SUP, INT):
    os.makedirs(d, exist_ok=True)

LEAD_C = "#1f77b4"
VAD_C = "#ff7f0e"
CLASS_C = {"high": "#d62728", "uncertain": "#e6c229", "low": "#2ca02c",
           "untested": "#cfcfcf"}
RATE_CMAP = "RdYlGn_r"
VIEW = (22, -58)
plt.rcParams.update({
    "font.size": 9, "axes.titlesize": 10, "axes.labelsize": 9,
    "xtick.labelsize": 8, "ytick.labelsize": 8, "legend.fontsize": 7.5,
    "figure.facecolor": "white", "axes.facecolor": "white",
    "savefig.facecolor": "white", "axes.grid": False,
})


def save(fig, name):
    fig.savefig(os.path.join(PUB, name + ".png"), dpi=300,
                bbox_inches="tight")
    fig.savefig(os.path.join(PUB, name + ".pdf"), bbox_inches="tight")
    fig.savefig(os.path.join(PUB, name + ".svg"), bbox_inches="tight")
    plt.close(fig)


def style3d(ax, title):
    ax.set_xlabel("v_e (m/s)", labelpad=4)
    ax.set_ylabel("v_p (m/s)", labelpad=4)
    ax.set_zlabel("Δt (s)", labelpad=4)
    ax.set_xlim(5.35, 8.15)
    ax.set_ylim(0.85, 3.15)
    ax.set_zlim(-1.1, 2.4)
    ax.set_title(title, pad=8)
    ax.view_init(elev=VIEW[0], azim=VIEW[1])
    ax.xaxis.pane.set_alpha(0.06)
    ax.yaxis.pane.set_alpha(0.06)
    ax.zaxis.pane.set_alpha(0.06)
    for a in (ax.xaxis, ax.yaxis, ax.zaxis):
        a.pane.set_edgecolor("0.85")
        a._axinfo["grid"]["color"] = "0.9"
        a._axinfo["grid"]["linewidth"] = 0.5


def cells_by_model(cells):
    out = {"lead": [], "vad": []}
    for k, c in cells.items():
        if c["n"] > 0:
            out[c["model"]].append(c)
    return out


def copy_cells(cells, key):
    return [c for c in cells.values() if c["n"] > 0 and c[key] == "1"]
