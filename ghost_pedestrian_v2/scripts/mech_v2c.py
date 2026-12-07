#!/usr/bin/env python3
"""V2-C mechanism figures: speed, controls, signed distance, conflict-zone
occupancy for the selected LEAD/VAD cases."""
import csv
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

BASE = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/" \
       "ghost_pedestrian_v2"
OUT = os.path.join(BASE, "results/v2c/figures")
os.makedirs(OUT, exist_ok=True)
ROWS = list(csv.DictReader(open(os.path.join(BASE,
                                             "results/v2c/merged_runs.csv"))))
EGO_HALF = 2.45
P_OFF = 1.75
NAME = {"lead": "LEAD", "vad": "VAD"}


def f(x, d=None):
    try:
        return float(x)
    except Exception:
        return d


def load(r):
    d = json.load(open(os.path.join(r["out_dir"], "summary.json")))
    tr = []
    p = os.path.join(r["out_dir"], "trace.jsonl")
    for line in open(p):
        try:
            tr.append(json.loads(line))
        except Exception:
            pass
    return d, tr


def rows_at(m, v, dt=None):
    rs = []
    for r in ROWS:
        if r["model"] != m or r.get("valid") != "1":
            continue
        if abs((f(r.get("v_target")) or 0) - v) > 1e-6:
            continue
        if dt is not None and abs((f(r.get("delta_t_target")) or 0) - dt) > 1e-6:
            continue
        rs.append(r)
    rs.sort(key=lambda r: int(f(r.get("seed"), 0) or 0))
    return rs


def rep(m, v, n=3):
    rs = rows_at(m, v)
    by = {}
    for r in rs:
        by.setdefault(r["termination_reason"], []).append(r)
    out = []
    for term in ("pedestrian_collision", "safe_pass", "scenario_timeout"):
        for r in by.get(term, [])[:n]:
            out.append(r)
    return out


def draw_traces(ax, rs, key):
    for r in rs:
        d, tr = load(r)
        th = d.get("t_handover_s")
        if not tr or th is None:
            continue
        t = [x["t"] - th for x in tr]
        lab = "%s s%s %s" % (NAME[r["model"]], r.get("seed", "?"),
                             r["termination_reason"][:4])
        if key == "speed":
            ax.plot(t, [x["ego_speed"] for x in tr], lw=1.0, label=lab)
        elif key == "controls":
            ax.plot(t, [x.get("applied_throttle") or 0 for x in tr],
                    lw=1.0, label=lab + " thr")
            ax.plot(t, [x.get("applied_brake") or 0 for x in tr],
                    lw=1.0, ls="--", label=lab + " brk")
        else:
            ax.plot(t, [x.get("ego_longitudinal_distance") or 0 for x in tr],
                    lw=1.0, label=lab)


PANELS = [("LEAD 4.75", rep("lead", 4.75)),
          ("LEAD 6.0", rep("lead", 6.0)),
          ("LEAD 6.5", rep("lead", 6.5)),
          ("LEAD 7.0", rep("lead", 7.0)),
          ("LEAD 7.375", rows_at("lead", 7.375)),
          ("LEAD 7.5", rep("lead", 7.5)),
          ("LEAD 7.625", rows_at("lead", 7.625)),
          ("VAD 6.0", rep("vad", 6.0)),
          ("Δt=+1.0", rows_at("lead", 7.5, dt=1.0)[:2]
           + rows_at("vad", 7.5, dt=1.0)[:2])]

for fname, key, title, ylab in (
        ("v2c_mech_speed.png", "speed", "Mechanism: ego speed",
         "ego speed (m/s)"),
        ("v2c_mech_controls.png", "controls",
         "Mechanism: applied throttle (solid) / brake (dashed)",
         "throttle / brake"),
        ("v2c_mech_distance.png", "distance",
         "Mechanism: signed distance to crossing "
         "(dotted = ±2.45 m body edge)", "signed s (m)")):
    fig, axes = plt.subplots(3, 3, figsize=(12, 9.5), sharex=True)
    for ax, (label, rs) in zip(axes.flat, PANELS):
        ax.set_title(label, fontsize=9)
        ax.grid(alpha=0.2)
        draw_traces(ax, rs, key)
        ax.axvline(0, color="black", lw=0.5, ls=":")
        if key == "distance":
            for yy in (-EGO_HALF, EGO_HALF):
                ax.axhline(yy, color="gray", lw=0.6, ls=":")
        if key == "speed":
            ax.set_ylim(-0.5, 10)
        if key == "controls":
            ax.set_ylim(-0.05, 1.05)
        ax.legend(fontsize=4, ncol=2)
    for ax in axes[-1]:
        ax.set_xlabel("t - handover (s)")
    for ax in axes[:, 0]:
        ax.set_ylabel(ylab)
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, fname), dpi=170)
    plt.close(fig)

# ---------------------------------------------------------- occupancy Gantt
sel = []
for label, rs in PANELS:
    for r in rs:
        sel.append((label, r))
fig, ax = plt.subplots(figsize=(10, 8))
for i, (label, r) in enumerate(sel):
    d, tr = load(r)
    th = d.get("t_handover_s")
    if not tr or th is None:
        continue
    ts = [x["t"] - th for x in tr]
    s = [x.get("ego_longitudinal_distance") for x in tr]
    ego_in = [t for t, ss in zip(ts, s)
              if ss is not None and -EGO_HALF <= ss <= EGO_HALF]
    ped_in = [t for t, x in zip(ts, tr)
              if x.get("ped_lateral") is not None
              and abs(x["ped_lateral"]) <= P_OFF]
    if ego_in:
        ax.add_patch(Rectangle((min(ego_in), i - 0.28),
                               max(1e-3, max(ego_in) - min(ego_in)), 0.56,
                               color="#1f77b4", alpha=0.55))
    if ped_in:
        ax.add_patch(Rectangle((min(ped_in), i - 0.16),
                               max(1e-3, max(ped_in) - min(ped_in)), 0.32,
                               color="#d62728", alpha=0.55))
    rel = f(r.get("release_actual")) - th if r.get("release_actual") else None
    pat = f(r.get("p_actual")) - th if r.get("p_actual") else None
    if rel is not None:
        ax.plot([rel], [i], marker="|", color="orange", ms=10)
    if pat is not None:
        ax.plot([pat], [i], marker="|", color="purple", ms=10)
ax.set_yticks(range(len(sel)))
ax.set_yticklabels(["%s / %s s%s" % (label, r["termination_reason"][:4],
                                     r.get("seed", "?"))
                    for label, r in sel], fontsize=5.5)
ax.set_xlabel("t - handover (s)")
ax.set_title("Conflict-zone occupancy: ego in crossing (blue), "
             "pedestrian in lane (red), release (orange), P (purple)")
ax.grid(alpha=0.2, axis="x")
ax.set_xlim(-2, 25)
fig.tight_layout()
fig.savefig(os.path.join(OUT, "v2c_mech_occupancy.png"), dpi=170)
plt.close(fig)
print("mechanism figures written to", OUT)
