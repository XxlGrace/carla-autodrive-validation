#!/usr/bin/env python3
"""Experiment 2: behaviour vs physics decoupling (offline kinematics).

Reference strategies (no carla):
  const_v   : hold the handover speed
  model_go  : hold the model's preferred go speed (data median)
  brake_stop: react 0.5 s, decelerate 5 m/s^2
  stop_restart: brake-stop, wait for pedestrian clear, restart
Physical conflict: 2-D box occupancy of the crossing line/lane.
The measured-cell prediction is q_go * r(physical), with q_go from P1.
"""
import csv
import json
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

BASE = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
OUT = BASE + "/ghost_pedestrian_v3d/results"
FIG = OUT + "/figures"
EGO_HALF = 2.45
EGO_W = 0.975
PED_R = 0.35
LANE = 1.325
HALF = 2.8
OFF0 = {1.0: 0.4, 1.25: 0.85, 1.5: 1.15, 1.75: 1.4,
        2.0: 1.55, 2.25: 1.65, 2.5: 1.75, 2.75: 1.85, 3.0: 1.9}


def f(x, d=None):
    try:
        return float(x)
    except Exception:
        return d


def offset0(vp):
    if vp in OFF0:
        return OFF0[vp]
    ks = sorted(OFF0)
    for a, b in zip(ks, ks[1:]):
        if a <= vp <= b:
            return OFF0[a] + (OFF0[b] - OFF0[a]) * (vp - a) / (b - a)
    return OFF0[ks[-1]]


def contact(v_e, v_go, dt, vp):
    off = offset0(vp) + dt
    if off < 0:
        return None
    lane0 = off + (4.0 - LANE) / vp
    lane1 = off + (4.0 + LANE) / vp
    d0 = 3.0 * v_e
    z0 = (d0 - HALF) / v_go
    z1 = (d0 + HALF) / v_go
    return 1 if max(lane0, z0) < min(lane1, z1) else 0


def brake_margin(v, tr, a=5.0):
    d_front = 3.0 * v - 2.45
    d_stop = v * tr + v * v / (2 * a)
    return d_front - d_stop


def main():
    cells = {}
    for r in csv.DictReader(open(os.path.join(OUT, "all_v3d_cells.csv"))):
        if abs(f(r["vp"], 0) - 1.5) > 1e-9:
            continue
        cells[(r["model"], round(f(r["v"]), 4), round(f(r["dt"]), 3))] = r
    rev = {}
    for r in csv.DictReader(open(os.path.join(OUT, "revision_runs.csv"))):
        if r["valid"] != "1" or abs(f(r["vp"], 0) - 1.5) > 1e-9:
            continue
        k = (r["model"], round(f(r["v"]), 4), round(f(r["dt"]), 3))
        rev.setdefault(k, []).append(r)
    # model go speeds (median v_zone of go runs)
    go_speed = {}
    for m in ("lead", "vad"):
        xs = [f(r["v_zone"]) for k, rs in rev.items() if k[0] == m
              for r in rs if r.get("behavior_class") == "go"
              and f(r.get("v_zone")) is not None]
        go_speed[m] = float(np.median(xs)) if xs else (7.4 if m == "lead"
                                                       else 5.3)
    print("model go speeds", go_speed)

    # full grid maps (vp=1.5)
    vs = np.arange(5.5, 8.001, 0.125)
    dts = np.arange(-1.0, 1.5001, 0.025)
    env = np.zeros((len(dts), len(vs)))
    glead = np.zeros_like(env)
    gvad = np.zeros_like(env)
    margin = np.zeros_like(env)
    for i, dt in enumerate(dts):
        for j, v in enumerate(vs):
            c = contact(v, v, dt, 1.5)
            env[i, j] = np.nan if c is None else c
            glead[i, j] = np.nan if contact(v, go_speed["lead"], dt, 1.5) is None else contact(v, go_speed["lead"], dt, 1.5)
            gvad[i, j] = np.nan if contact(v, go_speed["vad"], dt, 1.5) is None else contact(v, go_speed["vad"], dt, 1.5)
            margin[i, j] = brake_margin(v, 0.5)

    fig, axes = plt.subplots(2, 2, figsize=(12, 8))
    for ax, arr, title, cmap in (
            (axes[0][0], env, "const v_e: physical conflict", "RdYlGn_r"),
            (axes[0][1], glead, "LEAD go speed %.1f m/s" % go_speed["lead"], "RdYlGn_r"),
            (axes[1][0], gvad, "VAD go speed %.1f m/s" % go_speed["vad"], "RdYlGn_r"),
            (axes[1][1], margin, "brake-stop margin, tr=0.5 s (m)", "viridis")):
        im = ax.imshow(arr, origin="lower", aspect="auto", cmap=cmap,
                       extent=[vs[0], vs[-1], dts[0], dts[-1]],
                       vmin=0 if "conflict" in title or "go speed" in title else None,
                       vmax=1 if "conflict" in title or "go speed" in title else None)
        ax.set_xlabel("v_e (m/s)")
        ax.set_ylabel("Δt (s)")
        ax.set_title(title, fontsize=9)
        fig.colorbar(im, ax=ax, fraction=.035, pad=.02)
    for ax in axes.flat:
        for (m, v, dt), r in cells.items():
            if r["class20"] == "high":
                ax.scatter([v], [dt], s=18, c="#1f77b4" if m == "lead" else "#d62728",
                           marker="o" if m == "lead" else "^", edgecolors="black",
                           linewidths=.3, zorder=5)
    fig.tight_layout()
    fig.savefig(FIG + "/v3d_exp2_physical_maps.png", dpi=170)
    plt.close(fig)

    # measured-cell prediction
    rows = []
    for (m, v, dt), rs in rev.items():
        c = cells.get((m, v, dt))
        if not c or int(c["n_valid"]) == 0:
            continue
        n = int(c["n_valid"])
        ngo = sum(1 for r in rs if r.get("behavior_class") == "go")
        qgo = ngo / float(n)
        ce = contact(v, v, dt, 1.5)
        cg = contact(v, go_speed[m], dt, 1.5)
        rows.append({"model": m, "v": v, "dt": dt, "n": n,
                     "actual": f(c["rate_ped"]), "q_go": qgo,
                     "conflict_env": ce, "conflict_go": cg,
                     "pred_env": None if ce is None else qgo * ce,
                     "pred_go": None if cg is None else qgo * cg})
    with open(OUT + "/exp2_cells.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader(); w.writerows(rows)

    for key in ("pred_env", "pred_go"):
        xs = [r[key] for r in rows if r[key] is not None]
        ys = [r["actual"] for r in rows if r[key] is not None]
        if xs:
            print(key, "n", len(xs), "MAE", round(sum(abs(a - b) for a, b in zip(xs, ys)) / len(xs), 3),
                  "corr", round(np.corrcoef(xs, ys)[0, 1], 3))
    fig, ax = plt.subplots(figsize=(6.2, 5.2))
    for m, mk, col in (("lead", "o", "#1f77b4"), ("vad", "^", "#d62728")):
        rr = [r for r in rows if r["model"] == m and r["pred_go"] is not None]
        ax.scatter([r["pred_go"] for r in rr], [r["actual"] for r in rr],
                   s=14, c=col, marker=mk, alpha=.65,
                   label="%s (n cells %d)" % (m.upper(), len(rr)))
    ax.plot([0, 1], [0, 1], "--", color="gray", lw=.8)
    ax.set_xlabel("prediction: P(go) × physical conflict (model go speed)")
    ax.set_ylabel("observed collision rate")
    ax.set_xlim(-.03, 1.03); ax.set_ylim(-.03, 1.03)
    ax.grid(alpha=.2); ax.legend(fontsize=7)
    ax.set_title("Experiment 2: physical conflict × behaviour", fontsize=9)
    fig.tight_layout()
    fig.savefig(FIG + "/v3d_exp2_prediction.png", dpi=170)
    plt.close(fig)

    json.dump({"go_speed": go_speed}, open(OUT + "/exp2_summary.json", "w"),
              indent=2)
    print("exp2 cells", len(rows))


if __name__ == "__main__":
    main()
