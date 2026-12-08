#!/usr/bin/env python3
"""V3 behaviour classification and proportions per 2-D cell."""
import argparse
import csv
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

VS = (5.5, 6.0, 6.5, 7.0, 7.5, 8.0)
DTS = (-1.0, -0.5, 0.0, 0.5, 1.0, 1.5)
MODELS = ("lead", "vad")
NAME = {"lead": "LEAD", "vad": "VAD-Base"}
TAGS = ("direct", "yield", "yield_early", "brake_insufficient",
        "collision_no_brake", "timeout", "other")
COLORS = {"direct": "#2ca02c", "yield": "#1f77b4",
          "yield_early": "#17becf", "brake_insufficient": "#d62728",
          "collision_no_brake": "#8c1d1d", "timeout": "#7f7f7f",
          "other": "#c7c7c7"}


def f(x, d=None):
    try:
        return float(x)
    except Exception:
        return d


def classify(r):
    d = json.load(open(os.path.join(r["out_dir"], "summary.json")))
    tr = []
    p = os.path.join(r["out_dir"], "trace.jsonl")
    for line in open(p):
        try:
            tr.append(json.loads(line))
        except Exception:
            pass
    th = d.get("t_handover_s")
    if not tr or th is None:
        return "other", {}
    ts = [x["t"] - th for x in tr]
    sp = [x.get("ego_speed") or 0 for x in tr]
    br = [x.get("applied_brake") or 0 for x in tr]
    ped = [x.get("ped_lateral") for x in tr]
    coll = d.get("collisions_all") or []
    ped_hit = any("walker" in (c.get("other") or "") for c in coll)
    term = d.get("termination_reason")
    brake_t = next((t for t, b in zip(ts, br) if b > 0.3 and t >= 0),
                   None)
    stop_t = None
    for i in range(len(sp) - 2):
        if ts[i] >= 0 and all(sp[i + j] < 0.1 for j in range(3)):
            stop_t = ts[i]
            break
    restart_t = None
    if stop_t is not None:
        restart_t = next((t for t, v in zip(ts, sp)
                          if t > stop_t + 0.1 and v > 0.5), None)
    lane = [t for t, p in zip(ts, ped) if p is not None and abs(p) <= 1.75]
    ped_clear = max(lane) if lane else None
    ctime = None
    if coll:
        ct = coll[0].get("t")
        if ct is not None:
            ctime = ct - th
    info = {"stop": stop_t, "restart": restart_t, "brake": brake_t,
            "ped_clear": ped_clear, "collision": ctime, "term": term}
    if term == "scenario_timeout":
        return "timeout", info
    if ped_hit:
        if brake_t is not None and (ctime is None or brake_t < ctime - 0.05):
            return "brake_insufficient", info
        return "collision_no_brake", info
    if stop_t is not None:
        if restart_t is not None and ped_clear is not None \
                and restart_t < ped_clear - 0.1:
            return "yield_early", info
        return "yield", info
    if term in ("safe_pass", "early_clear"):
        return "direct", info
    return "other", info


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", required=True)
    ap.add_argument("--figdir", required=True)
    ap.add_argument("--outdir", required=True)
    a = ap.parse_args()
    os.makedirs(a.figdir, exist_ok=True)
    rows = list(csv.DictReader(open(a.runs)))
    out = []
    for r in rows:
        if r.get("valid") != "1":
            continue
        try:
            tag, info = classify(r)
        except Exception:
            continue
        out.append({"model": r["model"], "v": r["v_target"],
                    "dt": r["delta_t_target"], "run_id": r["run_id"],
                    "tag": tag, "stop_s": info.get("stop"),
                    "restart_s": info.get("restart"),
                    "brake_s": info.get("brake"),
                    "ped_clear_s": info.get("ped_clear"),
                    "collision_s": info.get("collision"),
                    "termination": r["termination_reason"]})
    with open(os.path.join(a.outdir, "behaviour_runs.csv"), "w",
              newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(out[0].keys()))
        w.writeheader()
        w.writerows(out)

    cells = {}
    for r in out:
        key = (r["model"], round(float(r["v"]), 2),
               round(float(r["dt"]), 2))
        cells.setdefault(key, {t: 0 for t in TAGS})
        cells[key][r["tag"]] = cells[key].get(r["tag"], 0) + 1
        cells[key]["_n"] = cells[key].get("_n", 0) + 1
    cell_rows = []
    for key in sorted(cells):
        m, v, dt = key
        n = cells[key]["_n"]
        rec = {"model": m, "v": "%.3f" % v, "dt": "%+.3f" % dt, "n": n}
        for t in TAGS:
            rec[t] = cells[key].get(t, 0)
            rec[t + "_frac"] = "%.3f" % (cells[key].get(t, 0) / float(n))
        cell_rows.append(rec)
    with open(os.path.join(a.outdir, "behaviour_cells.csv"), "w",
              newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(cell_rows[0].keys()))
        w.writeheader()
        w.writerows(cell_rows)

    # 2 x 6 stacked bars (models x dt)
    fig, axes = plt.subplots(2, 6, figsize=(13, 4.6), sharey=True)
    for i, m in enumerate(MODELS):
        for k, dt in enumerate(DTS):
            ax = axes[i][k]
            bottoms = np.zeros(len(VS))
            for t in TAGS:
                vals = []
                for v in VS:
                    c = cells.get((m, v, dt))
                    vals.append(0 if not c else c.get(t, 0) /
                                float(c["_n"]))
                ax.bar(range(len(VS)), vals, bottom=bottoms,
                       color=COLORS[t], width=0.8)
                bottoms += np.array(vals)
            ax.set_xticks(range(len(VS)))
            ax.set_xticklabels(["%g" % v for v in VS], fontsize=6)
            ax.set_ylim(0, 1)
            ax.set_title("%s Δt=%+g" % (NAME[m], dt), fontsize=8)
            ax.grid(alpha=0.2, axis="y")
            if k == 0:
                ax.set_ylabel("behaviour fraction")
    handles = [plt.Rectangle((0, 0), 1, 1, color=COLORS[t]) for t in TAGS]
    fig.legend(handles, TAGS, ncol=7, fontsize=6, loc="lower center")
    fig.tight_layout(rect=(0, 0.08, 1, 1))
    fig.savefig(os.path.join(a.figdir, "v3_fig7_behaviour.png"), dpi=170)
    plt.close(fig)
    print("behaviour figures written")


if __name__ == "__main__":
    main()
