#!/usr/bin/env python3
"""V2-B0 randomness diagnostics: same-seed repeatability and seed effect."""
import argparse
import csv
import json
import os
from collections import defaultdict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

COLOR = {"lead": "#1f77b4", "vad": "#d62728"}
NAME = {"lead": "LEAD", "vad": "VAD-Base"}
VS = (6.0, 7.0, 7.5, 8.0)


def fnum(x, d=None):
    try:
        return float(x)
    except Exception:
        return d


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


def v_of(r):
    v = fnum(r.get("v_target"))
    if v is not None:
        return v
    if r.get("variable") == "dt":
        return 7.5
    return None


def events(r):
    d = json.load(open(os.path.join(r["out_dir"], "summary.json")))
    tr = load_trace(r["out_dir"])
    th = d.get("t_handover_s")
    brk = None
    if tr and th is not None:
        brk = next((x["t"] for x in tr
                    if (x.get("applied_brake") or 0) > 0.3 and x["t"] >= th),
                   None)
    return {
        "outcome": r.get("termination_reason"),
        "brake": None if brk is None or th is None else round(brk - th, 2),
        "coll": (None if not d.get("collisions_all")
                 else round(d["collisions_all"][0]["t"] - th, 2)),
        "min_d": d.get("min_distance_m"),
        "v_h": d.get("v_at_handover_mps"),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--b0", required=True)
    ap.add_argument("--v2a", required=True)
    ap.add_argument("--figdir", required=True)
    args = ap.parse_args()
    os.makedirs(args.figdir, exist_ok=True)
    b0 = list(csv.DictReader(open(args.b0)))
    v2a = [r for r in csv.DictReader(open(args.v2a)) if r.get("valid") == "1"]
    # V2-A rows at the four speeds (7.5 arrives through the shared E1 dt=-1)
    va = []
    for r in v2a:
        if r.get("variable") == "vref":
            v = fnum(r.get("v_target"))
            if v is not None and any(abs(v - x) < 1e-6 for x in VS):
                va.append(r)
        elif (r.get("variable") == "dt"
              and abs((fnum(r.get("delta_t_target")) or 0.0) + 1.0) < 1e-6):
            va.append(r)

    rows = []
    print("model v group outcome brake coll min_d v_h")
    for m in ("lead", "vad"):
        for v in VS:
            grp = {
                "v2a(seeds0-4)": [r for r in va
                                  if r["model"] == m
                                  and abs(v_of(r) - v) < 1e-6],
                "b0 seed0 r5-7": [r for r in b0 if r["model"] == m
                                  and abs(v_of(r) - v) < 1e-6
                                  and r["seed"] == "0"],
                "b0 new seeds5,6": [r for r in b0 if r["model"] == m
                                    and abs(v_of(r) - v) < 1e-6
                                    and r["seed"] != "0"],
            }
            for g, rs in grp.items():
                k = sum(1 for r in rs if r["collision_pedestrian"] == "1")
                print("%-4s %-4s %-16s %d/%d %s" % (
                    m, v, g, k, len(rs),
                    " ".join(sorted({r["termination_reason"] for r in rs}))))
                rows.append((m, v, g, k, len(rs)))
            # event-level repeatability on the same-seed set
            same = sorted(grp["b0 seed0 r5-7"] + [
                r for r in grp["v2a(seeds0-4)"] if r["repeat"] == "0"],
                key=lambda r: r["run_id"])
            for r in same:
                try:
                    e = events(r)
                except Exception:
                    continue
                print("    %-22s %-20s brake=%s coll=%s min=%s" % (
                    r["run_id"], e["outcome"], e["brake"], e["coll"],
                    e["min_d"]))

    # ------------------------------------------------ traces (LEAD/VAD 6/7.5)
    fig, axes = plt.subplots(2, 2, figsize=(10, 7), sharex=True)
    for i, m in enumerate(("lead", "vad")):
        for j, v in enumerate((6.0, 7.5)):
            ax = axes[i][j]
            same = [r for r in va if r["model"] == m
                    and abs(v_of(r) - v) < 1e-6 and r["repeat"] == "0"]
            same += [r for r in b0 if r["model"] == m
                     and abs(v_of(r) - v) < 1e-6 and r["seed"] == "0"]
            for r in same:
                tr = load_trace(r["out_dir"])
                if not tr:
                    continue
                th = fnum(r.get("t_handover"))
                ax.plot([x["t"] - th for x in tr],
                        [x["ego_speed"] for x in tr], lw=1.1,
                        label="%s %s" % (r["run_id"].split("_")[-2:],
                                         "ped" if r["collision_pedestrian"]
                                         == "1" else "safe"))
            ax.axvline(0, color="black", lw=0.6, ls=":")
            ax.set_title("%s v=%g, seed=0 repeats" % (NAME[m], v),
                         fontsize=9)
            ax.grid(alpha=0.2)
            ax.legend(fontsize=5)
            if i == 1:
                ax.set_xlabel("t - handover (s)")
            if j == 0:
                ax.set_ylabel("ego speed (m/s)")
    fig.suptitle("V2-B0: same-seed repeatability at the two candidate points")
    fig.tight_layout()
    fig.savefig(os.path.join(args.figdir, "b0_repeatability.png"), dpi=170)
    plt.close(fig)
    print("figure written")


if __name__ == "__main__":
    main()
