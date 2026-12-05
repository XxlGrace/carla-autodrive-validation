#!/usr/bin/env python3
"""V1.2 pilot diagnostics: speed/control traces, schedule accuracy, takeover."""
import argparse
import csv
import json
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

COLORS = {4.0: "#1f77b4", 6.0: "#2ca02c", 8.0: "#d62728"}
MODEL_NAME = {"lead": "LEAD", "vad": "VAD-Base"}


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


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", required=True)
    ap.add_argument("--figdir", required=True)
    args = ap.parse_args()
    rows = [r for r in csv.DictReader(open(args.runs))]
    os.makedirs(args.figdir, exist_ok=True)

    # ---------------------------------------------------- speed + controls
    models = ["lead", "vad"]
    fig, axes = plt.subplots(3, 2, figsize=(11, 8), sharex=True)
    for j, m in enumerate(models):
        for r in rows:
            if r["model"] != m:
                continue
            tr = load_trace(r["out_dir"])
            if not tr:
                continue
            v = float(r["v_target"])
            t = [x["t"] for x in tr]
            axes[0][j].plot(t, [x["ego_speed"] for x in tr],
                            color=COLORS.get(v, "gray"),
                            label="v_target=%g" % v)
            axes[1][j].plot(t, [x.get("applied_throttle") or 0 for x in tr],
                            color=COLORS.get(v, "gray"))
            axes[1][j].plot(t, [x.get("model_throttle") or 0 for x in tr],
                            color=COLORS.get(v, "gray"), ls=":", lw=1)
            axes[2][j].plot(t, [x.get("applied_brake") or 0 for x in tr],
                            color=COLORS.get(v, "gray"))
            th = float(r["t_handover"]) if r["t_handover"] else None
            if th:
                for i in range(3):
                    axes[i][j].axvline(th, color="black", lw=0.8, ls="--")
            rr = float(r["release_actual"]) if r["release_actual"] else None
            if rr:
                axes[0][j].axvline(rr, color="orange", lw=0.8, ls=":")
            axes[0][j].set_title("%s: speed (dashed=handover, dotted=release)"
                                 % MODEL_NAME[m])
            axes[1][j].set_title("throttle: applied (solid) vs model (dotted)")
            axes[2][j].set_title("brake applied")
            axes[2][j].set_xlabel("simulation time (s)")
            for i in range(3):
                axes[i][j].grid(alpha=0.25)
        axes[0][j].legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(os.path.join(args.figdir, "pilot_speed_controls.png"), dpi=170)
    plt.close(fig)

    # ------------------------------------------------------ schedule error
    fig, ax = plt.subplots(figsize=(8, 4))
    labels = []
    for k, r in enumerate(rows):
        labels.append("%s v%g" % (MODEL_NAME[r["model"]], float(r["v_target"])))
        lag = float(r["release_lag"]) if r["release_lag"] != "" else 0.0
        perr = float(r["p_error"]) if r["p_error"] != "" else 0.0
        ax.bar([k - 0.18], [lag], width=0.34, color="#1f77b4",
               label="release lag" if k == 0 else None)
        ax.bar([k + 0.18], [perr], width=0.34, color="#d62728",
               label="P time error" if k == 0 else None)
    ax.axhline(0.10, color="gray", ls="--", lw=1)
    ax.axhline(-0.10, color="gray", ls="--", lw=1)
    ax.set_xticks(range(len(rows)))
    ax.set_xticklabels(labels, rotation=25, fontsize=7)
    ax.set_ylabel("actual - plan (s)")
    ax.set_title("V1.2 event scheduling error (tolerance ±0.10 s)")
    ax.grid(alpha=0.25, axis="y")
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(args.figdir, "pilot_schedule.png"), dpi=170)
    plt.close(fig)

    # ------------------------------------------- takeover at v=6 (zoom)
    picks = [r for r in rows if abs(float(r["v_target"]) - 6.0) < 1e-6]
    if picks:
        fig, axes = plt.subplots(2, len(picks), figsize=(5.2 * len(picks), 5),
                                 squeeze=False)
        for j, r in enumerate(picks):
            tr = load_trace(r["out_dir"])
            th = float(r["t_handover"]) if r["t_handover"] else None
            if not tr or th is None:
                continue
            tr = [x for x in tr if th - 0.5 <= x["t"] <= th + 0.8]
            t = [x["t"] - th for x in tr]
            axes[0][j].plot(t, [x.get("model_throttle") or 0 for x in tr],
                            label="model", lw=1.5, color="#d62728")
            axes[0][j].plot(t, [x.get("applied_throttle") or 0 for x in tr],
                            label="applied", lw=1.5, ls="--", color="#1f77b4")
            axes[0][j].axvline(0, color="black", lw=0.8, ls=":")
            axes[0][j].set_title("%s v=6 throttle takeover" % MODEL_NAME[r["model"]])
            axes[0][j].grid(alpha=0.25)
            axes[0][j].legend(fontsize=7)
            axes[1][j].plot(t, [x.get("model_steer") or 0 for x in tr],
                            label="model", lw=1.5, color="#d62728")
            axes[1][j].plot(t, [x.get("applied_steer") or 0 for x in tr],
                            label="applied", lw=1.5, ls="--", color="#1f77b4")
            axes[1][j].axvline(0, color="black", lw=0.8, ls=":")
            axes[1][j].set_title("steer")
            axes[1][j].grid(alpha=0.25)
            axes[1][j].set_xlabel("time since handover (s)")
        fig.tight_layout()
        fig.savefig(os.path.join(args.figdir, "pilot_takeover.png"), dpi=170)
        plt.close(fig)

    # -------------------------------------------------------------- table
    lines = ["run_id,v_target,v_handover,d_handover,Ta,speed_err,pos_err,"
             "rel_plan,rel_actual,rel_lag,p_plan,p_actual,p_err,outcome"]
    for r in rows:
        lines.append(",".join(str(r[k]) for k in (
            "run_id", "v_target", "v_at_handover", "d_at_handover",
            "t_approach_actual", "init_speed_error", "init_position_error",
            "release_plan", "release_actual", "release_lag", "p_plan",
            "p_actual", "p_error", "termination_reason")))
    with open(os.path.join(args.figdir, "pilot_table.csv"), "w") as fh:
        fh.write("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
