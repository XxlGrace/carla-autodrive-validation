#!/usr/bin/env python3
"""V1.2 diagnostics: speed control, handover-aligned trajectories, event
scheduling, per-run outcome matrix."""
import argparse
import csv
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

COLOR = {"lead": "#1f77b4", "vad": "#d62728"}
NAME = {"lead": "LEAD", "vad": "VAD-Base"}
OUT_COLOR = {
    "safe_pass": "#2ca02c", "pedestrian_collision": "#d62728",
    "other_collision": "#ff7f0e", "early_clear": "#17becf",
    "scenario_timeout": "#7f7f7f", "technical_invalid": "#222222",
}
OUT_SHORT = {
    "safe_pass": "safe", "pedestrian_collision": "ped",
    "other_collision": "other", "early_clear": "early",
    "scenario_timeout": "timeout", "technical_invalid": "invalid",
}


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


def fnum(x, default=None):
    try:
        return float(x)
    except Exception:
        return default


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", required=True)
    ap.add_argument("--figdir", required=True)
    args = ap.parse_args()
    rows = [r for r in csv.DictReader(open(args.runs))
            if r.get("summary_ok") == "1"]
    os.makedirs(args.figdir, exist_ok=True)
    e3 = [r for r in rows if r.get("variable") == "vref"]
    e1 = [r for r in rows if r.get("variable") == "dt"]
    e2 = [r for r in rows if r.get("variable") == "vp"]

    # ---------------------------------------------------------- figure 1
    if e3:
      fig, axes = plt.subplots(1, 3, figsize=(11, 3.8))
      keys = [("v_at_handover", "at handover", "o", "-"),
              ("release_speed", "at release", "s", "--"),
              ("v_at_p", "at P", "^", ":")]
      for ax, (key, label, mk, ls) in zip(axes, keys):
          for m in ("lead", "vad"):
              rs = sorted([r for r in e3 if r["model"] == m],
                          key=lambda r: float(r["v_target"]))
              xs = [float(r["v_target"]) for r in rs
                    if fnum(r.get(key)) is not None]
              ys = [fnum(r[key]) for r in rs if fnum(r.get(key)) is not None]
              ax.plot(xs, ys, marker=mk, ls=ls, ms=3.5, color=COLOR[m],
                      label=NAME[m])
          ax.plot([4, 8], [4, 8], color="gray", lw=0.8, ls="--", alpha=0.6)
          ax.set_xlabel("v_target (m/s)")
          ax.set_title("ego speed %s" % label)
          ax.grid(alpha=0.25)
          ax.legend(fontsize=7)
      axes[0].set_ylabel("actual speed (m/s)")
      fig.suptitle("E3: commanded vs actual ego speed (T_a=3, dt=-1, vp=1.5)")
      fig.tight_layout()
      fig.savefig(os.path.join(args.figdir, "v12_fig1_speed.png"), dpi=170)
      plt.close(fig)

    # ---------------------------------------------------------- figure 2
    if e3:
      vs = sorted({float(r["v_target"]) for r in e3})
      fig, axes = plt.subplots(len(vs), 2, figsize=(10.5, 2.1 * len(vs)),
                               sharex=True, squeeze=False)
      for i, v in enumerate(vs):
          for j, m in enumerate(("lead", "vad")):
              ax = axes[i][j]
              rs = [r for r in e3 if r["model"] == m
                    and abs(float(r["v_target"]) - v) < 1e-6]
              rs.sort(key=lambda r: int(fnum(r.get("repeat"), 0) or 0))
              if not rs:
                  continue
              r = rs[0]
              tr = load_trace(r["out_dir"])
              if not tr:
                  continue
              th = fnum(r["t_handover"])
              t = [x["t"] - th for x in tr]
              ax.plot(t, [x["ego_speed"] for x in tr], color=COLOR[m], lw=1.4)
              ev = [("release", fnum(r["release_actual"]), "orange", ":"),
                    ("P", fnum(r["p_actual"]), "purple", "-.")]
              for lab, tt, c, ls in ev:
                  if tt is not None:
                      ax.axvline(tt - th, color=c, ls=ls, lw=1)
              # ego front reaches the line
              front = next((x["t"] for x in tr
                            if x.get("ego_longitudinal_distance") is not None
                            and x["ego_longitudinal_distance"] + 2.45 >= 0), None)
              if front is not None:
                  ax.axvline(front - th, color="gray", ls="--", lw=0.8)
              brk = next((x["t"] for x in tr if x.get("applied_brake", 0) > 0.3
                          and x["t"] >= th), None)
              if brk is not None:
                  ax.axvline(brk - th, color="steelblue", ls=":", lw=1)
              term = r["termination_reason"]
              if term.endswith("collision"):
                  ct = fnum(r.get("collision_first_time"))
                  if ct is not None:
                      ax.axvline(ct - th, color="red", lw=1.4)
              elif term in ("safe_pass", "early_clear"):
                  ax.axvline(fnum(r["termination_time"]) - th,
                             color="green", lw=1.2)
              ax.set_title("%s  v_target=%g  (%s)" % (NAME[m], v,
                                                     OUT_SHORT.get(term, term)),
                           fontsize=8)
              ax.grid(alpha=0.2)
              if j == 0:
                  ax.set_ylabel("speed (m/s)", fontsize=8)
              if i == len(vs) - 1:
                  ax.set_xlabel("time since handover (s)")
      fig.suptitle("Handover-aligned speed: release, P, ego-at-line, brake, end")
      fig.tight_layout()
      fig.savefig(os.path.join(args.figdir, "v12_fig2_aligned.png"), dpi=170)
      plt.close(fig)

    # ---------------------------------------------------------- figure 3
    fig, axes = plt.subplots(1, 2, figsize=(10.5, 4))
    # E1
    ax = axes[0]
    for m in ("lead", "vad"):
        rs = sorted([r for r in e1 if r["model"] == m],
                    key=lambda r: float(r["delta_t_target"]))
        xs = [float(r["delta_t_target"]) for r in rs]
        rel = [fnum(r["release_actual"], 0) - fnum(r["t_handover"], 0)
               for r in rs]
        pp = [fnum(r["p_actual"], 0) - fnum(r["t_handover"], 0) for r in rs]
        ax.plot(xs, pp, "o-", color=COLOR[m], ms=4,
                label="%s P actual" % NAME[m])
        ax.plot(xs, rel, "x--", color=COLOR[m], ms=4,
                label="%s release actual" % NAME[m])
    xs = sorted({float(r["delta_t_target"]) for r in e1})
    ax.plot(xs, [3 + x for x in xs], color="black", lw=0.8, ls=":",
            label="planned P")
    ax.plot(xs, [3 + x - 1.85 for x in xs], color="gray", lw=0.8, ls=":",
            label="planned release")
    ax.set_xlabel("Δt (s)")
    ax.set_ylabel("time since handover (s)")
    ax.set_title("E1: planned vs actual release / P")
    ax.grid(alpha=0.25)
    ax.legend(fontsize=6)
    # E2 (include the shared vp=1.5 point from E1 dt=0)
    ax = axes[1]
    e2all = list(e2)
    for r in e1:
        if abs(float(r["delta_t_target"])) < 1e-6:
            rr = dict(r)
            rr["vp"] = "1.5"
            rr["variable"] = "vp"
            e2all.append(rr)
    for m in ("lead", "vad"):
        rs = sorted([r for r in e2all if r["model"] == m],
                    key=lambda r: float(r["vp"]))
        xs = [float(r["vp"]) for r in rs]
        pp = [fnum(r["p_actual"], 0) - fnum(r["t_handover"], 0) for r in rs]
        rel = [fnum(r["release_actual"], 0) - fnum(r["t_handover"], 0)
               for r in rs]
        ax.plot(xs, pp, "o-", color=COLOR[m], ms=4,
                label="%s P actual" % NAME[m])
        ax.plot(xs, rel, "x--", color=COLOR[m], ms=4,
                label="%s release actual" % NAME[m])
    ax.axhline(3.0, color="black", lw=0.8, ls=":")
    ax.set_xlabel("pedestrian speed v_p (m/s)")
    ax.set_ylabel("time since handover (s)")
    ax.set_title("E2: P stays at T_a=3 s across v_p")
    ax.grid(alpha=0.25)
    ax.legend(fontsize=6)
    fig.tight_layout()
    fig.savefig(os.path.join(args.figdir, "v12_fig3_schedule.png"), dpi=170)
    plt.close(fig)

    # ---------------------------------------------------------- figure 4
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.2),
                             gridspec_kw={"width_ratios": [1.35, 1]})
    # E3: rows = model x repetition, columns = v_target
    ax = axes[0]
    vs = sorted({float(r["v_target"]) for r in e3})
    reps = sorted({int(fnum(r.get("repeat"), 0) or 0) for r in e3})
    if not vs:
        ax.axis("off")
    ylab = []
    yi = 0
    for m in ("lead", "vad"):
        for rep in reps:
            for x, v in enumerate(vs):
                rs = [r for r in e3 if r["model"] == m
                      and abs(float(r["v_target"]) - v) < 1e-6
                      and int(fnum(r.get("repeat"), 0) or 0) == rep]
                if not rs:
                    continue
                term = rs[0]["termination_reason"]
                ax.add_patch(Rectangle((x - 0.43, yi - 0.43), 0.86, 0.86,
                                       color=OUT_COLOR.get(term, "white"),
                                       ec="black", lw=0.5))
                ax.text(x, yi, OUT_SHORT.get(term, "?"), ha="center",
                        va="center", fontsize=6, color="white")
            ylab.append("%s r%s" % (NAME[m], rep))
            yi += 1
    ax.set_xticks(range(len(vs)))
    ax.set_xticklabels(["%g" % v for v in vs])
    ax.set_yticks(range(len(ylab)))
    ax.set_yticklabels(ylab, fontsize=7)
    ax.set_xlim(-0.55, len(vs) - 0.45)
    ax.set_ylim(len(ylab) - 0.5, -0.5)
    ax.set_xlabel("v_target (m/s)")
    ax.set_title("E3 outcome matrix (3 reps)")

    # E1/E2: rows = model, columns = configuration
    ax = axes[1]
    labels = ["E1 Δt=-1", "E1 Δt=0", "E1 Δt=+1",
              "E2 vp=1.0", "E2 vp=2.5"]
    yi = 0
    for m in ("lead", "vad"):
        for x in range(5):
            if x < 3:
                dtv = (-1.0, 0.0, 1.0)[x]
                r = next((rr for rr in e1 if rr["model"] == m
                          and abs(float(rr["delta_t_target"]) - dtv) < 1e-6),
                         None)
            else:
                vpv = (1.0, 2.5)[x - 3]
                r = next((rr for rr in e2 if rr["model"] == m
                          and abs(float(rr["vp"]) - vpv) < 1e-6), None)
            if r is None:
                continue
            term = r["termination_reason"]
            ax.add_patch(Rectangle((x - 0.43, yi - 0.43), 0.86, 0.86,
                                   color=OUT_COLOR.get(term, "white"),
                                   ec="black", lw=0.5))
            ax.text(x, yi, OUT_SHORT.get(term, "?"), ha="center",
                    va="center", fontsize=6, color="white")
        yi += 1
    ax.set_xticks(range(len(labels)))
    ax.set_xticklabels(labels, rotation=30, ha="right", fontsize=6)
    ax.set_yticks(range(2))
    ax.set_yticklabels(["LEAD", "VAD"], fontsize=7)
    ax.set_xlim(-0.55, len(labels) - 0.45)
    ax.set_ylim(1.5, -0.5)
    ax.set_title("E1 / E2 outcome matrix")

    handles = [Rectangle((0, 0), 1, 1, color=OUT_COLOR[k])
               for k in ("safe_pass", "pedestrian_collision",
                         "other_collision", "early_clear",
                         "scenario_timeout", "technical_invalid")]
    fig.legend(handles, ["safe_pass", "pedestrian_collision",
                         "other_collision", "early_clear", "timeout",
                         "invalid"], ncol=6, fontsize=6,
               loc="lower center", frameon=False)
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    fig.savefig(os.path.join(args.figdir, "v12_fig4_matrix.png"), dpi=170)
    plt.close(fig)
    print("figures written to", args.figdir)


if __name__ == "__main__":
    main()
