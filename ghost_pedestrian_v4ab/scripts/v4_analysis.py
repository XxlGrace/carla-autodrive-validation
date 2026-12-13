#!/usr/bin/env python3
"""V4-A/B analysis: vp x dt and v_e x vp, behaviour, physics, prediction."""
import csv
import json
import math
import os
import statistics as st

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

B = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/ghost_pedestrian_v4ab"
R = B + "/results"
FIG = R + "/figures"
OFF0 = {1.0: 0.4, 1.5: 1.15, 2.0: 1.55, 2.5: 1.75, 3.0: 1.9}
LANE = 1.325


def f(x, d=None):
    try:
        return float(x)
    except Exception:
        return d


def wilson(k, n, z=1.96):
    if n <= 0:
        return float("nan"), float("nan")
    p = k / float(n)
    dd = 1 + z * z / n
    c = (p + z * z / (2 * n)) / dd
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / dd
    return max(0.0, c - h), min(1.0, c + h)


def cls(lo, hi, tau=0.2):
    if math.isnan(lo):
        return "undefined"
    if lo >= tau:
        return "high"
    if hi < tau:
        return "low"
    return "uncertain"


def contact(v, vp, dt, vgo):
    off = OFF0.get(round(vp, 2))
    if off is None:
        return None
    off += dt
    if off < 0:
        return None
    l0 = off + (4.0 - LANE) / vp
    l1 = off + (4.0 + LANE) / vp
    d0 = 3.0 * v
    z0 = (d0 - 2.8) / vgo
    z1 = (d0 + 2.8) / vgo
    return 1 if max(l0, z0) < min(l1, z1) else 0


def md(headers, rows):
    s = ["| " + " | ".join(headers) + " |",
         "|" + "|".join("---" for _ in headers) + "|"]
    for r in rows:
        s.append("| " + " | ".join(str(x) for x in r) + " |")
    return "\n".join(s)


def main():
    cells = {}
    for r in csv.DictReader(open(R + "/all_v4_cells.csv")):
        cells[(r["model"], round(f(r["v"]), 3), round(f(r["dt"]), 3),
               round(f(r["vp"]), 2))] = r
    rev = {}
    for r in csv.DictReader(open(R + "/revision_v4_runs.csv")):
        if r["valid"] != "1":
            continue
        k = (r["model"], round(f(r["v"]), 3), round(f(r["dt"]), 3),
             round(f(r["vp"]), 2))
        rev.setdefault(k, []).append(r)
    vgo = {}
    for m in ("lead", "vad"):
        xs = [f(r["v_zone"]) for k, rs in rev.items() if k[0] == m
              for r in rs if r.get("behavior_class") == "go"
              and f(r.get("v_zone")) is not None]
        vgo[m] = float(np.median(xs)) if xs else (7.32 if m == "lead"
                                                  else 5.27)
    print("vgo", vgo)

    VPS = (1.0, 1.5, 2.0, 2.5, 3.0)
    DTS = (-1.0, -0.5, 0.0, 0.5, 1.0, 1.5)
    VS = (5.5, 6.0, 6.5, 7.0, 7.5, 8.0)
    rows = []
    for m in ("lead", "vad"):
        for vp in VPS:
            for dt in DTS:
                r = cells.get((m, 7.5, round(dt, 3), round(vp, 2)))
                if not r or r["n_valid"] == "0":
                    continue
                rs = rev.get((m, 7.5, round(dt, 3), round(vp, 2)), [])
                n = int(r["n_valid"])
                ngo = sum(1 for x in rs if x.get("behavior_class") == "go")
                q = ngo / float(n) if n else 0
                c = contact(7.5, vp, dt, vgo[m])
                rows.append({"model": m, "v": 7.5, "vp": vp, "dt": dt,
                             "n": n, "k": int(r["k_ped"]),
                             "rate": f(r["rate_ped"]),
                             "lo": r["lo_ped"], "hi": r["hi_ped"],
                             "class20": r["class20"], "q_go": round(q, 3),
                             "contact": c,
                             "pred": None if c is None else round(q * c, 3)})
    # V4-B (dt=0) and V4-B+1 (VAD dt=+1)
    rows_b = []
    for m in ("lead", "vad"):
        for v in VS:
            for vp in VPS:
                r = cells.get((m, round(v, 3), 0.0, round(vp, 2)))
                if not r or r["n_valid"] == "0":
                    continue
                rs = rev.get((m, round(v, 3), 0.0, round(vp, 2)), [])
                n = int(r["n_valid"])
                ngo = sum(1 for x in rs if x.get("behavior_class") == "go")
                q = ngo / float(n) if n else 0
                c = contact(v, vp, 0.0, vgo[m])
                rows_b.append({"model": m, "v": v, "vp": vp, "dt": 0.0,
                               "n": n, "k": int(r["k_ped"]),
                               "rate": f(r["rate_ped"]),
                               "class20": r["class20"],
                               "q_go": round(q, 3), "contact": c,
                               "pred": None if c is None
                               else round(q * c, 3)})
    rows_add = []
    for v in VS:
        for vp in VPS:
            r = cells.get(("vad", round(v, 3), 1.0, round(vp, 2)))
            if not r or r["n_valid"] == "0":
                continue
            rs = rev.get(("vad", round(v, 3), 1.0, round(vp, 2)), [])
            n = int(r["n_valid"])
            ngo = sum(1 for x in rs if x.get("behavior_class") == "go")
            q = ngo / float(n) if n else 0
            c = contact(v, vp, 1.0, vgo["vad"])
            rows_add.append({"model": "vad", "v": v, "vp": vp, "dt": 1.0,
                             "n": n, "k": int(r["k_ped"]),
                             "rate": f(r["rate_ped"]),
                             "class20": r["class20"],
                             "q_go": round(q, 3), "contact": c,
                             "pred": None if c is None
                             else round(q * c, 3)})

    with open(R + "/v4_a_cells.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader(); w.writerows(rows)
    with open(R + "/v4_b_cells.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows_b[0].keys()))
        w.writeheader(); w.writerows(rows_b)
    with open(R + "/v4_add_cells.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows_add[0].keys()))
        w.writeheader(); w.writerows(rows_add)

    def map_fig(rs, xkey, ykey, title, fname):
        fig, axes = plt.subplots(1, 2, figsize=(12, 4.8), sharey=True)
        for ax, m in zip(axes, ("lead", "vad")):
            rr = [r for r in rs if r["model"] == m]
            if not rr:
                continue
            xs = [r[xkey] for r in rr]
            ys = [r[ykey] for r in rr]
            cs = [r["rate"] for r in rr]
            ss = [30 + 10 * r["n"] for r in rr]
            im = ax.scatter(xs, ys, s=ss, c=cs, cmap="RdYlGn_r",
                            vmin=0, vmax=1, edgecolors="black",
                            linewidths=.4)
            for r in rr:
                ax.text(r[xkey], r[ykey], "%s/%s" % (r["k"], r["n"]),
                        ha="center", va="center", fontsize=6)
            ax.set_xlabel(xkey)
            ax.set_ylabel(ykey)
            ax.set_title(m.upper(), fontsize=9)
            ax.grid(alpha=.2)
            fig.colorbar(im, ax=ax, fraction=.04, pad=.02)
        fig.suptitle(title, fontsize=10)
        fig.tight_layout()
        fig.savefig(FIG + "/" + fname, dpi=170)
        plt.close(fig)

    map_fig(rows, "vp", "dt", "V4-A: LEAD/VAD, v_e=7.5, vp x dt",
            "v4_a_rate.png")
    map_fig(rows_b, "vp", "v", "V4-B: dt=0, v_e x vp", "v4_b_rate.png")
    map_fig(rows_add, "vp", "v", "V4-B+1: VAD, dt=+1, v_e x vp",
            "v4_add_rate.png")

    # behavior maps (go fraction)
    def beh_fig(rs, xkey, ykey, title, fname):
        fig, axes = plt.subplots(1, 2, figsize=(12, 4.8), sharey=True)
        for ax, m in zip(axes, ("lead", "vad")):
            rr = [r for r in rs if r["model"] == m]
            if not rr:
                continue
            sc = ax.scatter([r[xkey] for r in rr], [r[ykey] for r in rr],
                            c=[r["q_go"] for r in rr], cmap="viridis",
                            vmin=0, vmax=1, s=40,
                            edgecolors="black", linewidths=.3)
            ax.set_xlabel(xkey); ax.set_ylabel(ykey)
            ax.set_title(m.upper(), fontsize=9); ax.grid(alpha=.2)
            fig.colorbar(sc, ax=ax, fraction=.04, pad=.02)
        fig.suptitle(title, fontsize=10)
        fig.tight_layout()
        fig.savefig(FIG + "/" + fname, dpi=170)
        plt.close(fig)

    beh_fig(rows, "vp", "dt", "V4-A P(go)", "v4_a_go.png")
    beh_fig(rows_b, "vp", "v", "V4-B P(go)", "v4_b_go.png")
    beh_fig(rows_add, "vp", "v", "V4-B+1 VAD P(go)", "v4_add_go.png")

    # prediction scatter
    fig, ax = plt.subplots(figsize=(6.2, 5.2))
    for rs, lab, col, mk in ((rows, "V4-A", "#1f77b4", "o"),
                             (rows_b, "V4-B", "#d62728", "^"),
                             (rows_add, "V4-B+1", "#2ca02c", "s")):
        rr = [r for r in rs if r["pred"] is not None]
        ax.scatter([r["pred"] for r in rr], [r["rate"] for r in rr],
                   s=14, c=col, marker=mk, alpha=.6, label=lab)
    ax.plot([0, 1], [0, 1], "--", color="gray", lw=.8)
    ax.set_xlabel("P(go) x physical contact")
    ax.set_ylabel("observed collision rate")
    ax.set_xlim(-.03, 1.03); ax.set_ylim(-.03, 1.03)
    ax.grid(alpha=.2); ax.legend(fontsize=8)
    ax.set_title("V4: behaviour x physics prediction", fontsize=9)
    fig.tight_layout()
    fig.savefig(FIG + "/v4_prediction.png", dpi=170)
    plt.close(fig)
    json.dump({"vgo": vgo, "v4a": len(rows), "v4b": len(rows_b),
               "add": len(rows_add)}, open(R + "/v4_summary.json", "w"),
              indent=2)
    print("V4 cells", len(rows), len(rows_b), len(rows_add))


if __name__ == "__main__":
    main()
