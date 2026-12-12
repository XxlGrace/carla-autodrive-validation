#!/usr/bin/env python3
"""Markdown tables for the V3-D report."""
import csv
import json
import os
import statistics as st

B = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/ghost_pedestrian_v3d"
R = B + "/results"


def f(x, d=None):
    try:
        return float(x)
    except Exception:
        return d


def md(headers, rows):
    s = ["| " + " | ".join(headers) + " |",
         "|" + "|".join("---" for _ in headers) + "|"]
    for r in rows:
        s.append("| " + " | ".join(str(x) for x in r) + " |")
    return "\n".join(s)


def med(xs):
    xs = [x for x in xs if x is not None]
    return round(float(st.median(xs)), 3) if xs else None


def main():
    L = ["# V3-D tables\n"]
    rev = [r for r in csv.DictReader(open(R + "/revision_runs.csv"))
           if r["valid"] == "1" and abs(f(r["vp"]) - 1.5) < 1e-9]
    # P1
    rows = []
    for m in ("lead", "vad"):
        rr = [r for r in rev if r["model"] == m]
        row = [m.upper()]
        for cls in ("go", "stop_restart", "stop_end"):
            s = [r for r in rr if r["behavior_class"] == cls]
            k = sum(1 for r in s if r["outcome"] == "pedestrian_collision")
            row.append("%d (%d)" % (len(s), k))
        rows.append(row)
    L.append("## P1 behaviour class × collision\n")
    L.append(md(["model", "go n (coll)", "stop+restart n (coll)",
                 "stop_end n (coll)"], rows))
    L.append("")
    # P2
    rows = []
    for m in ("lead", "vad"):
        rr = [r for r in rev if r["model"] == m]
        row = [m.upper()]
        for cls in ("ego_first", "ped_first", "overlap", "overlap_censored"):
            s = [r for r in rr if r["timing_class"] == cls]
            k = sum(1 for r in s if r["outcome"] == "pedestrian_collision")
            row.append("%d (%d)" % (len(s), k))
        rows.append(row)
    L.append("## P2 conflict-timing class × collision\n")
    L.append(md(["model", "ego_first n (coll)", "ped_first n (coll)",
                 "overlap n (coll)", "overlap_censored n (coll)"], rows))
    L.append("")
    # P3
    rows = []
    for m in ("lead", "vad"):
        for w in ("0.5", "1.0", "1.5"):
            for oc, tag in (("pedestrian_collision", "coll"),
                            ("safe_pass", "safe")):
                s = [r for r in rev if r["model"] == m
                     and r["outcome"] == oc and r.get("obs_" + w) == "1"]
                rows.append([m.upper(), w, tag, len(s),
                             med([f(r.get("decel_" + w)) for r in s]),
                             med([f(r.get("brake_int_" + w)) for r in s]),
                             med([f(r.get("thr_int_" + w)) for r in s])])
    L.append("## P3 fixed post-handover windows\n")
    L.append(md(["model", "window s", "outcome", "n",
                 "mean accel (m/s²)", "brake int (s)", "throttle int (s)"],
                rows))
    L.append("")

    # P4 connectivity lines
    p = R + "/connectivity_v3d.txt"
    if os.path.exists(p):
        L.append("## P4 connectivity (measured high cells)\n")
        L.append("```\n" + open(p).read().strip() + "\n```\n")
    # audits
    ap = R + "/audits_v3d.json"
    if os.path.exists(ap):
        A = json.load(open(ap))
        L.append("## P5/P6/P7/P8 audits\n")
        L.append("```json\n" + json.dumps(A, indent=1)[:5000] + "\n```\n")

    # Exp1 bins in the three regions
    bp = R + "/exp1_bins.csv"
    if os.path.exists(bp):
        bins = list(csv.DictReader(open(bp)))
        L.append("## Experiment 1 region rows\n")
        for m, name, sel in (
                ("lead", "A v_e=7.0", lambda r: abs(r["v"] - 7.0) < 1e-9),
                ("vad", "B v_e=7.5 +dt", lambda r: abs(r["v"] - 7.5) < 1e-9
                 and r["dt"] >= 0.5),
                ("lead", "C dt=-1", lambda r: abs(r["dt"] + 1.0) < 1e-9),
                ("vad", "C dt=-1", lambda r: abs(r["dt"] + 1.0) < 1e-9)):
            rr = [r for r in bins if r["model"] == m
                  and sel({"v": float(r["v"]), "dt": float(r["dt"])})]
            rr.sort(key=lambda r: float(r["dt"]) if "A" in name or "B" in name
                    else float(r["v"]))
            if not rr:
                continue
            rows = []
            for r in rr:
                rows.append([r["v"] if "C" in name else r["dt"], r["n"],
                             "%.2f" % float(r["rate"]),
                             "%.2f" % float(r["go"]),
                             "%.2f" % float(r["stop_restart"]),
                             "%.2f" % float(r["sustained_brake"]),
                             r["first_brake"], r["restart_margin"]])
            L.append("### %s %s\n" % (m.upper(), name))
            L.append(md(["x", "n", "rate", "P(go)", "P(stop+restart)",
                         "P(sustained brake)", "first brake s",
                         "restart margin s"], rows))
            L.append("")
    # Exp2
    ep = R + "/exp2_cells.csv"
    if os.path.exists(ep):
        E = list(csv.DictReader(open(ep)))
        L.append("## Experiment 2 measured-cell predictions\n")
        L.append(md(["model", "v", "dt", "n", "actual", "P(go)",
                     "conflict env", "conflict go", "pred env", "pred go"],
                    [[r["model"], r["v"], r["dt"], r["n"],
                      r["actual"], r["q_go"], r["conflict_env"],
                      r["conflict_go"], r["pred_env"], r["pred_go"]]
                     for r in E]))
        L.append("")
    open(R + "/v3d_tables.md", "w").write("\n".join(L) + "\n")
    print("wrote", R + "/v3d_tables.md")


if __name__ == "__main__":
    main()
