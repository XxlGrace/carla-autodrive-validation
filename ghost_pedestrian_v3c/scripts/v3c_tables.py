#!/usr/bin/env python3
"""Markdown tables for the V3-C report (no plotting)."""
import csv
import json
import math
import os

BASE = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
OUT = BASE + "/ghost_pedestrian_v3c/results"
VS = (5.5, 6.0, 6.5, 7.0, 7.5, 8.0)
DTS = (-1.0, -0.5, 0.0, 0.5, 1.0, 1.5)
MODELS = ("lead", "vad")
NAME = {"lead": "LEAD", "vad": "VAD-Base"}
C1_DTS = [round(-1.0 + 0.25 * i, 3) for i in range(11)]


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


def md(headers, rows):
    out = ["| " + " | ".join(headers) + " |",
           "|" + "|".join("---" for _ in headers) + "|"]
    for r in rows:
        out.append("| " + " | ".join(str(x) for x in r) + " |")
    return "\n".join(out)


def main():
    C = list(csv.DictReader(open(os.path.join(OUT, "all_2d_cells.csv"))))
    B = list(csv.DictReader(open(os.path.join(OUT,
                                              "v3c_behaviour_cells.csv"))))
    R = list(csv.DictReader(open(os.path.join(OUT,
                                              "all_compatible_runs.csv"))))
    cells = {(r["model"], round(f(r["v"]), 3), round(f(r["dt"]), 3)): r
             for r in C if abs(f(r["vp"]) - 1.5) < 1e-9}
    beh = {(r["model"], round(f(r["v"]), 3), round(f(r["dt"]), 3)): r
           for r in B}
    L = []

    L.append("# V3-C tables\n")
    L.append("## Data audit\n")
    from collections import Counter
    src = Counter(r["source"] for r in R)
    L.append(md(["source", "runs", "valid"],
                [(s, src[s], sum(1 for r in R if r["source"] == s
                                 and r["valid"] == "1")) for s in src]))
    L.append("")
    L.append("Invalid reasons: " + ", ".join(
        "%s=%d" % kv for kv in Counter(
            r["invalid_reason"] for r in R if r["valid"] != "1").items()))
    L.append("")
    L.append("XML rounding mismatches (|label-actual|>0.0005): %d runs"
             % sum(1 for r in R if str(r.get("xml_mismatch")) == "1"))
    ids = Counter((r["model"], r["run_id"]) for r in R)
    L.append("Duplicate (model, run_id) keys: %d"
             % sum(1 for k, v in ids.items() if v > 1))
    L.append("")

    # base tables
    for m in MODELS:
        L.append("## %s base grid k/n\n" % NAME[m])
        rows = []
        for dt in DTS:
            row = ["%+g" % dt]
            for v in VS:
                r = cells.get((m, v, dt))
                row.append("–" if not r or r["n_valid"] == "0"
                           else "%s/%s" % (r["k_ped"], r["n_valid"]))
            rows.append(row)
        L.append(md(["Δt \\ v_e"] + ["%g" % v for v in VS], rows))
        L.append("")

    # jaccard
    path = os.path.join(OUT, "v3c_jaccard.json")
    if os.path.exists(path):
        J = json.load(open(path))
        L.append("## Set overlap (base grid)\n")
        rows = [(k, v["lead"], v["vad"], v["inter"], v["union"],
                 "undefined" if v["J"] is None else "%.4f" % v["J"])
                for k, v in J.items()]
        L.append(md(["level", "LEAD", "VAD", "intersection", "union",
                     "Jaccard"], rows))
        L.append("")

    # C1
    L.append("## C1: LEAD, v_e=7.0, fine Δt\n")
    rows = []
    for dt in C1_DTS:
        r = cells.get(("lead", 7.0, dt))
        b = beh.get(("lead", 7.0, dt))
        if not r or r["n_valid"] == "0":
            rows.append(["%+g" % dt, 0, "–", "–", "–", "–", "–", "–"])
            continue
        rows.append([
            "%+g" % dt, r["n_valid"], r["k_ped"], r["rate_ped"],
            "[%s, %s]" % (r["lo_ped"][:5], r["hi_ped"][:5]),
            r["class20"], "%.2f" % f(b["med_v_at_zone_entry"]) if b else "–",
            "%.2f" % f(b["med_brake_integral_to_zone"]) if b else "–",
            "%.2f" % f(b["frac_stop"]) if b else "–",
            ("%s/%s (%.2f)" % (b["k_nostop"], b["n_nostop"],
                               f(b["hazard_nostop"]))) if b else "–"])
    L.append(md(["Δt", "n", "k", "rate", "Wilson 95%", "class20",
                 "v@zone", "brake dose", "stop frac",
                 "go: k/n (hazard)"], rows))
    L.append("")

    # C2 / C3
    for name, cells_list, models in (
            ("C2", [(6.5, 0.75), (7.0, 1.25), (8.0, 1.25), (8.0, 1.5)],
             MODELS),
            ("C3", [(7.375, -1.0), (7.5, -1.0), (7.625, -1.0),
                    (7.375, -0.875),
                    (7.5, -0.875), (7.625, -0.875), (7.375, -0.75),
                    (7.5, -0.75), (7.625, -0.75)], ("lead",))):
        L.append("## %s cells\n" % name)
        rows = []
        for m in models:
            for v, dt in cells_list:
                r = cells.get((m, round(v, 3), round(dt, 3)))
                b = beh.get((m, round(v, 3), round(dt, 3)))
                if not r or r["n_valid"] == "0":
                    rows.append([NAME[m], "%g" % v, "%+g" % dt, 0, "–",
                                 "–", "–", "–", "–", "–"])
                    continue
                rows.append([
                    NAME[m], "%.3f" % v, "%+g" % dt, r["n_valid"],
                    r["k_ped"], r["rate_ped"],
                    "[%s, %s]" % (r["lo_ped"][:5], r["hi_ped"][:5]),
                    r["class20"],
                    "%.2f" % f(b["med_v_at_zone_entry"]) if b else "–",
                    "%.2f" % f(b["frac_stop"]) if b else "–"])
        L.append(md(["model", "v_e", "Δt", "n", "k", "rate",
                     "Wilson 95%", "class20", "v@zone", "stop frac"], rows))
        L.append("")

    # D4
    p4 = os.path.join(OUT, "v3c_d4_cells.csv")
    if os.path.exists(p4):
        D = list(csv.DictReader(open(p4)))
        L.append("## D4 seed diagnostics (not in formal denominators)\n")
        L.append(md(["model", "v_e", "Δt", "seed0 k/n", "other-seed k/n"],
                    [(NAME[r["model"]], r["v"], r["dt"],
                      "%s/%s" % (r["seed0_k"], r["seed0_n"]),
                      "%s/%s" % (r["other_seed_k"], r["other_seed_n"]))
                     for r in D]))
        L.append("")

    open(os.path.join(OUT, "v3c_tables.md"), "w").write("\n".join(L) + "\n")
    print("wrote", os.path.join(OUT, "v3c_tables.md"))


if __name__ == "__main__":
    main()
