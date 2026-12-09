#!/usr/bin/env python3
"""Fill the V3-C report placeholders from the generated tables/stats."""
import csv
import json
import os
import re

B = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/ghost_pedestrian_v3c"
R = B + "/results"
REP = B + "/../../docs/V3C_report_results.tmp"  # not used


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


def extract_table(text, heading):
    i = text.index(heading)
    j = text.index("\n|", i)
    lines = []
    for ln in text[j + 1:].splitlines():
        if not ln.startswith("|"):
            break
        lines.append(ln)
    return "\n".join(lines)


def main():
    st = json.load(open(os.path.join(R, "v3c_d_stats.json")))
    cells = {}
    for r in csv.DictReader(open(os.path.join(R, "all_2d_cells.csv"))):
        if abs(f(r["vp"], 0) - 1.5) < 1e-9:
            cells[(r["model"], round(f(r["v"]), 3),
                   round(f(r["dt"]), 3))] = r
    beh = {}
    for r in csv.DictReader(open(os.path.join(R,
                                              "v3c_behaviour_cells.csv"))):
        beh[(r["model"], round(f(r["v"]), 3),
             round(f(r["dt"]), 3))] = r

    # C1 tail rows (dt > 0)
    tail, mtail = [], []
    for dt in (0.25, 0.5, 0.75, 1.0, 1.25, 1.5):
        c = cells.get(("lead", 7.0, dt))
        b = beh.get(("lead", 7.0, dt))
        if not c or c["n_valid"] == "0":
            continue
        n = int(c["n_valid"])
        k = int(c["k_ped"])
        tail.append("| %+.2f | %d | %d | %.3f | %s–%s | %s | %s | %s | %s | %s/%s (%.2f) |"
                    % (dt, n, k, f(c["rate_ped"]), c["lo_ped"][:5],
                       c["hi_ped"][:5], c["class20"],
                       "%.2f" % f(b["med_v_at_zone_entry"]),
                       "%.2f" % f(b["med_brake_integral_to_zone"]),
                       "%.2f" % f(b["frac_stop"]),
                       b["k_nostop"], b["n_nostop"],
                       f(b["hazard_nostop"])))
        mtail.append("| %+.2f | %.2f (%s/%s) | %.2f (%s/%s) | %.3f |"
                     % (dt, int(b["n_nostop"]) / float(n), b["n_nostop"], n,
                        f(b["hazard_nostop"]), b["k_nostop"],
                        b["n_nostop"], k / float(n)))
    # C1 rows in the report are -1..0; C1 table tail should start after +0.00
    c1_tail = "\n".join(tail)
    c1_mode_tail = "\n".join(mtail)

    # C2/C3 tables from v3c_tables.md
    tabs = open(os.path.join(R, "v3c_tables.md")).read()
    c2 = extract_table(tabs, "## C2 cells")
    c3 = extract_table(tabs, "## C3 cells")

    # D1 tables
    rows = []
    for m in ("lead", "vad"):
        for lab in ("collision", "safe"):
            v = st["models"][m][lab]
            rows.append("| %s | %s | %d | %s | %s | %s | %s | %s | %s |"
                        % (m.upper(), lab, v["n"], v["v_zone"], v["dose_zone"],
                           v["brake_onset"], v["stop_frac"],
                           "–" if v["stop_margin"] is None else v["stop_margin"],
                           v["window"]))
    d1 = ("| model | outcome | n | v@zone | brake dose | onset | stop frac | stop margin | window |\n"
          "|---|---|---|---|---|---|---|---|---|\n" + "\n".join(rows))
    drows = []
    for key in ("0-0.5", "0.5-1", "1-2", "2-10"):
        d = st["dose_bins"][key]
        vals = []
        for m in ("lead", "vad"):
            x = d.get(m + "_all", {"n": 0, "k": 0})
            vals += [x["n"], x["k"],
                     ("%.2f" % (x["k"] / float(x["n"]))) if x["n"] else "–"]
        drows.append("| %s | %s |" % (key, " | ".join(str(x) for x in vals)))
    ddose = ("| brake dose before zone (s) | LEAD n | LEAD k | LEAD rate | VAD n | VAD k | VAD rate |\n"
             "|---|---|---|---|---|---|---|\n" + "\n".join(drows))

    # D4 table
    d4rows = []
    p = os.path.join(R, "v3c_d4_cells.csv")
    if os.path.exists(p):
        for r in csv.DictReader(open(p)):
            c = cells.get((r["model"], round(f(r["v"]), 3),
                           round(f(r["dt"]), 3)))
            base = ("%s/%s" % (c["k_ped"], c["n_valid"])) if c else "–"
            d4rows.append("| %s | %s | %s | %s | %s/%s | %s/%s |"
                          % (r["model"].upper(), r["v"], r["dt"], base,
                             r["seed0_k"], r["seed0_n"],
                             r["other_seed_k"], r["other_seed_n"]))
    d4 = ("| model | v_e | Δt | formal k/n | seed 0 k/n | other seeds k/n |\n"
          "|---|---|---|---|---|---|\n" + "\n".join(d4rows))

    out = {"<!--C1_TAIL-->": c1_tail, "<!--C1_MODE_TAIL-->": c1_mode_tail,
           "<!--C2_TABLE-->": c2, "<!--C3_TABLE-->": c3,
           "<!--D1_TABLE-->": d1, "<!--D1_DOSE_TABLE-->": ddose,
           "<!--D4_TABLE-->": d4}
    path = B + "/report_results.md"
    txt = open(path).read() if os.path.exists(path) else ""
    for k, v in out.items():
        txt = txt.replace(k, v)
    open(path, "w").write(txt)
    print("filled", path, "c1 tail", len(tail), "d4", len(d4rows))


if __name__ == "__main__":
    main()
