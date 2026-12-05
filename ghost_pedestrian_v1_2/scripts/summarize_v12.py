#!/usr/bin/env python3
"""Aggregate V1.2 runs into a per-config table and print the outcome counts."""
import argparse
import csv
from collections import defaultdict, Counter

FIELDS = ["model", "variable", "target_value", "n", "valid",
          "safe_pass", "early_clear", "pedestrian_collision",
          "other_collision", "scenario_timeout", "technical_invalid",
          "rate_ped", "rate_any", "mean_v_handover", "mean_d_handover",
          "mean_lateral", "max_abs_release_lag", "max_abs_p_error"]


def fnum(x):
    try:
        return float(x)
    except Exception:
        return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", required=True)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    rows = list(csv.DictReader(open(args.runs)))
    groups = defaultdict(list)
    for r in rows:
        groups[(r["model"], r["variable"], float(r["target_value"]))].append(r)

    out = []
    for (m, var, val), rs in sorted(groups.items()):
        n = len(rs)
        terms = Counter(r["termination_reason"] for r in rs)
        valid = sum(1 for r in rs if r["valid"] == "1")
        ped = terms["pedestrian_collision"]
        anyc = ped + terms["other_collision"]
        vh = [fnum(r["v_at_handover"]) for r in rs if fnum(r["v_at_handover"])]
        dh = [fnum(r["d_at_handover"]) for r in rs if fnum(r["d_at_handover"])]
        lat = [fnum(r["lateral_at_handover"]) for r in rs
               if fnum(r["lateral_at_handover"]) is not None]
        lag = [abs(fnum(r["release_lag"])) for r in rs
               if fnum(r["release_lag"]) is not None]
        perr = [abs(fnum(r["p_error"])) for r in rs
                if fnum(r["p_error"]) is not None]
        out.append({
            "model": m, "variable": var, "target_value": "%.3f" % val,
            "n": n, "valid": valid,
            "safe_pass": terms["safe_pass"],
            "early_clear": terms["early_clear"],
            "pedestrian_collision": ped,
            "other_collision": terms["other_collision"],
            "scenario_timeout": terms["scenario_timeout"],
            "technical_invalid": terms["technical_invalid"],
            "rate_ped": "%.3f" % (ped / n) if n else "",
            "rate_any": "%.3f" % (anyc / n) if n else "",
            "mean_v_handover": "%.3f" % (sum(vh) / len(vh)) if vh else "",
            "mean_d_handover": "%.3f" % (sum(dh) / len(dh)) if dh else "",
            "mean_lateral": "%.3f" % (sum(lat) / len(lat)) if lat else "",
            "max_abs_release_lag": "%.3f" % max(lag) if lag else "",
            "max_abs_p_error": "%.3f" % max(perr) if perr else "",
        })
    with open(args.out, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=FIELDS)
        w.writeheader()
        w.writerows(out)
    for r in out:
        print("%-4s %-4s %-6s n=%d valid=%d safe=%d early=%d ped=%d other=%d "
              "to=%d inv=%d v_h=%s d_h=%s lat=%s" % (
                  r["model"], r["variable"], r["target_value"], r["n"],
                  r["valid"], r["safe_pass"], r["early_clear"],
                  r["pedestrian_collision"], r["other_collision"],
                  r["scenario_timeout"], r["technical_invalid"],
                  r["mean_v_handover"], r["mean_d_handover"],
                  r["mean_lateral"]))


if __name__ == "__main__":
    main()
