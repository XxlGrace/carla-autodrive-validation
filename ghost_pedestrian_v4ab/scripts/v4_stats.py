#!/usr/bin/env python3
"""Compact V4 statistics used by the report."""
import csv
import json
import math
import os
import statistics as st

R = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/ghost_pedestrian_v4ab/results"


def f(x, d=None):
    try:
        return float(x)
    except Exception:
        return d


def corr(a, b):
    if len(a) < 3:
        return float("nan")
    ma, mb = sum(a) / len(a), sum(b) / len(b)
    sa = math.sqrt(sum((x - ma) ** 2 for x in a))
    sb = math.sqrt(sum((x - mb) ** 2 for x in b))
    if sa == 0 or sb == 0:
        return float("nan")
    return sum((x - ma) * (y - mb) for x, y in zip(a, b)) / (sa * sb)


def load(name):
    return list(csv.DictReader(open(os.path.join(R, name))))


def cells(rows, keyx, keyy):
    return {(r["model"], round(f(r[keyx]), 3), round(f(r[keyy]), 3)):
            r for r in rows}


out = {}
for name, tag in (("v4_a_cells.csv", "A"), ("v4_b_cells.csv", "B"),
                  ("v4_add_cells.csv", "ADD")):
    rows = load(name)
    out[tag] = {"rows": len(rows)}
    for m in ("lead", "vad"):
        rr = [r for r in rows if r["model"] == m]
        if not rr:
            continue
        pp = [(f(r["pred"]), f(r["rate"])) for r in rr if r["pred"]]
        out[tag][m] = {
            "cells": len(rr),
            "top": sorted(
                ((f(r["rate"]), r.get("vp"), r.get("dt", ""), r.get("v"),
                  r["k"], r["n"]) for r in rr), reverse=True)[:6],
            "zero": sum(1 for r in rr if f(r["rate"]) == 0),
            "mean_rate": round(st.mean(f(r["rate"]) for r in rr), 3)
            if rr else None,
            "corr_pred": round(corr([a for a, b in pp],
                                    [b for a, b in pp]), 3),
            "mae": round(st.mean(abs(a - b) for a, b in pp), 3)
            if pp else None,
        }
print(json.dumps(out, indent=1, default=str)[:4000])
with open(R + "/v4_stats.json", "w") as fh:
    json.dump(out, fh, indent=1, default=str)

# rates by vp at fixed dt for V4-A
A = load("v4_a_cells.csv")
print("\nV4-A vp rows (dt=+1, dt=0, dt=-1):")
for m in ("lead", "vad"):
    for dt in (1.5, 1.0, 0.0, -1.0):
        line = ["%s dt=%+.1f" % (m, dt)]
        for r in A:
            if r["model"] == m and abs(f(r["dt"]) - dt) < 1e-9:
                line.append("vp%s %s/%s" % (r["vp"], r["k"], r["n"]))
        print(" ".join(line))
B = load("v4_b_cells.csv")
print("\nV4-B rows (vp=1 and vp=3):")
for m in ("lead", "vad"):
    for vp in (1.0, 3.0):
        line = ["%s vp=%.1f" % (m, vp)]
        for r in B:
            if r["model"] == m and abs(f(r["vp"]) - vp) < 1e-9:
                line.append("v%s %s/%s" % (r["v"], r["k"], r["n"]))
        print(" ".join(line))
