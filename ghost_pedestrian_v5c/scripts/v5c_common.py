#!/usr/bin/env python3
import csv
import math
import os

BASE = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
OUT = BASE + "/ghost_pedestrian_v5c/results"
CFG = BASE + "/ghost_pedestrian_v5c/configs"
VE = [5.5, 6.0, 6.5, 7.0, 7.5, 8.0]
VP = [1.0, 1.5, 2.0, 2.5, 3.0]
DT = [-1.0, -0.5, 0.0, 0.5, 1.0, 1.5]
OFF0 = {1.0: 0.4, 1.25: 0.85, 1.5: 1.15, 1.75: 1.4, 2.0: 1.55,
        2.25: 1.65, 2.5: 1.75, 2.75: 1.85, 3.0: 1.9}
NAN = float("nan")


def f(x, d=None):
    try:
        return float(x)
    except Exception:
        return d


def wilson(k, n, z=1.96):
    if n <= 0:
        return NAN, NAN
    p = k / float(n)
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return max(0.0, c - h), min(1.0, c + h)


def load_cells():
    out = {}
    for r in csv.DictReader(open(os.path.join(OUT, "all_cells.csv"))):
        k = (r["model"], round(f(r["v"]), 3), round(f(r["vp"]), 2),
             round(f(r["dt"]), 3))
        r["v"] = f(r["v"])
        r["vp"] = f(r["vp"])
        r["dt"] = f(r["dt"])
        r["rate"] = f(r["rate_ped"], NAN)
        r["lo"] = f(r["lo"], NAN)
        r["hi"] = f(r["hi"], NAN)
        r["n"] = int(r["n_valid"])
        r["k"] = int(r["k_ped"])
        out[k] = r
    return out


def load_runs():
    return list(csv.DictReader(open(os.path.join(OUT, "all_runs.csv"))))


def is_high(c, tau=0.2):
    return c["n"] > 0 and not math.isnan(c["lo"]) and c["lo"] >= tau


def is_potential(c, tau=0.2):
    return c["n"] > 0 and not math.isnan(c["hi"]) and c["hi"] >= tau


def manifest_cells(name):
    p = os.path.join(CFG, name + ".csv")
    if not os.path.exists(p):
        return []
    seen = []
    for r in csv.DictReader(open(p)):
        k = (r["model"], round(f(r["v_target"]), 3),
             round(f(r["vp"]), 2), round(f(r["delta_t_target"]), 3))
        if k not in seen:
            seen.append(k)
    return seen


def base_key(m, v, vp, dt):
    return (m, round(v, 3), round(vp, 2), round(dt, 3))
