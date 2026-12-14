#!/usr/bin/env python3
"""Shared loading/statistics for the V5 3-D analysis."""
import csv
import math
import os

BASE = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
OUT = BASE + "/ghost_pedestrian_v5_3d/results"
VE = [5.5, 6.0, 6.5, 7.0, 7.5, 8.0]
VP = [1.0, 1.5, 2.0, 2.5, 3.0]
DT = [-1.0, -0.5, 0.0, 0.5, 1.0, 1.5]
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
    cells = {}
    for r in csv.DictReader(open(os.path.join(OUT, "all_3d_cells.csv"))):
        k = (r["model"], round(f(r["v"]), 3), round(f(r["vp"]), 2),
             round(f(r["dt"]), 3))
        r["rate"] = f(r["rate_ped"], NAN)
        r["lo"] = f(r["lo"], NAN)
        r["hi"] = f(r["hi"], NAN)
        r["n"] = int(r["n_valid"])
        r["k"] = int(r["k_ped"])
        r["feas"] = bool(int(r["feasible"]))
        cells[k] = r
    return cells


def load_runs():
    return list(csv.DictReader(open(os.path.join(OUT, "all_3d_runs.csv"))))


def is_high(c, tau=0.2):
    return c["n"] > 0 and not math.isnan(c["lo"]) and c["lo"] >= tau


def is_potential(c, tau=0.2):
    return c["n"] > 0 and not math.isnan(c["hi"]) and c["hi"] >= tau


def idx(x, xs):
    return min(range(len(xs)), key=lambda i: abs(xs[i] - x))


def comps(nodes, neigh):
    """Connected components of an index set under a neighbourhood rule."""
    left = set(nodes)
    out = []
    while left:
        seed = left.pop()
        comp = {seed}
        stack = [seed]
        while stack:
            a = stack.pop()
            for d in neigh:
                b = (a[0] + d[0], a[1] + d[1], a[2] + d[2])
                if b in left:
                    left.remove(b)
                    comp.add(b)
                    stack.append(b)
        out.append(comp)
    return out


NEIGH = {
    "6": [(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)],
    "18": [(a, b, c) for a in (-1, 0, 1) for b in (-1, 0, 1)
           for c in (-1, 0, 1)
           if 0 < abs(a) + abs(b) + abs(c) <= 2 and max(abs(a), abs(b),
                                                       abs(c)) <= 1],
    "26": [(a, b, c) for a in (-1, 0, 1) for b in (-1, 0, 1)
           for c in (-1, 0, 1) if (a, b, c) != (0, 0, 0)],
}


def cell_index(key):
    m, v, vp, dt = key
    return (idx(v, VE), idx(vp, VP), idx(dt, DT))


def key_from_index(m, i):
    return (m, VE[i[0]], VP[i[1]], DT[i[2]])
