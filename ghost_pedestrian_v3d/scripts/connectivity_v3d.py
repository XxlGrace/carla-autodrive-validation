#!/usr/bin/env python3
"""P4: multi-resolution connectivity of the high-risk set.

All valid vp=1.5 runs are aggregated on a common grid at h=0.5/0.25/0.125
(nearest centre; measured bins only).  A bin is high at tau only if the
combined Wilson lower bound >= tau; uncertain bins are NOT connected.
Components use 4- and 8-neighbour adjacency.  Unmeasured bins do not
connect anything.
"""
import csv
import json
import math
import os

BASE = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
OUT = BASE + "/ghost_pedestrian_v3d/results"
H = (0.5, 0.25, 0.125)
TAUS = (0.2, 0.5, 0.8)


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


def cls(lo, hi, tau):
    if math.isnan(lo):
        return "undefined"
    if lo >= tau:
        return "high"
    if hi < tau:
        return "low"
    return "uncertain"


def comps(pts, neigh):
    adj = [(-1, 0), (1, 0), (0, -1), (0, 1)]
    if neigh == 8:
        adj += [(-1, -1), (-1, 1), (1, -1), (1, 1)]
    seen, out = set(), []
    for p in pts:
        if p in seen:
            continue
        stack, c = [p], []
        seen.add(p)
        while stack:
            q = stack.pop(); c.append(q)
            for d in adj:
                z = (q[0] + d[0], q[1] + d[1])
                if z in pts and z not in seen:
                    seen.add(z); stack.append(z)
        out.append(c)
    out.sort(key=len, reverse=True)
    return out


rows = [r for r in csv.DictReader(open(os.path.join(OUT, "all_v3d_runs.csv")))
        if r["valid"] == "1" and abs(f(r["vp"], 0) - 1.5) < 1e-9]
lines = []
for h in H:
    v0 = 5.5
    d0 = -1.0
    bins = {}
    for r in rows:
        vi = int(round((f(r["v_target"]) - v0) / h))
        di = int(round((f(r["delta_t_target"]) - d0) / h))
        b = bins.setdefault((r["model"], vi, di), [0, 0])
        b[0] += 1
        b[1] += int(r["collision_pedestrian"] == "1")
    for tau in TAUS:
        for m in ("lead", "vad"):
            hi = set()
            unc = set()
            for (mm, vi, di), (n, k) in bins.items():
                if mm != m:
                    continue
                lo, up = wilson(k, n)
                c = cls(lo, up, tau)
                if c == "high":
                    hi.add((vi, di))
                elif c == "uncertain":
                    unc.add((vi, di))
            for neigh in (4, 8):
                cc = comps(hi, neigh)
                sizes = [len(c) for c in cc]
                # known high centres
                known = []
                pairs = []
                if m == "lead":
                    known = [(6, -1), (6.5, -0.5), (7, -0.25), (7.5, -1),
                             (8, 0), (8, 0.5)]
                else:
                    known = [(6, 0.5), (6.5, 0.5), (6.5, 1), (7, 1),
                             (7.5, 1), (8, 1.5)]
                known_hi = []
                for v, dt in known:
                    vi = int(round((v - v0) / h))
                    di = int(round((dt - d0) / h))
                    if (vi, di) in hi:
                        known_hi.append((v, dt))
                # connected pairs among requested neighbours
                def cid(v, dt):
                    vi = int(round((v - v0) / h))
                    di = int(round((dt - d0) / h))
                    for ci, c in enumerate(cc):
                        if (vi, di) in c:
                            return ci
                    return None
                if m == "lead":
                    for a, b in (((6, -1), (7.5, -1)), ((7, -0.25), (7.5, -1))):
                        ca, cb = cid(*a), cid(*b)
                        pairs.append((a, b, ca is not None and ca == cb))
                else:
                    for a, b in (((6, 0.5), (7.5, 1)), ((7.5, 1), (8, 1.5))):
                        ca, cb = cid(*a), cid(*b)
                        pairs.append((a, b, ca is not None and ca == cb))
                lines.append(
                    "h=%.3f tau=%.1f %s neigh=%d high_bins=%d uncertain=%d "
                    "comps=%d sizes=%s connected=%s"
                    % (h, tau, m, neigh, len(hi), len(unc), len(cc), sizes,
                       ";".join("%s-%s:%s" % (a, b, c) for a, b, c in pairs)))
open(os.path.join(OUT, "connectivity_v3d.txt"), "w").write("\n".join(lines) + "\n")
print("\n".join([l for l in lines if l.startswith("h=0.250 tau=0.2")]))
print("wrote", len(lines), "lines")
