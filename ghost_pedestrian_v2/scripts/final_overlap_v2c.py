import csv
import math
import sys


def f(x, d=None):
    try:
        return float(x)
    except Exception:
        return d


def wilson(k, n, z=1.96):
    if n <= 0:
        return (float("nan"), float("nan"))
    p = k / float(n)
    dd = 1 + z * z / n
    c = (p + z * z / (2 * n)) / dd
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / dd
    return max(0.0, c - h), min(1.0, c + h)


def memberships(rows):
    e1, e2, e3 = [], [], []
    for r in rows:
        v = f(r.get("v_target")); dt = f(r.get("delta_t_target"))
        vp = f(r.get("vp"))
        if v is None or dt is None or vp is None:
            continue
        if abs(v - 7.5) < 1e-6 and abs(vp - 1.5) < 1e-6:
            rr = dict(r); rr["_x"] = dt; e1.append(rr)
        if abs(v - 7.5) < 1e-6 and abs(dt) < 1e-6:
            rr = dict(r); rr["_x"] = vp; e2.append(rr)
        if abs(dt + 1.0) < 1e-6 and abs(vp - 1.5) < 1e-6:
            rr = dict(r); rr["_x"] = v; e3.append(rr)
    return {"dt": e1, "vp": e2, "vref": e3}


def jac(a, b):
    if not a and not b:
        return float("nan")
    return len(a & b) / float(len(a | b))


rows = list(csv.DictReader(open(sys.argv[1])))
mem = memberships(rows)
for key in ("dt", "vp", "vref"):
    obs, hi = {}, {}
    for m in ("lead", "vad"):
        rs = [r for r in mem[key] if r["model"] == m and r["valid"] == "1"]
        g = {}
        for r in rs:
            g.setdefault(round(r["_x"], 3), []).append(r)
        obs[m] = {x for x, rr in g.items()
                  if sum(1 for r in rr if r["collision_pedestrian"] == "1")}
        hi[m] = {}
        for tau in (0.2, 0.5, 0.8):
            hs = set()
            for x, rr in g.items():
                k = sum(1 for r in rr if r["collision_pedestrian"] == "1")
                lo, _ = wilson(k, len(rr))
                if not math.isnan(lo) and lo >= tau:
                    hs.add(x)
            hi[m][tau] = hs
    print("%-4s observed LEAD=%s VAD=%s J=%s" % (
        key, sorted(obs["lead"]), sorted(obs["vad"]),
        ("%.3f" % jac(obs["lead"], obs["vad"]))
        if not (not obs["lead"] and not obs["vad"]) else "undefined"))
    for tau in (0.2, 0.5, 0.8):
        j = jac(hi["lead"][tau], hi["vad"][tau])
        print("     tau=%.1f high LEAD=%s VAD=%s J=%s" % (
            tau, sorted(hi["lead"][tau]), sorted(hi["vad"][tau]),
            "undefined" if math.isnan(j) else "%.3f" % j))
