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
        return 0.0, 1.0
    p = k / float(n)
    dd = 1 + z * z / n
    c = (p + z * z / (2 * n)) / dd
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / dd
    return max(0.0, c - h), min(1.0, c + h)


def memberships(rows):
    e1 = [r for r in rows if r.get("variable") == "dt"]
    e2 = [r for r in rows if r.get("variable") == "vp"]
    e3 = [r for r in rows if r.get("variable") == "vref"]
    for r in e1:
        dt = f(r.get("delta_t_target"))
        if dt == 0.0:
            rr = dict(r); rr["_x"] = 1.5; e2.append(rr)
        if dt == -1.0:
            rr = dict(r); rr["_x"] = 7.5; e3.append(rr)
    for key, rs in (("dt", e1), ("vp", e2), ("vref", e3)):
        for r in rs:
            if key == "dt":
                r["_x"] = f(r.get("delta_t_target"))
            elif key == "vp":
                r.setdefault("_x", f(r.get("vp")))
            else:
                r.setdefault("_x", f(r.get("v_target")))
    return {"dt": e1, "vp": e2, "vref": e3}


rows = list(csv.DictReader(open(sys.argv[1])))
mem = memberships(rows)
print("axis  observed LEAD / VAD / Jaccard")
for key in ("dt", "vp", "vref"):
    obs = {}
    hi = {}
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
                if lo >= tau:
                    hs.add(x)
            hi[m][tau] = hs

    def jac(a, b):
        if not a and not b:
            return float("nan")
        return len(a & b) / float(len(a | b))

    print("%-4s observed LEAD=%s VAD=%s J=%.3f" % (
        key, sorted(obs["lead"]), sorted(obs["vad"]),
        jac(obs["lead"], obs["vad"])))
    for tau in (0.2, 0.5, 0.8):
        print("     tau=%.1f high LEAD=%s VAD=%s J=%.3f" % (
            tau, sorted(hi["lead"][tau]), sorted(hi["vad"][tau]),
            jac(hi["lead"][tau], hi["vad"][tau])))
