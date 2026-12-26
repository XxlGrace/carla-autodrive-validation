#!/usr/bin/env python3
"""Scan historical V1-V8 route XMLs and CSV manifests for used seeds; verify V9 seed pool is fresh."""
import csv, glob, os, re, sys
WORK = "/home/lab2439/Work/XXL"
V9ROOT = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/ghost_pedestrian_v9_bg_ablation"
used = {}
for root, dirs, files in os.walk(WORK):
    rel = os.path.relpath(root, WORK)
    parts = rel.split(os.sep)
    if parts[0] in ("v9_runs", "v9_eval", "code", "CARLA_0.9.16", "envs", "repo"):
        dirs[:] = []
        continue
    if len(parts) > 4:
        dirs[:] = []
        continue
    for f in files:
        p = os.path.join(root, f)
        try:
            if f.endswith(".xml"):
                txt = open(p, errors="ignore").read()
                for m in re.finditer(r'seed="(-?\d+)"', txt):
                    used.setdefault(int(m.group(1)), p)
            elif f.endswith(".csv") and any(x in root for x in ("runs", "configs", "results")):
                rows = list(csv.DictReader(open(p, errors="ignore")))
                for r in rows:
                    for k in ("seed", "seed_base"):
                        if k in r and str(r[k]).strip().lstrip("-").isdigit():
                            used.setdefault(int(str(r[k]).strip()), p)
        except Exception:
            pass
pool = list(csv.DictReader(open(os.path.join(V9ROOT, "configs", "v9_seed_pool.csv"))))
collisions = [r for r in pool if int(r["seed"]) in used]
print("historical used seed count:", len(used))
print("V9 pool rows:", len(pool), "seed min/max:", min(int(r['seed']) for r in pool), max(int(r['seed']) for r in pool))
print("V9 seed collisions with historical:", len(collisions))
if collisions:
    for c in collisions:
        print("COLLISION", c, used[int(c["seed"])])
    sys.exit(1)
# also verify generated V9 route XML values and seed counts
xmls = glob.glob(WORK + "/v9_runs/routes/*/*.xml")
print("generated V9 route XML count:", len(xmls))
vals = set()
for p in xmls:
    txt = open(p).read()
    m = re.search(r'<ghost_params\s+([^>]+)>', txt)
    if not m:
        print("MISSING_PARAMS", p); sys.exit(1)
    attrs = dict(re.findall(r'(\w+)="([^"]*)"', m.group(1)))
    vals.add((attrs.get("vref"), attrs.get("walker_speed"), attrs.get("delta_t"), attrs.get("seed")))
print("distinct route (v, vp, dt, seed):", len(vals))
print("fresh seed pool verified")
