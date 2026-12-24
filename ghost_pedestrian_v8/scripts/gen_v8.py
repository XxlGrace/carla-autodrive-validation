#!/usr/bin/env python3
"""Generate V8 main manifests: B1/C1 lines + D1/D2 blocks, both models, 20 repeats/coord-model.
New seeds 180000-185519 (stage1 B1/C1 180000-181039; stage2 D1/D2 181040-185519).
Interleaved model blocks and balanced 3-way shards. Prepares D manifests but launches only stage1 first.
"""
import csv, os, sys, collections, json
HERE = os.path.dirname(os.path.abspath(__file__))
REPO = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
V8 = REPO + "/ghost_pedestrian_v8"
sys.path.insert(0, HERE)
sys.path.insert(0, REPO + "/ghost_pedestrian_v6night/scripts")
import v6night_lib as L
ROOT = "/home/lab2439/Work/XXL/v8_runs"
REPEATS = 20
V13 = [round(6.0 + 0.125*i, 5) for i in range(13)]
V7 = [round(6.0 + 0.25*i, 5) for i in range(7)]
B1 = [(v, 1.50000, -1.00000) for v in V13]
C1 = [(v, 2.00000, 0.50000) for v in V13]
D1_all = [(v, vp, dt) for v in V7 for vp in (1.50000, 1.75000, 2.00000) for dt in (-1.00000, -0.75000, -0.50000)]
D2_all = [(v, vp, dt) for v in V7 for vp in (1.75000, 2.00000, 2.25000) for dt in (0.25000, 0.50000, 0.75000)]
assert len(D1_all) == 63 and len(D2_all) == 63 and len(V13) == 13
shared1 = set(D1_all) & set(B1); shared2 = set(D2_all) & set(C1)
new1 = [c for c in D1_all if c not in set(B1)]
new2 = [c for c in D2_all if c not in set(C1)]
assert len(shared1) == 7 and len(shared2) == 7 and len(new1) == 56 and len(new2) == 56
assert len(set(B1) | set(C1) | set(new1) | set(new2)) == 138

def code(v, vp, dt):
    return "v%.3f_vp%.3f_dt%+.3f" % (v, vp, dt)

coords = []  # dicts: coord, primary_group, groups, role
for c in B1:
    coords.append({"coord": c, "primary_group": "B1", "groups": "B1;D1" if c in shared1 else "B1",
                   "role": "B1 main line (LEAD candidate, vp=1.50, dt=-1.00); endpoints A/B; block D1 coarse line"})
for c in C1:
    coords.append({"coord": c, "primary_group": "C1", "groups": "C1;D2" if c in shared2 else "C1",
                   "role": "C1 main line (VAD candidate, vp=2.00, dt=+0.50); block D2 coarse line"})
for c in sorted(new1):
    coords.append({"coord": c, "primary_group": "D1", "groups": "D1",
                   "role": "D1 early-arrival block new coordinate (vp 1.50/1.75/2.00, dt -1.00/-0.75/-0.50)"})
for c in sorted(new2):
    coords.append({"coord": c, "primary_group": "D2", "groups": "D2",
                   "role": "D2 late-arrival block new coordinate (vp 1.75/2.00/2.25, dt +0.25/+0.50/+0.75)"})
assert len(coords) == 138 and len({x["coord"] for x in coords}) == 138

meta_fields = ["v_target","vp","delta_t_target","coord_code","group","groups","role","in_B1","in_C1","in_D1","in_D2","is_D1_new","is_D2_new","endpoints_line"]
meta_rows = []
for x in coords:
    v, vp, dt = x["coord"]
    meta_rows.append({"v_target":"%.5f"%v,"vp":"%.5f"%vp,"delta_t_target":"%+.5f"%dt,"coord_code":code(*x["coord"]),
                      "group":x["primary_group"],"groups":x["groups"],"role":x["role"],
                      "in_B1":int(x["coord"] in set(B1)),"in_C1":int(x["coord"] in set(C1)),
                      "in_D1":int(x["coord"] in set(D1_all)),"in_D2":int(x["coord"] in set(D2_all)),
                      "is_D1_new":int(x["coord"] in set(new1)),"is_D2_new":int(x["coord"] in set(new2)),
                      "endpoints_line":("6.000,1.500,-1.000 -> 7.500,1.500,-1.000" if x["coord"] in set(B1) or x["coord"] in set(D1_all) else "6.000,2.000,+0.500 -> 7.500,2.000,+0.500")})
os.makedirs(V8 + "/configs", exist_ok=True)
with open(V8 + "/configs/v8_points.csv", "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=meta_fields); w.writeheader(); w.writerows(meta_rows)

def make_block(x, model, seed_start):
    v, vp, dt = x["coord"]
    rows = []
    for k in range(REPEATS):
        seed = seed_start + k
        task = "%s_%s_%s" % (x["primary_group"], model, code(v, vp, dt))
        rid = "v8_%s_%s_%s_r%02d_s%d" % (x["primary_group"], model, code(v, vp, dt), k, seed)
        out = os.path.join(ROOT, "runs", model, rid)
        rp = os.path.join(ROOT, "routes", model, rid + ".xml")
        os.makedirs(out, exist_ok=True); os.makedirs(os.path.dirname(rp), exist_ok=True)
        tp = L.TP[L.vp_key(vp)]
        open(rp, "w").write(L.build_xml("GP8_%s_%s" % (model, rid), out, vp, dt, v, tp, seed, 3.0))
        keycfg = "v1.2_scheme_d_b130736|%s|v=%.5f|dt=%+.5f|vp=%.5f|T=3.00000" % (model, v, dt, vp)
        rows.append({"task": task, "group": x["primary_group"], "groups": x["groups"], "model": model,
                     "v_target": "%.5f" % v, "vp": "%.5f" % vp, "delta_t_target": "%+.5f" % dt,
                     "logical_repeat": k, "repeat": k, "attempt": 0, "kind": "v8", "batch": "v8_main",
                     "phase": "main", "retry_of": "", "route_xml": rp, "out_dir": out, "run_id": rid, "seed": seed,
                     "carla_version": "0.9.16", "variable": "vref", "target_value": "%.5f" % v,
                     "tp": "%.5f" % tp, "t_approach": "3.00000", "config_key": keycfg,
                     "reason": x["role"], "endpoints": "line endpoints 6.000/7.500"})
    return rows

fields = ["task","group","groups","model","v_target","vp","delta_t_target","logical_repeat","repeat","attempt",
          "kind","batch","phase","retry_of","run_id","seed","tp","route_xml","out_dir","carla_version","variable",
          "target_value","t_approach","config_key","reason","endpoints"]

def assign_shards(stage_coords, models=("vad", "lead"), start_seed=180000):
    # precompute block estimates
    est = {"vad": 20*175.0, "lead": 20*35.0}
    # model blocks: list (coord_entry, model)
    blocks = []
    for model in models:
        for x in stage_coords:
            blocks.append((x, model))
    # assign VAD blocks round-robin first to balance dominant runtime, then LEAD greedily
    shards = [[], [], []]; loads = [0.0, 0.0, 0.0]
    order = {"vad": [], "lead": []}
    for x, model in blocks: order[model].append((x, model))
    for model in ("vad", "lead"):
        for i, (x, model) in enumerate(order[model]):
            if model == "vad":
                k = i % 3
            else:
                k = min(range(3), key=lambda j: loads[j])
            shards[k].append((x, model)); loads[k] += est[model]
    # assign seeds in deterministic sorted coord order per stage (independent of shard)
    seedmap = {}
    seed = start_seed
    for x in sorted(stage_coords, key=lambda z: (z["primary_group"], z["coord"])):
        for model in ("lead", "vad"):
            seedmap[(x["coord"], model)] = seed; seed += REPEATS
    # interleave models inside each shard: alternate vad/lead blocks sorted by group/v
    out_shards = []
    for k, sh in enumerate(shards):
        vlist = sorted([b for b in sh if b[1] == "vad"], key=lambda b: (b[0]["primary_group"], b[0]["coord"]))
        llist = sorted([b for b in sh if b[1] == "lead"], key=lambda b: (b[0]["primary_group"], b[0]["coord"]))
        seq = []
        for i in range(max(len(vlist), len(llist))):
            if i < len(llist): seq.append(llist[i])
            if i < len(vlist): seq.append(vlist[i])
        rows = []
        for x, model in seq:
            rows.extend(make_block(x, model, seedmap[(x["coord"], model)]))
        out_shards.append({"rows": rows, "load": loads[k], "n_vad": len(vlist), "n_lead": len(llist),
                           "vad_rows": len(vlist)*20, "lead_rows": len(llist)*20})
    return out_shards, seed

stage1 = [x for x in coords if x["primary_group"] in ("B1", "C1")]
stage2 = [x for x in coords if x["primary_group"] in ("D1", "D2")]
assert len(stage1) == 26 and len(stage2) == 112
sh1, next_seed = assign_shards(stage1, start_seed=180000)
sh2, last_seed = assign_shards(stage2, start_seed=next_seed)
for stage, shards, prefix in (("stage1", sh1, "v8_stage1"), ("stage2", sh2, "v8_stage2")):
    allrows = []
    for k, sh in enumerate(shards):
        with open(V8 + "/configs/%s_shard%d.csv" % (prefix, k), "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=fields); w.writeheader(); w.writerows(sh["rows"])
        allrows.extend(sh["rows"])
        print(stage, "shard", k, "rows", len(sh["rows"]), "vad_rows", sh["vad_rows"], "lead_rows", sh["lead_rows"],
              "est_h", round(sh["load"]/3600.0, 2), "seeds_minmax", min(r["seed"] for r in sh["rows"]), max(r["seed"] for r in sh["rows"]))
    with open(V8 + "/configs/%s_all.csv" % prefix, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=fields); w.writeheader(); w.writerows(allrows)
    print(stage, "total rows", len(allrows), "tasks", len({r["task"] for r in allrows}))
with open(V8 + "/configs/v8_all.csv", "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=fields); w.writeheader(); w.writerows(sh1[0]["rows"] + sh1[1]["rows"] + sh1[2]["rows"] + sh2[0]["rows"] + sh2[1]["rows"] + sh2[2]["rows"])
print("total main rows", sum(len(s["rows"]) for s in sh1 + sh2), "seeds 180000..%d" % last_seed)
assert last_seed - 1 == 185519
# check unique seeds and run ids
allrows = list(csv.DictReader(open(V8 + "/configs/v8_all.csv")))
assert len(allrows) == 5520 and len({r["seed"] for r in allrows}) == 5520 and len({r["run_id"] for r in allrows}) == 5520
assert len({(r["model"], r["v_target"], r["vp"], r["delta_t_target"]) for r in allrows}) == 276
print("verified 5520 rows, 276 model-coordinate combos, 20 repeats each, unique seeds/run_ids")
