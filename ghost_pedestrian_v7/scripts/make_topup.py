#!/usr/bin/env python3
"""Create manifest rows for (a) replacing invalid/missing logical repeats (to reach n=20),
or (b) follow-up repeats 20->40 for specified key tasks. Uses fresh seeds and out dirs.
Usage:
  make_topup.py --ledger results/run_ledger_current.csv --mode retry --out configs/v7_topup.csv --seed-start 165000
  make_topup.py --ledger results/run_ledger_current.csv --mode followup --tasks C_BR_LEAD_01,C_BR_VAD_01 --out configs/v7_followup.csv --seed-start 170000
"""
import argparse, csv, collections, os, sys, xml.etree.ElementTree as ET
HERE = os.path.dirname(os.path.abspath(__file__))
REPO = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
V7 = REPO + "/ghost_pedestrian_v7"
sys.path.insert(0, HERE)
sys.path.insert(0, REPO + "/ghost_pedestrian_v6night/scripts")
import v6night_lib as L
ROOT = "/home/lab2439/Work/XXL/v7_runs"

def read_csv(p):
    with open(p, newline="") as fh: return list(csv.DictReader(fh))

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ledger", required=True)
    ap.add_argument("--mode", choices=["retry", "followup"], required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--tasks", default="")
    ap.add_argument("--seed-start", type=int, required=True)
    ap.add_argument("--target-valid", type=int, default=20)
    args = ap.parse_args()
    manifest = read_csv(V7 + "/configs/v7_all.csv")
    fields = list(manifest[0].keys())
    by_task = collections.OrderedDict()
    for r in manifest: by_task.setdefault(r["task"], []).append(r)
    ledger = read_csv(args.ledger)
    valid = collections.Counter(); attempts = collections.Counter()
    for r in ledger:
        attempts[r["task"]] += 1
        if r.get("count_valid") == "1": valid[r["task"]] += 1
    rows = []; seed = args.seed_start; prefix = "top" if args.mode == "retry" else "fu"
    if args.mode == "retry":
        for task, mrows in by_task.items():
            tgt = args.target_valid
            # existing attempts may include extra invalid rows; add up to tgt-valid, also ensure logical repeat unique-ish
            need = max(0, tgt - valid[task])
            for j in range(need):
                base = dict(mrows[j % len(mrows)])
                k = valid[task] + j
                rid = "v7_%s_%s_r%02d_s%d" % (task, prefix, k, seed)
                out = os.path.join(ROOT, "runs", base["model"], rid)
                os.makedirs(out, exist_ok=True)
                rp = os.path.join(ROOT, "routes", base["model"], rid + ".xml"); os.makedirs(os.path.dirname(rp), exist_ok=True)
                vp = float(base["vp"]); dt = float(base["delta_t_target"]); v = float(base["v_target"]); tp = float(base["tp"])
                open(rp, "w").write(L.build_xml("GP7_%s_%s" % (base["model"], rid), out, vp, dt, v, tp, seed, 3.0))
                row = dict(base)
                row.update({"run_id": rid, "seed": str(seed), "logical_repeat": str(k), "repeat": str(k),
                            "route_xml": rp, "out_dir": out, "attempt": str(int(base.get("attempt", 0) or 0) + 1)})
                rows.append(row); seed += 1
    else:
        tasks = [x.strip() for x in args.tasks.split(",") if x.strip()]
        for task in tasks:
            if task not in by_task:
                raise SystemExit("unknown task %s" % task)
            base = dict(by_task[task][0])
            have = valid[task]
            need = max(0, args.target_valid - have)
            for j in range(need):
                k = have + j
                rid = "v7_%s_%s_r%02d_s%d" % (task, prefix, k, seed)
                out = os.path.join(ROOT, "runs", base["model"], rid); os.makedirs(out, exist_ok=True)
                rp = os.path.join(ROOT, "routes", base["model"], rid + ".xml"); os.makedirs(os.path.dirname(rp), exist_ok=True)
                vp = float(base["vp"]); dt = float(base["delta_t_target"]); v = float(base["v_target"]); tp = float(base["tp"])
                open(rp, "w").write(L.build_xml("GP7_%s_%s" % (base["model"], rid), out, vp, dt, v, tp, seed, 3.0))
                row = dict(base)
                row.update({"run_id": rid, "seed": str(seed), "logical_repeat": str(k), "repeat": str(k),
                            "route_xml": rp, "out_dir": out, "attempt": "1"})
                rows.append(row); seed += 1
    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    with open(args.out, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=fields); w.writeheader(); w.writerows(rows)
    # balanced shards
    est = {"vad": 190.0, "lead": 45.0}
    shards = [[], [], []]; loads = [0.0, 0.0, 0.0]
    # group rows by task
    grp = collections.OrderedDict()
    for r in rows: grp.setdefault(r["task"], []).append(r)
    for t, rs in sorted(grp.items(), key=lambda kv: (-est[kv[1][0]["model"]], kv[0])):
        k = min(range(3), key=lambda i: loads[i]); shards[k].extend(rs); loads[k] += len(rs) * est[rs[0]["model"]]
    for k, sh in enumerate(shards):
        if sh:
            p = args.out.replace(".csv", "_shard%d.csv" % k)
            with open(p, "w", newline="") as fh:
                w = csv.DictWriter(fh, fieldnames=fields); w.writeheader(); w.writerows(sh)
    print("mode", args.mode, "rows", len(rows), "seeds", args.seed_start, seed - 1,
          "shards", [len(s) for s in shards])
    for r in rows[:3]: print(" ", r["task"], r["run_id"], r["seed"])

if __name__ == "__main__":
    main()
