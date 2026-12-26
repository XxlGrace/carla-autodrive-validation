#!/usr/bin/env python3
"""Generate frozen V9 A/B background-vehicle manifests, route XMLs and seed pool.

Only A and B are generated (100 pairs = 200 formal runs). Phase-2 C-E is not generated.
Main seeds 210000-210019, backup seeds 210020-210029, trial seeds 210100-210101.
All route parameters use the frozen V1.2 scheme-D protocol and 5-decimal strings.
"""
import csv, os, sys, json

HERE = os.path.dirname(os.path.abspath(__file__))
V9 = os.path.dirname(HERE)
REPO = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
WORK = "/home/lab2439/Work/XXL/v9_runs"
sys.path.insert(0, HERE)
sys.path.insert(0, REPO + "/ghost_pedestrian_v6night/scripts")
import v6night_lib as L  # noqa

CASES = [
    # case_id, model, v_e, v_p, delta_t, reference_task, reference_k, reference_n
    ("A1", "VAD",  "7.50000", "1.50000", "-0.750", "B1_VAD_01",  0, 20),
    ("A2", "VAD",  "7.50000", "1.50000", "-0.250", "B1_VAD_02", 20, 20),
    ("A3", "VAD",  "7.50000", "1.50000", "+1.750", "B1_VAD_03",  0, 20),
    ("B1", "LEAD", "7.53125", "1.50000", "-1.000", "B2_LEAD_01", 20, 20),
    ("B2", "LEAD", "7.56250", "1.50000", "-1.000", "B2_LEAD_02",  0, 20),
]
MAIN_SEEDS = list(range(210000, 210020))
BACKUP_SEEDS = list(range(210020, 210030))
TRIAL_SEEDS = {"B1": 210100, "A2": 210101}
T_APPROACH = "3.00000"

FIELDS = [
    "version", "case_id", "reference_task", "reference_k", "reference_n",
    "model", "v_target", "vp", "delta_t_target", "tp", "t_approach",
    "seed", "seed_index", "seed_role", "traffic_condition", "background_mode",
    "pair_id", "pair_order", "phase", "attempt", "run_id", "route_xml",
    "out_dir", "capture_dir", "config_key", "timeout", "reason",
]


def make_row(case, seed, seed_index, seed_role, condition, pair_order, phase, attempt,
             reason, capture=False):
    case_id, model, v, vp, dt, ref_task, ref_k, ref_n = case
    model_l = model.lower()
    onoff = "ON" if condition == "ON" else "OFF"
    mode = "default" if condition == "ON" else "off"
    seed_str = str(int(seed))
    tp = "%.5f" % L.TP[L.vp_key(float(vp))]
    out = os.path.join(WORK, "runs", model_l, "")
    rid = "v9_%s_%s_%s_s%s_a%d_%s" % (case_id, model_l, onoff.lower(), seed_str, attempt, phase)
    out = os.path.join(WORK, "runs", model_l, rid)
    rp = os.path.join(WORK, "routes", model_l, rid + ".xml")
    os.makedirs(out, exist_ok=True)
    os.makedirs(os.path.dirname(rp), exist_ok=True)
    xml = L.build_xml("GP9_%s_%s" % (model_l, rid), out, float(vp), float(dt),
                      float(v), float(tp), int(seed), float(T_APPROACH))
    with open(rp, "w") as fh:
        fh.write(xml)
    pair_id = "v9_%s_s%s_%s" % (case_id, seed_str, phase)
    key = "v1.2_scheme_d_b130736|%s|v=%s|dt=%s|vp=%s|T=%s|bg=%s" % (
        model_l, v, dt, vp, T_APPROACH, mode)
    return {
        "version": "V9", "case_id": case_id, "reference_task": ref_task,
        "reference_k": ref_k, "reference_n": ref_n, "model": model_l,
        "v_target": v, "vp": vp, "delta_t_target": dt, "tp": tp,
        "t_approach": T_APPROACH, "seed": seed_str, "seed_index": seed_index,
        "seed_role": seed_role, "traffic_condition": onoff,
        "background_mode": mode, "pair_id": pair_id, "pair_order": pair_order,
        "phase": phase, "attempt": attempt, "run_id": rid, "route_xml": rp,
        "out_dir": out, "capture_dir": (os.path.join(out, "audit_capture") if capture else ""),
        "config_key": key, "timeout": 480, "reason": reason,
    }


def write_csv(path, rows, fields=FIELDS):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)


def main():
    os.makedirs(V9 + "/configs", exist_ok=True)
    os.makedirs(WORK + "/state", exist_ok=True)
    # cases table
    cf = ["case_id", "model", "v_target", "vp", "delta_t_target", "reference_task",
          "reference_k", "reference_n"]
    write_csv(V9 + "/configs/v9_cases.csv",
              [dict(zip(cf, [c[0], c[1].lower(), c[2], c[3], c[4], c[5], c[6], c[7]]))
               for c in CASES], cf)
    # seed pool
    pool = []
    for i, s in enumerate(MAIN_SEEDS):
        pool.append({"seed": s, "role": "main", "seed_index": i})
    for i, s in enumerate(BACKUP_SEEDS):
        pool.append({"seed": s, "role": "backup", "seed_index": i})
    for c, s in sorted(TRIAL_SEEDS.items()):
        pool.append({"seed": s, "role": "trial_%s" % c, "seed_index": 0})
    write_csv(V9 + "/configs/v9_seed_pool.csv", pool,
              ["seed", "role", "seed_index"])
    # trials: B1 first (ON->OFF), A2 second (OFF->ON)
    trial_rows = []
    for case_id, order in (("B1", ["ON", "OFF"]), ("A2", ["OFF", "ON"])):
        case = [c for c in CASES if c[0] == case_id][0]
        seed = TRIAL_SEEDS[case_id]
        for idx, cond in enumerate(order):
            trial_rows.append(make_row(case, seed, 0, "trial_%s" % case_id, cond,
                                       idx + 1, "trial", 0,
                                       "V9 trial %s for background switch and capture" % case_id,
                                       capture=True))
    write_csv(V9 + "/configs/v9_trials.csv", trial_rows)

    # main pairs: per case 20 seeds, alternate first condition by seed index
    pairs = []
    for case in CASES:
        case_id = case[0]
        for j, seed in enumerate(MAIN_SEEDS):
            first = "ON" if (j % 2 == 0) else "OFF"
            second = "OFF" if first == "ON" else "ON"
            pair_rows = []
            for ord_i, cond in enumerate((first, second)):
                pair_rows.append(make_row(
                    case, seed, j, "main", cond, ord_i + 1, "main", 0,
                    "main paired seed j=%d first=%s" % (j, first)))
            pairs.append({"case": case_id, "model": case[1].lower(), "seed": seed,
                          "j": j, "rows": pair_rows})
    # assign VAD pairs 20/20/20, LEAD pairs 14/13/13 greedily by rows
    shards = [[], [], []]
    vad_pairs = [p for p in pairs if p["model"] == "vad"]
    lead_pairs = [p for p in pairs if p["model"] == "lead"]
    for i, p in enumerate(vad_pairs):
        shards[i % 3].append(p)
    for p in lead_pairs:
        k = min(range(3), key=lambda x: len(shards[x]))
        shards[k].append(p)
    # order within each shard: interleave lead and vad pairs, deterministic
    shard_rows = []
    for k in range(3):
        sp = shards[k]
        lp = [p for p in sp if p["model"] == "lead"]
        vp = [p for p in sp if p["model"] == "vad"]
        ordered = []
        for i in range(max(len(lp), len(vp))):
            if i < len(lp):
                ordered.append(lp[i])
            if i < len(vp):
                ordered.append(vp[i])
        rows = []
        for p in ordered:
            rows.extend(p["rows"])
        shard_rows.append(rows)
        write_csv(V9 + "/configs/v9_main_shard%d.csv" % k, rows)
    # canonical all order sorted case order then seed j then pair order
    allrows = []
    for case in CASES:
        for p in pairs:
            if p["case"] == case[0]:
                allrows.extend(p["rows"])
    write_csv(V9 + "/configs/v9_main_all.csv", allrows)
    print("cases", len(CASES), "pairs", len(pairs), "main rows", len(allrows),
          "trials", len(trial_rows))
    for k, rows in enumerate(shard_rows):
        print("shard", k, "rows", len(rows), "pairs", len(rows)//2,
              "vad_pairs", sum(1 for r in rows if r["model"]=="vad")//2,
              "lead_pairs", sum(1 for r in rows if r["model"]=="lead")//2)
    assert len(allrows) == 200 and len(trial_rows) == 4
    assert len({r["run_id"] for r in allrows + trial_rows}) == 204
    assert len({r["pair_id"] for r in allrows}) == 100
    # pair order checks: each config 10 ON-first and 10 OFF-first
    for case in CASES:
        prs = [p for p in pairs if p["case"] == case[0]]
        firsts = [p["rows"][0]["traffic_condition"] for p in prs]
        assert firsts.count("ON") == 10 and firsts.count("OFF") == 10, (case[0], firsts)
    print("verified 100 pairs, 200 main runs, 4 trial runs, 10 ON-first/10 OFF-first per case")


if __name__ == "__main__":
    main()
