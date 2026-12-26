#!/usr/bin/env python3
"""After a formal pass, generate same-seed retry rows and, for exhausted failures, backup-seed pairs.

Rules (from V9 guide):
- Technical invalid side: record reason, retry same seed once (attempt=1, phase=retry).
- If still invalid after the same-seed retry, use a preallocated backup seed for BOTH sides of that config.
- A valid single side stays in attempts as unpaired; main table only uses complete pairs.
"""
import argparse, csv, os, sys
from collections import defaultdict
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import gen_v9 as G

def inum(x, d=0):
    try:
        if x is None or x == "": return d
        return int(float(x))
    except Exception:
        return d

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--attempts", required=True)
    ap.add_argument("--retry-out", required=True)
    ap.add_argument("--backup-out", required=True)
    args = ap.parse_args()
    rows = list(csv.DictReader(open(args.attempts)))
    formal = [r for r in rows if r.get("phase") in ("main", "retry", "backup")]
    by_key = defaultdict(list)
    for r in formal:
        by_key[(r["case_id"], inum(r["seed"]), r["traffic_condition"])].append(r)
    cases = {c[0]: c for c in G.CASES}
    retry_rows = []
    # 1) same-seed retry once for any invalid main/backup attempt without attempt=1 yet
    for r in formal:
        if int(float(r.get("attempt") or 0)) != 0:
            continue
        if r.get("count_valid") == "1":
            continue
        key = (r["case_id"], inum(r["seed"]), r["traffic_condition"])
        has_retry = any(int(float(x.get("attempt") or 0)) == 1 for x in by_key[key])
        if has_retry:
            continue
        # backup-phase invalid also gets same-seed retry; retry attempt 1 with same phase target? Use retry phase.
        case = cases[r["case_id"]]
        seed = inum(r["seed"])
        j = int(float(r.get("seed_index") or 0))
        seed_role = r.get("seed_role") or ("main" if seed <= 210019 else "backup")
        new = G.make_row(case, seed, j, seed_role, r["traffic_condition"],
                         int(float(r.get("pair_order") or 1)), "retry", 1,
                         "same-seed retry of invalid %s attempt 0; reason=%s" % (
                             r.get("run_id"), r.get("invalid_reason", "")[:80]))
        retry_rows.append(new)
    # 2) exhausted failures -> backup seed pair
    backup_rows = []
    backup_pool = list(G.BACKUP_SEEDS)
    used_backup_seeds = {inum(r["seed"]) for r in formal if r.get("seed_role") == "backup"}
    next_backup_idx = 0
    # determine which initial main seeds are exhausted (no valid on one side, and failed after retry)
    main_seeds = defaultdict(lambda: defaultdict(list))
    for r in formal:
        if r.get("seed_role", "main") == "main":
            main_seeds[r["case_id"]][inum(r["seed"])].append(r)
    # track which case/initial seed already has a backup allocated (store in reason/rows? infer by reason string)
    already_backed = set()
    for r in formal:
        if r.get("phase") == "backup":
            reason = r.get("reason", "")
            if "replaces_seed=" in reason:
                try:
                    old = int(reason.split("replaces_seed=")[1].split()[0].split(";")[0])
                    already_backed.add((r["case_id"], old))
                except Exception:
                    pass
    need_backup = []
    for cid in cases:
        for seed in sorted(main_seeds.get(cid, {})):
            if (cid, seed) in already_backed:
                continue
            for cond in ("ON", "OFF"):
                rs = [x for x in main_seeds[cid][seed] if x["traffic_condition"] == cond]
                if not rs:
                    continue
                valid = any(x.get("count_valid") == "1" for x in rs)
                if not valid:
                    has_retry = any(int(float(x.get("attempt") or 0)) == 1 for x in rs)
                    invalid_retry = any(int(float(x.get("attempt") or 0)) == 1 and x.get("count_valid") != "1" for x in rs)
                    if not has_retry:
                        # retry pending; don't allocate backup yet
                        continue
                    if invalid_retry:
                        need_backup.append((cid, seed))
                        break
    for cid, oldseed in need_backup:
        # find an unused backup seed
        while next_backup_idx < len(backup_pool) and backup_pool[next_backup_idx] in used_backup_seeds:
            next_backup_idx += 1
        if next_backup_idx >= len(backup_pool):
            print("ERROR: backup seed pool exhausted; unresolved", cid, oldseed)
            sys.exit(2)
        bseed = backup_pool[next_backup_idx]
        next_backup_idx += 1
        used_backup_seeds.add(bseed)
        case = cases[cid]
        # carry the original pair first-condition order
        origs = [r for r in formal if r["case_id"] == cid and inum(r["seed"]) == oldseed and r.get("phase") in ("main", "retry")]
        first_cond = min(origs, key=lambda x: int(float(x.get("pair_order") or 1)))["traffic_condition"] if origs else "ON"
        order = [first_cond, "OFF" if first_cond == "ON" else "ON"]
        for idx, cond in enumerate(order):
            backup_rows.append(G.make_row(
                case, bseed, 0, "backup", cond, idx + 1, "backup", 0,
                "backup for exhausted %s seed=%d; replaces_seed=%d" % (cid, oldseed, oldseed)))
    G.write_csv(args.retry_out, retry_rows)
    G.write_csv(args.backup_out, backup_rows)
    print("retry rows:", len(retry_rows), "backup rows:", len(backup_rows))
    for r in retry_rows:
        print(" RETRY", r["run_id"], r["seed"], r["traffic_condition"])
    for r in backup_rows:
        print(" BACKUP", r["run_id"], r["seed"], r["traffic_condition"], r["reason"])

if __name__ == "__main__":
    main()
