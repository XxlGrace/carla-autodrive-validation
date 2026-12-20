#!/usr/bin/env python3
"""V6 overnight queue (standard library only).

Usage:
    python3 V6_queue.py progress.csv > next.tmp && mv next.tmp next.csv

progress.csv has header exactly: task,k,n.  Counts are NEW valid runs only.
next.csv is written to stdout with header; diagnostics go to stderr.

Rules follow V6_整夜补充实验.md:
  * Wilson two-sided 95% (z=1.96), alpha=0.20: H if lower>=0.20,
    L if upper<0.20, otherwise U.
  * C1/C2: first batch 20 per point; no decisions/topups/other groups until
    every first-batch point reaches 20 valid.  U at 20 -> one +20 topup;
    U at 40 is retained and treated as U by triggers.
  * gap = C1_01 H, C1_04 H and (C1_02 L or C1_03 L).
    D0 if gap. D1 if gap and C1_05..08 all H.
    D3 if gap; priority after D2 unless D1 pending/supported:
       D1 unsupported (not all 11 H settled) -> ahead of C3;
       D1 all 11 H -> after E.
    D4 if D1 all 11 nodes H (coarse C1 nodes + D1 5 new nodes).
  * D2, D2R if C2_01 (I) H.  X1 if C2_01 H, C2_05 H and one of C2_02..04 L.
  * C3L/C3V/A2/E always.  X2 if any pre-set C3V adjacent pair has settled
    rate difference >= 0.40 (C3V_01-02, C3V_02-03, C3V_05-06).
  * Any group with topup_valid>0: once topup starts, finish the full batch;
    U at the end is retained (no further topup).
"""
import csv
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
TASKS = os.path.join(HERE, "V6_tasks.csv")
ALPHA = 0.20
Z = 1.96

FIELDS = ["task", "group", "model", "v", "vp", "dt", "kind",
          "initial_valid", "topup_valid", "old_k", "old_n", "route", "order",
          "new_done", "new_valid", "next_valid", "priority", "rule"]


def wilson(k, n, z=Z):
    if n <= 0:
        return float("nan"), float("nan")
    p = k / float(n)
    d = 1.0 + z * z / n
    c = (p + z * z / (2.0 * n)) / d
    h = z * math.sqrt(p * (1.0 - p) / n + z * z / (4.0 * n * n)) / d
    return max(0.0, c - h), min(1.0, c + h)


def label(k, n):
    if n <= 0:
        return "N"
    lo, hi = wilson(k, n)
    if lo >= ALPHA:
        return "H"
    if hi < ALPHA:
        return "L"
    return "U"


def load_tasks():
    rows = []
    with open(TASKS) as fh:
        for r in csv.DictReader(fh):
            r["initial_valid"] = int(r["initial_valid"])
            r["topup_valid"] = int(r["topup_valid"])
            r["order"] = int(r["order"])
            rows.append(r)
    rows.sort(key=lambda r: (r["order"], r["task"]))
    return rows, {r["task"]: r for r in rows}


def load_progress(path, tasks):
    stats = {}
    with open(path) as fh:
        rd = csv.reader(fh)
        try:
            hdr = next(rd)
        except StopIteration:
            raise SystemExit("progress.csv is empty (header task,k,n required)")
        if [h.strip() for h in hdr] != ["task", "k", "n"]:
            raise SystemExit("progress header must be exactly: task,k,n")
        for row in rd:
            if not row or not any(x.strip() for x in row):
                continue
            if len(row) != 3:
                raise SystemExit("bad progress row: %r" % (row,))
            tid, k, n = row[0].strip(), int(row[1]), int(row[2])
            if tid not in tasks:
                raise SystemExit("unknown task in progress: %s" % tid)
            if k < 0 or n < 0 or k > n:
                raise SystemExit("invalid k/n for %s: %s/%s" % (tid, k, n))
            if tid in stats:
                raise SystemExit("duplicate progress row: %s" % tid)
            stats[tid] = (k, n)
    return stats


def main():
    if len(sys.argv) != 2:
        raise SystemExit("usage: V6_queue.py progress.csv")
    rows, tasks = load_tasks()
    stats = load_progress(sys.argv[1], tasks)
    g1 = [r["task"] for r in rows if r["group"] in ("C1", "C2")]
    if len(g1) != 14:
        raise SystemExit("expected 14 C1/C2 tasks, got %d" % len(g1))
    # Optional fault-handling override written by the orchestrator only after a
    # logical repeat exhausted its 2 allowed technical retries.  Blocked tasks
    # keep their true counts but are treated as settled 'U' (never H/L) and
    # receive no more dispatches; independent always-on groups remain runnable.
    blocked = set()
    bpath = os.path.join(HERE, "blocked_tasks.txt")
    if os.path.exists(bpath):
        with open(bpath) as fh:
            blocked = {x.strip() for x in fh if x.strip()}

    def st(tid):
        return stats.get(tid, (0, 0))

    def is_settled(tid):
        """A point is settled when its planned batch (initial or started topup)
        is complete.  U at n=20 with topup_valid>0 is NOT settled yet."""
        r = tasks[tid]
        k, n = st(tid)
        init, top = r["initial_valid"], r["topup_valid"]
        if tid in blocked:
            return True
        if n < init:
            return False
        if top > 0:
            if n < init + top and (n > init or label(k, n) == "U"):
                return False
        return True

    def slabel(tid):
        if tid in blocked:
            return "U"
        if not is_settled(tid):
            return None
        k, n = st(tid)
        return label(k, n)

    def srate(tid):
        k, n = st(tid)
        return (k / float(n)) if n > 0 else None

    def target_row(tid, rule, priority):
        r = tasks[tid]
        k, n = st(tid)
        init, top = r["initial_valid"], r["topup_valid"]
        if tid in blocked:
            return None
        if n < init:
            target = init
        elif top > 0:
            if n == init:
                target = init + top if label(k, n) == "U" else init
            elif n < init + top:
                target = init + top
            else:
                target = init + top
        else:
            target = init
        nv = max(0, target - n)
        if nv == 0:
            return None
        return {"task": tid, "group": r["group"], "model": r["model"],
                "v": r["v"], "vp": r["vp"], "dt": r["dt"],
                "kind": r["kind"], "initial_valid": r["initial_valid"],
                "topup_valid": r["topup_valid"], "old_k": r["old_k"],
                "old_n": r["old_n"], "route": r["route"], "order": r["order"],
                "new_done": n, "new_valid": target, "next_valid": nv,
                "priority": priority, "rule": rule}

    next_rows = []
    any_first_pending = any(st(t)[1] < tasks[t]["initial_valid"] and t not in blocked
                            for t in g1)
    if any_first_pending:
        for tid in g1:
            r = tasks[tid]
            k, n = st(tid)
            if tid in blocked:
                continue
            if n < r["initial_valid"]:
                next_rows.append({
                    "task": tid, "group": r["group"], "model": r["model"],
                    "v": r["v"], "vp": r["vp"], "dt": r["dt"],
                    "kind": r["kind"],
                    "initial_valid": r["initial_valid"],
                    "topup_valid": r["topup_valid"],
                    "old_k": r["old_k"], "old_n": r["old_n"],
                    "route": r["route"], "order": r["order"],
                    "new_done": n, "new_valid": r["initial_valid"],
                    "next_valid": r["initial_valid"] - n,
                    "priority": 10, "rule": "first_batch"})
    else:
        # C1/C2 topups: U at 20 -> +20; if topup in progress finish it.
        for tid in g1:
            if tid in blocked:
                continue
            r = tasks[tid]
            k, n = st(tid)
            if n > r["initial_valid"] and n < r["initial_valid"] + r["topup_valid"]:
                row = target_row(tid, "first_batch_U_topup|continue", 5)
                if row:
                    next_rows.append(row)
            elif n == r["initial_valid"] and r["topup_valid"] > 0 and label(k, n) == "U":
                row = target_row(tid, "first_batch_U_topup", 5)
                if row:
                    next_rows.append(row)

        # condition helpers (all require settled labels)
        c1a, c1b, c1c, c1d = "C1_01", "C1_02", "C1_03", "C1_04"
        c1dt = ["C1_05", "C1_06", "C1_07", "C1_08"]
        la, lb, lc, ld = (slabel(x) for x in (c1a, c1b, c1c, c1d))
        gap = (la == "H" and ld == "H" and (lb == "L" or lc == "L"))
        endpoints_h_middle_u = (la == "H" and ld == "H" and lb == "U" and lc == "U")
        dt_edge_h = all(slabel(x) == "H" for x in c1dt)
        d1_trigger = gap and dt_edge_h

        d1_nodes = [c1a, c1d] + c1dt + ["D1_%02d" % i for i in range(1, 6)]
        d1_labels = [slabel(x) for x in d1_nodes]
        d1_all_settled = all(x is not None for x in d1_labels)
        d1_supported = d1_all_settled and all(x == "H" for x in d1_labels)

        i_lab = slabel("C2_01")
        c2_05 = slabel("C2_05")
        c2_mid_l = any(slabel("C2_%02d" % i) == "L" for i in (2, 3, 4))
        x1_cond = (i_lab == "H" and c2_05 == "H" and c2_mid_l)

        x2_reasons = []
        for a, b in (("C3V_01", "C3V_02"), ("C3V_02", "C3V_03"),
                     ("C3V_05", "C3V_06")):
            sa, sb = slabel(a), slabel(b)
            if sa is not None and sb is not None:
                ra, rb = srate(a), srate(b)
                if ra is not None and rb is not None and abs(ra - rb) >= 0.40 - 1e-12:
                    x2_reasons.append("%s-%s:%.3f" % (a, b, abs(ra - rb)))
        x2_cond = bool(x2_reasons)

        # D3 priority rule
        if not d1_trigger:
            d3_prio = 23
            d3_rule_extra = "D1_not_triggered"
        elif d1_all_settled and not d1_supported:
            d3_prio = 23
            d3_rule_extra = "D1_unsupported"
        elif d1_supported:
            d3_prio = 65
            d3_rule_extra = "D1_supported_after_E"
        else:
            d3_prio = 25
            d3_rule_extra = "D1_pending"

        prio = {"D1": 20, "D0": 21, "D2": 22, "C3L": 30, "C3V": 31,
                "A2": 40, "E": 50, "D2R": 60, "D4": 61, "X1": 62, "X2": 63}
        rule_by_group = {
            "D1": "gap&C1_05..08_allH",
            "D0": "gap",
            "D2": "C2_01(I)_H",
            "D3": "gap|" + d3_rule_extra,
            "C3L": "always",
            "C3V": "always",
            "A2": "always",
            "E": "always",
            "D2R": "C2_01(I)_H",
            "D4": "D1_all11_H",
            "X1": "I_H&C2_05_H&middle_L",
            "X2": "C3V_gap>=0.40:" + ",".join(x2_reasons),
        }
        elig = {
            "D0": gap,
            "D1": d1_trigger,
            "D2": i_lab == "H",
            "D3": gap,
            "C3L": True,
            "C3V": True,
            "A2": True,
            "E": True,
            "D2R": i_lab == "H",
            "D4": d1_supported,
            "X1": x1_cond,
            "X2": x2_cond,
        }
        for r in rows:
            tid = r["task"]
            grp = r["group"]
            if grp in ("C1", "C2") or not elig.get(grp, False):
                continue
            pr = d3_prio if grp == "D3" else prio[grp]
            # extra priority: pending/unsupported D1 means D3 is after D2 (22)
            # handled above; supported D3 goes after E (50 -> 65).
            row = target_row(tid, rule_by_group[grp], pr)
            if row:
                next_rows.append(row)
        # record diagnostic decisions for stderr (no side effects)
        if gap and endpoints_h_middle_u:
            sys.stderr.write("DIAG valley_uncertain: endpoints H, middles U; no gap trigger\n")
        sys.stderr.write("DIAG gap=%s endpoints_H_mid_U=%s dt_edge_H=%s d1_trigger=%s "
                         "d1_supported=%s i_H=%s x1=%s x2=%s\n" % (
                             gap, endpoints_h_middle_u, dt_edge_h, d1_trigger,
                             d1_supported, i_lab == "H", x1_cond, x2_cond))

    next_rows.sort(key=lambda r: (r["priority"], r["order"], r["task"]))
    w = csv.DictWriter(sys.stdout, fieldnames=FIELDS, lineterminator="\n")
    w.writeheader()
    for r in next_rows:
        w.writerow(r)
    sys.stderr.write("next_rows=%d next_valid=%d\n" % (
        len(next_rows), sum(int(r["next_valid"]) for r in next_rows)))


if __name__ == "__main__":
    main()
