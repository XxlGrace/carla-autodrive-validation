#!/usr/bin/env python3
"""V6 overnight offline analysis: F1-F4, TTC audit, model overlap, statistics.

Reads the independent run ledger and raw reference files; writes all tables to
ghost_pedestrian_v6night/results/ and a machine-readable summary.json.
No historical database is modified.
"""
import collections
import csv
import json
import math
import os
import random
import statistics as st
import sys
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

REPO = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
NIGHT = REPO + "/ghost_pedestrian_v6night"
WORK = "/home/lab2439/Work/XXL/v6night_runs"
RES = NIGHT + "/results"
REF = NIGHT + "/reference"
LEDGER = WORK + "/run_ledger.csv"
TASKS_CSV = NIGHT + "/tasks/V6_tasks.csv"
DECISIONS_RAW = WORK + "/decisions.csv"
OLD_RUNS = REF + "/all_runs_v6.csv"
OLD_CELLS = REF + "/all_cells_v6.csv"
OLD_LEGACY = REF + "/ttc_runs_legacy.csv"
GEO_RUNS = RES + "/geo_sensitivity_runs.csv"
WILSON_Z = 1.96
ALPHA = 0.20
RANDOM_SEED = 20261220


def fnum(x, default=None):
    try:
        if x is None or x == "":
            return default
        if isinstance(x, str) and x.strip().lower() in ("inf", "+inf", "infinity"):
            return float("inf")
        return float(x)
    except Exception:
        return default


def wilson(k, n, z=WILSON_Z):
    if n <= 0:
        return (float("nan"), float("nan"))
    p = k / float(n)
    d = 1.0 + z * z / n
    c = (p + z * z / (2.0 * n)) / d
    h = z * math.sqrt(p * (1.0 - p) / n + z * z / (4.0 * n * n)) / d
    return (max(0.0, c - h), min(1.0, c + h))


def label(k, n, alpha=ALPHA):
    if n <= 0:
        return "N"
    lo, hi = wilson(k, n)
    if lo >= alpha:
        return "H"
    if hi < alpha:
        return "L"
    return "U"


def read_csv(path):
    if not os.path.exists(path):
        return []
    with open(path, newline="") as fh:
        return list(csv.DictReader(fh))


def write_csv(path, rows, fields=None):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    if fields is None:
        fields = list(rows[0].keys()) if rows else []
    with open(path, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=fields, extrasaction="ignore")
        w.writeheader()
        for r in rows:
            w.writerow(r)


def key_of(r, vk="v_target", dtk="delta_t_target", vpk="vp"):
    return (r["model"], round(fnum(r.get(vk), 0.0), 5),
            round(fnum(r.get(vpk), 0.0), 5), round(fnum(r.get(dtk), 0.0), 5))


def task_cfg(r):
    return (r["model"], round(fnum(r["v"]), 5), round(fnum(r["vp"]), 5),
            round(fnum(r["dt"]), 5))


def load_tasks():
    rows = read_csv(TASKS_CSV)
    for r in rows:
        r["initial_valid"] = int(r["initial_valid"])
        r["topup_valid"] = int(r["topup_valid"])
        r["order"] = int(r["order"])
    return rows, {r["task"]: r for r in rows}


def parse_bool(x):
    return str(x) in ("1", "1.0", "True", "true")


def tonight_row(r):
    """Normalise one ledger row (valid logical run expected)."""
    coll = parse_bool(r.get("collision_pedestrian"))
    off_fail = parse_bool(r.get("off_failure"))
    ref_fail = parse_bool(r.get("ref_failure"))
    off_nm = parse_bool(r.get("off_near_miss"))
    ref_nm = parse_bool(r.get("ref_near_miss"))
    mt = fnum(r.get("minimum_ttc_off_s"))
    mtr = fnum(r.get("minimum_ttc_ref_s"))
    return {
        "raw": r,
        "task": r.get("task", ""), "group": r.get("group", ""),
        "model": r.get("model", ""), "kind": r.get("kind", ""),
        "v": round(fnum(r.get("v_target"), 0.0), 5),
        "vp": round(fnum(r.get("vp"), 0.0), 5),
        "dt": round(fnum(r.get("delta_t_target"), 0.0), 5),
        "seed": r.get("seed", ""), "logical_repeat": int(r.get("logical_repeat", 0)),
        "attempt": int(r.get("attempt", 0)), "run_id": r.get("run_id", ""),
        "worker": r.get("worker", ""), "wave": r.get("wave", ""),
        "collision": int(coll), "off_near_miss": int(off_nm),
        "off_failure": int(off_fail), "ref_near_miss": int(ref_nm),
        "ref_failure": int(ref_fail), "min_ttc": mt, "min_ttc_ref": mtr,
        "ttc_agree": int(r.get("ttc_agree", "1") or 1),
        "near_threshold": int(r.get("near_threshold", "0") or 0),
        "ttc_quality": r.get("ttc_quality", ""),
        "wall_s": fnum(r.get("wall_s")),
        "out_dir": r.get("out_dir", ""), "route_xml": r.get("route_xml", ""),
        "v_hand": fnum(r.get("v_at_handover")),
        "d_hand": fnum(r.get("d_at_handover")),
        "ta_actual": fnum(r.get("t_approach_actual")),
        "rel_lag": fnum(r.get("release_lag")),
        "p_error": fnum(r.get("p_error")),
        "init_speed_error": fnum(r.get("init_speed_error")),
        "init_pos_error": fnum(r.get("init_position_error")),
        "init_heading_error": fnum(r.get("init_heading_error")),
        "lateral": fnum(r.get("lateral_at_handover")),
        "termination": r.get("termination_reason", ""),
        "valid_controller": int(r.get("valid", "0") in ("1", "1.0")),
        "count_valid": int(r.get("count_valid", "0") in ("1", "1.0")),
        "config_key": r.get("config_key", ""),
        "tp": fnum(r.get("tp")),
        "vref_cmd": fnum(r.get("vref_cmd_mps")),
        "dt_read": fnum(r.get("delta_t_target_s")),
        "vp_read": fnum(r.get("walker_speed_mps")),
        "tp_read": fnum(r.get("tp_used_s")),
        "ta_read": fnum(r.get("t_approach_target_s")),
    }


def one_sided_fisher(a, n1, b, n2):
    """P(X >= a | margins) one-sided Fisher exact for p1 > p2."""
    # table: row1 a successes n1-a fail; row2 b successes n2-b fail
    N = n1 + n2
    K = a + b
    if N == 0:
        return 1.0
    lo = max(0, K - n2)
    hi = min(n1, K)
    if a > hi:
        return 0.0
    den = math.comb(N, K)

    def prob(x):
        return (math.comb(n1, x) * math.comb(n2, K - x)) / den if 0 <= x <= n1 and 0 <= K - x <= n2 else 0.0

    return min(1.0, sum(prob(x) for x in range(a, hi + 1)))


def diff_ci_newcombe(a, n1, b, n2, z=WILSON_Z):
    if n1 <= 0 or n2 <= 0:
        return (float("nan"), float("nan"), float("nan"))
    p1, p2 = a / float(n1), b / float(n2)
    l1, u1 = wilson(a, n1, z)
    l2, u2 = wilson(b, n2, z)
    d = p1 - p2
    lo = d - math.sqrt(max(0.0, (p1 - l1) ** 2 + (u2 - p2) ** 2))
    hi = d + math.sqrt(max(0.0, (u1 - p1) ** 2 + (p2 - l2) ** 2))
    return d, max(-1.0, lo), min(1.0, hi)


def holm(pvals):
    m = len(pvals)
    order = sorted(range(m), key=lambda i: pvals[i])
    adj = [1.0] * m
    prev = 0.0
    for rank, i in enumerate(order):
        val = min(1.0, (m - rank) * pvals[i])
        prev = max(prev, val)
        adj[i] = prev
    return adj


ROUTES = {
    "C1_dt0": ["C1_01", "C1_02", "C1_03", "C1_04"],
    "C1_dt05": ["C1_05", "C1_06", "C1_07", "C1_08"],
    "D0": ["C1_01", "D0_01", "D0_02", "D0_03", "C1_04"],
    "D1": ["C1_01", "D1_01", "C1_05", "D1_02", "C1_06", "D1_03",
           "C1_07", "D1_04", "C1_08", "D1_05", "C1_04"],
    "D4": ["C1_01", "D4_01", "D1_01", "D4_02", "C1_05", "D4_03",
           "D1_02", "D4_04", "C1_06", "D4_05", "D1_03", "D4_06",
           "C1_07", "D4_07", "D1_04", "D4_08", "C1_08", "D4_09",
           "D1_05", "D4_10", "C1_04"],
    "D3": ["C1_01", "D3_01", "D3_02", "D3_03", "D3_04", "D3_05",
           "D3_06", "D3_07", "D3_08", "D3_09", "C1_04"],
    "C2": ["C2_01", "C2_02", "C2_03", "C2_04", "C2_05", "C2_06"],
    "X1": ["C2_01", "X1_01", "C2_02", "X1_02", "C2_03", "X1_03",
           "C2_04", "X1_04", "C2_05", "X1_05", "C2_06"],
    "D2": ["C2_01", "D2_01", "D2_02", "D2_03", "D2_04", "D2_05"],
    "D2R": ["C2_01", "D2R_01", "D2R_02", "D2R_03", "D2R_04", "D2R_05"],
    "C3L": ["C3L_01", "C3L_02", "C3L_03", "C3L_04", "C3L_05"],
    "C3V": ["C3V_01", "C3V_02", "C3V_03", "C3V_04", "C3V_05", "C3V_06"],
    "X2": ["C3V_01", "X2_01", "C3V_02", "X2_02", "C3V_03",
           "C3V_04", "C3V_05", "X2_03", "C3V_06"],
    "A2L": ["A2L_01", "A2L_02", "A2L_03"],
    "A2V": ["A2V_01", "A2V_02", "A2V_03"],
}


def route_conclusion(node_stats, task_list):
    labs = []
    settled = []
    measured = 0
    for t in task_list:
        s = node_stats.get(t)
        if not s or s["n"] == 0:
            labs.append("N")
            settled.append(False)
        else:
            measured += 1
            labs.append(s["label"])
            settled.append(s["settled"])
    nL = labs.count("L"); nH = labs.count("H"); nU = labs.count("U"); nN = labs.count("N")
    if nL > 0:
        concl = "excluded_confirmed_L"
    elif nH == len(task_list) and all(settled):
        concl = "all_H_settled_supported_path_in_listed_nodes"
    elif nH + nU == len(task_list) and nU > 0:
        concl = "insufficient_evidence_U_or_missing"
    elif nH == len(task_list) and not all(settled):
        concl = "all_H_some_nodes_partial"
    elif nN > 0:
        concl = "unmeasured_or_untriggered_nodes"
    else:
        concl = "mixed"
    return {"conclusion": concl, "nH": nH, "nL": nL, "nU": nU, "nN": nN,
            "n_measured": measured, "all_settled": int(all(settled))}


def main():
    os.makedirs(RES, exist_ok=True)
    task_rows, tasks = load_tasks()
    ledger_raw = read_csv(LEDGER)
    ledger = [tonight_row(r) for r in ledger_raw]
    valid_attempts = [r for r in ledger if r["count_valid"] == 1]
    # enforce one valid logical run per (task, repeat)
    seen = set()
    indep_attempts = []
    for r in valid_attempts:
        k = (r["task"], r["logical_repeat"])
        if k in seen:
            continue
        seen.add(k)
        indep_attempts.append(r)
    # summary counts
    n_attempts = len(ledger)
    n_valid = len(indep_attempts)
    n_invalid = sum(1 for r in ledger if r["count_valid"] != 1)
    valid_nonE = [r for r in indep_attempts if r["group"] != "E"]
    indep_nonE = valid_nonE
    e_fixed = [r for r in indep_attempts if r["group"] == "E" and r["kind"] == "fixed"]
    e_new = [r for r in indep_attempts if r["group"] == "E" and r["kind"] == "newseed"]

    # ---------- TTC audit ----------
    audit_rows = []
    for r in ledger:
        raw = r["raw"]
        mt, mtr = r["min_ttc"], r["min_ttc_ref"]
        if mt is not None and mtr is not None and not math.isinf(mt) and not math.isinf(mtr):
            err = abs(mt - mtr)
        elif mt is not None and mtr is not None and math.isinf(mt) and math.isinf(mtr):
            err = 0.0
        else:
            err = float("inf") if r["ttc_quality"] == "ok" else ""
        first_off = fnum(raw.get("first_ttc_lt_1_off_s"))
        first_ref = fnum(raw.get("first_ttc_lt_1_ref_s"))
        first_err = (abs(first_off - first_ref) if first_off is not None and first_ref is not None else "")
        if isinstance(err, float) and math.isinf(err):
            err_s = "inf"
        elif err == "":
            err_s = ""
        else:
            err_s = "%.6f" % err
        uncoll = int(not r["collision"])
        audit_rows.append({
            "task": r["task"], "group": r["group"], "model": r["model"],
            "kind": r["kind"], "v": "%.5f" % r["v"], "vp": "%.5f" % r["vp"],
            "dt": "%+.5f" % r["dt"], "run_id": r["run_id"], "seed": r["seed"],
            "logical_repeat": r["logical_repeat"], "attempt": r["attempt"],
            "count_valid": r["count_valid"], "valid": r["valid_controller"],
            "ttc_quality": r["ttc_quality"], "collision": r["collision"],
            "uncollided": uncoll,
            "min_ttc_off": raw.get("minimum_ttc_off_s", ""),
            "min_ttc_ref": raw.get("minimum_ttc_ref_s", ""),
            "first_lt1_off": raw.get("first_ttc_lt_1_off_s", ""),
            "first_lt1_ref": raw.get("first_ttc_lt_1_ref_s", ""),
            "min_ttc_abs_err": err_s, "first_lt1_abs_err": (
                "%.5f" % first_err if first_err != "" else ""),
            "off_near_miss": r["off_near_miss"], "off_failure": r["off_failure"],
            "ref_near_miss": r["ref_near_miss"], "ref_failure": r["ref_failure"],
            "ttc_agree": r["ttc_agree"], "near_threshold_0p9_1p1": r["near_threshold"],
            "finite_inf_mismatch_frames": raw.get("finite_inf_mismatch_frames", ""),
            "class_mismatch_frames": raw.get("class_mismatch_frames", ""),
        })
    write_csv(RES + "/ttc_audit.csv", audit_rows)
    # crosstab by batch for uncollided valid runs
    def batch_of(r):
        if r["group"] in ("C1", "C2"):
            return "C_first20" if r["logical_repeat"] < 20 else "C_topup_U"
        if r["group"] == "E":
            return "E_fixed" if r["kind"] == "fixed" else "E_newseed"
        return {"D1": "D1", "D0": "D0", "D2": "D2", "D3": "D3", "D2R": "D2R",
                "D4": "D4", "X1": "X1", "X2": "X2", "C3L": "C3L", "C3V": "C3V",
                "A2": "A2"}.get(r["group"], r["group"] or "other")

    batches = collections.OrderedDict()
    for r in indep_attempts:
        b = batch_of(r)
        batches.setdefault(b, []).append(r)
    cross_rows = []
    for b, rs in list(batches.items()) + [("all_valid", indep_attempts)]:
        unc = [r for r in rs if not r["collision"]]
        c = collections.Counter((r["off_failure"], r["ref_failure"]) for r in unc)
        fr_errs = [abs(r["min_ttc"] - r["min_ttc_ref"]) for r in unc
                   if not math.isinf(r["min_ttc"]) and not math.isinf(r["min_ttc_ref"])]
        cross_rows.append({
            "batch": b, "n_valid": len(rs), "n_uncollided": len(unc),
            "off0_ref0": c[(0, 0)], "off0_ref1": c[(0, 1)],
            "off1_ref0": c[(1, 0)], "off1_ref1": c[(1, 1)],
            "label_disagreements": c[(0, 1)] + c[(1, 0)],
            "near_threshold_runs": sum(1 for r in rs if r["near_threshold"] == 1),
            "finite_inf_mismatch_runs": sum(1 for r in rs if fnum(r["raw"].get("finite_inf_mismatch_frames"), 0) > 0),
            "min_ttc_abs_err_mean": ("%.6f" % (sum(fr_errs) / len(fr_errs))) if fr_errs else "",
            "min_ttc_abs_err_max": ("%.6f" % max(fr_errs)) if fr_errs else "",
        })
    write_csv(RES + "/ttc_crosstab_by_batch.csv", cross_rows)
    review = [a for a in audit_rows if (str(a["count_valid"]) == "1" and (str(a["ttc_agree"]) == "0" or str(a["ttc_quality"]) != "ok")) or str(a["near_threshold_0p9_1p1"]) == "1"]
    write_csv(RES + "/ttc_review_list.csv", review)

    # TTC label impact: recompute task labels using ref vs off labels
    def stats_for(rows, fail_field="off_failure", include_fixed=False):
        out = {}
        by_task = collections.defaultdict(list)
        for r in rows:
            if not include_fixed and r["group"] == "E" and r["kind"] == "fixed":
                continue
            by_task[r["task"]].append(r)
        for t, tr in by_task.items():
            k = sum(1 for r in tr if r[fail_field] == 1)
            n = len(tr)
            lo, hi = wilson(k, n)
            out[t] = {"n": n, "k": k, "p": (k / float(n) if n else None),
                      "lo": lo, "hi": hi, "label": label(k, n)}
        return out

    stats_off = stats_for(indep_attempts, "off_failure", include_fixed=True)
    stats_ref = stats_for(indep_attempts, "ref_failure", include_fixed=True)
    impact_rows = []
    for tr in task_rows:
        t = tr["task"]
        so = stats_off.get(t)
        sr = stats_ref.get(t)
        if not so and not sr:
            continue
        lo = so["label"] if so else "N"
        lr = sr["label"] if sr else "N"
        impact_rows.append({
            "task": t, "group": tr["group"], "model": tr["model"],
            "v": tr["v"], "vp": tr["vp"], "dt": tr["dt"],
            "n": (so or sr)["n"], "k_off": so["k"] if so else "",
            "k_ref": sr["k"] if sr else "",
            "p_off": "%.5f" % so["p"] if so and so["p"] is not None else "",
            "p_ref": "%.5f" % sr["p"] if sr and sr["p"] is not None else "",
            "label_off": lo, "label_ref": lr,
            "label_changed": int(lo != lr and lo in ("H", "L", "U") and lr in ("H", "L", "U")),
        })
    write_csv(RES + "/ttc_impact.csv", impact_rows)
    n_label_changed = sum(1 for r in impact_rows if r["label_changed"])

    # ---------- task/cell aggregation ----------
    # add settled target info
    for t, s in stats_off.items():
        tr = tasks[t]
        init, top = tr["initial_valid"], tr["topup_valid"]
        cur_lab = label(s["k"], s["n"])
        target = init
        if top > 0 and (s["n"] > init or (s["n"] == init and cur_lab == "U")):
            target = init + top
        # if dispatch ended before reaching target, settled=0
        s["target"] = target
        s["settled"] = int(s["n"] >= target)
        s["label"] = cur_lab
        for _ in range(0):
            pass
    # nodes with no runs
    for tr in task_rows:
        t = tr["task"]
        if t not in stats_off:
            stats_off[t] = {"n": 0, "k": 0, "p": None, "lo": float("nan"),
                            "hi": float("nan"), "label": "N", "settled": 0,
                            "target": tr["initial_valid"]}

    # cells_by_batch
    cell_rows = []
    # historical V6-B
    old_runs = read_csv(OLD_RUNS)
    old_valid = [r for r in old_runs if str(r.get("valid")) == "1" and r.get("ttc_quality") == "ok"]

    def add_cell(batch, rows, vk, dtk, fail_key, coll_key=None, nm_key=None,
                 include_fixed=False):
        groups = collections.defaultdict(list)
        for r in rows:
            if not include_fixed and r.get("group") == "E" and r.get("kind") == "fixed":
                continue
            key = key_of(r, vk=vk, dtk=dtk)
            groups[key].append(r)
        for key, rs in sorted(groups.items()):
            model, v, vp, dt = key
            k = sum(1 for x in rs if x.get("_failure", x.get("off_failure")) == 1 or x.get("_failure") is True)
            if "_failure" not in rs[0]:
                k = sum(1 for x in rs if (x.get(fail_key) if isinstance(x.get(fail_key), bool) else str(x.get(fail_key)) in ("1", "1.0", "True", "true")))
            n = len(rs)
            lo, hi = wilson(k, n)
            col = sum(1 for x in rs if (x.get("collision_pedestrian") if coll_key is None else x.get(coll_key)) in ("1", 1, True, "1.0"))
            nm = n - col - sum(1 for x in rs if not (x.get("_failure", x.get("off_failure")) in ("1", 1, True, "1.0")))
            cell_rows.append({
                "batch": batch, "model": model, "v": "%.5f" % v, "vp": "%.5f" % vp,
                "dt": "%+.5f" % dt, "n": n, "k_failure": k,
                "p_failure": "%.5f" % (k / float(n)), "wilson_lo": "%.5f" % lo,
                "wilson_hi": "%.5f" % hi, "label": label(k, n),
                "k_collision": col, "k_near_miss": max(0, n - col - (n - k)),
                "k_safe": n - k,
            })

    # Historical cells
    hgroups = collections.defaultdict(list)
    for r in old_valid:
        hgroups[key_of(r)].append(r)
    for key, rs in sorted(hgroups.items()):
        model, v, vp, dt = key
        k = sum(1 for x in rs if str(x.get("failure")) == "1")
        n = len(rs)
        lo, hi = wilson(k, n)
        col = sum(1 for x in rs if str(x.get("collision_pedestrian")) == "1")
        nm = sum(1 for x in rs if str(x.get("near_miss")) == "1")
        cell_rows.append({"batch": "historical_v6b", "model": model, "v": "%.5f" % v,
                          "vp": "%.5f" % vp, "dt": "%+.5f" % dt, "n": n,
                          "k_failure": k, "p_failure": "%.5f" % (k / float(n)),
                          "wilson_lo": "%.5f" % lo, "wilson_hi": "%.5f" % hi,
                          "label": label(k, n), "k_collision": col,
                          "k_near_miss": nm, "k_safe": n - k})
    # Tonight batches
    for b in ["C_first20", "C_topup_U", "D1", "D0", "D2", "D3", "D2R", "D4",
              "X1", "X2", "C3L", "C3V", "A2", "E_fixed", "E_newseed"]:
        rs = [r for r in indep_attempts if batch_of(r) == b]
        if not rs:
            continue
        groups = collections.defaultdict(list)
        for r in rs:
            groups[(r["model"], r["v"], r["vp"], r["dt"])].append(r)
        for key, g in sorted(groups.items()):
            model, v, vp, dt = key
            k = sum(1 for x in g if x["off_failure"] == 1)
            n = len(g)
            lo, hi = wilson(k, n)
            col = sum(1 for x in g if x["collision"] == 1)
            nm = sum(1 for x in g if x["off_near_miss"] == 1)
            cell_rows.append({"batch": b, "model": model, "v": "%.5f" % v,
                              "vp": "%.5f" % vp, "dt": "%+.5f" % dt, "n": n,
                              "k_failure": k, "p_failure": "%.5f" % (k / float(n)),
                              "wilson_lo": "%.5f" % lo, "wilson_hi": "%.5f" % hi,
                              "label": label(k, n), "k_collision": col,
                              "k_near_miss": nm, "k_safe": n - k})
    # tonight all independent (exclude E entirely)
    rs = indep_nonE
    groups = collections.defaultdict(list)
    for r in rs:
        groups[(r["model"], r["v"], r["vp"], r["dt"])].append(r)
    for key, g in sorted(groups.items()):
        model, v, vp, dt = key
        k = sum(1 for x in g if x["off_failure"] == 1)
        n = len(g)
        lo, hi = wilson(k, n)
        cell_rows.append({"batch": "tonight_all_independent", "model": model,
                          "v": "%.5f" % v, "vp": "%.5f" % vp, "dt": "%+.5f" % dt,
                          "n": n, "k_failure": k, "p_failure": "%.5f" % (k / float(n)),
                          "wilson_lo": "%.5f" % lo, "wilson_hi": "%.5f" % hi,
                          "label": label(k, n),
                          "k_collision": sum(1 for x in g if x["collision"] == 1),
                          "k_near_miss": sum(1 for x in g if x["off_near_miss"] == 1),
                          "k_safe": n - k})
    write_csv(RES + "/cells_by_batch.csv", cell_rows)

    # tonight all cells compact
    cell_ton = []
    for key, g in sorted(groups.items()):
        model, v, vp, dt = key
        k = sum(1 for x in g if x["off_failure"] == 1); n = len(g)
        lo, hi = wilson(k, n)
        cell_ton.append({"model": model, "v": "%.5f" % v, "vp": "%.5f" % vp,
                         "dt": "%+.5f" % dt, "n": n, "k_failure": k,
                         "p_failure": "%.5f" % (k / float(n)),
                         "wilson_lo": "%.5f" % lo, "wilson_hi": "%.5f" % hi,
                         "label": label(k, n),
                         "k_collision": sum(1 for x in g if x["collision"] == 1),
                         "k_near_miss": sum(1 for x in g if x["off_near_miss"] == 1)})
    write_csv(RES + "/cells_tonight.csv", cell_ton)

    # ---------- path_nodes ----------
    path_rows = []
    route_conclusions = {}
    for rid, tlist in ROUTES.items():
        prev = None
        for i, t in enumerate(tlist):
            tr = tasks.get(t)
            if not tr:
                continue
            s = stats_off[t]
            p = s["p"]
            dv = dvt = dve = 0.0
            if prev is not None:
                pv, pvp, pdt = prev
                dv = s_v = 0.0
                v_cur = float(tr["v"]); vp_cur = float(tr["vp"]); dt_cur = float(tr["dt"])
                v_prev, vp_prev, dt_prev = pv, pvp, pdt
                dve = abs(v_cur - v_prev); dvp = abs(vp_cur - vp_prev); dvt = abs(dt_cur - dt_prev)
                edge_len = math.sqrt(dve ** 2 + dvp ** 2 + dvt ** 2)
            else:
                dve = dvp = dvt = 0.0
                edge_len = 0.0
            path_rows.append({
                "route": rid, "node_order": i, "task": t,
                "model": tr["model"], "v": tr["v"], "vp": tr["vp"], "dt": tr["dt"],
                "n": s["n"], "k": s["k"], "p": ("%.5f" % p) if p is not None else "",
                "wilson_lo": ("%.5f" % s["lo"]) if s["n"] else "",
                "wilson_hi": ("%.5f" % s["hi"]) if s["n"] else "",
                "label": s["label"], "status": s["label"],
                "settled": s["settled"], "target_n": s.get("target", tr["initial_valid"]),
                "prev_task": tlist[i - 1] if i > 0 else "",
                "edge_dv": "%.5f" % dve, "edge_dvp": "%.5f" % dvp,
                "edge_ddt": "%.5f" % dvt, "edge_length": "%.5f" % edge_len,
                "unmeasured": int(s["n"] == 0),
            })
            prev = (float(tr["v"]), float(tr["vp"]), float(tr["dt"]))
        route_conclusions[rid] = route_conclusion(stats_off, tlist)
    write_csv(RES + "/path_nodes.csv", path_rows)

    # condition/trigger summary
    def lab(t):
        return stats_off[t]["label"] if t in stats_off else "N"

    gap = (lab("C1_01") == "H" and lab("C1_04") == "H" and
           (lab("C1_02") == "L" or lab("C1_03") == "L"))
    endpoints_h_mid_u = (lab("C1_01") == "H" and lab("C1_04") == "H" and
                         lab("C1_02") == "U" and lab("C1_03") == "U")
    dt_edge_h = all(lab(x) == "H" for x in ("C1_05", "C1_06", "C1_07", "C1_08"))
    d1_nodes = ROUTES["D1"]
    d1_all_h_settled = all(stats_off[t]["label"] == "H" and stats_off[t]["settled"] for t in d1_nodes)
    d4_trigger = d1_all_h_settled
    i_h = lab("C2_01") == "H"
    c2_valley = (lab("C2_01") == "H" and lab("C2_05") == "H" and
                 any(lab("C2_%02d" % j) == "L" for j in (2, 3, 4)))
    x2_pairs = []
    for a, b in (("C3V_01", "C3V_02"), ("C3V_02", "C3V_03"),
                 ("C3V_05", "C3V_06")):
        sa, sb = stats_off[a], stats_off[b]
        if sa["n"] > 0 and sb["n"] > 0:
            d = abs(sa["p"] - sb["p"])
            x2_pairs.append({"pair": "%s-%s" % (a, b), "abs_diff": d,
                             "x2_triggered": int(d >= 0.40 - 1e-12)})
    x2_cond = any(x["x2_triggered"] for x in x2_pairs)
    triggers = {
        "c1_gap": int(gap), "c1_endpoints_H_middles_U": int(endpoints_h_mid_u),
        "C1_dt05_all_H": int(dt_edge_h), "D0_trigger": int(gap),
        "D1_trigger": int(gap and dt_edge_h),
        "D1_all11_H_settled": int(d1_all_h_settled), "D4_trigger": int(d4_trigger),
        "D2_trigger": int(i_h), "D2R_trigger": int(i_h),
        "D3_trigger": int(gap), "X1_trigger": int(c2_valley),
        "X2_trigger": int(x2_cond), "X2_pairs": x2_pairs,
        "C3L_trigger": 1, "C3V_trigger": 1, "A2_trigger": 1, "E_trigger": 1,
    }

    # ---------- decisions merged + final triggers ----------
    dec_rows = read_csv(DECISIONS_RAW)
    dec_fields = ["time", "chunk", "event", "task", "group", "detail"]
    final_dec = [dict(r) for r in dec_rows]
    for k, v in triggers.items():
        if k == "X2_pairs":
            continue
        final_dec.append({"time": "", "chunk": "final_analysis",
                          "event": "final_trigger_status", "task": k,
                          "group": "", "detail": "value=%s" % v})
    for p in x2_pairs:
        final_dec.append({"time": "", "chunk": "final_analysis",
                          "event": "final_trigger_status", "task": p["pair"],
                          "group": "X2", "detail": "abs_rate_diff=%.5f x2_triggered=%d" % (
                              p["abs_diff"], p["x2_triggered"])})
    write_csv(RES + "/decisions.csv", final_dec, fields=dec_fields)

    # ---------- F1 repeats ----------
    # Build run pools per cell: historical V6-B + tonight independent non-E
    pools_old = collections.defaultdict(list)
    for r in old_valid:
        pools_old[key_of(r)].append({"failure": str(r.get("failure")) == "1",
                                     "source": "v6b", "run_id": r.get("run_id", "")})
    pools_ton = collections.defaultdict(list)
    for r in indep_nonE:
        pools_ton[(r["model"], r["v"], r["vp"], r["dt"])].append(
            {"failure": r["off_failure"] == 1, "source": "tonight",
             "run_id": r["run_id"]})
    pools_comb = {}
    for k in sorted(set(list(pools_old) + list(pools_ton))):
        # historical first, tonight in logical_repeat order
        old = sorted(pools_old.get(k, []), key=lambda x: x["run_id"])
        ton = sorted(pools_ton.get(k, []), key=lambda x: x["run_id"])
        pools_comb[k] = old + ton
    ns = [5, 10, 15, 20, 30, 40, 50]
    f1_rows = []
    for dataset, pools in (("v6b_prefix", pools_old),
                           ("combined_prefix", pools_comb)):
        for n in ns:
            elig = [k for k, v in pools.items() if len(v) >= n]
            if not elig:
                continue
            widths, ucnt, hcnt, lcnt = [], 0, 0, 0
            for k in elig:
                kk = sum(1 for x in pools[k][:n] if x["failure"])
                lo, hi = wilson(kk, n)
                widths.append(hi - lo)
                lb = label(kk, n)
                if lb == "U": ucnt += 1
                elif lb == "H": hcnt += 1
                elif lb == "L": lcnt += 1
            f1_rows.append({"dataset": dataset, "n": n, "n_cells_available": len(elig),
                            "mean_wilson_width": "%.4f" % (sum(widths) / len(widths)),
                            "median_wilson_width": "%.4f" % st.median(widths),
                            "U_fraction": "%.4f" % (ucnt / float(len(elig))),
                            "H_fraction": "%.4f" % (hcnt / float(len(elig))),
                            "L_fraction": "%.4f" % (lcnt / float(len(elig))),
                            "n_H": hcnt, "n_U": ucnt, "n_L": lcnt})
    write_csv(RES + "/F1_repeat_summary.csv", f1_rows)
    # F1 valley stability with fixed prefix on combined C1/C2 pools
    f1v = []
    for valley, cells, end_a, end_b, mid in (
            ("C1", ["C1_01", "C1_02", "C1_03", "C1_04"], "C1_01", "C1_04", ["C1_02", "C1_03"]),
            ("C2", ["C2_01", "C2_02", "C2_03", "C2_04", "C2_05", "C2_06"], "C2_01", "C2_05", ["C2_02", "C2_03", "C2_04"])):
        # map task id to cell key
        cellkey = {}
        for tr in task_rows:
            if tr["task"] in cells:
                cellkey[tr["task"]] = (tr["model"], round(float(tr["v"]), 5),
                                       round(float(tr["vp"]), 5), round(float(tr["dt"]), 5))
        for n in ns:
            if any(len(pools_comb.get(cellkey[t], [])) < n for t in cells):
                continue
            labs = {}
            ks = {}
            for t in cells:
                pool = pools_comb[cellkey[t]]
                kk = sum(1 for x in pool[:n] if x["failure"])
                ks[t] = kk
                labs[t] = label(kk, n)
            gapv = (labs[end_a] == "H" and labs[end_b] == "H" and
                    any(labs[m] == "L" for m in mid))
            f1v.append({"valley": valley, "n": n, "N": len(pools_comb[cellkey[end_a]]),
                        "k_end_left": ks[end_a], "label_end_left": labs[end_a],
                        "k_end_right": ks[end_b], "label_end_right": labs[end_b],
                        "k_mid": ";".join("%s=%d/%s" % (m, ks[m], labs[m]) for m in mid),
                        "valley_confirmed_fixed_prefix": int(gapv)})
    write_csv(RES + "/F1_valley_stability.csv", f1v)
    # F1 bootstrap without replacement (fixed seed), 1000 iterations
    rng = random.Random(RANDOM_SEED)
    boot_rows = []
    for n in [5, 10, 15, 20, 30, 40]:
        elig = [k for k, v in pools_comb.items() if len(v) >= n]
        if not elig:
            continue
        widths = []
        ufracs = []
        for it in range(1000):
            ws = []
            u = 0
            for k in elig:
                sub = rng.sample(pools_comb[k], n)
                kk = sum(1 for x in sub if x["failure"])
                lo, hi = wilson(kk, n)
                ws.append(hi - lo)
                if label(kk, n) == "U":
                    u += 1
            widths.append(sum(ws) / len(ws))
            ufracs.append(u / float(len(elig)))
        widths.sort(); ufracs.sort()
        boot_rows.append({
            "n": n, "n_cells": len(elig), "n_iter": 1000,
            "seed": RANDOM_SEED,
            "mean_width_median": "%.4f" % st.median(widths),
            "mean_width_p05": "%.4f" % widths[49],
            "mean_width_p95": "%.4f" % widths[949],
            "U_fraction_median": "%.4f" % st.median(ufracs),
            "U_fraction_p05": "%.4f" % ufracs[49],
            "U_fraction_p95": "%.4f" % ufracs[949],
        })
    write_csv(RES + "/F1_bootstrap.csv", boot_rows)
    # bootstrap valley conclusion probabilities using combined C1/C2 pools
    boot_valley = []
    for valley, cells, end_a, end_b, mid in (
            ("C1", ["C1_01", "C1_02", "C1_03", "C1_04"], "C1_01", "C1_04", ["C1_02", "C1_03"]),
            ("C2", ["C2_01", "C2_02", "C2_03", "C2_04", "C2_05", "C2_06"], "C2_01", "C2_05", ["C2_02", "C2_03", "C2_04"])):
        cellkey = {}
        for tr in task_rows:
            if tr["task"] in cells:
                cellkey[tr["task"]] = (tr["model"], round(float(tr["v"]), 5),
                                       round(float(tr["vp"]), 5), round(float(tr["dt"]), 5))
        maxn = min(len(pools_comb.get(cellkey[t], [])) for t in cells)
        for n in [5, 10, 15, 20, 30, 40]:
            if n > maxn:
                continue
            hits = 0
            u_mid = 0
            for it in range(1000):
                labs = {}
                for t in cells:
                    sub = rng.sample(pools_comb[cellkey[t]], n)
                    kk = sum(1 for x in sub if x["failure"])
                    labs[t] = label(kk, n)
                if labs[end_a] == "H" and labs[end_b] == "H" and any(labs[m] == "L" for m in mid):
                    hits += 1
                if labs[end_a] == "H" and labs[end_b] == "H" and any(labs[m] == "U" for m in mid):
                    u_mid += 1
            boot_valley.append({"valley": valley, "n": n, "n_iter": 1000,
                                "seed": RANDOM_SEED, "n_cells": len(cells),
                                "max_pool_min": maxn,
                                "P_confirmed_gap": "%.4f" % (hits / 1000.0),
                                "P_endpoints_H_mid_U": "%.4f" % (u_mid / 1000.0)})
    write_csv(RES + "/F1_bootstrap_valley.csv", boot_valley)

    # ---------- F2 resolution ----------
    f2_rows = []
    f2_edges = []
    level_defs = [("0.5", ROUTES["D1"][::2] if False else ["C1_01", "C1_05", "C1_06", "C1_07", "C1_08", "C1_04"]),
                  ("0.25", ROUTES["D1"]), ("0.125", ROUTES["D4"])]
    # verify coarse list equals D1 indices 0,2,4,6,8,10
    level_defs[0] = ("0.5", [ROUTES["D1"][i] for i in (0, 2, 4, 6, 8, 10)])
    for lvl, tlist in level_defs:
        # record split edges for this level
        for i in range(1, len(tlist)):
            a, b = tasks[tlist[i - 1]], tasks[tlist[i]]
            dv = abs(float(a["v"]) - float(b["v"]))
            dvp = abs(float(a["vp"]) - float(b["vp"]))
            ddt = abs(float(a["dt"]) - float(b["dt"]))
            f2_edges.append({"level": lvl, "edge_index": i - 1,
                             "from_task": tlist[i - 1], "to_task": tlist[i],
                             "dv": "%.5f" % dv, "dvp": "%.5f" % dvp,
                             "ddt": "%.5f" % ddt,
                             "edge_length": "%.5f" % math.sqrt(dv * dv + dvp * dvp + ddt * ddt)})
        for mode in ("observed", "first5", "first10"):
            measured = []
            missing = []
            for t in tlist:
                tr = tasks[t]
                rows_t = [r for r in indep_nonE if r["task"] == t]
                rows_t.sort(key=lambda r: r["logical_repeat"])
                if mode == "first5":
                    rows_t = rows_t[:5]
                elif mode == "first10":
                    rows_t = rows_t[:10]
                if not rows_t:
                    missing.append(t)
                    continue
                k = sum(1 for r in rows_t if r["off_failure"] == 1)
                nn = len(rows_t)
                lo, hi = wilson(k, nn)
                measured.append({"task": t, "n": nn, "k": k, "p": k / float(nn),
                                 "lo": lo, "hi": hi, "label": label(k, nn)})
            if not measured:
                continue
            minp = min(x["p"] for x in measured)
            minlo = min(x["lo"] for x in measured)
            lows = [x["task"] for x in measured if x["label"] == "L"]
            us = [x["task"] for x in measured if x["label"] == "U"]
            hs = [x["task"] for x in measured if x["label"] == "H"]
            if lows:
                concl = "excluded_confirmed_L"
            elif len(hs) == len(tlist) and mode == "observed":
                concl = "all_H_supported_path"
            elif len(measured) == len(tlist) and not lows:
                concl = "insufficient_evidence_U_or_partial"
            else:
                concl = "unmeasured_or_U"
            f2_rows.append({
                "level": lvl, "repeat_mode": mode, "nodes_total": len(tlist),
                "nodes_measured": len(measured), "nodes_missing": len(missing),
                "missing_nodes": "|".join(missing),
                "min_failure_rate": "%.5f" % minp,
                "min_failure_node": ";".join(sorted(x["task"] for x in measured if abs(x["p"] - minp) < 1e-12)),
                "min_wilson_lower": "%.5f" % minlo,
                "min_lower_node": ";".join(sorted(x["task"] for x in measured if abs(x["lo"] - minlo) < 1e-12)),
                "n_L": len(lows), "n_U": len(us), "n_H": len(hs),
                "L_nodes": "|".join(lows), "U_nodes": "|".join(us),
                "route_conclusion": concl,
            })
    write_csv(RES + "/F2_resolution.csv", f2_rows)
    write_csv(RES + "/F2_edges.csv", f2_edges)

    # ---------- F3 sensitivity grid ----------
    legacy_by_dir = {}
    for r in read_csv(OLD_LEGACY):
        legacy_by_dir[r.get("out_dir", "")] = r
    f3_rows = []
    sens_rows = []
    # helper compute cell labels for criterion & alpha from pools of {_failure per criterion}
    criteria = [("collision", None), ("collision_or_ttc_lt", 0.5),
                ("collision_or_ttc_lt", 0.75), ("collision_or_ttc_lt", 1.0),
                ("collision_or_ttc_lt", 1.25), ("collision_or_ttc_lt", 1.5)]
    alphas = [0.20, 0.50, 0.80]

    def fail_for_criterion(coll, mttc, crit, thr):
        if coll:
            return 1
        if crit == "collision":
            return 0
        return 1 if (mttc is not None and not math.isinf(mttc) and mttc < thr) else 0

    # pools: V6-B measured, V6-B legacy, tonight measured, tonight no_offset, tonight legacy
    def make_pools_old(field_min="min_ttc_s", field_coll="collision", legacy=False):
        pools = collections.defaultdict(list)
        if legacy:
            for r in old_valid:
                lr = legacy_by_dir.get(r.get("out_dir", ""))
                if not lr or lr.get("valid") != "1":
                    continue
                pools[key_of(r)].append({"collision": r.get("collision_pedestrian") == "1",
                                         "min_ttc": fnum(lr.get("min_ttc_s"))})
        else:
            for r in old_valid:
                pools[key_of(r)].append({"collision": r.get("collision_pedestrian") == "1",
                                         "min_ttc": fnum(r.get("min_ttc_s"))})
        return pools

    def make_pools_ton(geo):
        pools = collections.defaultdict(list)
        if not os.path.exists(GEO_RUNS):
            return pools
        for r in read_csv(GEO_RUNS):
            model = r["model"]
            # value keys in geo csv: v,vp,dt strings
            key = (model, round(fnum(r["v"]), 5), round(fnum(r["vp"]), 5),
                   round(fnum(r["dt"]), 5))
            pools[key].append({"collision": r.get("collision") == "1",
                               "min_ttc": fnum(r.get(geo + "_min_ttc"))})
        return pools

    def eval_dataset(dataset_name, geometry_name, pools, cells_focus_tasks=None):
        out = []
        for crit, thr in criteria:
            for alpha in alphas:
                H = set(); L = set(); U = set(); N = 0
                for key, runs in pools.items():
                    if not runs:
                        N += 1
                        continue
                    k = sum(fail_for_criterion(x["collision"], x["min_ttc"], crit, thr) for x in runs)
                    n = len(runs)
                    lb = label(k, n, alpha)
                    if lb == "H": H.add(key)
                    elif lb == "L": L.add(key)
                    elif lb == "U": U.add(key)
                # focal endpoint statuses for tonight routes based on cell keys
                ep = {}
                if cells_focus_tasks:
                    for t in cells_focus_tasks:
                        key = cells_focus_tasks[t]
                        runs = pools.get(key, [])
                        if runs:
                            k = sum(fail_for_criterion(x["collision"], x["min_ttc"], crit, thr) for x in runs)
                            ep[t] = label(k, len(runs), alpha)
                        else:
                            ep[t] = "N"
                    gap_flag = int(ep.get("C1_01") == "H" and ep.get("C1_04") == "H" and
                                   (ep.get("C1_02") == "L" or ep.get("C1_03") == "L"))
                    c2val = int(ep.get("C2_01") == "H" and ep.get("C2_05") == "H" and
                                any(ep.get("C2_%02d" % j) == "L" for j in (2, 3, 4)))
                    ep_summary = "C1_gap=%d;C2_valley=%d;endpoints:%s" % (
                        gap_flag, c2val, ",".join("%s=%s" % (t, ep[t]) for t in sorted(ep)))
                else:
                    gap_flag = c2val = ""
                    ep_summary = ""
                sortie = (crit if crit == "collision" else "%s_%g" % (crit, thr))
                out.append({
                    "dataset": dataset_name, "geometry": geometry_name,
                    "criterion": crit, "ttc_threshold_s": "" if thr is None else thr,
                    "alpha_threshold": "%.2f" % alpha,
                    "n_cells": len(pools), "n_H": len(H), "n_U": len(U), "n_L": len(L),
                    "c1_gap": gap_flag, "c2_valley": c2val,
                    "endpoints": ep_summary,
                })
        return out

    old_meas = make_pools_old()
    old_leg = make_pools_old(legacy=True)
    ton_meas = make_pools_ton("measured_offset")
    ton_nooff = make_pools_ton("measured_no_offset")
    ton_leg = make_pools_ton("legacy")
    # focus task->cell keys for focal statuses
    focus_tasks = ["C1_01", "C1_02", "C1_03", "C1_04", "C2_01", "C2_02", "C2_03", "C2_04", "C2_05"]
    focus_map = {}
    for tr in task_rows:
        if tr["task"] in focus_tasks:
            focus_map[tr["task"]] = (tr["model"], round(float(tr["v"]), 5),
                                     round(float(tr["vp"]), 5), round(float(tr["dt"]), 5))
    rows_f3 = []
    rows_f3 += eval_dataset("v6b_frozen", "measured_no_offset_v6b", old_meas, focus_map)
    rows_f3 += eval_dataset("v6b_frozen", "legacy", old_leg, focus_map)
    rows_f3 += eval_dataset("tonight_new", "measured_offset", ton_meas, focus_map)
    rows_f3 += eval_dataset("tonight_new", "measured_no_offset", ton_nooff, focus_map)
    rows_f3 += eval_dataset("tonight_new", "legacy", ton_leg, focus_map)
    write_csv(RES + "/F3_criteria_threshold.csv", rows_f3)

    # monotonic checks on primary datasets (v6b measured_no_offset and tonight measured_offset)
    def monotonic_checks(pools, ds, geom):
        # k nondecreasing as threshold increases (per cell), collision-only <= any ttc
        viol_k = 0
        for key, runs in pools.items():
            ks = []
            for crit, thr in criteria:
                ks.append(sum(fail_for_criterion(x["collision"], x["min_ttc"], crit, thr) for x in runs))
            if any(ks[i] > ks[i + 1] for i in range(len(ks) - 1)):
                viol_k += 1
        # H sets shrink as alpha increases
        viol_h = 0
        for crit, thr in criteria:
            hs = []
            for alpha in alphas:
                H = set()
                for key, runs in pools.items():
                    k = sum(fail_for_criterion(x["collision"], x["min_ttc"], crit, thr) for x in runs)
                    if label(k, len(runs), alpha) == "H":
                        H.add(key)
                hs.append(H)
            if not (hs[2] <= hs[1] <= hs[0]):
                viol_h += 1
        return {"dataset": ds, "geometry": geom, "cells_with_k_nonmonotone": viol_k,
                "criteria_with_H_nonmonotone_alpha": viol_h}
    mono = [monotonic_checks(old_meas, "v6b_frozen", "measured_no_offset_v6b"),
            monotonic_checks(ton_meas, "tonight_new", "measured_offset")]
    # append monotonic rows to sensitivity later

    # geometry summary rows for sensitivity.csv
    def run_counts(rows, label_name, geo):
        if not rows:
            return None
        valid = [r for r in rows if r.get("valid") == "1"]
        coll = sum(1 for r in valid if r.get("collision_pedestrian") == "1")
        return coll
    sens_rows = []
    # threshold grid rows are in F3 file; put compact rows in sensitivity.csv too
    for r in rows_f3:
        sens_rows.append({
            "section": "F3_criterion_alpha", "dataset": r["dataset"],
            "geometry": r["geometry"], "criterion": r["criterion"],
            "ttc_threshold_s": r["ttc_threshold_s"],
            "alpha": r["alpha_threshold"], "n_cells": r["n_cells"],
            "n_H": r["n_H"], "n_U": r["n_U"], "n_L": r["n_L"],
            "notes": "c1_gap=%s;c2_valley=%s" % (r["c1_gap"], r["c2_valley"]),
        })
    # geometry sensitivity section: tonight geo runs + V6-B counts
    if os.path.exists(GEO_RUNS):
        gr = read_csv(GEO_RUNS)
        for g in ("measured_offset", "measured_no_offset", "legacy"):
            n = len(gr)
            coll = sum(1 for r in gr if r.get("collision") == "1")
            fail = sum(1 for r in gr if r.get(g + "_failure") == "1")
            nm = sum(1 for r in gr if r.get(g + "_near_miss") == "1")
            p = pools = make_pools_ton(g)
            h20 = u20 = l20 = 0
            for k, runs in p.items():
                kk = sum(fail_for_criterion(x["collision"], x["min_ttc"], "collision_or_ttc_lt", 1.0) for x in runs)
                lb = label(kk, len(runs), 0.20)
                if lb == "H": h20 += 1
                elif lb == "U": u20 += 1
                else: l20 += 1
            sens_rows.append({"section": "geometry", "dataset": "tonight_new",
                              "geometry": g, "criterion": "collision_or_ttc_lt",
                              "ttc_threshold_s": 1.0, "alpha": "0.20",
                              "n_cells": len(p), "n_H": h20, "n_U": u20, "n_L": l20,
                              "notes": "runs=%d collision=%d near_miss=%d failure=%d" % (n, coll, nm, fail)})
    # old geometry counts V6-B
    for g, pools_set in (("measured_no_offset_v6b", old_meas), ("legacy", old_leg)):
        n = len(old_valid)
        coll = sum(1 for r in old_valid if r.get("collision_pedestrian") == "1")
        fails = 0; nms = 0; h20 = 0; u20 = 0; l20 = 0
        for k, runs in pools_set.items():
            kk = sum(fail_for_criterion(x["collision"], x["min_ttc"], "collision_or_ttc_lt", 1.0) for x in runs)
            r_nm = kk - sum(1 for x in runs if x["collision"])
            fails += kk; nms += r_nm
            lb = label(kk, len(runs), 0.20)
            if lb == "H": h20 += 1
            elif lb == "U": u20 += 1
            else: l20 += 1
        sens_rows.append({"section": "geometry", "dataset": "v6b_frozen",
                          "geometry": g, "criterion": "collision_or_ttc_lt",
                          "ttc_threshold_s": 1.0, "alpha": "0.20",
                          "n_cells": len(pools_set), "n_H": h20, "n_U": u20, "n_L": l20,
                          "notes": "runs=%d collision=%d near_miss=%d failure=%d" % (n, coll, nms, fails)})
    for m in mono:
        sens_rows.append({"section": "monotonicity_check", "dataset": m["dataset"],
                          "geometry": m["geometry"], "criterion": "all_6",
                          "ttc_threshold_s": "", "alpha": "0.20/0.50/0.80",
                          "n_cells": "", "n_H": "", "n_U": "", "n_L": "",
                          "notes": "cells_with_k_nonmonotone=%d;criteria_with_H_nonmonotone_alpha=%d" % (
                              m["cells_with_k_nonmonotone"], m["criteria_with_H_nonmonotone_alpha"])})

    # geometry flip points tonight
    flip_rows = []
    if os.path.exists(GEO_RUNS):
        gr = read_csv(GEO_RUNS)
        # aggregate per task per geo
        geos = ["measured_offset", "measured_no_offset", "legacy"]
        task_geo = {}
        for r in gr:
            for g in geos:
                task_geo.setdefault(r["task"], {}).setdefault(g, []).append(r)
        for t in sorted(task_geo):
            tr = tasks[t]
            labs = {}
            ks = {}
            ns = {}
            for g in geos:
                rows_t = task_geo[t][g]
                kk = sum(1 for r in rows_t if r.get(g + "_failure") == "1")
                labs[g] = label(kk, len(rows_t)); ks[g] = kk; ns[g] = len(rows_t)
            if len(set(labs.values())) > 1 or any(ks[g] != ks["measured_offset"] for g in geos):
                flip_rows.append({"task": t, "group": tr["group"], "model": tr["model"],
                                  "v": tr["v"], "vp": tr["vp"], "dt": tr["dt"],
                                  "n": ns["measured_offset"],
                                  "k_primary": ks["measured_offset"],
                                  "k_no_offset": ks["measured_no_offset"],
                                  "k_legacy": ks["legacy"],
                                  "label_primary": labs["measured_offset"],
                                  "label_no_offset": labs["measured_no_offset"],
                                  "label_legacy": labs["legacy"],
                                  "label_flip": int(len(set(labs.values())) > 1),
                                  "k_flip": int(any(ks[g] != ks["measured_offset"] for g in geos))})
    write_csv(RES + "/geometry_flip_points.csv", flip_rows)
    for r in flip_rows:
        if r["label_flip"]:
            sens_rows.append({"section": "geometry_flip", "dataset": "tonight_new",
                              "geometry": "legacy/no_offset", "criterion": "collision_or_ttc_lt",
                              "ttc_threshold_s": 1.0, "alpha": "0.20",
                              "n_cells": "", "n_H": r["label_legacy"], "n_U": r["label_no_offset"],
                              "n_L": r["label_primary"],
                              "notes": "task=%s primary=%s no_offset=%s legacy=%s k=%d/%d/%d" % (
                                  r["task"], r["label_primary"], r["label_no_offset"],
                                  r["label_legacy"], r["k_primary"], r["k_no_offset"], r["k_legacy"])})

    # ---------- F4 batches ----------
    def agg_hand(rows):
        vals = lambda key: [r[key] for r in rows if r[key] is not None]
        def stat(arr):
            if not arr: return "", ""
            return "%.4f" % (sum(arr) / len(arr)), "%.4f" % (st.pstdev(arr) if len(arr) > 1 else 0.0)
        mv, sv = stat(vals("v_hand"))
        md, sd = stat(vals("d_hand"))
        mta, sta = stat(vals("ta_actual"))
        ml, sl = stat([abs(x) for x in vals("rel_lag")])
        mp, sp = stat([abs(x) for x in vals("p_error")])
        mw, sw = stat([x for x in vals("wall_s") if x is not None])
        return {"mean_v_handover": mv, "sd_v_handover": sv,
                "mean_d_handover": md, "sd_d_handover": sd,
                "mean_Ta_actual": mta, "sd_Ta_actual": sta,
                "mean_abs_release_lag": ml, "mean_abs_p_error": mp,
                "mean_wall_s": mw, "sd_wall_s": sw}

    f4_rows = []
    batch_defs = [("historical_V6B", None)]
    for b in ["C_first20", "C_topup_U", "D1", "D0", "D2", "D3", "D2R", "D4",
              "X1", "X2", "C3L", "C3V", "A2", "E_fixed", "E_newseed"]:
        batch_defs.append((b, b))
    for bname, keyb in batch_defs:
        if keyb is None:
            rows_b = old_valid
            k = sum(1 for x in rows_b if str(x.get("failure")) == "1")
            n = len(rows_b)
            coll = sum(1 for x in rows_b if x.get("collision_pedestrian") == "1")
            nm = sum(1 for x in rows_b if x.get("near_miss") == "1")
            lo, hi = wilson(k, n)
            row = {"batch": bname, "n_attempts": "", "n_valid_logical": n,
                   "n_invalid_attempts": "", "k_failure": k, "p_failure": "%.5f" % (k / float(n)),
                   "wilson_lo": "%.5f" % lo, "wilson_hi": "%.5f" % hi,
                   "label": label(k, n), "k_collision": coll, "k_near_miss": nm,
                   "k_safe": n - k, "termination_reasons": "",
                   "mean_v_handover": "", "sd_v_handover": "", "mean_d_handover": "",
                   "sd_d_handover": "", "mean_Ta_actual": "", "sd_Ta_actual": "",
                   "mean_abs_release_lag": "", "mean_abs_p_error": "",
                   "mean_wall_s": "", "sd_wall_s": ""}
            f4_rows.append(row)
            continue
        rows_att = [r for r in ledger if batch_of(r) == keyb]
        rows_b = [r for r in indep_attempts if batch_of(r) == keyb]
        n = len(rows_b)
        k = sum(1 for x in rows_b if x["off_failure"] == 1)
        coll = sum(1 for x in rows_b if x["collision"] == 1)
        nm = sum(1 for x in rows_b if x["off_near_miss"] == 1)
        lo, hi = wilson(k, n)
        row = {"batch": bname, "n_attempts": len(rows_att), "n_valid_logical": n,
               "n_invalid_attempts": len(rows_att) - n, "k_failure": k,
               "p_failure": ("%.5f" % (k / float(n))) if n else "",
               "wilson_lo": ("%.5f" % lo) if n else "",
               "wilson_hi": ("%.5f" % hi) if n else "",
               "label": label(k, n), "k_collision": coll, "k_near_miss": nm,
               "k_safe": n - k,
               "termination_reasons": json.dumps(dict(collections.Counter(x["termination"] for x in rows_b)))}
        row.update(agg_hand(rows_b))
        f4_rows.append(row)
    # combined independent tonight row
    rows_b = indep_nonE
    n = len(rows_b); k = sum(1 for x in rows_b if x["off_failure"] == 1)
    lo, hi = wilson(k, n)
    row = {"batch": "all_tonight_independent_nonE", "n_attempts": "",
           "n_valid_logical": n, "n_invalid_attempts": "",
           "k_failure": k, "p_failure": "%.5f" % (k / float(n)),
           "wilson_lo": "%.5f" % lo, "wilson_hi": "%.5f" % hi,
           "label": label(k, n),
           "k_collision": sum(1 for x in rows_b if x["collision"] == 1),
           "k_near_miss": sum(1 for x in rows_b if x["off_near_miss"] == 1),
           "k_safe": n - k, "termination_reasons": ""}
    row.update(agg_hand(rows_b))
    f4_rows.append(row)
    write_csv(RES + "/F4_batches.csv", f4_rows)

    # F4 by-cell with batches
    f4_cell = []
    ton_batches_keys = collections.defaultdict(list)
    for r in indep_attempts:
        b = batch_of(r)
        if b.startswith("E") or r["group"] == "E":
            continue
        ton_batches_keys[(r["model"], r["v"], r["vp"], r["dt"])].append(r)
    for key, rs in sorted(ton_batches_keys.items()):
        model, v, vp, dt = key
        old_rs = pools_old.get(key, [])
        batches_for_cell = [("historical_v6b", [{"off_failure": int(x["failure"]), "n": 1, "collision": 0, "off_near_miss": 0, "v_hand": None, "d_hand": None, "ta_actual": None, "rel_lag": None, "p_error": None, "wall_s": None} for x in old_rs])]
        # recompute historical directly
        if old_rs:
            och = [r for r in old_valid if key_of(r) == key]
            k0 = sum(1 for x in och if str(x.get("failure")) == "1")
            n0 = len(och)
            lo, hi = wilson(k0, n0)
            f4_cell.append({"cell_model": model, "v": "%.5f" % v, "vp": "%.5f" % vp,
                            "dt": "%+.5f" % dt, "batch": "historical_v6b", "n": n0,
                            "k_failure": k0, "p_failure": "%.5f" % (k0 / float(n0)),
                            "wilson_lo": "%.5f" % lo, "wilson_hi": "%.5f" % hi,
                            "label": label(k0, n0),
                            "k_collision": sum(1 for x in och if x.get("collision_pedestrian") == "1"),
                            "k_near_miss": sum(1 for x in och if x.get("near_miss") == "1"),
                            "retries": "", "mean_v_handover": "", "mean_d_handover": "",
                            "mean_Ta_actual": "", "mean_abs_release_lag": ""})
        for b in sorted(set(batch_of(x) for x in rs)):
            g = [x for x in rs if batch_of(x) == b]
            kk = sum(1 for x in g if x["off_failure"] == 1); nn = len(g)
            lo, hi = wilson(kk, nn)
            h = agg_hand(g)
            att = sum(1 for x in ledger if batch_of(x) == b and x["task"] in [y["task"] for y in g])
            f4_cell.append({"cell_model": model, "v": "%.5f" % v, "vp": "%.5f" % vp,
                            "dt": "%+.5f" % dt, "batch": b, "n": nn,
                            "k_failure": kk, "p_failure": "%.5f" % (kk / float(nn)),
                            "wilson_lo": "%.5f" % lo, "wilson_hi": "%.5f" % hi,
                            "label": label(kk, nn),
                            "k_collision": sum(1 for x in g if x["collision"] == 1),
                            "k_near_miss": sum(1 for x in g if x["off_near_miss"] == 1),
                            "retries": max(0, att - nn),
                            "mean_v_handover": h["mean_v_handover"],
                            "mean_d_handover": h["mean_d_handover"],
                            "mean_Ta_actual": h["mean_Ta_actual"],
                            "mean_abs_release_lag": h["mean_abs_release_lag"]})
    write_csv(RES + "/F4_batches_by_cell.csv", f4_cell)

    # ---------- E fixed vs newseed repeatability ----------
    e_rows = []
    for tr in task_rows:
        if tr["group"] != "E":
            continue
        t = tr["task"]
        rs = [r for r in indep_attempts if r["task"] == t]
        if not rs:
            continue
        rows_att = [r for r in ledger if r["task"] == t]
        k = sum(1 for x in rs if x["off_failure"] == 1)
        n = len(rs); lo, hi = wilson(k, n)
        # first divergence across traces (0.01 m ego or walker) at common timestamps
        traces = []
        for x in rs:
            tp = os.path.join(x["out_dir"], "trace.jsonl")
            try:
                fr = [json.loads(l) for l in open(tp) if l.strip()]
            except Exception:
                fr = []
            traces.append({round(float(y.get("t", 0)), 3): y for y in fr})
        div_s = ""
        if len(traces) >= 2:
            common = sorted(set.intersection(*[set(z.keys()) for z in traces]))
            for tt in common:
                exs = [z[tt].get("ego_x") for z in traces if z[tt].get("ego_x") is not None]
                eys = [z[tt].get("ego_y") for z in traces if z[tt].get("ego_y") is not None]
                wxs = [z[tt].get("walker_x") for z in traces if z[tt].get("walker_x") is not None]
                wys = [z[tt].get("walker_y") for z in traces if z[tt].get("walker_y") is not None]
                big = False
                for arr in (exs, eys, wxs, wys):
                    if len(arr) >= 2 and (max(arr) - min(arr)) > 0.01:
                        big = True
                if big:
                    div_s = "%.3f" % tt
                    break
        e_rows.append({"task": t, "model": tr["model"], "config_v": tr["v"],
                       "vp": tr["vp"], "dt": tr["dt"], "kind": tr["kind"],
                       "n_attempts": len(rows_att), "n_valid": n,
                       "k_failure": k, "p_failure": "%.5f" % (k / float(n)),
                       "wilson_lo": "%.5f" % lo, "wilson_hi": "%.5f" % hi,
                       "label": label(k, n),
                       "k_collision": sum(1 for x in rs if x["collision"] == 1),
                       "k_near_miss": sum(1 for x in rs if x["off_near_miss"] == 1),
                       "first_divergence_s_gt_0p01m": div_s,
                       "handover_v_min": ("%.4f" % min([x["v_hand"] for x in rs if x["v_hand"] is not None])) if any(x["v_hand"] is not None for x in rs) else "",
                       "handover_v_max": ("%.4f" % max([x["v_hand"] for x in rs if x["v_hand"] is not None])) if any(x["v_hand"] is not None for x in rs) else "",
                       "min_ttc_min": ("%.5f" % min([x["min_ttc"] for x in rs if x["min_ttc"] is not None])) if any(x["min_ttc"] is not None and not math.isinf(x["min_ttc"]) for x in rs) else "inf",
                       "release_actual_min": ("%.4f" % min([fnum(x["raw"].get("release_actual")) for x in rs if fnum(x["raw"].get("release_actual")) is not None])) if any(fnum(x["raw"].get("release_actual")) is not None for x in rs) else "",
                       "release_actual_max": ("%.4f" % max([fnum(x["raw"].get("release_actual")) for x in rs if fnum(x["raw"].get("release_actual")) is not None])) if any(fnum(x["raw"].get("release_actual")) is not None for x in rs) else ""})
    write_csv(RES + "/E_repeatability.csv", e_rows)

    # ---------- model overlap ----------
    base_keys = set()
    old_cells = read_csv(OLD_CELLS)
    for c in old_cells:
        if str(c.get("on_base_grid")) == "1" and str(c.get("feasible")) == "1":
            base_keys.add((c["model"], round(fnum(c["v"]), 5), round(fnum(c["vp"]), 5), round(fnum(c["dt"]), 5)))
    # normalize base configs without model
    base_cfg = set((round(fnum(c["v"]), 5), round(fnum(c["vp"]), 5), round(fnum(c["dt"]), 5))
                   for c in old_cells if str(c.get("on_base_grid")) == "1" and str(c.get("feasible")) == "1")
    # 168 expected
    overlap_rows = []

    def compute_overlap(pools_by_model, rule, tau, cfgset):
        """pools_by_model[model][cfg] = list of dicts with collision,min_ttc."""
        counts = {}
        for m in ("lead", "vad"):
            H = set(); L = set(); U = set(); N = 0
            for cfg in cfgset:
                runs = pools_by_model.get(m, {}).get(cfg, [])
                if not runs:
                    N += 1; continue
                k = sum(fail_for_criterion(x["collision"], x["min_ttc"], rule, tau) for x in runs)
                n = len(runs)
                lb = label(k, n, 0.20)
                if lb == "H": H.add(cfg)
                elif lb == "L": L.add(cfg)
                else: U.add(cfg)
            counts[m] = (H, L, U, N)
        Hl, Ll, Ul, Nl = counts["lead"]
        Hv, Lv, Uv, Nv = counts["vad"]
        both = Hl & Hv
        union = Hl | Hv
        jac = "%.5f" % (len(both) / float(len(union))) if union else "NA"
        return {"rule": rule, "ttc_threshold_s": "" if tau is None else tau,
                "tau_alpha": 0.20, "common_cells": len(cfgset),
                "lead_high": len(Hl), "vad_high": len(Hv),
                "both_high": len(both), "lead_only_high": len(Hl - Hv),
                "vad_only_high": len(Hv - Hl), "jaccard": jac,
                "clear_one_sided_diff": len((Hl & Lv) | (Lv & Hl) | (Hl & Lv) | (Hv & Ll)) if False else len((Hl & Lv) | (Hv & Ll)),
                "both_low": len(Ll & Lv),
                "contains_uncertain": len((Ul | Uv | (set(cfgset) - Hl - Ll - Ul) | (set(cfgset) - Hv - Lv - Uv)))}

    # V6-B historical pools on base 168
    old_by_model = {"lead": collections.defaultdict(list), "vad": collections.defaultdict(list)}
    for r in old_valid:
        cfg = (round(fnum(r["v_target"]), 5), round(fnum(r["vp"]), 5), round(fnum(r["delta_t_target"]), 5))
        if cfg in base_cfg:
            old_by_model[r["model"]][cfg].append({"collision": r.get("collision_pedestrian") == "1",
                                                  "min_ttc": fnum(r.get("min_ttc_s"))})
    rules = [("collision", None), ("collision_or_ttc_lt", 0.5),
             ("collision_or_ttc_lt", 1.0), ("collision_or_ttc_lt", 1.5)]
    for rule, tau in rules:
        ov = compute_overlap(old_by_model, rule, tau, base_cfg)
        ov["dataset"] = "v6b_frozen_base168"
        overlap_rows.append(ov)
    # Tonight new independent non-E (exclude E), shared base configs both models have >=5 runs
    ton_by_model = {"lead": collections.defaultdict(list), "vad": collections.defaultdict(list)}
    for r in indep_nonE:
        cfg = (r["v"], r["vp"], r["dt"])
        if cfg in base_cfg:
            ton_by_model[r["model"]][cfg].append({"collision": r["collision"] == 1,
                                                  "min_ttc": r["min_ttc"]})
    shared_ton = set(cfg for cfg in base_cfg
                     if len(ton_by_model["lead"].get(cfg, [])) >= 5 and
                     len(ton_by_model["vad"].get(cfg, [])) >= 5)
    for rule, tau in rules:
        ov = compute_overlap(ton_by_model, rule, tau, shared_ton) if shared_ton else {
            "rule": rule, "ttc_threshold_s": "" if tau is None else tau,
            "tau_alpha": 0.20, "common_cells": 0, "lead_high": 0,
            "vad_high": 0, "both_high": 0, "lead_only_high": 0,
            "vad_only_high": 0, "jaccard": "NA", "clear_one_sided_diff": 0,
            "both_low": 0, "contains_uncertain": 0}
        ov["dataset"] = "tonight_new_shared_base"
        overlap_rows.append(ov)
    # merged base 168 (historical + tonight non-E)
    merged_by_model = {"lead": collections.defaultdict(list), "vad": collections.defaultdict(list)}
    for m in ("lead", "vad"):
        for cfg in base_cfg:
            merged_by_model[m][cfg] = list(old_by_model[m].get(cfg, [])) + list(ton_by_model[m].get(cfg, []))
    for rule, tau in rules:
        ov = compute_overlap(merged_by_model, rule, tau, base_cfg)
        ov["dataset"] = "v6b_plus_tonight_merged_base168"
        overlap_rows.append(ov)
    write_csv(RES + "/model_overlap.csv", overlap_rows)

    # frozen 12 common high under V6B failure20 on base168
    def labels_for(pools_model, cfg, rule, tau, alpha=0.20):
        runs = pools_model.get(cfg, [])
        if not runs:
            return "N", 0, 0, None, None
        k = sum(fail_for_criterion(x["collision"], x["min_ttc"], rule, tau) for x in runs)
        n = len(runs); lo, hi = wilson(k, n)
        return label(k, n, alpha), k, n, lo, hi
    frozen12 = []
    for cfg in sorted(base_cfg):
        ll = labels_for(old_by_model["lead"], cfg, "collision_or_ttc_lt", 1.0)
        lv = labels_for(old_by_model["vad"], cfg, "collision_or_ttc_lt", 1.0)
        if ll[0] == "H" and lv[0] == "H":
            ml = labels_for(merged_by_model["lead"], cfg, "collision_or_ttc_lt", 1.0)
            mv = labels_for(merged_by_model["vad"], cfg, "collision_or_ttc_lt", 1.0)
            nl = labels_for(ton_by_model["lead"], cfg, "collision_or_ttc_lt", 1.0)
            nv = labels_for(ton_by_model["vad"], cfg, "collision_or_ttc_lt", 1.0)
            frozen12.append({"model_pair": "lead+vad", "v": "%.5f" % cfg[0],
                             "vp": "%.5f" % cfg[1], "dt": "%+.5f" % cfg[2],
                             "v6b_lead_label": ll[0], "v6b_lead_k_n": "%d/%d" % (ll[1], ll[2]),
                             "v6b_vad_label": lv[0], "v6b_vad_k_n": "%d/%d" % (lv[1], lv[2]),
                             "tonight_lead_n": nl[2], "tonight_lead_k": nl[1],
                             "tonight_vad_n": nv[2], "tonight_vad_k": nv[1],
                             "merged_lead_label": ml[0], "merged_lead_k_n": "%d/%d" % (ml[1], ml[2]),
                             "merged_vad_label": mv[0], "merged_vad_k_n": "%d/%d" % (mv[1], mv[2])})
    write_csv(RES + "/frozen12_before_after.csv", frozen12)

    # ---------- statistical confirmation (C1/C2 first 20) ----------
    contrasts = [
        ("C1_left_vs_mid", "C1_01", "C1_02", "C1"),
        ("C1_right_vs_mid", "C1_04", "C1_02", "C1"),
        ("C2_left_vs_mid", "C2_01", "C2_03", "C2"),
        ("C2_right_vs_mid", "C2_05", "C2_03", "C2"),
    ]
    def first20(t):
        rs = [r for r in indep_nonE if r["task"] == t and r["logical_repeat"] < 20]
        return sum(1 for r in rs if r["off_failure"] == 1), len(rs)
    stat_rows = []
    pvals = []
    for name, ta, tb, valley in contrasts:
        a, n1 = first20(ta); b, n2 = first20(tb)
        p = one_sided_fisher(a, n1, b, n2)
        pvals.append(p)
        d, lo, hi = diff_ci_newcombe(a, n1, b, n2)
        stat_rows.append({"comparison": name, "valley": valley,
                          "task_a": ta, "task_b": tb,
                          "k_a": a, "n_a": n1, "p_a": "%.5f" % (a / float(n1)) if n1 else "",
                          "k_b": b, "n_b": n2, "p_b": "%.5f" % (b / float(n2)) if n2 else "",
                          "diff_p_a_minus_p_b": "%.5f" % d if n1 and n2 else "",
                          "diff_ci95_lo": "%.5f" % lo if n1 and n2 else "",
                          "diff_ci95_hi": "%.5f" % hi if n1 and n2 else "",
                          "fisher_one_sided_p": "%.6g" % p,
                          "fisher_holm_p": "", "supported_after_holm": ""})
    adj = holm(pvals)
    for r, pa in zip(stat_rows, adj):
        r["fisher_holm_p"] = "%.6g" % pa
        r["supported_after_holm"] = int(pa < 0.05 and fnum(r["diff_p_a_minus_p_b"], 0) is not None
                                       and fnum(r["diff_p_a_minus_p_b"], 0) > 0)
    # exploratory extra contrasts (C1 7.0 etc)
    for name, ta, tb, valley in [("C1_explore_7p0_vs_6p5", "C1_03", "C1_02", "C1"),
                                 ("C1_explore_7p0_vs_7p5", "C1_04", "C1_03", "C1"),
                                 ("C2_explore_6p0_vs_6p5", "C2_02", "C2_03", "C2"),
                                 ("C2_explore_7p0_vs_6p5", "C2_04", "C2_03", "C2")]:
        a, n1 = first20(ta); b, n2 = first20(tb)
        p = one_sided_fisher(a, n1, b, n2)
        d, lo, hi = diff_ci_newcombe(a, n1, b, n2)
        stat_rows.append({"comparison": name, "valley": valley,
                          "task_a": ta, "task_b": tb, "k_a": a, "n_a": n1,
                          "p_a": "%.5f" % (a / float(n1)) if n1 else "",
                          "k_b": b, "n_b": n2, "p_b": "%.5f" % (b / float(n2)) if n2 else "",
                          "diff_p_a_minus_p_b": "%.5f" % d if n1 and n2 else "",
                          "diff_ci95_lo": "%.5f" % lo if n1 and n2 else "",
                          "diff_ci95_hi": "%.5f" % hi if n1 and n2 else "",
                          "fisher_one_sided_p": "%.6g" % p,
                          "fisher_holm_p": "exploratory_not_in_holm",
                          "supported_after_holm": ""})
    write_csv(RES + "/stats_confirmation.csv", stat_rows)
    c1_supported = all(r["supported_after_holm"] == 1 for r in stat_rows[:2])
    c2_supported = all(r["supported_after_holm"] == 1 for r in stat_rows[2:4])

    # ---------- readback audit ----------
    rb_rows = []
    for r in ledger:
        raw = r["raw"]
        if r["count_valid"] != 1:
            continue
        tr = tasks.get(r["task"], {})
        try:
            root = ET.parse(r["route_xml"]).getroot()
            gp = root.find(".//scenario/ghost_params")
            xmlv = {k: gp.attrib.get(k) for k in ("vref", "walker_speed", "delta_t", "tp", "t_approach", "seed")}
        except Exception:
            xmlv = {}
        def diff(a, b):
            if a is None or b is None:
                return ""
            return "%.8f" % abs(a - b)
        da = diff(r["vref_cmd"], float(xmlv.get("vref", "nan")))
        db = diff(r["dt_read"], float(xmlv.get("delta_t", "nan")))
        dc = diff(r["vp_read"], float(xmlv.get("walker_speed", "nan")))
        dd = diff(r["tp_read"], float(xmlv.get("tp", "nan")))
        rb_rows.append({
            "task": r["task"], "run_id": r["run_id"], "model": r["model"],
            "target_v": r["raw"].get("v_target"), "target_vp": r["raw"].get("vp"),
            "target_dt": r["raw"].get("delta_t_target"),
            "xml_vref": xmlv.get("vref", ""), "xml_vp": xmlv.get("walker_speed", ""),
            "xml_dt": xmlv.get("delta_t", ""), "xml_tp": xmlv.get("tp", ""),
            "xml_seed": xmlv.get("seed", ""), "manifest_seed": r["seed"],
            "summary_vref": r["raw"].get("vref_cmd_mps", ""),
            "summary_vp": r["raw"].get("walker_speed_mps", ""),
            "summary_dt": r["raw"].get("delta_t_target_s", ""),
            "summary_tp": r["raw"].get("tp_used_s", ""),
            "abs_diff_vref": da, "abs_diff_vp": dc, "abs_diff_dt": db, "abs_diff_tp": dd,
            "seed_match": int(str(xmlv.get("seed", "")) == str(r["seed"])),
        })
    write_csv(RES + "/readback_audit.csv", rb_rows)

    # ---------- C3L resolution + boundary diagnostics ----------
    c3l_rows = []
    for t in ["C3L_01", "C3L_02", "C3L_03", "C3L_04", "C3L_05"]:
        rs = [r for r in indep_nonE if r["task"] == t]
        if not rs:
            continue
        vals = sorted([r["v_hand"] for r in rs if r["v_hand"] is not None])
        if vals:
            q1 = vals[int(0.25 * (len(vals) - 1))]
            q3 = vals[int(0.75 * (len(vals) - 1))]
            med = st.median(vals)
        else:
            q1 = med = q3 = None
        k = sum(1 for r in rs if r["off_failure"] == 1); n = len(rs)
        c3l_rows.append({"task": t, "target_v": tasks[t]["v"],
                         "n": n, "k_failure": k,
                         "p_failure": "%.5f" % (k / float(n)),
                         "label": label(k, n),
                         "v_hand_median": "" if med is None else "%.5f" % med,
                         "v_hand_q1": "" if q1 is None else "%.5f" % q1,
                         "v_hand_q3": "" if q3 is None else "%.5f" % q3,
                         "v_hand_min": "" if not vals else "%.5f" % vals[0],
                         "v_hand_max": "" if not vals else "%.5f" % vals[-1],
                         "median_v_hand": med})
    # resolution sufficiency: medians non-increasing or IQR overlap
    meds = [r["median_v_hand"] for r in c3l_rows]
    resolution_ok = ""
    if all(x is not None for x in meds) and len(meds) >= 2:
        noninc = all(meds[i] < meds[i + 1] for i in range(len(meds) - 1))
        # adjacent IQR overlap
        overlap_adj = False
        for i in range(len(c3l_rows) - 1):
            a, b = c3l_rows[i], c3l_rows[i + 1]
            if fnum(a["v_hand_q3"], 0) is not None and fnum(b["v_hand_q1"], 0) is not None:
                if fnum(a["v_hand_q3"]) >= fnum(b["v_hand_q1"]):
                    overlap_adj = True
        resolution_ok = "distinct_increasing" if (noninc and not overlap_adj) else "resolution_insufficient"
    c3l_fields = ["task", "target_v", "n", "k_failure", "p_failure", "label",
                  "v_hand_median", "v_hand_q1", "v_hand_q3", "v_hand_min", "v_hand_max"]
    write_csv(RES + "/C3L_resolution.csv", [dict((k, v) for k, v in r.items() if k != "median_v_hand") for r in c3l_rows], fields=c3l_fields)

    c3v_rows = []
    for r in indep_nonE:
        if r["group"] != "C3V":
            continue
        c3v_rows.append({"task": r["task"], "dt": "%.5f" % r["dt"],
                         "n": 1, "k_failure": r["off_failure"],
                         "p_failure": r["off_failure"],
                         "release_lag": r["raw"].get("release_lag", ""),
                         "p_error": r["raw"].get("p_error", ""),
                         "release_plan": r["raw"].get("release_plan", ""),
                         "release_actual": r["raw"].get("release_actual", ""),
                         "p_plan": r["raw"].get("p_plan", ""),
                         "p_actual": r["raw"].get("p_actual", ""),
                         "release_speed": r["raw"].get("release_speed", ""),
                         "termination": r["termination"]})
    write_csv(RES + "/C3V_boundary_runs.csv", c3v_rows)
    # C3V summary actual release ticks by dt
    c3v_sum = []
    for t in ["C3V_01", "C3V_02", "C3V_03", "C3V_04", "C3V_05", "C3V_06"]:
        rs = [r for r in indep_nonE if r["task"] == t]
        if not rs:
            continue
        pl = [fnum(r["raw"].get("release_plan")) for r in rs if fnum(r["raw"].get("release_plan")) is not None]
        ac = [fnum(r["raw"].get("release_actual")) for r in rs if fnum(r["raw"].get("release_actual")) is not None]
        pe = [abs(r["p_error"]) for r in rs if r["p_error"] is not None]
        rl = [abs(r["rel_lag"]) for r in rs if r["rel_lag"] is not None]
        c3v_sum.append({"task": t, "dt": tasks[t]["dt"], "n": len(rs),
                        "k_failure": sum(1 for r in rs if r["off_failure"] == 1),
                        "release_lag_mean_abs": ("%.4f" % (sum(rl) / len(rl))) if rl else "",
                        "release_lag_max_abs": ("%.4f" % max(rl)) if rl else "",
                        "p_error_mean_abs": ("%.4f" % (sum(pe) / len(pe))) if pe else "",
                        "p_error_max_abs": ("%.4f" % max(pe)) if pe else "",
                        "release_plan_mean": ("%.4f" % (sum(pl) / len(pl))) if pl else "",
                        "release_actual_mean": ("%.4f" % (sum(ac) / len(ac))) if ac else ""})
    write_csv(RES + "/C3V_resolution.csv", c3v_sum)

    # A2 error audit + trajectory examples
    a2_rows = []
    for r in valid_attempts:
        if r["group"] != "A2":
            continue
        if not r["collision"]:
            fo = r["min_ttc"]; fr = r["min_ttc_ref"]
            finite_both = fo is not None and fr is not None and not math.isinf(fo) and not math.isinf(fr)
            a2_rows.append({"task": r["task"], "model": r["model"], "v": r["v"],
                            "vp": r["vp"], "dt": r["dt"], "run_id": r["run_id"],
                            "min_ttc_off": r["raw"].get("minimum_ttc_off_s"),
                            "min_ttc_ref": r["raw"].get("minimum_ttc_ref_s"),
                            "finite_both": int(finite_both),
                            "abs_err": ("%.5f" % abs(fo - fr)) if finite_both else "",
                            "off_failure": r["off_failure"], "ref_failure": r["ref_failure"],
                            "ttc_agree": r["ttc_agree"]})
    write_csv(RES + "/A2_error_audit.csv", a2_rows)

    # trajectory examples: pick up to 4 configs with both failure and safe tonight
    by_cfg = collections.defaultdict(list)
    for r in indep_nonE:
        by_cfg[(r["model"], r["v"], r["vp"], r["dt"])].append(r)
    ex_cfgs = []
    for key, rs in sorted(by_cfg.items()):
        fails = [r for r in rs if r["off_failure"] == 1]
        safes = [r for r in rs if r["off_failure"] == 0]
        if fails and safes:
            ex_cfgs.append((key, fails, safes))
    # prefer C1/C2/D1 then others, limit 4
    def prio(item):
        key = item[0]
        grp = item[1][0]["group"] if item[1] else "Z"
        order = {"C1": 0, "C2": 1, "D1": 2, "D3": 3, "C3L": 4, "C3V": 5}.get(grp, 9)
        return (order, key)
    ex_cfgs.sort(key=prio)
    ex_meta = []
    ex_traces = []
    selected_runs = []
    for key, fails, safes in ex_cfgs[:4]:
        f_run = sorted(fails, key=lambda r: r["logical_repeat"])[0]
        s_run = sorted(safes, key=lambda r: r["logical_repeat"])[0]
        for tagrun, rr in (("failure", f_run), ("safe", s_run)):
            selected_runs.append(rr)
            try:
                summ = json.load(open(os.path.join(rr["out_dir"], "summary.json")))
            except Exception:
                summ = {}
            ex_meta.append({
                "case_id": "%s_%s_%s_%s" % (key[0], key[1], key[2], key[3]),
                "outcome": tagrun, "model": key[0], "v": key[1], "vp": key[2], "dt": key[3],
                "run_id": rr["run_id"], "task": rr["task"], "seed": rr["seed"],
                "collision": rr["collision"], "off_failure": rr["off_failure"],
                "min_ttc_s": rr["raw"].get("minimum_ttc_off_s"),
                "ref_min_ttc_s": rr["raw"].get("minimum_ttc_ref_s"),
                "termination_reason": rr["termination"],
                "min_distance_m": rr["raw"].get("min_distance_m", ""),
                "min_distance_time_s": rr["raw"].get("min_distance_time_s", ""),
                "t_handover_s": rr["raw"].get("t_handover", ""),
                "v_at_handover": rr["raw"].get("v_at_handover", ""),
                "release_lag": rr["raw"].get("release_lag", ""),
                "p_time_error_s": rr["raw"].get("p_error", ""),
                "brake_onset_time_s": summ.get("brake_onset_s", summ.get("brake_onset_time_s", "")),
                "max_decel_mps2": summ.get("max_decel_mps2", ""),
                "visible_time_s": summ.get("visible_time_s", ""),
            })
            # save downsampled trace for reproducibility (every frame, t from handover-0.2)
            try:
                with open(os.path.join(rr["out_dir"], "trace.jsonl")) as fh:
                    frs = [json.loads(l) for l in fh if l.strip()]
            except Exception:
                frs = []
            for fr in frs:
                ex_traces.append({
                    "case_id": "%s_%s_%s_%s" % (key[0], key[1], key[2], key[3]),
                    "outcome": tagrun, "run_id": rr["run_id"],
                    "t": fr.get("t"), "phase": fr.get("phase"),
                    "ego_x": fr.get("ego_x"), "ego_y": fr.get("ego_y"),
                    "ego_speed": fr.get("ego_speed"),
                    "walker_x": fr.get("walker_x"), "walker_y": fr.get("walker_y"),
                    "walker_speed": fr.get("walker_speed"),
                    "dist_ego_walker": fr.get("dist_ego_walker"),
                    "released": fr.get("released"),
                    "throttle": fr.get("applied_throttle"),
                    "brake": fr.get("applied_brake"),
                    "min_ttc_s": rr["raw"].get("minimum_ttc_off_s"),
                })
    write_csv(RES + "/trajectory_examples_meta.csv", ex_meta)
    write_csv(RES + "/trajectory_examples_traces.csv", ex_traces)

    # E batch rows into sensitivity.csv + random batch sensitivity
    for b in f4_rows:
        if b["batch"] in ("E_fixed", "E_newseed", "C_first20", "C_topup_U",
                          "historical_V6B", "all_tonight_independent_nonE"):
            sens_rows.append({"section": "batch_sensitivity", "dataset": "tonight_new",
                              "geometry": "measured_offset", "criterion": "collision_or_ttc_lt",
                              "ttc_threshold_s": 1.0, "alpha": "0.20",
                              "n_cells": "", "n_H": b["k_failure"], "n_U": b["n_valid_logical"],
                              "n_L": b["k_collision"],
                              "notes": "batch=%s p=%s CI=[%s,%s] label=%s" % (
                                  b["batch"], b["p_failure"], b["wilson_lo"], b["wilson_hi"], b["label"])})
    write_csv(RES + "/sensitivity.csv", sens_rows)

    # ---------- summary JSON ----------
    f1_c1 = [r for r in f1v if r["valley"] == "C1"]
    f1_c2 = [r for r in f1v if r["valley"] == "C2"]
    final_next_rows = read_csv(WORK + "/next.csv")
    remaining_next_valid = sum(int(r.get("next_valid", 0)) for r in final_next_rows)
    complete_remaining = []
    for r in final_next_rows:
        t = r["task"]; s = stats_off[t]
        target = s.get("target", tasks[t]["initial_valid"])
        complete_remaining.append({"task": t, "group": r["group"],
                                   "next_valid": int(r["next_valid"]),
                                   "new_done": s["n"], "new_valid_target": target,
                                   "rule": r.get("rule", "")})
    # top 5 points worth supplementing: remaining queue rows prioritized by next_valid and key groups
    top5 = sorted(complete_remaining, key=lambda x: (x["group"] not in ("C1", "C2", "D1", "D3", "D2", "D2R", "D4", "X1", "X2"), x["next_valid"]))[:5]
    summary = {
        "generated_at": datetime_now(),
        "n_attempts": n_attempts, "n_valid_logical": n_valid,
        "n_invalid_attempts": n_invalid,
        "n_valid_nonE": len(indep_nonE),
        "n_E_fixed": len(e_fixed), "n_E_newseed": len(e_new),
        "n_valid_controller": sum(1 for r in ledger if r["valid_controller"] == 1),
        "n_ttc_quality_ok": sum(1 for r in ledger if r["ttc_quality"] == "ok"),
        "n_label_disagreements": sum(1 for r in indep_attempts if r["ttc_agree"] == 0),
        "n_tasks_with_runs": len(stats_off) - sum(1 for t in stats_off if stats_off[t]["n"] == 0),
        "tasks_with_runs": sum(1 for tr in task_rows if stats_off[tr["task"]]["n"] > 0),
        "tasks_complete_settled": sum(1 for tr in task_rows if stats_off[tr["task"]].get("settled") == 1 and stats_off[tr["task"]]["n"] > 0),
        "task_stats": {tr["task"]: {k: stats_off[tr["task"]][k] for k in ("n", "k", "p", "lo", "hi", "label", "settled", "target")} for tr in task_rows},
        "route_conclusions": route_conclusions,
        "triggers": triggers,
        "n_ttc_ref_label_changed_tasks": n_label_changed,
        "ttc_crosstab": cross_rows,
        "statistics": stat_rows,
        "c1_supported_valley": bool(c1_supported),
        "c2_supported_valley": bool(c2_supported),
        "f1_prefix": f1_rows,
        "f1_valley": f1v,
        "f1_bootstrap": boot_rows,
        "f1_bootstrap_valley": boot_valley,
        "f2_resolution": f2_rows,
        "f3_monotonic": mono,
        "geometry_flip_points": flip_rows,
        "c3l_resolution": {"rows": [{k: v for k, v in r.items() if k != "median_v_hand"} for r in c3l_rows],
                           "resolution_flag": resolution_ok},
        "c3v_summary": c3v_sum,
        "E_repeatability": e_rows,
        "model_overlap": overlap_rows,
        "frozen12": frozen12,
        "remaining_next_valid": remaining_next_valid,
        "remaining_rows": complete_remaining,
        "top5_suggested_points": top5,
        "readback_audit": {
            "n_runs_checked": len(rb_rows),
            "max_abs_diff_vref": max([fnum(r["abs_diff_vref"], 0.0) or 0.0 for r in rb_rows], default=0.0),
            "max_abs_diff_vp": max([fnum(r["abs_diff_vp"], 0.0) or 0.0 for r in rb_rows], default=0.0),
            "max_abs_diff_dt": max([fnum(r["abs_diff_dt"], 0.0) or 0.0 for r in rb_rows], default=0.0),
            "max_abs_diff_tp": max([fnum(r["abs_diff_tp"], 0.0) or 0.0 for r in rb_rows], default=0.0),
            "all_seed_match": all(r["seed_match"] == 1 for r in rb_rows if rb_rows),
        },
        "f4_batches": f4_rows,
    }
    with open(RES + "/summary.json", "w") as fh:
        json.dump(summary, fh, indent=1, default=str)
    print("analysis done: valid", n_valid, "attempts", n_attempts, "invalid", n_invalid)
    print("route conclusions:", json.dumps(route_conclusions, indent=1))
    print("triggers:", json.dumps({k: v for k, v in triggers.items() if k != "X2_pairs"}))
    print("c1/c2 supported:", c1_supported, c2_supported)


def datetime_now():
    import datetime
    return datetime.datetime.now().strftime("%Y-%m-%dT%H:%M:%S")


if __name__ == "__main__":
    main()
