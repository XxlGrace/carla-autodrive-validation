#!/usr/bin/env python3
"""Analyze V9 attempts: complete pairs, by-case Wilson H/L/U, ON/OFF paired counts and contrasts."""
import argparse, csv, json, math, os, sys
from collections import defaultdict, OrderedDict

CASES = OrderedDict([
    ("A1", {"model": "vad", "v": "7.50000", "vp": "1.50000", "dt": "-0.750", "ref": "B1_VAD_01"}),
    ("A2", {"model": "vad", "v": "7.50000", "vp": "1.50000", "dt": "-0.250", "ref": "B1_VAD_02"}),
    ("A3", {"model": "vad", "v": "7.50000", "vp": "1.50000", "dt": "+1.750", "ref": "B1_VAD_03"}),
    ("B1", {"model": "lead", "v": "7.53125", "vp": "1.50000", "dt": "-1.000", "ref": "B2_LEAD_01"}),
    ("B2", {"model": "lead", "v": "7.56250", "vp": "1.50000", "dt": "-1.000", "ref": "B2_LEAD_02"}),
])
Z = 1.959963984540054
ALPHA = 0.20


def wilson(k, n, z=Z):
    if n <= 0:
        return 0.0, 0.0, 0.0
    p = k / float(n)
    den = 1.0 + z * z / n
    center = (p + z * z / (2 * n)) / den
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return max(0.0, center - half), min(1.0, center + half), p


def hlu(k, n):
    lo, hi, p = wilson(k, n)
    if lo >= ALPHA:
        return "H"
    if hi < ALPHA:
        return "L"
    return "U"


def exact_mcnemar(b, c):
    # two-sided exact binomial on discordant pairs; b=ON-only fail, c=OFF-only fail
    n = b + c
    if n == 0:
        return 1.0
    tail = sum(math.comb(n, i) for i in range(0, min(b, c) + 1)) / (2.0 ** n)
    return min(1.0, 2.0 * tail)


def fnum(x, d=None):
    try:
        if x is None or x == "":
            return d
        return float(x)
    except Exception:
        return d


def inum(x, d=0):
    try:
        if x is None or x == "":
            return d
        return int(float(x))
    except Exception:
        return d


def load_attempts(path):
    rows = list(csv.DictReader(open(path)))
    for r in rows:
        for k in ("seed", "seed_index", "attempt"):
            r[k] = inum(r.get(k))
        for k in ("count_valid", "valid", "failure_ttc", "collision_pedestrian",
                  "old_joint_failure_collision_or_ttc", "bg_max_extra_vehicles",
                  "bg_off_violation", "bg_event_dynamic_spawn_count",
                  "bg_event_parked_spawned_count", "lead_at_handover"):
            r[k + "_i"] = inum(r.get(k))
    return rows


def select_formal(rows):
    """One best valid attempt per (case, seed, condition); formal attempts only."""
    formal = [r for r in rows if r.get("phase") in ("main", "retry", "backup")]
    chosen = {}
    for r in formal:
        if r["count_valid_i"] != 1:
            continue
        key = (r["case_id"], r["seed"], r["traffic_condition"])
        # prefer main > retry > backup; if duplicate choose earliest phase priority
        pri = {"main": 0, "retry": 1, "backup": 2}.get(r.get("phase"), 9)
        if key not in chosen or pri < chosen[key][0]:
            chosen[key] = (pri, r)
    # collect all valid attempts too for unpaired reporting
    all_valid = defaultdict(list)
    for r in formal:
        if r["count_valid_i"] == 1:
            all_valid[(r["case_id"], r["seed"], r["traffic_condition"])].append(r)
    return {k: v[1] for k, v in chosen.items()}, all_valid


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--attempts", required=True)
    ap.add_argument("--outdir", required=True)
    args = ap.parse_args()
    os.makedirs(args.outdir, exist_ok=True)
    rows = load_attempts(args.attempts)
    selected, all_valid = select_formal(rows)
    # build eligible pairs per case: seeds with valid ON and OFF
    pairs_by_case = OrderedDict()
    unpaired_valid = []
    for cid in CASES:
        ons = {s for (c, s, cond) in selected if c == cid and cond == "ON"}
        offs = {s for (c, s, cond) in selected if c == cid and cond == "OFF"}
        common = sorted(ons & offs)
        pairs_by_case[cid] = common
        for cond, sset in (("ON", ons), ("OFF", offs)):
            other = offs if cond == "ON" else ons
            for s in sorted(sset - other):
                r = selected[(cid, s, cond)]
                unpaired_valid.append({"case_id": cid, "seed": s, "condition": cond,
                                       "run_id": r["run_id"], "phase": r["phase"],
                                       "reason": "counterpart_invalid_or_missing"})
    # save selected pairs table and unpaired
    pair_fields = ["case_id", "model", "seed", "on_run_id", "off_run_id",
                   "on_failure", "off_failure", "on_min_ttc_s", "off_min_ttc_s",
                   "on_collision", "off_collision", "on_old_joint", "off_old_joint",
                   "on_lead_at_handover", "off_lead_at_handover",
                   "on_max_extra_vehicles", "off_max_extra_vehicles", "pair_outcome"]
    pair_rows = []
    by_case_rows = []
    paired_rows = []
    summary = {"cases": {}, "contrasts": {}, "background": {}, "unpaired_valid": unpaired_valid}
    for cid, meta in CASES.items():
        seeds = pairs_by_case[cid]
        pair_data = []
        for s in seeds:
            on = selected[(cid, s, "ON")]
            off = selected[(cid, s, "OFF")]
            pair_rows.append({
                "case_id": cid, "model": meta["model"], "seed": s,
                "on_run_id": on["run_id"], "off_run_id": off["run_id"],
                "on_failure": on["failure_ttc"], "off_failure": off["failure_ttc"],
                "on_min_ttc_s": on["minimum_ttc_s"], "off_min_ttc_s": off["minimum_ttc_s"],
                "on_collision": on["collision_pedestrian"], "off_collision": off["collision_pedestrian"],
                "on_old_joint": on["old_joint_failure_collision_or_ttc"],
                "off_old_joint": off["old_joint_failure_collision_or_ttc"],
                "on_lead_at_handover": on["lead_at_handover"],
                "off_lead_at_handover": off["lead_at_handover"],
                "on_max_extra_vehicles": on["bg_max_extra_vehicles"],
                "off_max_extra_vehicles": off["bg_max_extra_vehicles"],
                "pair_outcome": ("ON_only_fail" if on["failure_ttc_i"] and not off["failure_ttc_i"]
                                 else "OFF_only_fail" if off["failure_ttc_i"] and not on["failure_ttc_i"]
                                 else "both_fail" if on["failure_ttc_i"] and off["failure_ttc_i"]
                                 else "both_safe"),
            })
            pair_data.append((s, on, off))
        for cond, col in (("ON", "on_failure"), ("OFF", "off_failure")):
            k = sum(int(pd[1 if cond == "ON" else 2]["failure_ttc_i"]) for pd in pair_data)
            n = len(pair_data)
            lo, hi, p = wilson(k, n)
            coll = sum(int(pd[1 if cond == "ON" else 2]["collision_pedestrian_i"]) for pd in pair_data)
            old = sum(int(pd[1 if cond == "ON" else 2]["old_joint_failure_collision_or_ttc_i"]) for pd in pair_data)
            by_case_rows.append({
                "case_id": cid, "model": meta["model"], "v_target": meta["v"],
                "vp": meta["vp"], "delta_t_target": meta["dt"], "reference_task": meta["ref"],
                "traffic_condition": cond, "background_mode": "default" if cond == "ON" else "off",
                "n": n, "k_failure_ttc": k, "failure_rate": p,
                "wilson95_low": lo, "wilson95_high": hi, "label_hlU": hlu(k, n),
                "k_collision_diagnostic": coll, "k_old_joint_diagnostic": old,
                "failure_rate_pct": round(100.0 * p, 2),
                "wilson_low_pct": round(100.0 * lo, 2), "wilson_high_pct": round(100.0 * hi, 2),
            })
        n = len(pair_data)
        b = sum(1 for pd in pair_data if pd[1]["failure_ttc_i"] and not pd[2]["failure_ttc_i"])
        c = sum(1 for pd in pair_data if pd[2]["failure_ttc_i"] and not pd[1]["failure_ttc_i"])
        bothf = sum(1 for pd in pair_data if pd[1]["failure_ttc_i"] and pd[2]["failure_ttc_i"])
        boths = sum(1 for pd in pair_data if not pd[1]["failure_ttc_i"] and not pd[2]["failure_ttc_i"])
        k_on = sum(pd[1]["failure_ttc_i"] for pd in pair_data)
        k_off = sum(pd[2]["failure_ttc_i"] for pd in pair_data)
        paired_rows.append({
            "section": "paired_case", "row_id": cid, "model": meta["model"],
            "case_a": cid, "case_b": "", "n_pairs": n,
            "on_only_fail": b, "off_only_fail": c, "both_fail": bothf, "both_safe": boths,
            "on_k": k_on, "off_k": k_off,
            "off_minus_on_pp": round(100.0 * (k_off - k_on) / n, 2) if n else "",
            "mcnemar_exact_p": round(exact_mcnemar(b, c), 6) if n else "",
            "on_rate_a": "", "on_rate_b": "", "on_diff_pp": "",
            "off_rate_a": "", "off_rate_b": "", "off_diff_pp": "",
            "off_minus_on_diff_pp": "",
            "note": "complete paired seeds: %s" % ",".join(str(pd[0]) for pd in pair_data),
        })
        summary["cases"][cid] = {
            "model": meta["model"], "n_pairs": n, "seeds": seeds,
            "ON": {"k": k_on, "n": n, "rate": k_on / n if n else None,
                   "wilson": list(wilson(k_on, n)), "label": hlu(k_on, n)},
            "OFF": {"k": k_off, "n": n, "rate": k_off / n if n else None,
                    "wilson": list(wilson(k_off, n)), "label": hlu(k_off, n)},
            "paired": {"on_only_fail": b, "off_only_fail": c, "both_fail": bothf,
                       "both_safe": boths, "off_minus_on_pp": (100.0 * (k_off - k_on) / n if n else None),
                       "mcnemar_exact_p": exact_mcnemar(b, c)},
        }
    # contrasts using common seeds between the two configurations
    contrasts = [("A2-A1", "A2", "A1"), ("A2-A3", "A2", "A3"), ("B1-B2", "B1", "B2")]
    for name, ca, cb in contrasts:
        common = sorted(set(pairs_by_case[ca]) & set(pairs_by_case[cb]))
        out = {"n_pairs": len(common), "seeds": common}
        for cond in ("ON", "OFF"):
            ka = sum(selected[(ca, s, cond)]["failure_ttc_i"] for s in common)
            kb = sum(selected[(cb, s, cond)]["failure_ttc_i"] for s in common)
            n = len(common)
            ra = ka / n if n else None
            rb = kb / n if n else None
            diff = round(100.0 * (ra - rb), 2) if n else None
            out[cond] = {"k_a": ka, "k_b": kb, "n": n, "rate_a": ra, "rate_b": rb,
                         "diff_pp": diff, "label_a": hlu(ka, n), "label_b": hlu(kb, n)}
        if out["ON"]["diff_pp"] is not None and out["OFF"]["diff_pp"] is not None:
            out["off_minus_on_diff_pp"] = round(out["OFF"]["diff_pp"] - out["ON"]["diff_pp"], 2)
        else:
            out["off_minus_on_diff_pp"] = None
        out["note"] = "full eligible seed sets: %s=%d, %s=%d; common=%d" % (
            ca, len(pairs_by_case[ca]), cb, len(pairs_by_case[cb]), len(common))
        paired_rows.append({
            "section": "contrast", "row_id": name,
            "model": CASES[ca]["model"], "case_a": ca, "case_b": cb,
            "n_pairs": len(common),
            "on_only_fail": "", "off_only_fail": "", "both_fail": "", "both_safe": "",
            "on_k": "", "off_k": "",
            "off_minus_on_pp": "", "mcnemar_exact_p": "",
            "on_rate_a": out["ON"]["rate_a"], "on_rate_b": out["ON"]["rate_b"],
            "on_diff_pp": out["ON"]["diff_pp"],
            "off_rate_a": out["OFF"]["rate_a"], "off_rate_b": out["OFF"]["rate_b"],
            "off_diff_pp": out["OFF"]["diff_pp"],
            "off_minus_on_diff_pp": out["off_minus_on_diff_pp"],
            "note": out["note"],
        })
        summary["contrasts"][name] = out
    # background verification summary from selected pairs + all formal attempts
    formal = [r for r in rows if r.get("phase") in ("main", "retry", "backup")]
    off_formal = [r for r in formal if r["traffic_condition"] == "OFF"]
    on_formal = [r for r in formal if r["traffic_condition"] == "ON"]
    bgsum = {
        "formal_attempts": len(formal),
        "formal_valid": sum(r["count_valid_i"] for r in formal),
        "trial_attempts": sum(1 for r in rows if r.get("phase") == "trial"),
        "off_runs": len(off_formal),
        "off_all_valid": sum(r["count_valid_i"] for r in off_formal),
        "off_max_extra_vehicles": max([r["bg_max_extra_vehicles_i"] for r in off_formal], default=0),
        "off_any_extra_or_spawn": sum(1 for r in off_formal if r["bg_max_extra_vehicles_i"] > 0 or r["bg_off_violation_i"] or r["bg_event_dynamic_spawn_count_i"] > 0 or r["bg_event_parked_spawned_count_i"] > 0),
        "off_total_bg_frames": sum(inum(r.get("bg_frames_audit")) for r in off_formal),
        "off_total_dynamic_spawns": sum(r["bg_event_dynamic_spawn_count_i"] for r in off_formal),
        "off_total_parked_spawns": sum(r["bg_event_parked_spawned_count_i"] for r in off_formal),
        "off_max_static_mesh_count": max([inum(r.get("bg_max_static_prop_mesh_count_off")) for r in off_formal], default=0),
        "on_runs": len(on_formal),
        "on_valid": sum(r["count_valid_i"] for r in on_formal),
        "on_runs_with_background": sum(1 for r in on_formal if r["bg_max_extra_vehicles_i"] > 0),
        "on_mean_max_extra_vehicles": (sum(r["bg_max_extra_vehicles_i"] for r in on_formal) / len(on_formal) if on_formal else None),
        "on_max_extra_vehicles": max([r["bg_max_extra_vehicles_i"] for r in on_formal], default=0),
        "on_total_dynamic_spawns": sum(r["bg_event_dynamic_spawn_count_i"] for r in on_formal),
        "on_total_parked_spawns": sum(r["bg_event_parked_spawned_count_i"] for r in on_formal),
        "on_runs_with_lead_at_handover": sum(1 for r in on_formal if r["lead_at_handover_i"] == 1),
        "on_lead_at_handover_denom": sum(1 for r in on_formal if r.get("lead_at_handover") != ""),
        "on_max_static_mesh_count": max([inum(r.get("bg_max_static_prop_mesh_count")) for r in on_formal], default=0),
    }
    def vals(rows, key):
        out = []
        for r in rows:
            try:
                if r.get(key) not in (None, ""):
                    out.append(float(r[key]))
            except Exception:
                pass
        return out
    on_valid = [r for r in on_formal if r["count_valid_i"] == 1]
    off_valid = [r for r in off_formal if r["count_valid_i"] == 1]
    lg = vals(on_valid, "lead_gap_at_handover_m")
    mlg = vals(on_valid, "min_lead_gap_observation_m")
    fe = vals(on_valid, "first_ego_brake_time_s")
    fl = vals(on_valid, "first_lead_brake_time_s")
    bgsum.update({
        "on_lead_at_handover_count": sum(1 for r in on_valid if r["lead_at_handover_i"] == 1),
        "on_lead_gap_at_handover_mean_m": (sum(lg)/len(lg) if lg else None),
        "on_lead_gap_at_handover_min_m": (min(lg) if lg else None),
        "on_lead_gap_at_handover_max_m": (max(lg) if lg else None),
        "on_min_lead_gap_observation_mean_m": (sum(mlg)/len(mlg) if mlg else None),
        "on_min_lead_gap_observation_min_m": (min(mlg) if mlg else None),
        "on_first_ego_brake_time_mean_s": (sum(fe)/len(fe) if fe else None),
        "on_first_lead_brake_time_mean_s": (sum(fl)/len(fl) if fl else None),
        "off_lead_at_handover_count": sum(1 for r in off_valid if r["lead_at_handover_i"] == 1),
    })
    summary["background"] = bgsum
    # write CSVs
    def write_csv(name, fields, data):
        p = os.path.join(args.outdir, name)
        os.makedirs(os.path.dirname(p), exist_ok=True)
        with open(p, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=fields, extrasaction="ignore")
            w.writeheader()
            w.writerows(data)
    write_csv("by_case.csv", list(by_case_rows[0].keys()), by_case_rows)
    pf = ["section", "row_id", "model", "case_a", "case_b", "n_pairs", "on_only_fail",
          "off_only_fail", "both_fail", "both_safe", "on_k", "off_k", "off_minus_on_pp",
          "mcnemar_exact_p", "on_rate_a", "on_rate_b", "on_diff_pp", "off_rate_a",
          "off_rate_b", "off_diff_pp", "off_minus_on_diff_pp", "note"]
    write_csv("paired.csv", pf, paired_rows)
    write_csv("main_pairs_v9.csv", pair_fields, pair_rows)
    if unpaired_valid:
        write_csv("unpaired_valid_v9.csv", list(unpaired_valid[0].keys()), unpaired_valid)
    # attempts summary / background verification table
    bg_fields = ["run_id", "case_id", "model", "traffic_condition", "background_mode", "seed",
                 "phase", "attempt", "count_valid", "valid", "invalid_reason", "ttc_quality",
                 "termination_reason", "bg_frames_audit", "bg_max_extra_vehicles",
                 "bg_max_static_prop_mesh_count", "bg_max_static_prop_mesh_count_off",
                 "bg_event_background_behavior_added", "bg_event_background_behavior_skipped",
                 "bg_event_dynamic_spawn_count", "bg_event_parked_spawned_count",
                 "bg_event_parked_spawn_skipped", "bg_event_parked_loop_skipped",
                 "bg_event_parked_spawn_call_default",
                 "bg_off_violation", "eval_meta_mode_arg", "eval_meta_mode_env",
                 "eval_meta_modules_under_v9", "bg_switch_evidence_ok", "bg_audit_ok",
                 "bg_violation_reason", "lead_at_handover", "lead_gap_at_handover_m",
                 "min_lead_gap_observation_m", "first_ego_brake_time_s",
                 "first_lead_brake_time_s", "out_dir"]
    write_csv("background_verification_v9.csv", bg_fields, rows)
    trials = [r for r in rows if r.get("phase") == "trial"]
    if trials:
        tf = ["run_id", "case_id", "model", "traffic_condition", "background_mode", "seed",
              "summary_ok", "valid", "count_valid", "invalid_reason", "ttc_quality",
              "failure_ttc", "collision_pedestrian", "termination_reason",
              "t_handover", "release_actual", "p_actual", "release_lag", "p_error",
              "bg_frames_audit", "bg_max_extra_vehicles", "bg_max_static_prop_mesh_count",
              "bg_event_background_behavior_added", "bg_event_background_behavior_skipped",
              "bg_event_dynamic_spawn_count", "bg_event_parked_spawned_count",
              "bg_event_parked_spawn_skipped", "bg_event_parked_loop_skipped",
              "eval_meta_mode_arg", "eval_meta_mode_env", "bg_switch_evidence_ok",
              "bg_audit_ok", "bg_violation_reason", "capture_dir", "out_dir"]
        write_csv("trials_v9.csv", tf, trials)
    with open(os.path.join(args.outdir, "analysis_summary.json"), "w") as fh:
        json.dump(summary, fh, indent=2)
    print(json.dumps({"by_case_n": len(by_case_rows), "pairs": {k: len(v) for k, v in pairs_by_case.items()},
                      "unpaired": len(unpaired_valid), "background": bgsum}, indent=2))


if __name__ == "__main__":
    main()
