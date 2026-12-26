#!/usr/bin/env python3
"""Collect V9 attempts into a per-run ledger with paper TTC label and background audit."""
import argparse, csv, json, math, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import score_v9 as S

FIELDS = [
    "version", "case_id", "reference_task", "reference_k", "reference_n", "model",
    "v_target", "vp", "delta_t_target", "tp", "t_approach", "seed", "seed_index",
    "seed_role", "traffic_condition", "background_mode", "pair_id", "pair_order",
    "phase", "attempt", "run_id", "route_xml", "out_dir", "capture_dir", "config_key",
    "summary_ok", "valid_protocol", "valid", "invalid_reason", "count_valid",
    "handover_ok", "t_handover", "v_at_handover", "d_at_handover", "yaw_at_handover",
    "t_approach_actual", "init_speed_error", "init_position_error", "init_heading_error",
    "approach_time_error", "lateral_at_handover", "init_collision",
    "release_plan", "release_actual", "release_lag", "release_clamped", "release_speed",
    "d_at_release", "p_plan", "p_actual", "p_error", "v_at_p", "post_handover_override_count",
    "min_distance_m", "min_distance_time_s", "passed", "early_clear",
    "termination_reason", "termination_time", "num_records", "vref_cmd_mps",
    "delta_t_target_s", "walker_speed_mps", "tp_used_s", "t0_s", "wall_s",
    "scorer_version", "ttc_threshold_s", "ttc_strict_lt", "geometry_ego_hl",
    "geometry_ego_hw", "geometry_ped_r", "ttc_quality", "minimum_ttc_s",
    "minimum_ttc_time_s", "minimum_ttc_frame", "first_ttc_lt_1_s",
    "duration_ttc_lt_1_s", "ttc_window_frames", "ttc_window_start_t", "ttc_window_end_t",
    "failure_ttc", "collision_pedestrian", "collision_other", "collision_any",
    "collision_first_object", "collision_first_time",
    "old_joint_failure_collision_or_ttc",
    "background_mode_summary", "bg_frames_audit", "bg_max_extra_vehicles",
    "bg_max_static_prop_mesh_count", "bg_max_static_prop_mesh_count_off",
    "bg_extra_ids_seen_count", "bg_static_ids_seen_count", "bg_off_violation",
    "bg_event_background_behavior_added", "bg_event_background_behavior_skipped",
    "bg_event_dynamic_spawn_events", "bg_event_dynamic_spawn_count",
    "bg_event_parked_spawned_events", "bg_event_parked_spawned_count",
    "bg_event_parked_spawn_skipped", "bg_event_parked_loop_skipped",
    "bg_event_parked_spawn_call_default",
    "eval_meta_found", "eval_meta_mode_arg", "eval_meta_mode_env",
    "eval_meta_evaluator_script", "eval_meta_route_scenario_module",
    "eval_meta_background_activity_module", "eval_meta_scenario_manager_module",
    "eval_meta_modules_under_v9", "bg_switch_expected", "bg_switch_evidence_ok",
    "bg_audit_ok", "bg_violation_reason",
    "lead_at_handover", "lead_gap_at_handover_m", "lead_speed_at_handover_mps",
    "lead_brake_at_handover", "observation_frames", "lead_present_any_observation",
    "same_lane_lead_frames", "min_lead_gap_observation_m", "min_lead_gap_time_s",
    "first_ego_brake_time_s", "first_ego_brake_after_handover_s",
    "first_lead_brake_time_s", "max_extra_vehicles_observation",
    "static_mesh_max_observation",
]


def fnum(x, d=None):
    try:
        if x is None or x == "":
            return d
        return float(x)
    except Exception:
        return d


def fmt(x, nd=9):
    if x is None or x == "":
        return ""
    try:
        xf = float(x)
    except Exception:
        return str(x)
    if math.isinf(xf):
        return "inf"
    return ("%." + str(nd) + "f") % xf


def read_jsonl(path):
    out = []
    try:
        for line in open(path):
            try:
                out.append(json.loads(line))
            except Exception:
                pass
    except Exception:
        pass
    return out


AUDIT_KEYS = [
    "bg_frames_audit", "bg_max_extra_vehicles", "bg_max_static_prop_mesh_count",
    "bg_max_static_prop_mesh_count_off", "bg_extra_ids_seen_count",
    "bg_static_ids_seen_count", "bg_off_violation",
    "bg_event_background_behavior_added", "bg_event_background_behavior_skipped",
    "bg_event_dynamic_spawn_events", "bg_event_dynamic_spawn_count",
    "bg_event_parked_spawned_events", "bg_event_parked_spawned_count",
    "bg_event_parked_spawn_skipped", "bg_event_parked_loop_skipped",
    "bg_event_parked_spawn_call_default",
    "eval_meta_found", "eval_meta_mode_arg", "eval_meta_mode_env",
    "eval_meta_evaluator_script", "eval_meta_route_scenario_module",
    "eval_meta_background_activity_module", "eval_meta_scenario_manager_module",
    "eval_meta_modules_under_v9", "bg_switch_expected", "bg_switch_evidence_ok",
    "bg_audit_ok", "bg_violation_reason", "lead_at_handover",
    "lead_gap_at_handover_m", "lead_speed_at_handover_mps",
    "lead_brake_at_handover", "observation_frames",
    "lead_present_any_observation", "same_lane_lead_frames",
    "min_lead_gap_observation_m", "min_lead_gap_time_s",
    "first_ego_brake_time_s", "first_ego_brake_after_handover_s",
    "first_lead_brake_time_s", "max_extra_vehicles_observation",
    "static_mesh_max_observation",
]


def audit_run(out, row, d):
    """Parse background trace/events/eval metadata; return audit fields + reasons."""
    rec = {k: "" for k in AUDIT_KEYS}
    reasons = []
    bg_path = os.path.join(out, "bg_trace.jsonl")
    bg_rows = read_jsonl(bg_path)
    bg_errors = sum(1 for r in bg_rows if r.get("audit_error"))
    rec["bg_frames_audit"] = len(bg_rows)
    max_extra = 0
    max_static = 0
    max_static_off = 0
    extra_ids = set()
    static_ids = set()
    for r in bg_rows:
        max_extra = max(max_extra, int(r.get("extra_vehicle_count") or 0))
        max_static = max(max_static, int(r.get("static_prop_mesh_count") or 0))
        if r.get("background_mode") == "off":
            max_static_off = max(max_static_off, int(r.get("static_prop_mesh_count") or 0))
        for i in (r.get("extra_vehicle_ids") or []):
            extra_ids.add(int(i))
        for i in (r.get("static_prop_mesh_ids") or []):
            static_ids.add(int(i))
    rec["bg_off_violation"] = int(bool((d.get("bg_audit") or {}).get("off_violation")))
    rec["bg_max_extra_vehicles"] = max_extra
    rec["bg_max_static_prop_mesh_count"] = max_static
    rec["bg_max_static_prop_mesh_count_off"] = max_static_off
    rec["bg_extra_ids_seen_count"] = len(extra_ids)
    rec["bg_static_ids_seen_count"] = len(static_ids)
    if bg_errors:
        reasons.append("bg_trace_errors=%d" % bg_errors)
    if not bg_rows:
        reasons.append("missing_bg_trace")
    # events
    events = read_jsonl(os.path.join(out, "v9_bg_events.jsonl"))
    counts = {}
    dyn_count = 0
    parked_count = 0
    for e in events:
        ev = e.get("event", "")
        counts[ev] = counts.get(ev, 0) + 1
        if ev == "background_dynamic_spawn":
            dyn_count += int(e.get("count") or 1)
        if ev == "parked_spawned":
            parked_count += int(e.get("spawned") or 0)
    rec["bg_event_background_behavior_added"] = counts.get("background_behavior_added", 0)
    rec["bg_event_background_behavior_skipped"] = counts.get("background_behavior_skipped", 0)
    rec["bg_event_dynamic_spawn_events"] = counts.get("background_dynamic_spawn", 0)
    rec["bg_event_dynamic_spawn_count"] = dyn_count
    rec["bg_event_parked_spawned_events"] = counts.get("parked_spawned", 0)
    rec["bg_event_parked_spawned_count"] = parked_count
    rec["bg_event_parked_spawn_skipped"] = counts.get("parked_spawn_skipped", 0)
    rec["bg_event_parked_loop_skipped"] = counts.get("parked_spawn_loop_skipped", 0)
    rec["bg_event_parked_spawn_call_default"] = counts.get("parked_spawn_call_default", 0)
    # eval metadata
    meta_path = os.path.join(out, "v9_eval_meta.json")
    meta = {}
    if os.path.exists(meta_path):
        try:
            meta = json.load(open(meta_path))
        except Exception:
            meta = {}
    rec["eval_meta_found"] = int(bool(meta))
    rec["eval_meta_mode_arg"] = meta.get("background_mode_arg", "")
    rec["eval_meta_mode_env"] = meta.get("background_mode_env", "")
    rec["eval_meta_evaluator_script"] = meta.get("evaluator_script", "")
    mods = meta.get("modules") or {}
    rec["eval_meta_route_scenario_module"] = mods.get("leaderboard.scenarios.route_scenario", "")
    rec["eval_meta_background_activity_module"] = mods.get("srunner.scenarios.background_activity", "")
    rec["eval_meta_scenario_manager_module"] = mods.get("leaderboard.scenarios.scenario_manager", "")
    paths = [v for v in mods.values() if v]
    rec["eval_meta_modules_under_v9"] = int(bool(paths) and all("/v9_eval/" in p for p in paths))
    expected = row.get("background_mode", "default")
    rec["bg_switch_expected"] = expected
    ev_ok = bool(meta) and meta.get("background_mode_arg") == expected and meta.get("background_mode_env") == expected
    if expected == "off":
        ev_ok = (ev_ok and rec["bg_event_background_behavior_added"] == 0
                 and rec["bg_event_background_behavior_skipped"] >= 1
                 and (rec["bg_event_parked_loop_skipped"] >= 1
                      or rec["bg_event_parked_spawn_skipped"] >= 1))
        if max_extra > 0 or rec["bg_off_violation"]:
            reasons.append("bg_off_extra_vehicle")
        if rec["bg_event_background_behavior_added"] or dyn_count or parked_count:
            reasons.append("bg_off_spawn_event")
        if counts.get("background_dynamic_spawn", 0) or counts.get("parked_spawned", 0):
            reasons.append("bg_off_spawn_event")
    else:
        ev_ok = (ev_ok and rec["bg_event_background_behavior_added"] >= 1
                 and rec["bg_event_parked_spawn_call_default"] >= 1)
    rec["bg_switch_evidence_ok"] = int(bool(ev_ok))
    if not ev_ok:
        reasons.append("bg_switch_evidence_missing")
    if not rec["eval_meta_modules_under_v9"] and meta:
        reasons.append("eval_modules_not_v9")
        ev_ok = False
        rec["bg_switch_evidence_ok"] = 0
    rec["bg_audit_ok"] = int(not any(r.startswith("bg_") or r in ("missing_bg_trace", "eval_modules_not_v9") for r in reasons))
    rec["bg_violation_reason"] = "|".join([r for r in reasons if r.startswith("bg_") or r in ("missing_bg_trace", "eval_modules_not_v9")])
    # lead/lag summary from bg traces
    th = fnum(d.get("t_handover_s"))
    if bg_rows and th is not None:
        near = min(bg_rows, key=lambda r: abs(float(r.get("t", 0)) - th))
        if abs(float(near.get("t", 0)) - th) <= 0.11:
            rec["lead_at_handover"] = int(near.get("lead_exists") or 0)
            if near.get("lead_exists"):
                rec["lead_gap_at_handover_m"] = near.get("lead_gap_m")
                rec["lead_speed_at_handover_mps"] = near.get("lead_speed_mps")
                rec["lead_brake_at_handover"] = near.get("lead_brake")
        obs = [r for r in bg_rows if float(r.get("t", -1)) >= th - 1e-9]
        rec["observation_frames"] = len(obs)
        leads = [r for r in obs if r.get("lead_exists")]
        rec["lead_present_any_observation"] = int(bool(leads))
        rec["same_lane_lead_frames"] = len(leads)
        if leads:
            mn = min(leads, key=lambda r: float(r.get("lead_gap_m")))
            rec["min_lead_gap_observation_m"] = mn.get("lead_gap_m")
            rec["min_lead_gap_time_s"] = mn.get("t")
        ego_brakes = [r for r in obs if r.get("ego_brake") is not None and float(r.get("ego_brake")) > 0.3]
        if ego_brakes:
            rec["first_ego_brake_time_s"] = ego_brakes[0].get("t")
            rec["first_ego_brake_after_handover_s"] = round(float(ego_brakes[0]["t"]) - th, 3)
        lead_brakes = [r for r in leads if r.get("lead_brake") is not None and float(r.get("lead_brake")) > 0.3]
        if lead_brakes:
            rec["first_lead_brake_time_s"] = lead_brakes[0].get("t")
        rec["max_extra_vehicles_observation"] = max([int(r.get("extra_vehicle_count") or 0) for r in obs], default=0)
        rec["static_mesh_max_observation"] = max([int(r.get("static_prop_mesh_count") or 0) for r in obs], default=0)
    return rec, reasons


def collect_row(row, existing_only=False):
    out = row["out_dir"]
    rec = {k: "" for k in FIELDS}
    for k in ("version", "case_id", "reference_task", "reference_k", "reference_n",
              "model", "v_target", "vp", "delta_t_target", "tp", "t_approach", "seed",
              "seed_index", "seed_role", "traffic_condition", "background_mode",
              "pair_id", "pair_order", "phase", "attempt", "run_id", "route_xml",
              "out_dir", "capture_dir", "config_key"):
        rec[k] = row.get(k, "")
    reasons = []
    sp = os.path.join(out, "summary.json")
    if existing_only and not os.path.exists(sp):
        return None
    d = {}
    if not os.path.exists(sp):
        rec["invalid_reason"] = "no_summary"
        rec["ttc_quality"] = "no_summary"
        rec["background_mode_summary"] = ""
        rec["bg_audit_ok"] = 0
        rec["bg_switch_evidence_ok"] = 0
        rec["valid"] = 0; rec["valid_protocol"] = 0; rec["count_valid"] = 0
        return rec
    try:
        d = json.load(open(sp))
    except Exception:
        rec["invalid_reason"] = "bad_summary"
        rec["ttc_quality"] = "bad_summary"
        rec["valid"] = 0; rec["valid_protocol"] = 0; rec["count_valid"] = 0
        return rec
    if d.get("status") != "final":
        rec["invalid_reason"] = "not_final"
        rec["ttc_quality"] = "not_final"
        rec["valid"] = 0; rec["valid_protocol"] = 0; rec["count_valid"] = 0
        return rec
    rec["summary_ok"] = 1
    if os.path.exists(os.path.join(out, "run_meta.json")):
        try:
            rec["wall_s"] = json.load(open(os.path.join(out, "run_meta.json"))).get("wall_s", "")
        except Exception:
            pass
    for src, dst in (("vref_cmd_mps", "vref_cmd_mps"), ("delta_t_target_s", "delta_t_target_s"),
                     ("walker_speed_mps", "walker_speed_mps"), ("tp_used_s", "tp_used_s"),
                     ("t0_s", "t0_s")):
        if d.get(src) is not None:
            rec[dst] = d.get(src)
    rec["background_mode_summary"] = d.get("background_mode", "")
    # protocol fields
    rec.update({
        "handover_ok": int(bool(d.get("handover_ok"))),
        "t_handover": d.get("t_handover_s", ""),
        "v_at_handover": d.get("v_at_handover_mps", ""),
        "d_at_handover": d.get("d_at_handover_m", ""),
        "yaw_at_handover": d.get("yaw_at_handover_deg", ""),
        "t_approach_actual": d.get("t_approach_actual_s", ""),
        "init_speed_error": d.get("init_speed_error_mps", ""),
        "init_position_error": d.get("init_position_error_m", ""),
        "init_heading_error": d.get("init_heading_error_deg", ""),
        "lateral_at_handover": d.get("lateral_at_handover_m", ""),
        "approach_time_error": d.get("approach_time_error_s", ""),
        "init_collision": int(bool(d.get("init_collision"))),
        "release_plan": d.get("release_plan_s", ""),
        "release_actual": d.get("release_actual_s", ""),
        "release_lag": d.get("release_lag_s", ""),
        "release_clamped": int(bool(d.get("release_clamped"))),
        "release_speed": d.get("release_speed_mps", ""),
        "d_at_release": d.get("actual_trigger_distance_m", ""),
        "p_plan": d.get("p_plan_s", ""),
        "p_actual": d.get("p_actual_s", ""),
        "p_error": d.get("p_time_error_s", ""),
        "v_at_p": d.get("ego_speed_at_p_mps", ""),
        "min_distance_m": d.get("min_distance_m", ""),
        "min_distance_time_s": d.get("min_distance_time_s", ""),
        "termination_reason": d.get("termination_reason", ""),
        "termination_time": d.get("termination_time_s", ""),
        "num_records": d.get("num_records", ""),
    })
    rec["passed"] = int(d.get("termination_reason") in ("safe_pass", "early_clear"))
    rec["early_clear"] = int(d.get("termination_reason") == "early_clear")
    if rec["v_at_p"] == "":
        trace = S.load_jsonl(os.path.join(out, "trace.jsonl"))
        if trace and d.get("p_actual_s") is not None:
            near = min(trace, key=lambda r: abs(r.get("t", 0) - d["p_actual_s"]))
            rec["v_at_p"] = near.get("ego_speed", "")
    if rec["approach_time_error"] == "" and rec["t_approach_actual"] != "":
        try:
            rec["approach_time_error"] = round(abs(float(rec["t_approach_actual"]) - float(row.get("t_approach"))), 4)
        except Exception:
            pass
    # post override
    trace = S.load_jsonl(os.path.join(out, "trace.jsonl"))
    post_override = 0
    for x in trace:
        if x.get("phase") != "interaction" or x.get("model_throttle") is None:
            continue
        if (abs((x.get("model_throttle") or 0) - (x.get("applied_throttle") or 0)) > 1e-3 or
            abs((x.get("model_brake") or 0) - (x.get("applied_brake") or 0)) > 1e-3 or
            abs((x.get("model_steer") or 0) - (x.get("applied_steer") or 0)) > 1e-3):
            post_override += 1
    rec["post_handover_override_count"] = post_override
    # TTC paper score
    sc = S.score_run(out)
    for k, v in sc.items():
        if k == "geometry":
            continue
        rec[k] = v
    if sc.get("ttc_quality") != "ok":
        reasons.append("ttc:" + str(sc.get("ttc_quality", "error"))[:60])
    # protocol validity
    if not d.get("handover_ok"): reasons.append("no_handover")
    if d.get("init_collision"): reasons.append("init_collision")
    if d.get("release_actual_s") is None: reasons.append("no_release")
    if d.get("release_clamped"): reasons.append("release_clamped")
    lag = fnum(d.get("release_lag_s"))
    if lag is not None and abs(lag) > 0.10: reasons.append("release_lag")
    perr = fnum(d.get("p_time_error_s"))
    if perr is not None and d.get("termination_reason") not in ("early_clear",) and abs(perr) > 0.10:
        reasons.append("p_error")
    if (d.get("num_records") or 0) < 20: reasons.append("short_run")
    vt = fnum(row.get("v_target"), 0.0) or 0.0
    se = fnum(rec["init_speed_error"])
    if se is not None and abs(se) > 0.10: reasons.append("speed_error")
    pe = fnum(rec["init_position_error"])
    if pe is not None and pe > vt * 0.05 + 0.02: reasons.append("position_error")
    ae = fnum(rec["approach_time_error"])
    if ae is not None and ae > 0.05: reasons.append("approach_time_error")
    lh = fnum(rec["lateral_at_handover"])
    if lh is not None and abs(lh) > 0.10: reasons.append("lateral")
    he = fnum(rec["init_heading_error"])
    if he is not None and he > 1.0: reasons.append("heading")
    if post_override > 0: reasons.append("post_override")
    # background audit
    rec["t_handover"] = d.get("t_handover_s", "")
    audit_fields, bg_reasons = audit_run(out, row, d)
    # preserve protocol/ttc fields overwritten? audit fields only its own keys
    for k, v in audit_fields.items():
        if k in AUDIT_KEYS:
            rec[k] = v
    reasons.extend(bg_reasons)
    # summary background mode check
    if d.get("background_mode") != row.get("background_mode"):
        reasons.append("summary_bg_mode_mismatch")
    # bg off static extra check deferred to analysis; record count.
    rec["valid_protocol"] = int(not any(r for r in reasons if not (r.startswith("bg_") or r.startswith("ttc:") or r == "missing_bg_trace" or r == "eval_modules_not_v9")))
    # valid includes protocol + background switch audit but not TTC quality
    core_reasons = [r for r in reasons if not r.startswith("ttc:")]
    rec["valid"] = int(not core_reasons)
    rec["invalid_reason"] = "|".join(reasons)
    rec["count_valid"] = int(rec["valid"] == 1 and rec.get("ttc_quality") == "ok")
    return rec


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--manifest", action="append", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--existing-only", action="store_true")
    args = ap.parse_args()
    rows = []
    seen = set()
    for m in args.manifest:
        for r in csv.DictReader(open(m)):
            key = (r.get("run_id"), r.get("out_dir"))
            if key in seen:
                continue
            seen.add(key)
            rows.append(r)
    out_rows = []
    for r in rows:
        rec = collect_row(r, existing_only=args.existing_only)
        if rec is not None:
            out_rows.append(rec)
    os.makedirs(os.path.dirname(args.out) or ".", exist_ok=True)
    with open(args.out, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=FIELDS, extrasaction="ignore")
        w.writeheader()
        w.writerows(out_rows)
    print("wrote %s (%d rows, count_valid=%d)" % (args.out, len(out_rows), sum(int(r.get("count_valid") or 0) for r in out_rows)))


if __name__ == "__main__":
    main()
