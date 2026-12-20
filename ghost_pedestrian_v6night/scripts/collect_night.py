#!/usr/bin/env python3
"""Collect V1.2 scheme-D summaries into a per-run CSV."""
import argparse
import csv
import json
import math
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import night_ttc

EGO_HALF_LENGTH = 2.45

FIELDS = [
    "task", "group", "logical_repeat", "attempt", "kind", "wave", "worker",
    "batch",
    "model", "run_id", "seed", "repeat", "variable", "target_value",
    "config_key",
    "v_target", "t_approach_target",
    "delta_t_target", "vp", "tp",
    "handover_ok", "t_handover", "v_at_handover", "d_at_handover",
    "yaw_at_handover", "t_approach_actual", "init_speed_error",
    "init_position_error", "init_heading_error", "lateral_at_handover",
    "approach_time_error", "init_collision",
    "governor_end_time", "governor_overrides", "post_handover_override_count",
    "release_plan", "release_actual", "release_lag", "release_clamped",
    "release_speed", "d_at_release",
    "p_plan", "p_actual", "p_error", "v_at_p",
    "collision_pedestrian", "collision_other", "collision_any",
    "collision_first_object", "collision_first_time", "collision_speed",
    "min_distance_m", "min_distance_time_s",
    "rear_clearance_m", "passed", "early_clear", "termination_reason",
    "termination_time", "timeout", "valid", "invalid_reason",
    "warmup_s", "model_throttle_1s_before", "applied_throttle_at_handover",
    "accel_0p5s", "pre_handover_saturation",
    "num_records", "wall_s", "summary_ok", "out_dir", "route_xml",
    "vref_cmd_mps", "delta_t_target_s", "walker_speed_mps", "tp_used_s",
    "t_approach_target_s", "t0_s", "release_plan_planned_s", "release_actual_tick_s",
    "minimum_ttc_off_s", "minimum_ttc_ref_s", "first_ttc_lt_1_off_s",
    "first_ttc_lt_1_ref_s", "duration_ttc_lt_1_off_s", "duration_ttc_lt_1_ref_s",
    "safety_margin_off_s", "ttc_agree", "near_threshold",
    "finite_inf_mismatch_frames", "class_mismatch_frames",
    "off_near_miss", "off_failure", "ref_near_miss", "ref_failure",
    "ttc_quality", "count_valid",
]


def fnum(x):
    try:
        return float(x)
    except Exception:
        return None


def read_trace(path):
    out = []
    if not os.path.exists(path):
        return out
    with open(path) as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            try:
                out.append(json.loads(line))
            except Exception:
                pass
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--manifest", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--clear-margin", type=float, default=1.0)
    args = ap.parse_args()

    rows = list(csv.DictReader(open(args.manifest)))
    out_rows = []
    for row in rows:
        out = row["out_dir"]
        sp = os.path.join(out, "summary.json")
        rec = {f: "" for f in FIELDS}
        for key in ("task", "group", "logical_repeat", "attempt", "kind",
                    "wave", "worker", "batch",
                    "model", "run_id", "seed", "repeat", "variable",
                    "target_value", "v_target",
                    "delta_t_target", "vp", "tp", "out_dir", "route_xml"):
            if key in FIELDS:
                rec[key] = row.get(key, "")
        rec["t_approach_target"] = row.get("t_approach", "")
        rec["config_key"] = row.get("config_key", "")
        if os.path.exists(os.path.join(out, "run_meta.json")):
            try:
                rec["wall_s"] = json.load(
                    open(os.path.join(out, "run_meta.json"))).get("wall_s", "")
            except Exception:
                pass
        if not os.path.exists(sp):
            rec.update({"summary_ok": 0, "valid": 0,
                        "invalid_reason": "no_summary",
                        "termination_reason": "technical_invalid",
                        "ttc_quality": "missing_summary", "count_valid": 0})
            out_rows.append(rec)
            continue
        try:
            d = json.load(open(sp))
        except Exception:
            rec.update({"summary_ok": 0, "valid": 0,
                        "invalid_reason": "bad_summary",
                        "termination_reason": "technical_invalid",
                        "ttc_quality": "bad_summary", "count_valid": 0})
            out_rows.append(rec)
            continue
        if d.get("status") != "final":
            rec.update({"summary_ok": 0, "valid": 0,
                        "invalid_reason": "not_final",
                        "termination_reason": "technical_invalid",
                        "ttc_quality": "not_final", "count_valid": 0})
            out_rows.append(rec)
            continue
        rec["summary_ok"] = 1
        for src_key, dst_key in (
                ("vref_cmd_mps", "vref_cmd_mps"),
                ("delta_t_target_s", "delta_t_target_s"),
                ("walker_speed_mps", "walker_speed_mps"),
                ("tp_used_s", "tp_used_s"),
                ("t_approach_target_s", "t_approach_target_s"),
                ("t0_s", "t0_s"),
                ("release_plan_s", "release_plan_planned_s"),
                ("release_actual_s", "release_actual_tick_s")):
            if d.get(src_key) is not None:
                rec[dst_key] = d.get(src_key)
        trace = read_trace(os.path.join(out, "trace.jsonl"))
        geom = d.get("geometry") or {}
        rear = d.get("rear_clearance_at_clear_m")
        if rear is None:
            try:
                cx, cy = geom["crossing"][0], geom["crossing"][1]
                yaw = math.radians(geom.get("crossing_yaw", 0.0))
                fx, fy = math.cos(yaw), math.sin(yaw)
                smax = max((r["ego_x"] - cx) * fx + (r["ego_y"] - cy) * fy
                           for r in trace if r.get("ego_x") is not None)
                rear = round(smax - EGO_HALF_LENGTH, 3)
            except Exception:
                rear = None
        passed = int(d.get("termination_reason") in ("safe_pass",
                                                     "early_clear"))
        if passed:
            # EgoCleared fires at s - half >= 1.0, so the enforced clearance
            # is at least the margin even though the trace stops one tick
            # before the condition.
            rear = max(args.clear_margin, rear or 0.0)
        rec["rear_clearance_m"] = "" if rear is None else rear

        coll = d.get("collisions_all") or []
        ped = [c for c in coll if "walker" in (c.get("other") or "")]
        oth = [c for c in coll if "walker" not in (c.get("other") or "")]
        first = coll[0] if coll else None
        first_speed = None
        if first is not None and trace:
            near = min(trace, key=lambda r: abs(r.get("t", 0) - first["t"]))
            first_speed = near.get("ego_speed")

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
            "governor_end_time": d.get("governor_end_time_s", ""),
            "governor_overrides": d.get("governor_overrides", ""),
            "post_handover_override_count":
                d.get("post_handover_override_count", ""),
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
            "collision_pedestrian": int(bool(ped)),
            "collision_other": int(bool(oth)),
            "collision_any": int(bool(coll)),
            "collision_first_object": (first or {}).get("other", ""),
            "collision_first_time": (first or {}).get("t", ""),
            "collision_speed": "" if first_speed is None else first_speed,
            "min_distance_m": d.get("min_distance_m", ""),
            "min_distance_time_s": d.get("min_distance_time_s", ""),
            "passed": passed,
            "early_clear": int(d.get("termination_reason") == "early_clear"),
            "termination_reason": d.get("termination_reason", ""),
            "termination_time": d.get("termination_time_s", ""),
            "timeout": int(d.get("termination_reason") == "scenario_timeout"),
            "num_records": d.get("num_records", ""),
        })
        if not d.get("ego_speed_at_p_mps") and trace:
            p = d.get("p_actual_s")
            if p is not None:
                near = min(trace, key=lambda r: abs(r.get("t", 0) - p))
                rec["v_at_p"] = near.get("ego_speed")
        # lateral at handover and post-handover override count from the trace
        post_override = 0
        if trace and d.get("t_handover_s") is not None:
            th = d["t_handover_s"]
            post = [x for x in trace if x.get("phase") == "interaction"]
            for x in post:
                if x.get("model_throttle") is None:
                    continue
                if (abs((x.get("model_throttle") or 0)
                        - (x.get("applied_throttle") or 0)) > 1e-3
                        or abs((x.get("model_brake") or 0)
                               - (x.get("applied_brake") or 0)) > 1e-3
                        or abs((x.get("model_steer") or 0)
                               - (x.get("applied_steer") or 0)) > 1e-3):
                    post_override += 1
            rec["post_handover_override_count"] = post_override
            if rec["lateral_at_handover"] == "":
                near = min(trace, key=lambda r: abs(r.get("t", 0) - th))
                rec["lateral_at_handover"] = near.get(
                    "ego_lateral_offset", "")
        if trace and d.get("t_handover_s") is not None:
            th = d["t_handover_s"]
            pre = [x for x in trace if th - 1.0 <= x.get("t", 0) < th]
            post = [x for x in trace if x.get("t", 0) >= th]
            if pre:
                mt = [x.get("model_throttle") for x in pre
                      if x.get("model_throttle") is not None]
                rec["model_throttle_1s_before"] = (
                    round(sum(mt) / len(mt), 3) if mt else "")
                sat = [abs((x.get("model_throttle") or 0)
                           - (x.get("applied_throttle") or 0)) > 0.2
                       for x in pre]
                rec["pre_handover_saturation"] = round(
                    sum(sat) / float(len(sat)), 3)
            if post:
                rec["applied_throttle_at_handover"] = post[0].get(
                    "applied_throttle", "")
                v0 = post[0].get("ego_speed", 0.0)
                later = [x for x in post if x.get("t", 0) >= th + 0.5]
                if later:
                    rec["accel_0p5s"] = round(
                        (later[0].get("ego_speed", 0.0) - v0) / 0.5, 2)
            rec["warmup_s"] = round(th - trace[0].get("t", 0.0), 2)
        if rec["approach_time_error"] == "" and rec["t_approach_actual"] != "":
            try:
                rec["approach_time_error"] = round(abs(
                    float(rec["t_approach_actual"])
                    - float(rec["t_approach_target"])), 4)
            except Exception:
                pass

        reasons = []
        if not d.get("handover_ok"):
            reasons.append("no_handover")
        if d.get("init_collision"):
            reasons.append("init_collision")
        if d.get("release_actual_s") is None:
            reasons.append("no_release")
        if d.get("release_clamped"):
            reasons.append("release_clamped")
        lag = fnum(d.get("release_lag_s"))
        if lag is not None and abs(lag) > 0.10:
            reasons.append("release_lag")
        perr = fnum(d.get("p_time_error_s"))
        if (perr is not None
                and d.get("termination_reason") not in ("early_clear",)
                and abs(perr) > 0.10):
            reasons.append("p_error")
        if (d.get("num_records") or 0) < 20:
            reasons.append("short_run")
        vt = fnum(rec["v_target"]) or 0.0
        se = fnum(rec["init_speed_error"])
        if se is not None and se > 0.10:
            reasons.append("speed_error")
        pe = fnum(rec["init_position_error"])
        if pe is not None and pe > vt * 0.05 + 0.02:
            reasons.append("position_error")
        ae = fnum(rec["approach_time_error"])
        if ae is not None and ae > 0.05:
            reasons.append("approach_time_error")
        lh = fnum(rec["lateral_at_handover"])
        if lh is not None and abs(lh) > 0.10:
            reasons.append("lateral")
        he = fnum(rec["init_heading_error"])
        if he is not None and he > 1.0:
            reasons.append("heading")
        if post_override > 0:
            reasons.append("post_override")
        rec["valid"] = int(not reasons)
        rec["invalid_reason"] = "|".join(reasons)
        # two-label TTC evaluation (independent of controller validity)
        try:
            th = d.get("t_handover_s")
            if th is None:
                th = 0.0
            yaw0 = fnum(d.get("yaw_at_handover_deg"))
            if yaw0 is None:
                yaw0 = fnum(geom.get("crossing_yaw"))
            if yaw0 is None:
                yaw0 = 0.0
            wyaw = fnum(((geom.get("walker") or {}).get("walk_yaw")))
            if wyaw is None:
                wyaw = fnum(geom.get("crossing_yaw")) or 0.0
            res = night_ttc.evaluate(
                out, float(th), math.radians(yaw0), math.radians(wyaw),
                bool(ped), write=True)
            def fmt(x, nd=5):
                if x is None or x == "":
                    return ""
                try:
                    xf = float(x)
                except Exception:
                    return str(x)
                if math.isinf(xf):
                    return "inf"
                return ("%." + str(nd) + "f") % xf
            rec["minimum_ttc_off_s"] = fmt(res.get("min_ttc_s"))
            rec["minimum_ttc_ref_s"] = fmt(res.get("ref_min_ttc_s"))
            rec["first_ttc_lt_1_off_s"] = fmt(res.get("first_ttc_lt_1_s"), 5)
            rec["first_ttc_lt_1_ref_s"] = fmt(res.get("ref_first_lt_1_s"), 5)
            rec["duration_ttc_lt_1_off_s"] = fmt(res.get("duration_ttc_lt_1_s"), 5)
            rec["duration_ttc_lt_1_ref_s"] = fmt(res.get("ref_duration_lt_1_s"), 5)
            rec["safety_margin_off_s"] = fmt(res.get("safety_margin_s"))
            for kk in ("ttc_agree", "near_threshold", "finite_inf_mismatch_frames",
                       "class_mismatch_frames", "off_near_miss", "off_failure",
                       "ref_near_miss", "ref_failure"):
                rec[kk] = res.get(kk, "")
            rec["ttc_quality"] = res.get("ttc_quality", "")
        except Exception as exc:
            rec["ttc_quality"] = "eval_error:%s" % str(exc)[:80]
        rec["count_valid"] = int(rec["valid"] == 1 and rec["ttc_quality"] == "ok")
        out_rows.append(rec)

    os.makedirs(os.path.dirname(args.out) or ".", exist_ok=True)
    with open(args.out, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=FIELDS)
        w.writeheader()
        w.writerows(out_rows)
    print("wrote %s (%d rows)" % (args.out, len(out_rows)))


if __name__ == "__main__":
    main()
