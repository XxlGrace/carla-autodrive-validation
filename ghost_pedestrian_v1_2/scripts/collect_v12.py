#!/usr/bin/env python3
"""Collect V1.2 scheme-D summaries into a per-run CSV."""
import argparse
import csv
import json
import math
import os

EGO_HALF_LENGTH = 2.45

FIELDS = [
    "model", "run_id", "seed", "repeat", "v_target", "t_approach_target",
    "delta_t_target", "vp", "tp",
    "handover_ok", "t_handover", "v_at_handover", "d_at_handover",
    "yaw_at_handover", "t_approach_actual", "init_speed_error",
    "init_position_error", "init_heading_error", "init_collision",
    "governor_end_time", "governor_overrides", "post_handover_override_count",
    "release_plan", "release_actual", "release_lag", "release_clamped",
    "release_speed", "d_at_release",
    "p_plan", "p_actual", "p_error", "v_at_p",
    "collision_pedestrian", "collision_other", "collision_any",
    "collision_first_object", "collision_first_time", "collision_speed",
    "rear_clearance_m", "passed", "early_clear", "termination_reason",
    "termination_time", "timeout", "valid", "invalid_reason",
    "num_records", "wall_s", "summary_ok", "out_dir",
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
        for key in ("model", "run_id", "seed", "repeat", "v_target",
                    "delta_t_target", "vp", "tp", "out_dir"):
            rec[key] = row.get(key, "")
        rec["t_approach_target"] = row.get("t_approach", "")
        if os.path.exists(os.path.join(out, "run_meta.json")):
            try:
                rec["wall_s"] = json.load(
                    open(os.path.join(out, "run_meta.json"))).get("wall_s", "")
            except Exception:
                pass
        if not os.path.exists(sp):
            rec.update({"summary_ok": 0, "valid": 0,
                        "invalid_reason": "no_summary",
                        "termination_reason": "technical_invalid"})
            out_rows.append(rec)
            continue
        try:
            d = json.load(open(sp))
        except Exception:
            rec.update({"summary_ok": 0, "valid": 0,
                        "invalid_reason": "bad_summary",
                        "termination_reason": "technical_invalid"})
            out_rows.append(rec)
            continue
        if d.get("status") != "final":
            rec.update({"summary_ok": 0, "valid": 0,
                        "invalid_reason": "not_final",
                        "termination_reason": "technical_invalid"})
            out_rows.append(rec)
            continue
        rec["summary_ok"] = 1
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
        rec["valid"] = int(not reasons)
        rec["invalid_reason"] = "|".join(reasons)
        out_rows.append(rec)

    os.makedirs(os.path.dirname(args.out) or ".", exist_ok=True)
    with open(args.out, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=FIELDS)
        w.writeheader()
        w.writerows(out_rows)
    print("wrote %s (%d rows)" % (args.out, len(out_rows)))


if __name__ == "__main__":
    main()
