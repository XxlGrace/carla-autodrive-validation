#!/usr/bin/env python3
"""Collect V1/V1.1 run summaries into runs.csv (per-run index).

V1.1 changes:
  * passed uses the signed road coordinate: the ego's REAR bumper must pass
    the crossing by --clear-margin (default 1.0 m), not the front bumper;
  * termination reason is taken from the scenario when present, else inferred;
  * collisions are split into pedestrian / other, with the first object, time
    and ego speed;
  * no-collision-not-passed is counted separately from collision failures.
"""
import argparse
import csv
import json
import math
import os

EGO_HALF_LENGTH = 2.45

FIELDS = [
    "model", "carla_version", "run_id", "seed", "repeat", "variable",
    "target_value", "d0", "vref_cmd", "vp", "delta_t_target", "tp",
    "t0_s", "speed_at_t0_mps", "v0_error", "release_time_s",
    "release_plan_time_s", "release_lag_s", "t_p_s", "p_time_error_s",
    "walker_speed_at_p_mps", "p_missing",
    "collision_pedestrian", "collision_other", "collision_any",
    "collision_first_object", "collision_first_time_s", "collision_speed",
    "min_distance_m", "min_distance_time_s",
    "rear_clearance_m", "passed", "termination_reason", "termination_time_s",
    "ego_cleared_time_s", "ped_cleared_time_s", "window_s",
    "not_passed_no_collision", "timeout",
    "valid", "invalid_reason", "num_records", "wall_s", "summary_ok",
    "out_dir",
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


def signed_clearance(trace, geom):
    """Max signed road coordinate of the ego centre (m downstream of crossing)."""
    try:
        cx, cy = geom["crossing"][0], geom["crossing"][1]
        yaw = math.radians(geom.get("crossing_yaw", 0.0))
    except Exception:
        return None
    fx, fy = math.cos(yaw), math.sin(yaw)
    best = None
    for r in trace:
        x, y = r.get("ego_x"), r.get("ego_y")
        if x is None or y is None:
            continue
        s = (x - cx) * fx + (y - cy) * fy
        if best is None or s > best:
            best = s
    return best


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
        meta_p = os.path.join(out, "run_meta.json")
        rec = {f: "" for f in FIELDS}
        for key in ("model", "carla_version", "run_id", "seed", "repeat",
                    "variable", "target_value", "d0", "vp", "delta_t_target",
                    "tp", "out_dir"):
            rec[key] = row.get(key, "")
        meta = {}
        if os.path.exists(meta_p):
            try:
                meta = json.load(open(meta_p))
            except Exception:
                meta = {}
        rec["wall_s"] = meta.get("wall_s", "")
        if not os.path.exists(sp):
            rec["summary_ok"] = 0
            rec["valid"] = 0
            rec["invalid_reason"] = "no_summary"
            rec["termination_reason"] = "technical_error"
            out_rows.append(rec)
            continue
        try:
            d = json.load(open(sp))
        except Exception:
            rec["summary_ok"] = 0
            rec["valid"] = 0
            rec["invalid_reason"] = "bad_summary"
            rec["termination_reason"] = "technical_error"
            out_rows.append(rec)
            continue
        rec["summary_ok"] = 1
        trace = read_trace(os.path.join(out, "trace.jsonl"))
        geom = d.get("geometry") or {}
        s_max = signed_clearance(trace, geom)
        rear = None if s_max is None else round(s_max - EGO_HALF_LENGTH, 3)
        rec["rear_clearance_m"] = "" if rear is None else rear
        passed = int(rear is not None and rear >= args.clear_margin)

        coll = d.get("collisions_all") or []
        ped = [c for c in coll if "walker" in (c.get("other") or "")]
        oth = [c for c in coll if "walker" not in (c.get("other") or "")]
        first = coll[0] if coll else None
        first_speed = None
        if first is not None and trace:
            near = min(trace, key=lambda r: abs(r.get("t", 0) - first["t"]),
                       default=None)
            if near is not None:
                first_speed = near.get("ego_speed")

        rec.update({
            "vref_cmd": d.get("vref_cmd_mps", ""),
            "t0_s": d.get("t0_s", ""),
            "speed_at_t0_mps": d.get("speed_at_t0_mps", ""),
            "v0_error": (round(d["speed_at_t0_mps"] - d["vref_cmd_mps"], 3)
                         if d.get("speed_at_t0_mps") is not None
                         and d.get("vref_cmd_mps") else ""),
            "release_time_s": d.get("release_time_s", ""),
            "release_plan_time_s": d.get("release_plan_time_s", ""),
            "release_lag_s": d.get("release_lag_s", ""),
            "t_p_s": d.get("t_p_s", ""),
            "p_time_error_s": d.get("p_time_error_s", ""),
            "walker_speed_at_p_mps": d.get("walker_speed_at_p_mps", ""),
            "p_missing": int(d.get("t_p_s") is None),
            "collision_pedestrian": int(bool(ped)),
            "collision_other": int(bool(oth)),
            "collision_any": int(bool(coll)),
            "collision_first_object": (first or {}).get("other", ""),
            "collision_first_time_s": (first or {}).get("t", ""),
            "collision_speed": "" if first_speed is None else first_speed,
            "min_distance_m": d.get("min_distance_m", ""),
            "min_distance_time_s": d.get("min_distance_time_s", ""),
            "passed": passed,
            "termination_reason": d.get("termination_reason", ""),
            "termination_time_s": d.get("termination_time_s", ""),
            "ego_cleared_time_s": d.get("ego_cleared_time_s", ""),
            "ped_cleared_time_s": d.get("ped_cleared_time_s", ""),
            "window_s": d.get("window_s", ""),
            "num_records": d.get("num_records", ""),
        })
        # infer termination for pre-V1.1 summaries
        if not rec["termination_reason"]:
            if ped:
                rec["termination_reason"] = "pedestrian_collision"
            elif oth:
                rec["termination_reason"] = "other_collision"
            elif passed:
                rec["termination_reason"] = "safe_pass"
            elif d.get("release_time_s") is None:
                rec["termination_reason"] = "technical_error"
            else:
                rec["termination_reason"] = "scenario_timeout"
        rec["timeout"] = int(rec["termination_reason"] == "scenario_timeout")
        rec["not_passed_no_collision"] = int(
            passed == 0 and not coll)

        reasons = []
        if d.get("status") != "final":
            reasons.append("not_final")
        if d.get("release_time_s") is None:
            reasons.append("no_release")
        lag = d.get("release_lag_s")
        if lag is not None and abs(lag) > 0.10:
            reasons.append("release_lag")
        perr = d.get("p_time_error_s")
        if perr is not None and abs(perr) > 0.10:
            reasons.append("p_time_error")
        if (d.get("num_records") or 0) < 60:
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
