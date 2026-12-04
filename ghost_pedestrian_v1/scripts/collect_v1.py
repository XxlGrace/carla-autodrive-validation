#!/usr/bin/env python3
"""Collect V1 run summaries into runs.csv (per-run index)."""
import argparse
import csv
import json
import os

FIELDS = [
    "model", "carla_version", "run_id", "seed", "variable", "target_value",
    "d0", "vref_cmd", "vp", "delta_t_target", "tp",
    "t0_s", "speed_at_t0_mps", "v0_error", "release_time_s",
    "release_plan_time_s",
    "release_lag_s", "actual_trigger_distance_m", "t_p_s",
    "p_time_error_s", "walker_speed_at_p_mps",
    "collision_pedestrian", "collision_other", "collision_speed",
    "min_distance_m", "min_distance_time_s", "passed", "timeout",
    "valid", "invalid_reason", "num_records", "wall_s", "summary_ok",
]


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
    args = ap.parse_args()

    rows = list(csv.DictReader(open(args.manifest)))
    out_rows = []
    for row in rows:
        out = row["out_dir"]
        sp = os.path.join(out, "summary.json")
        meta_p = os.path.join(out, "run_meta.json")
        rec = {f: "" for f in FIELDS}
        for key in ("model", "carla_version", "run_id", "seed", "variable",
                    "target_value", "d0", "vp", "delta_t_target", "tp"):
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
            out_rows.append(rec)
            continue
        try:
            d = json.load(open(sp))
        except Exception:
            rec["summary_ok"] = 0
            rec["valid"] = 0
            rec["invalid_reason"] = "bad_summary"
            out_rows.append(rec)
            continue
        rec["summary_ok"] = 1
        trace = read_trace(os.path.join(out, "trace.jsonl"))
        passed = 0
        timed_out = 0
        if trace:
            front = [r.get("ego_front_cross") for r in trace
                     if r.get("ego_front_cross") is not None]
            passed = int(bool(front) and min(front) <= 0.0)
            tmax = max(r.get("t", 0.0) for r in trace)
            timed_out = int(not passed and tmax >= 44.0)
        coll = d.get("collisions_all") or []
        ped = bool(d.get("collision_pedestrian"))
        coll_speed = None
        for c in coll:
            if "walker" in (c.get("other") or ""):
                near = min(trace, key=lambda r: abs(r.get("t", 0) - c["t"]),
                           default=None)
                if near is not None:
                    coll_speed = near.get("ego_speed")
                break
        for key in ("carla_version",):
            rec[key] = row.get(key, "")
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
            "actual_trigger_distance_m": d.get("actual_trigger_distance_m", ""),
            "t_p_s": d.get("t_p_s", ""),
            "p_time_error_s": d.get("p_time_error_s", ""),
            "walker_speed_at_p_mps": d.get("walker_speed_at_p_mps", ""),
            "collision_pedestrian": int(ped),
            "collision_other": int(len(coll) > 0 and not ped),
            "collision_speed": "" if coll_speed is None else coll_speed,
            "min_distance_m": d.get("min_distance_m", ""),
            "min_distance_time_s": d.get("min_distance_time_s", ""),
            "passed": passed,
            "timeout": timed_out,
            "num_records": d.get("num_records", ""),
        })
        # validity: schedule must be honest and the run must have data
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
        # The measured t0 speed error is recorded (v0_error) but is not a
        # validity gate: a model damping the injected v_ref on the first tick
        # is model behaviour, not a scheduling error.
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
