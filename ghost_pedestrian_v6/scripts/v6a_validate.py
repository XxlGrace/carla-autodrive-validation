#!/usr/bin/env python3
"""V6-A validation: compare offline reconstructed TTC with truth-state TTC
from the 40 extended-logging runs; also audit actor geometry constants."""
import csv
import json
import math
import os
import statistics as st

from ttc import ttc_ego_ped, clearance_ego_ped, INF
from v6_ttc import (EGO_HL, EGO_HW, PED_R, reconstruct_arrays, f, load_trace)

BASE = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/" \
       "ghost_pedestrian_v6"
CFG = BASE + "/configs/v6a.csv"
OUT = BASE + "/results"


def summarize(ts, ttcs, thresh=1.0):
    finite = [(t, v) for t, v in zip(ts, ttcs) if not math.isinf(v)]
    if finite:
        tmin, minv = min(finite, key=lambda x: (x[1], x[0]))
        margin = minv - thresh
    else:
        tmin, minv, margin = None, INF, INF
    first = next((t for t, v in zip(ts, ttcs) if v < thresh), None)
    dur = 0.0
    for k in range(1, len(ts)):
        if ttcs[k] < thresh:
            dur += max(0.0, ts[k] - ts[k - 1])
    if ttcs and ttcs[0] < thresh:
        dur += 0.05
    return {"min_ttc": minv, "min_time": tmin, "first_lt1": first,
            "duration": dur, "margin": margin}


def wrap_deg(a):
    while a > 180.0:
        a -= 360.0
    while a < -180.0:
        a += 360.0
    return a


def main():
    rows = list(csv.DictReader(open(CFG)))
    per_run = []
    geo = []
    for r in rows:
        od = r["out_dir"]
        rid = r["run_id"]
        summary = json.load(open(os.path.join(od, "summary.json")))
        trace = load_trace(os.path.join(od, "trace.jsonl"))
        ext = load_trace(os.path.join(od, "trace_ext.jsonl"))
        th = f(summary.get("t_handover_s"))
        geom = summary.get("geometry") or {}
        yaw0 = f(summary.get("yaw_at_handover_deg"), 0.0)
        wyaw = f(((geom.get("walker") or {}).get("walk_yaw")), None)
        if wyaw is None:
            wyaw = f(geom.get("crossing_yaw"), 0.0)
        # truth-state reference TTC
        ext_w = [e for e in ext if f(e.get("t"), -1) >= th - 1e-9]
        ts_ref, ttc_ref = [], []
        for e in ext_w:
            ttc = ttc_ego_ped(e["ego_x"], e["ego_y"],
                              math.radians(e["ego_yaw_deg"]),
                              e["ego_vx"], e["ego_vy"],
                              e["walker_x"], e["walker_y"],
                              e["walker_vx"], e["walker_vy"],
                              EGO_HL, EGO_HW, PED_R)
            ts_ref.append(f(e["t"]))
            ttc_ref.append(ttc)
        ref = summarize(ts_ref, ttc_ref)
        # offline reconstruction
        rec = reconstruct_arrays(trace, th, math.radians(yaw0),
                                 math.radians(wyaw), 1.0)
        off = summarize(rec["ts"], rec["ttc"])
        # frame alignment by time
        ref_map = {round(t, 3): v for t, v in zip(ts_ref, ttc_ref)}
        off_map = {round(t, 3): v for t, v in zip(rec["ts"], rec["ttc"])}
        common_t = sorted(set(ref_map) & set(off_map))
        errs = []
        fin_errs = []
        inf_mis = 0
        cls_mis = 0
        for t in common_t:
            a, b = ref_map[t], off_map[t]
            if math.isinf(a) and math.isinf(b):
                errs.append(0.0)
                continue
            if math.isinf(a) != math.isinf(b):
                inf_mis += 1
                errs.append(float("inf"))
            else:
                errs.append(abs(a - b))
                fin_errs.append(abs(a - b))
            if (a < 1.0) != (b < 1.0):
                cls_mis += 1
        finite_errs = [e for e in errs if not math.isinf(e)]
        # yaw reconstruction error (full trace aligned to ext)
        yaw_err = []
        ext_map = {round(f(e.get("t"), -1), 3): e for e in ext}
        for i, fr in enumerate(trace):
            t = round(f(fr.get("t"), 0), 3)
            e = ext_map.get(t)
            if e is None:
                continue
            off_yaw = math.degrees(rec["yaws"][i]) if i < len(rec["yaws"]) else 0.0
            yaw_err.append(abs(wrap_deg(off_yaw - e["ego_yaw_deg"])))
        # velocity errors on window frames
        vel_e_err, vel_w_err = [], []
        for i, fr in enumerate(trace):
            t = round(f(fr.get("t"), 0), 3)
            e = ext_map.get(t)
            if e is None or f(fr.get("t"), 0) < th - 1e-9:
                continue
            sp = f(fr.get("ego_speed"), 0.0) or 0.0
            if sp < 0.03:
                sp = 0.0
            yaw = rec["yaws"][i] if i < len(rec["yaws"]) else 0.0
            vel_e_err.append(math.hypot(sp * math.cos(yaw) - e["ego_vx"],
                                        sp * math.sin(yaw) - e["ego_vy"]))
        # classification agreement
        coll = bool(summary.get("collision_pedestrian"))
        ref_nm = (not coll) and (not math.isinf(ref["min_ttc"])) and ref["min_ttc"] < 1.0
        off_nm = (not coll) and (not math.isinf(off["min_ttc"])) and off["min_ttc"] < 1.0
        ref_fail = coll or ref_nm
        off_fail = coll or off_nm
        row = {
            "run_id": rid, "model": r["model"], "v": r["v_target"],
            "vp": r["vp"], "dt": r["delta_t_target"],
            "n_frames": len(rec["ts"]), "collision": int(coll),
            "ref_min_ttc": "%.4f" % ref["min_ttc"] if not math.isinf(ref["min_ttc"]) else "inf",
            "off_min_ttc": "%.4f" % off["min_ttc"] if not math.isinf(off["min_ttc"]) else "inf",
            "min_ttc_abs_err": ("%.4f" % abs(ref["min_ttc"] - off["min_ttc"]))
            if not (math.isinf(ref["min_ttc"]) or math.isinf(off["min_ttc"])) else ("0.0000" if math.isinf(ref["min_ttc"]) and math.isinf(off["min_ttc"]) else "inf"),
            "min_time_err": ("%.3f" % abs(ref["min_time"] - off["min_time"]))
            if ref["min_time"] is not None and off["min_time"] is not None else "",
            "first_lt1_ref": "" if ref["first_lt1"] is None else "%.3f" % ref["first_lt1"],
            "first_lt1_off": "" if off["first_lt1"] is None else "%.3f" % off["first_lt1"],
            "first_lt1_err": ("%.3f" % abs(ref["first_lt1"] - off["first_lt1"]))
            if ref["first_lt1"] is not None and off["first_lt1"] is not None else "",
            "ref_near_miss": int(ref_nm), "off_near_miss": int(off_nm),
            "ref_failure": int(ref_fail), "off_failure": int(off_fail),
            "fail_agree": int(ref_fail == off_fail),
            "frame_mae": "%.4f" % (sum(fin_errs) / len(fin_errs)) if fin_errs else "",
            "frame_class_mismatch": cls_mis,
            "frame_inf_mismatch": inf_mis,
            "frame_max_err": "%.4f" % max(fin_errs) if fin_errs else "",
            "yaw_mae_deg": "%.3f" % (sum(yaw_err) / len(yaw_err)) if yaw_err else "",
            "yaw_max_deg": "%.3f" % max(yaw_err) if yaw_err else "",
            "vel_err_mean": "%.3f" % (sum(vel_e_err) / len(vel_e_err)) if vel_e_err else "",
        }
        per_run.append(row)
        if ext:
            geo.append({
                "run_id": rid, "model": r["model"],
                "ego_bbox_hl": ext_w[0]["ego_bbox_hl"],
                "ego_bbox_hw": ext_w[0]["ego_bbox_hw"],
                "ego_bbox_hz": ext_w[0]["ego_bbox_hz"],
                "ego_bbox_off_x": ext_w[0]["ego_bbox_off_x"],
                "ego_bbox_off_y": ext_w[0]["ego_bbox_off_y"],
                "walker_bbox_hl": ext_w[0].get("walker_bbox_hl"),
                "walker_bbox_hw": ext_w[0].get("walker_bbox_hw"),
                "walker_bbox_hz": ext_w[0].get("walker_bbox_hz"),
                "walker_bbox_off_x": ext_w[0].get("walker_bbox_off_x"),
                "walker_bbox_off_y": ext_w[0].get("walker_bbox_off_y"),
            })
    os.makedirs(OUT, exist_ok=True)
    with open(os.path.join(OUT, "v6a_per_run.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(per_run[0].keys()))
        w.writeheader(); w.writerows(per_run)
    with open(os.path.join(OUT, "v6a_geometry.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(geo[0].keys()))
        w.writeheader(); w.writerows(geo)

    def nums(key):
        out = []
        for r in per_run:
            try:
                out.append(float(r[key]))
            except Exception:
                pass
        return out

    fails = sum(1 for r in per_run if int(r["fail_agree"]) != 1)
    nm_ref = sum(r["ref_near_miss"] for r in per_run)
    nm_off = sum(r["off_near_miss"] for r in per_run)
    summ = {
        "n_runs": len(per_run),
        "models": {m: sum(1 for r in per_run if r["model"] == m)
                   for m in ("lead", "vad")},
        "collisions": sum(r["collision"] for r in per_run),
        "ref_near_miss": nm_ref, "off_near_miss": nm_off,
        "ref_failure": sum(r["ref_failure"] for r in per_run),
        "off_failure": sum(r["off_failure"] for r in per_run),
        "failure_agreement": len(per_run) - fails,
        "min_ttc_abs_err_mean": sum(nums("min_ttc_abs_err")) / max(1, len(nums("min_ttc_abs_err"))),
        "min_ttc_abs_err_max": max(nums("min_ttc_abs_err")) if nums("min_ttc_abs_err") else None,
        "min_ttc_abs_err_median": st.median(nums("min_ttc_abs_err")) if nums("min_ttc_abs_err") else None,
        "first_lt1_err_mean": (sum(nums("first_lt1_err")) / len(nums("first_lt1_err"))) if nums("first_lt1_err") else None,
        "first_lt1_err_max": max(nums("first_lt1_err")) if nums("first_lt1_err") else None,
        "min_time_err_max": max(nums("min_time_err")) if nums("min_time_err") else None,
        "frame_mae_mean": sum(nums("frame_mae")) / max(1, len(nums("frame_mae"))),
        "frame_mae_max": max(nums("frame_mae")) if nums("frame_mae") else None,
        "frame_class_mismatches": sum(int(r["frame_class_mismatch"]) for r in per_run),
        "frame_inf_mismatches": sum(int(r["frame_inf_mismatch"]) for r in per_run),
        "yaw_mae_deg_mean": sum(nums("yaw_mae_deg")) / max(1, len(nums("yaw_mae_deg"))),
        "yaw_mae_deg_max_run": max(nums("yaw_mae_deg")) if nums("yaw_mae_deg") else None,
        "yaw_max_deg_max": max(nums("yaw_max_deg")) if nums("yaw_max_deg") else None,
        "vel_err_mean_max": max(nums("vel_err_mean")) if nums("vel_err_mean") else None,
        "geometry": {
            "ego_bbox_hl": [min(g["ego_bbox_hl"] for g in geo), max(g["ego_bbox_hl"] for g in geo)],
            "ego_bbox_hw": [min(g["ego_bbox_hw"] for g in geo), max(g["ego_bbox_hw"] for g in geo)],
            "ego_bbox_off_x": [min(g["ego_bbox_off_x"] for g in geo), max(g["ego_bbox_off_x"] for g in geo)],
            "ego_bbox_off_y": [min(g["ego_bbox_off_y"] for g in geo), max(g["ego_bbox_off_y"] for g in geo)],
            "ego_bbox_hz": [min(g["ego_bbox_hz"] for g in geo), max(g["ego_bbox_hz"] for g in geo)],
            "walker_bbox_hl": [min(g["walker_bbox_hl"] for g in geo), max(g["walker_bbox_hl"] for g in geo)],
            "walker_bbox_hw": [min(g["walker_bbox_hw"] for g in geo), max(g["walker_bbox_hw"] for g in geo)],
            "walker_bbox_hz": [min(g["walker_bbox_hz"] for g in geo), max(g["walker_bbox_hz"] for g in geo)],
            "walker_bbox_off_x": [min(g["walker_bbox_off_x"] for g in geo), max(g["walker_bbox_off_x"] for g in geo)],
            "walker_bbox_off_y": [min(g["walker_bbox_off_y"] for g in geo), max(g["walker_bbox_off_y"] for g in geo)],
            "constants": {"EGO_HL": EGO_HL, "EGO_HW": EGO_HW, "PED_R": PED_R},
        },
    }
    json.dump(summ, open(os.path.join(OUT, "v6a_summary.json"), "w"), indent=1)
    print(json.dumps(summ, indent=1))
    print("worst runs by min_ttc error:")
    for r in sorted(per_run, key=lambda x: -float(x["min_ttc_abs_err"]) if x["min_ttc_abs_err"] != "inf" else 1e9)[:5]:
        print(" ", r["run_id"], r["ref_min_ttc"], r["off_min_ttc"], r["min_ttc_abs_err"],
              "fail", r["ref_failure"], r["off_failure"], "coll", r["collision"])


if __name__ == "__main__":
    main()
