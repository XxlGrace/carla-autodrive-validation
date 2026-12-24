#!/usr/bin/env python3
"""Collect V8 runs into a per-run ledger (C collision / F joint / TTC-only).

Primary label: joint failure = CARLA pedestrian collision OR min circular TTC < 1 s
(circular TTC from full-state trace_ext.jsonl with recorded yaw/velocities/bboxes).
Sensitivity: rectangle-rectangle swept-SAT TTC from trace_ext (no extra sim).
Secondary: backward-heading offline circle TTC from trace.jsonl (agreement check).
Invalid attempts are kept with count_valid=0 and excluded from denominators.
"""
import argparse, csv, json, math, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import night_ttc as T
from ttc import INF

EL, EW = T.EGO_HL, T.EGO_HW
WL, WW = 0.18768, 0.18768
THRESH = 1.0

FIELDS = ["task","group","groups","model","v_target","vp","delta_t_target","logical_repeat","repeat","seed","run_id",
          "tp","t_approach_target","config_key","out_dir","route_xml","route_xml_vref","route_xml_vp","route_xml_dt","route_xml_seed",
          "reason","endpoints","attempt","phase","retry_of","kind","batch","summary_ok","valid","invalid_reason",
          "handover_ok","t_handover","v_at_handover","d_at_handover","yaw_at_handover","t_approach_actual",
          "init_speed_error","init_position_error","init_heading_error","approach_time_error","lateral_at_handover",
          "init_collision","release_plan","release_actual","release_lag","release_clamped","release_speed","d_at_release",
          "p_plan","p_actual","p_error","v_at_p","post_handover_override_count",
          "collision_pedestrian","collision_other","collision_any","collision_first_object","collision_first_time",
          "min_distance_m","min_distance_time_s","passed","early_clear","termination_reason","termination_time","num_records",
          "vref_cmd_mps","delta_t_target_s","walker_speed_mps","tp_used_s","t0_s","wall_s",
          "minimum_ttc_s","minimum_ttc_time_s","first_ttc_lt_1_s","duration_ttc_lt_1_s","safety_margin_s",
          "minimum_ttc_trace_s","first_ttc_lt_1_trace_s","ttc_agree","near_threshold","finite_inf_mismatch_frames","class_mismatch_frames",
          "near_miss_circle","failure_circle","collision_or_circle","C_collision","F_joint","T_only_ttc",
          "minimum_ttc_rect_s","minimum_ttc_rect_time_s","first_ttc_lt_1_rect_s","near_miss_rect","failure_rect",
          "rect_vs_circle_agree","rect_vs_circle_diff_failure","ttc_quality","count_valid"]

def fnum(x, d=None):
    try:
        if x is None or x == "": return d
        return float(x)
    except Exception:
        return d

def fmt(x, nd=5):
    if x is None or x == "": return ""
    try: xf = float(x)
    except Exception: return str(x)
    if math.isinf(xf): return "inf"
    return ("%."+str(nd)+"f") % xf

def axes(yaw):
    cs, sn = math.cos(yaw), math.sin(yaw)
    return [(cs, sn), (-sn, cs)]

def obb_ttc(c1x, c1y, yaw1, vx1, vy1, hl1, hw1,
            c2x, c2y, yaw2, vx2, vy2, hl2, hw2):
    axes_all = axes(yaw1) + axes(yaw2)
    enter = -INF; exit = INF
    for ax, ay in axes_all:
        def rad(yaw, hl, hw):
            cs, sn = math.cos(yaw), math.sin(yaw)
            return hl*abs(ax*cs+ay*sn) + hw*abs(-ax*sn+ay*cs)
        a_c = c1x*ax + c1y*ay; b_c = c2x*ax + c2y*ay
        R = rad(yaw1, hl1, hw1) + rad(yaw2, hl2, hw2)
        d = b_c - a_c
        vr = (vx2-vx1)*ax + (vy2-vy1)*ay
        if abs(vr) < 1e-12:
            if abs(d) > R + 1e-10: return INF
            lo, hi = -INF, INF
        else:
            t1 = (-R-d)/vr; t2 = (R-d)/vr
            lo, hi = (t1, t2) if t1 <= t2 else (t2, t1)
        enter = max(enter, lo); exit = min(exit, hi)
        if enter > exit + 1e-10: return INF
    if exit < -1e-9: return INF
    if enter <= 1e-9: return 0.0
    return enter

def rect_ttcs(ext, th):
    out_t, out_v = [], []
    for e in ext:
        t = fnum(e.get("t"), -1.0)
        if t < th - 1e-9: continue
        if e.get("walker_bbox_cx") is None or e.get("walker_bbox_cy") is None:
            continue
        out_t.append(t)
        yaw_e = math.radians(fnum(e.get("ego_yaw_deg"), 0.0))
        yaw_w = math.radians(fnum(e.get("walker_yaw_deg"), 0.0))
        out_v.append(obb_ttc(
            fnum(e.get("ego_bbox_cx"), 0.0), fnum(e.get("ego_bbox_cy"), 0.0), yaw_e,
            fnum(e.get("ego_vx"), 0.0), fnum(e.get("ego_vy"), 0.0),
            fnum(e.get("ego_bbox_hl"), EL), fnum(e.get("ego_bbox_hw"), EW),
            fnum(e.get("walker_bbox_cx"), 0.0), fnum(e.get("walker_bbox_cy"), 0.0), yaw_w,
            fnum(e.get("walker_vx"), 0.0), fnum(e.get("walker_vy"), 0.0),
            fnum(e.get("walker_bbox_hl"), WL), fnum(e.get("walker_bbox_hw"), WW)))
    return out_t, out_v

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--manifest", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--existing-only", action="store_true")
    args = ap.parse_args()
    rows = list(csv.DictReader(open(args.manifest)))
    out_rows = []
    for row in rows:
        out = row["out_dir"]
        if args.existing_only and not os.path.exists(os.path.join(out, "summary.json")):
            continue
        rec = {f: "" for f in FIELDS}
        for k in ("task","group","groups","model","v_target","vp","delta_t_target","logical_repeat","repeat","seed","run_id",
                  "tp","config_key","out_dir","route_xml","reason","endpoints","attempt","phase","retry_of","kind","batch"):
            rec[k] = row.get(k, "")
        rec["t_approach_target"] = row.get("t_approach", "")
        # route XML check (5-decimal targets/seed)
        try:
            import xml.etree.ElementTree as ET
            gp = ET.parse(row["route_xml"]).getroot().find(".//scenario/ghost_params").attrib
            rec["route_xml_vref"] = gp.get("vref", ""); rec["route_xml_vp"] = gp.get("walker_speed", "")
            rec["route_xml_dt"] = gp.get("delta_t", ""); rec["route_xml_seed"] = gp.get("seed", "")
        except Exception:
            pass
        sp = os.path.join(out, "summary.json")
        if not os.path.exists(sp):
            rec.update({"summary_ok":0,"valid":0,"invalid_reason":"no_summary","termination_reason":"technical_invalid",
                        "ttc_quality":"missing_summary","count_valid":0})
            out_rows.append(rec); continue
        try:
            d = json.load(open(sp))
        except Exception:
            rec.update({"summary_ok":0,"valid":0,"invalid_reason":"bad_summary","termination_reason":"technical_invalid",
                        "ttc_quality":"bad_summary","count_valid":0})
            out_rows.append(rec); continue
        if d.get("status") != "final":
            rec.update({"summary_ok":0,"valid":0,"invalid_reason":"not_final","termination_reason":"technical_invalid",
                        "ttc_quality":"not_final","count_valid":0})
            out_rows.append(rec); continue
        rec["summary_ok"] = 1
        for src, dst in (("vref_cmd_mps","vref_cmd_mps"),("delta_t_target_s","delta_t_target_s"),
                         ("walker_speed_mps","walker_speed_mps"),("tp_used_s","tp_used_s"),
                         ("t_approach_target_s","t_approach_target"),("t0_s","t0_s")):
            if d.get(src) is not None: rec[dst] = d.get(src)
        trace = T.load_jsonl(os.path.join(out, "trace.jsonl"))
        ext = T.load_jsonl(os.path.join(out, "trace_ext.jsonl"))
        if os.path.exists(os.path.join(out, "run_meta.json")):
            try: rec["wall_s"] = json.load(open(os.path.join(out, "run_meta.json"))).get("wall_s", "")
            except Exception: pass
        geom = d.get("geometry") or {}
        rear = d.get("rear_clearance_at_clear_m")
        if rear is None:
            try:
                cx, cy = geom["crossing"][0], geom["crossing"][1]
                yaw = math.radians(geom.get("crossing_yaw", 0.0))
                fx, fy = math.cos(yaw), math.sin(yaw)
                smax = max((r["ego_x"]-cx)*fx + (r["ego_y"]-cy)*fy for r in trace if r.get("ego_x") is not None)
                rear = round(smax - EL, 3)
            except Exception:
                rear = None
        passed = int(d.get("termination_reason") in ("safe_pass", "early_clear"))
        coll = d.get("collisions_all") or []
        ped = [c for c in coll if "walker" in (c.get("other") or "")]
        oth = [c for c in coll if "walker" not in (c.get("other") or "")]
        first = coll[0] if coll else None
        rec.update({
            "handover_ok": int(bool(d.get("handover_ok"))),
            "t_handover": d.get("t_handover_s", ""), "v_at_handover": d.get("v_at_handover_mps", ""),
            "d_at_handover": d.get("d_at_handover_m", ""), "yaw_at_handover": d.get("yaw_at_handover_deg", ""),
            "t_approach_actual": d.get("t_approach_actual_s", ""),
            "init_speed_error": d.get("init_speed_error_mps", ""), "init_position_error": d.get("init_position_error_m", ""),
            "init_heading_error": d.get("init_heading_error_deg", ""),
            "lateral_at_handover": d.get("lateral_at_handover_m", ""),
            "approach_time_error": d.get("approach_time_error_s", ""),
            "init_collision": int(bool(d.get("init_collision"))),
            "release_plan": d.get("release_plan_s", ""), "release_actual": d.get("release_actual_s", ""),
            "release_lag": d.get("release_lag_s", ""), "release_clamped": int(bool(d.get("release_clamped"))),
            "release_speed": d.get("release_speed_mps", ""), "d_at_release": d.get("actual_trigger_distance_m", ""),
            "p_plan": d.get("p_plan_s", ""), "p_actual": d.get("p_actual_s", ""),
            "p_error": d.get("p_time_error_s", ""), "v_at_p": d.get("ego_speed_at_p_mps", ""),
            "collision_pedestrian": int(bool(ped)), "collision_other": int(bool(oth)), "collision_any": int(bool(coll)),
            "collision_first_object": (first or {}).get("other", ""), "collision_first_time": (first or {}).get("t", ""),
            "min_distance_m": d.get("min_distance_m", ""), "min_distance_time_s": d.get("min_distance_time_s", ""),
            "passed": passed, "early_clear": int(d.get("termination_reason") == "early_clear"),
            "termination_reason": d.get("termination_reason", ""), "termination_time": d.get("termination_time_s", ""),
            "num_records": d.get("num_records", ""),
        })
        if not rec["v_at_p"] and trace and d.get("p_actual_s") is not None:
            near = min(trace, key=lambda r: abs(r.get("t", 0) - d["p_actual_s"]))
            rec["v_at_p"] = near.get("ego_speed", "")
        post_override = 0
        if trace and d.get("t_handover_s") is not None:
            th = d["t_handover_s"]
            post = [x for x in trace if x.get("phase") == "interaction"]
            for x in post:
                if x.get("model_throttle") is None: continue
                if (abs((x.get("model_throttle") or 0) - (x.get("applied_throttle") or 0)) > 1e-3 or
                    abs((x.get("model_brake") or 0) - (x.get("applied_brake") or 0)) > 1e-3 or
                    abs((x.get("model_steer") or 0) - (x.get("applied_steer") or 0)) > 1e-3):
                    post_override += 1
        rec["post_handover_override_count"] = post_override
        if rec["approach_time_error"] == "" and rec["t_approach_actual"] != "":
            try: rec["approach_time_error"] = round(abs(float(rec["t_approach_actual"]) - float(rec["t_approach_target"])), 4)
            except Exception: pass
        # ---- technical validity (same thresholds as V6/V6night) ----
        reasons = []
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
        if se is not None and se > 0.10: reasons.append("speed_error")
        pe = fnum(rec["init_position_error"])
        if pe is not None and pe > vt*0.05 + 0.02: reasons.append("position_error")
        ae = fnum(rec["approach_time_error"])
        if ae is not None and ae > 0.05: reasons.append("approach_time_error")
        lh = fnum(rec["lateral_at_handover"])
        if lh is not None and abs(lh) > 0.10: reasons.append("lateral")
        he = fnum(rec["init_heading_error"])
        if he is not None and he > 1.0: reasons.append("heading")
        if post_override > 0: reasons.append("post_override")
        rec["valid"] = int(not reasons)
        rec["invalid_reason"] = "|".join(reasons)
        # ---- TTC evaluation ----
        th = d.get("t_handover_s")
        if th is None: th = 0.0
        yaw0 = fnum(d.get("yaw_at_handover_deg"))
        if yaw0 is None: yaw0 = fnum(geom.get("crossing_yaw"))
        if yaw0 is None: yaw0 = 0.0
        wyaw = fnum(((geom.get("walker") or {}).get("walk_yaw")))
        if wyaw is None: wyaw = fnum(geom.get("crossing_yaw")) or 0.0
        ped_bool = bool(ped)
        try:
            if not ext:
                raise RuntimeError("missing_ext")
            rt, rv = T.reference_ttcs(ext, float(th))
            sr = T.summarize(rt, rv)
            min_c = sr["min_ttc"]
            rec["minimum_ttc_s"] = fmt(min_c)
            rec["minimum_ttc_time_s"] = fmt(sr["min_time"], 3)
            rec["first_ttc_lt_1_s"] = fmt(sr["first_lt1"], 3)
            rec["duration_ttc_lt_1_s"] = fmt(sr["duration_lt1"], 3)
            rec["safety_margin_s"] = "inf" if math.isinf(min_c) else fmt(min_c - THRESH)
            nm_c = (not ped_bool) and (not math.isinf(min_c)) and min_c < THRESH
            fail_c = ped_bool or ((not math.isinf(min_c)) and min_c < THRESH)
            rec["near_miss_circle"] = int(nm_c)
            rec["failure_circle"] = int(fail_c)
            rec["collision_or_circle"] = int(fail_c)
            rec["C_collision"] = int(ped_bool)
            rec["F_joint"] = int(fail_c)
            rec["T_only_ttc"] = int(nm_c)
            # secondary trace offline TTC
            try:
                ot, ov = T.offline_ttcs(trace, float(th), math.radians(yaw0), math.radians(wyaw))
                so = T.summarize(ot, ov)
                rec["minimum_ttc_trace_s"] = fmt(so["min_ttc"])
                rec["first_ttc_lt_1_trace_s"] = fmt(so["first_lt1"], 3)
                off_fail = ped_bool or ((not math.isinf(so["min_ttc"])) and so["min_ttc"] < THRESH)
                rec["ttc_agree"] = int(off_fail == fail_c)
                rmap = {round(t, 5): v for t, v in zip(rt, rv)}
                fi = 0; cm = 0
                for t, v in zip(ot, ov):
                    vr = rmap.get(round(t, 5))
                    if vr is None: continue
                    if math.isinf(v) != math.isinf(vr): fi += 1
                    if (v < THRESH) != (vr < THRESH): cm += 1
                rec["finite_inf_mismatch_frames"] = fi
                rec["class_mismatch_frames"] = cm
            except Exception as exc:
                rec["minimum_ttc_trace_s"] = "trace_error:%s" % str(exc)[:40]
            rec["near_threshold"] = int((not math.isinf(min_c)) and 0.9 <= min_c <= 1.1)
            # rectangle-rectangle sensitivity from trace_ext
            xt, xv = rect_ttcs(ext, float(th))
            sx = T.summarize(xt, xv)
            min_r = sx["min_ttc"]
            rec["minimum_ttc_rect_s"] = fmt(min_r)
            rec["minimum_ttc_rect_time_s"] = fmt(sx["min_time"], 3)
            rec["first_ttc_lt_1_rect_s"] = fmt(sx["first_lt1"], 3)
            nm_r = (not ped_bool) and (not math.isinf(min_r)) and min_r < THRESH
            fail_r = ped_bool or ((not math.isinf(min_r)) and min_r < THRESH)
            rec["near_miss_rect"] = int(nm_r)
            rec["failure_rect"] = int(fail_r)
            rec["rect_vs_circle_agree"] = int(fail_r == fail_c)
            rec["rect_vs_circle_diff_failure"] = int(fail_r != fail_c)
            rec["ttc_quality"] = "ok"
        except Exception as exc:
            rec["ttc_quality"] = "eval_error:%s" % str(exc)[:80]
        rec["count_valid"] = int(rec["valid"] == 1 and rec["ttc_quality"] == "ok")
        out_rows.append(rec)
    os.makedirs(os.path.dirname(args.out) or ".", exist_ok=True)
    with open(args.out, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=FIELDS, extrasaction="ignore")
        w.writeheader(); w.writerows(out_rows)
    print("wrote %s (%d rows, count_valid=%d)" % (args.out, len(out_rows), sum(int(r["count_valid"]) for r in out_rows)))

if __name__ == "__main__":
    main()
