#!/usr/bin/env python3
"""V6 overnight two-label TTC evaluation.

Primary label: offline reconstruction from trace.jsonl (same backward-heading
method as V6-B v6_ttc.py), using the measured V6 geometry including the planar
ego bbox centre offset x=-0.0063 m (rotated with ego yaw) and walker enclosing
circle r=0.2654 m.
Reference label: full-state trace_ext.jsonl (recorded yaw, 2-D velocities,
bbox centres), same constant-velocity geometry.

Failure = pedestrian collision OR (no collision AND minTTC < 1.0 s); exactly
1.0 s is NOT a near miss; inf = no predicted contact.
"""
import json
import math
import os

from ttc import ttc_ego_ped, clearance_ego_ped, INF

EGO_HL = 2.4462
EGO_HW = 0.9184
EGO_OFF_X = -0.0063
EGO_OFF_Y = 0.0
PED_R = 0.2654
THRESH = 1.0
LAG = 4


def f(x, d=None):
    try:
        return float(x)
    except Exception:
        return d


def load_jsonl(path):
    out = []
    try:
        with open(path) as fh:
            for line in fh:
                try:
                    out.append(json.loads(line))
                except Exception:
                    pass
    except Exception:
        pass
    return out


def _center(x, y, yaw, ox, oy):
    cs, sn = math.cos(yaw), math.sin(yaw)
    return x + cs * ox - sn * oy, y + sn * ox + cs * oy


def summarize(ts, ttcs, thresh=THRESH):
    finite = [(t, v) for t, v in zip(ts, ttcs) if not math.isinf(v)]
    if finite:
        tmin, minv = min(finite, key=lambda x: (x[1], x[0]))
    else:
        tmin, minv = None, INF
    first = next((t for t, v in zip(ts, ttcs) if v < thresh), None)
    dur = 0.0
    for k in range(1, len(ts)):
        if ttcs[k] < thresh:
            dur += max(0.0, ts[k] - ts[k - 1])
    if ttcs and ttcs[0] < thresh:
        dur += 0.05
    return {"min_ttc": minv, "min_time": tmin, "first_lt1": first,
            "duration_lt1": dur, "n": len(ts), "n_finite": len(finite)}


def offline_ttcs(frames, th, yaw0, walk_yaw, thresh=THRESH,
                 hl=EGO_HL, hw=EGO_HW, r=PED_R, off_x=EGO_OFF_X,
                 off_y=EGO_OFF_Y):
    """Backward reconstruction from trace.jsonl only; no future look-ahead."""
    ts = [f(x.get("t"), 0.0) for x in frames]
    ex = [f(x.get("ego_x"), 0.0) for x in frames]
    ey = [f(x.get("ego_y"), 0.0) for x in frames]
    es = [f(x.get("ego_speed")) for x in frames]
    wx = [f(x.get("walker_x")) for x in frames]
    wy = [f(x.get("walker_y")) for x in frames]
    ws = [f(x.get("walker_speed")) for x in frames]
    rel = [bool(x.get("released", x.get("pedestrian_released", False)))
           for x in frames]
    n = len(frames)
    yaws = []
    last = yaw0
    for i in range(n):
        j = max(0, i - LAG)
        if i > j and ts[i] > ts[j]:
            dx, dy = ex[i] - ex[j], ey[i] - ey[j]
            if math.hypot(dx, dy) >= 0.02:
                last = math.atan2(dy, dx)
        yaws.append(last)
    wyaws = []
    lastw = walk_yaw
    for i in range(n):
        if rel[i]:
            j = max(0, i - LAG)
            if i > j and ts[i] > ts[j]:
                dx, dy = wx[i] - wx[j], wy[i] - wy[j]
                if math.hypot(dx, dy) >= 0.005:
                    lastw = math.atan2(dy, dx)
        wyaws.append(lastw)
    out_t, out_v = [], []
    for i in range(n):
        if ts[i] < th - 1e-9:
            continue
        v_e = es[i] if (es[i] is not None and es[i] > 0.03) else 0.0
        vx_e = v_e * math.cos(yaws[i])
        vy_e = v_e * math.sin(yaws[i])
        if rel[i] and wx[i] is not None and wy[i] is not None:
            sp = ws[i]
            if sp is None or sp < 0:
                j = max(0, i - 1)
                sp = (math.hypot(wx[i] - wx[j], wy[i] - wy[j]) /
                      (ts[i] - ts[j])) if ts[i] > ts[j] else 0.0
            if sp < 0.03:
                sp = 0.0
            vx_p = sp * math.cos(wyaws[i])
            vy_p = sp * math.sin(wyaws[i])
        else:
            vx_p = vy_p = 0.0
        if wx[i] is None or wy[i] is None:
            ttc = INF
        else:
            cx, cy = _center(ex[i], ey[i], yaws[i], off_x, off_y)
            ttc = ttc_ego_ped(cx, cy, yaws[i], vx_e, vy_e, wx[i], wy[i],
                              vx_p, vy_p, hl, hw, r)
        out_t.append(ts[i])
        out_v.append(ttc)
    return out_t, out_v


def reference_ttcs(ext_frames, th, thresh=THRESH,
                   hl=EGO_HL, hw=EGO_HW, r=PED_R, off_x=EGO_OFF_X,
                   off_y=EGO_OFF_Y):
    out_t, out_v = [], []
    for e in ext_frames:
        t = f(e.get("t"), -1.0)
        if t < th - 1e-9:
            continue
        yaw = math.radians(f(e.get("ego_yaw_deg"), 0.0))
        if e.get("ego_bbox_cx") is not None and e.get("ego_bbox_cy") is not None:
            cx, cy = f(e["ego_bbox_cx"]), f(e["ego_bbox_cy"])
        else:
            cx, cy = _center(f(e.get("ego_x"), 0.0), f(e.get("ego_y"), 0.0),
                             yaw, f(e.get("ego_bbox_off_x"), off_x), off_y)
        wx = f(e.get("walker_x"))
        wy = f(e.get("walker_y"))
        if wx is None or wy is None:
            out_t.append(t); out_v.append(INF); continue
        if e.get("walker_bbox_cx") is not None and e.get("walker_bbox_cy") is not None:
            wcx, wcy = f(e["walker_bbox_cx"]), f(e["walker_bbox_cy"])
        else:
            wcx, wcy = wx, wy
        ttc = ttc_ego_ped(cx, cy, yaw, f(e.get("ego_vx"), 0.0),
                          f(e.get("ego_vy"), 0.0), wcx, wcy,
                          f(e.get("walker_vx"), 0.0),
                          f(e.get("walker_vy"), 0.0),
                          hl, hw, r)
        out_t.append(t)
        out_v.append(ttc)
    return out_t, out_v


def evaluate(out_dir, t_h, yaw0, walk_yaw, collision,
             geo=None, write=True):
    """Compute both labels for one run; write ttc_frames.jsonl & ttc_labels.json."""
    geo = geo or {}
    hl = geo.get("hl", EGO_HL)
    hw = geo.get("hw", EGO_HW)
    rr = geo.get("r", PED_R)
    ox = geo.get("off_x", EGO_OFF_X)
    oy = geo.get("off_y", EGO_OFF_Y)
    res = {"min_ttc_s": "", "min_ttc_time_s": "", "first_ttc_lt_1_s": "",
           "duration_ttc_lt_1_s": "", "safety_margin_s": "",
           "ref_min_ttc_s": "", "ref_min_ttc_time_s": "",
           "ref_first_lt_1_s": "", "ref_duration_lt_1_s": "",
           "off_near_miss": "", "off_failure": "", "ref_near_miss": "",
           "ref_failure": "", "ttc_agree": "", "near_threshold": "",
           "finite_inf_mismatch_frames": "", "class_mismatch_frames": "",
           "ttc_quality": ""}
    trace = load_jsonl(os.path.join(out_dir, "trace.jsonl"))
    ext = load_jsonl(os.path.join(out_dir, "trace_ext.jsonl"))
    if not trace:
        res["ttc_quality"] = "missing_trace"
        return res
    th = t_h if t_h is not None else 0.0
    ot, ov = offline_ttcs(trace, th, yaw0, walk_yaw,
                          hl=hl, hw=hw, r=rr, off_x=ox, off_y=oy)
    so = summarize(ot, ov)
    off_nm = (not collision) and (not math.isinf(so["min_ttc"])) and so["min_ttc"] < THRESH
    off_fail = bool(collision) or bool(off_nm)
    res.update({
        "min_ttc_s": so["min_ttc"], "min_ttc_time_s": so["min_time"],
        "first_ttc_lt_1_s": so["first_lt1"],
        "duration_ttc_lt_1_s": so["duration_lt1"],
        "safety_margin_s": (so["min_ttc"] - THRESH) if not math.isinf(so["min_ttc"]) else "inf",
        "off_near_miss": int(off_nm), "off_failure": int(off_fail),
    })
    if not ext:
        res["ttc_quality"] = "missing_ext"
        return res
    rt, rv = reference_ttcs(ext, th, hl=hl, hw=hw, r=rr, off_x=ox, off_y=oy)
    sr = summarize(rt, rv)
    rmap = {round(t, 5): v for t, v in zip(rt, rv)}
    fin_inf_mis = 0
    cls_mis = 0
    frames_path = os.path.join(out_dir, "ttc_frames.jsonl")
    if write:
        with open(frames_path, "w") as fh:
            for t, v in zip(ot, ov):
                vr = rmap.get(round(t, 5))
                fo = "inf" if math.isinf(v) else repr(v)
                fr = "na" if vr is None else ("inf" if math.isinf(vr) else repr(vr))
                fh.write(json.dumps({"t": t, "ttc_offline": fo,
                                     "ttc_ref": fr}) + "\n")
                if vr is None:
                    continue
                if math.isinf(v) != math.isinf(vr):
                    fin_inf_mis += 1
                if (v < THRESH) != (vr < THRESH):
                    cls_mis += 1
    else:
        for t, v in zip(ot, ov):
            vr = rmap.get(round(t, 5))
            if vr is None:
                continue
            if math.isinf(v) != math.isinf(vr):
                fin_inf_mis += 1
            if (v < THRESH) != (vr < THRESH):
                cls_mis += 1
    ref_nm = (not collision) and (not math.isinf(sr["min_ttc"])) and sr["min_ttc"] < THRESH
    ref_fail = bool(collision) or bool(ref_nm)
    near_thr = 0
    for m in (so["min_ttc"], sr["min_ttc"]):
        if not math.isinf(m) and 0.9 <= m <= 1.1:
            near_thr = 1
    res.update({
        "ref_min_ttc_s": sr["min_ttc"], "ref_min_ttc_time_s": sr["min_time"],
        "ref_first_lt_1_s": sr["first_lt1"],
        "ref_duration_lt_1_s": sr["duration_lt1"],
        "ref_near_miss": int(ref_nm), "ref_failure": int(ref_fail),
        "ttc_agree": int(off_fail == ref_fail),
        "near_threshold": near_thr,
        "finite_inf_mismatch_frames": fin_inf_mis,
        "class_mismatch_frames": cls_mis,
        "ttc_quality": "ok",
    })
    if write:
        labels = dict(res)
        labels.update({"t_handover": t_h, "collision": int(bool(collision)),
                       "yaw0_deg": math.degrees(yaw0),
                       "walk_yaw_deg": math.degrees(walk_yaw),
                       "geometry": {"hl": hl, "hw": hw, "r": rr,
                                    "off_x": ox, "off_y": oy}})
        with open(os.path.join(out_dir, "ttc_labels.json"), "w") as fh:
            json.dump(labels, fh, indent=1, default=str)
    return res
