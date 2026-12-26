#!/usr/bin/env python3
"""V9 paper-criterion TTC scorer (independent linear-oriented-rectangle vs circle).

Primary label: min circular TTC in the post-handover 25 s observation window,
strictly < 1.0 s = failure; exactly 1.0 s = not failure.
Collision is kept as a diagnostic only and is NOT part of the primary label.
Geometry follows the measured V6-A/V6-B/V7/V8 scorer: ego bbox 2.4462 x 0.9184 m,
pedestrian enclosing circle r=0.2654 m, full planar recorded state and bbox centres.
"""
import json, math, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from ttc import ttc_ego_ped, INF

THRESH = 1.0
EGO_HL = 2.4462
EGO_HW = 0.9184
EGO_OFF_X = -0.0063
PED_R = 0.2654
SCORER_VERSION = "v9_paper_ttc_only_2026-12-26"


def fnum(x, default=None):
    try:
        if x is None or x == "":
            return default
        v = float(x)
        if math.isnan(v):
            return default
        return v
    except Exception:
        return default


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


def frame_ttc(e):
    """Compute TTC for one trace_ext frame; raise ValueError if required state missing."""
    yaw = math.radians(fnum(e.get("ego_yaw_deg")))
    if e.get("ego_bbox_cx") is not None and e.get("ego_bbox_cy") is not None:
        cx, cy = fnum(e.get("ego_bbox_cx")), fnum(e.get("ego_bbox_cy"))
    else:
        ex, ey = fnum(e.get("ego_x")), fnum(e.get("ego_y"))
        if ex is None or ey is None:
            raise ValueError("missing_ego_position")
        cx, cy = _center(ex, ey, yaw, fnum(e.get("ego_bbox_off_x"), EGO_OFF_X),
                         fnum(e.get("ego_bbox_off_y"), 0.0))
    vx = fnum(e.get("ego_vx")); vy = fnum(e.get("ego_vy"))
    if e.get("walker_bbox_cx") is not None and e.get("walker_bbox_cy") is not None:
        wcx, wcy = fnum(e.get("walker_bbox_cx")), fnum(e.get("walker_bbox_cy"))
    else:
        wx, wy = fnum(e.get("walker_x")), fnum(e.get("walker_y"))
        if wx is None or wy is None:
            raise ValueError("missing_walker_position")
        wcx, wcy = wx, wy
    wvx, wvy = fnum(e.get("walker_vx")), fnum(e.get("walker_vy"))
    if None in (cx, cy, vx, vy, wcx, wcy, wvx, wvy):
        raise ValueError("missing_required_state")
    hl = fnum(e.get("ego_bbox_hl"), EGO_HL)
    hw = fnum(e.get("ego_bbox_hw"), EGO_HW)
    return ttc_ego_ped(cx, cy, yaw, vx, vy, wcx, wcy, wvx, wvy,
                       hl=hl, hw=hw, r=PED_R)


def score_frames(ext_frames, t_handover):
    """Return paper TTC score over t >= t_handover (handover frame included).

    Any missing required state in the window raises ValueError so it is never
    counted as safe.
    """
    if t_handover is None:
        raise ValueError("no_handover_time")
    ts, vs, frames = [], [], []
    missing = 0
    for e in ext_frames:
        t = fnum(e.get("t"))
        if t is None:
            continue
        if t < float(t_handover) - 1e-9:
            continue
        try:
            v = frame_ttc(e)
        except Exception:
            missing += 1
            continue
        ts.append(t)
        vs.append(v)
        frames.append(e.get("frame"))
    if missing:
        raise ValueError("missing_state_frames=%d" % missing)
    if not ts:
        raise ValueError("no_post_handover_frames")
    finite = [(t, v, fr) for t, v, fr in zip(ts, vs, frames) if not math.isinf(v)]
    if finite:
        tmin, minv, fmin = min(finite, key=lambda x: (x[1], x[0]))
    else:
        tmin, minv, fmin = None, INF, None
    first = next((t for t, v in zip(ts, vs) if v < THRESH), None)
    dur = 0.0
    for k in range(1, len(ts)):
        if vs[k] < THRESH:
            dur += max(0.0, ts[k] - ts[k - 1])
    if vs and vs[0] < THRESH:
        dur += 0.05
    return {
        "min_ttc": minv, "min_ttc_time_s": tmin, "min_ttc_frame": fmin,
        "first_ttc_lt_1_s": first, "duration_ttc_lt_1_s": dur,
        "window_frames": len(ts), "window_start_t": ts[0], "window_end_t": ts[-1],
        "failure_ttc": int((not math.isinf(minv)) and minv < THRESH),
    }


def score_run(out_dir):
    """Score one run directory with the paper TTC-only primary criterion."""
    res = {}
    sp = os.path.join(out_dir, "summary.json")
    try:
        d = json.load(open(sp))
    except Exception as exc:
        return {"ttc_quality": "bad_summary:%s" % str(exc)[:60]}
    th = fnum(d.get("t_handover_s"))
    ext_path = os.path.join(out_dir, "trace_ext.jsonl")
    ext = load_jsonl(ext_path)
    if not ext:
        return {"ttc_quality": "missing_trace_ext"}
    try:
        s = score_frames(ext, th)
    except Exception as exc:
        return {"ttc_quality": "error:%s" % str(exc)[:100],
                "scorer_version": SCORER_VERSION,
                "geometry": {"ego_hl": EGO_HL, "ego_hw": EGO_HW, "ped_r": PED_R,
                             "threshold": THRESH, "strict": True}}
    coll = d.get("collisions_all") or []
    ped = [c for c in coll if "walker" in (c.get("other") or "")]
    oth = [c for c in coll if "walker" not in (c.get("other") or "")]
    mt = s["min_ttc"]
    res.update({
        "scorer_version": SCORER_VERSION,
        "ttc_threshold_s": THRESH,
        "ttc_strict_lt": 1,
        "geometry_ego_hl": EGO_HL, "geometry_ego_hw": EGO_HW,
        "geometry_ped_r": PED_R,
        "ttc_quality": "ok",
        "minimum_ttc_s": ("inf" if math.isinf(mt) else repr(mt)),
        "minimum_ttc_time_s": s["min_ttc_time_s"],
        "minimum_ttc_frame": s["min_ttc_frame"],
        "first_ttc_lt_1_s": s["first_ttc_lt_1_s"],
        "duration_ttc_lt_1_s": s["duration_ttc_lt_1_s"],
        "ttc_window_frames": s["window_frames"],
        "ttc_window_start_t": s["window_start_t"],
        "ttc_window_end_t": s["window_end_t"],
        "failure_ttc": s["failure_ttc"],
        "collision_pedestrian": int(bool(ped)),
        "collision_other": int(bool(oth)),
        "collision_any": int(bool(coll)),
        "collision_first_object": (coll[0] if coll else {}).get("other", ""),
        "collision_first_time": (coll[0] if coll else {}).get("t", ""),
        "old_joint_failure_collision_or_ttc": int(bool(ped) or bool(s["failure_ttc"])),
        "min_distance_m": d.get("min_distance_m"),
        "termination_reason": d.get("termination_reason", ""),
    })
    return res


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("out_dir")
    a = ap.parse_args()
    print(json.dumps(score_run(a.out_dir), indent=2))
