#!/usr/bin/env python3
"""Offline TTC reconstruction from trace.jsonl (V6-A/B).

Window: t >= t_handover_s .. last trace sample (or first collision sample).
Ego heading: backward finite-difference of ego position (last <=0.2 s), carrying
the last reliable heading; initial fallback = yaw_at_handover_deg (else road
crossing_yaw). When ego speed < 0.2 m/s the heading is held.
Ego velocity vector = ego_speed scalar * (cos yaw, sin yaw).
Walker: before release velocity = 0; after release heading from backward
displacement (fallback geometry walk_yaw), speed from walker_speed scalar.
Geometry: ego rectangle 2.45 x 0.975 half-extents, pedestrian circle r=0.35 m.
"""
import csv
import json
import math
import os
import sys

from ttc import ttc_ego_ped, clearance_ego_ped, INF

# Geometry verified from the 40 V6-A truth-state runs (CARLA actor bboxes):
# ego bbox half-length 2.4462 m, half-width 0.9184 m, center offset x -0.0063 m;
# walker bbox half-extents 0.1877 m (planar) -> enclosing circle radius 0.2654 m.
EGO_HL = 2.4462
EGO_HW = 0.9184
PED_R = 0.2654
TTC_THRESH = 1.0
LAG = 4  # 0.2 s backward window at 20 Hz


def f(x, d=None):
    try:
        return float(x)
    except Exception:
        return d


def load_trace(path):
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


def _backward_yaw(t, x, y, i, last_yaw, min_disp=0.02):
    j = max(0, i - LAG)
    if i > j:
        dx = x[i] - x[j]
        dy = y[i] - y[j]
        if math.hypot(dx, dy) >= min_disp and t[i] > t[j]:
            return math.atan2(dy, dx), True
    return last_yaw, False


def reconstruct_arrays(frames, th, yaw0, walk_yaw, thresh=TTC_THRESH,
                       hl=None, hw=None, r=None):
    """Return dict with arrays and summary metrics for one trace."""
    hl = EGO_HL if hl is None else hl
    hw = EGO_HW if hw is None else hw
    r = PED_R if r is None else r
    n = len(frames)
    ts = [f(fr.get("t"), 0.0) for fr in frames]
    ex = [f(fr.get("ego_x"), 0.0) for fr in frames]
    ey = [f(fr.get("ego_y"), 0.0) for fr in frames]
    es = [f(fr.get("ego_speed")) for fr in frames]
    wx = [f(fr.get("walker_x")) for fr in frames]
    wy = [f(fr.get("walker_y")) for fr in frames]
    ws = [f(fr.get("walker_speed")) for fr in frames]
    rel = [bool(fr.get("released", fr.get("pedestrian_released", False)))
           for fr in frames]
    # ego heading (backward, no look-ahead)
    yaws = []
    last_yaw = yaw0
    fb = 0
    for i in range(n):
        last_yaw, ok = _backward_yaw(ts, ex, ey, i, last_yaw)
        if not ok:
            fb += 1
        yaws.append(last_yaw)
    # walker heading (backward, after release)
    wyaws = []
    last_wyaw = walk_yaw
    wfb = 0
    for i in range(n):
        if rel[i]:
            # require positive displacement; walker starts moving at release
            j = max(0, i - LAG)
            if i > j:
                dx = wx[i] - wx[j]
                dy = wy[i] - wy[j]
                if math.hypot(dx, dy) >= 0.005 and ts[i] > ts[j]:
                    last_wyaw = math.atan2(dy, dx)
                elif math.hypot(dx, dy) < 0.005:
                    wfb += 1
        wyaws.append(last_wyaw)
    # per-frame TTC in window
    ttcs = []
    clrs = []
    idx_win = [i for i in range(n) if ts[i] >= th - 1e-9]
    for i in idx_win:
        v_e = es[i] if (es[i] is not None and es[i] > 0.03) else 0.0
        vx_e = v_e * math.cos(yaws[i])
        vy_e = v_e * math.sin(yaws[i])
        if rel[i] and wx[i] is not None and wy[i] is not None:
            sp = ws[i]
            if sp is None or sp < 0.0:
                j = max(0, i - 1)
                if ts[i] > ts[j] and wx[j] is not None:
                    sp = math.hypot(wx[i] - wx[j], wy[i] - wy[j]) / (ts[i] - ts[j])
                else:
                    sp = 0.0
            if sp < 0.03:
                sp = 0.0
            vx_p = sp * math.cos(wyaws[i])
            vy_p = sp * math.sin(wyaws[i])
        else:
            vx_p = vy_p = 0.0
        if wx[i] is None or wy[i] is None:
            ttc = INF
            clr = INF
        else:
            ttc = ttc_ego_ped(ex[i], ey[i], yaws[i], vx_e, vy_e,
                              wx[i], wy[i], vx_p, vy_p, hl, hw, r)
            clr = clearance_ego_ped(ex[i], ey[i], yaws[i], wx[i], wy[i],
                                    hl, hw, r)
        ttcs.append((ts[i], ttc))
        clrs.append((ts[i], clr))
    finite = [(t, v) for t, v in ttcs if not math.isinf(v)]
    if finite:
        t_min, min_ttc = min(finite, key=lambda x: (x[1], x[0]))
        safety = min_ttc - thresh
    else:
        t_min, min_ttc, safety = None, INF, INF
    first_lt = next((t for t, v in ttcs if v < thresh), None)
    dur = 0.0
    for k in range(1, len(ttcs)):
        if ttcs[k][1] < thresh:
            dur += max(0.0, ttcs[k][0] - ttcs[k - 1][0])
    if ttcs and ttcs[0][1] < thresh:
        dur += 0.05
    min_clr = min([c for t, c in clrs if not math.isinf(c)], default=INF)
    return {
        "ts": [t for t, v in ttcs], "ttc": [v for t, v in ttcs],
        "yaws": yaws, "wyaws": wyaws, "n_win": len(idx_win),
        "n_frames": n, "min_ttc_s": min_ttc, "min_ttc_time_s": t_min,
        "first_ttc_lt_1_s": first_lt, "duration_ttc_lt_1_s": dur,
        "safety_margin_s": safety, "min_clearance_m": min_clr,
        "heading_fallback_frames": fb, "walker_heading_fallback_frames": wfb,
        "window_start": ttcs[0][0] if ttcs else None,
        "window_end": ttcs[-1][0] if ttcs else None,
    }


def process_run(row, thresh=TTC_THRESH, hl=None, hw=None, r=None):
    """row needs: valid, run_id, model, source_experiment?, out_dir, collision fields"""
    out = {
        "run_id": row.get("run_id", ""), "model": row.get("model", ""),
        "out_dir": row.get("out_dir", ""),
        "source_experiment": row.get("source_experiment", ""),
        "v_target": row.get("v_target", row.get("v_ego_target", "")),
        "vp": row.get("vp", row.get("v_ped_target", "")),
        "delta_t_target": row.get("delta_t_target", ""),
        "valid": row.get("valid", ""),
        "collision": 0, "near_miss": 0, "failure": 0,
        "min_ttc_s": "", "min_ttc_time_s": "", "first_ttc_lt_1_s": "",
        "duration_ttc_lt_1_s": "", "safety_margin_s": "",
        "min_clearance_m": "", "n_frames_window": 0,
        "window_start": "", "window_end": "",
        "heading_fallback_frames": "", "walker_heading_fallback_frames": "",
        "ttc_quality": "",
    }
    if str(row.get("valid")) != "1":
        out["ttc_quality"] = "invalid"
        return out, None
    od = row.get("out_dir", "")
    tp_ = os.path.join(od, "trace.jsonl")
    sp_ = os.path.join(od, "summary.json")
    if not os.path.exists(tp_) or os.path.getsize(tp_) == 0:
        out["ttc_quality"] = "missing_trace"
        return out, None
    try:
        s = json.load(open(sp_))
    except Exception:
        s = {}
    frames = load_trace(tp_)
    if not frames:
        out["ttc_quality"] = "missing_trace"
        return out, None
    th = f(s.get("t_handover_s"))
    if th is None:
        th = f(row.get("t_handover"))
    if th is None:
        # fallback: first interaction frame
        inter = [f(fr.get("t")) for fr in frames if fr.get("phase") == "interaction"]
        if inter:
            th = inter[0]
    yaw0 = f(s.get("yaw_at_handover_deg"))
    if yaw0 is None:
        yaw0 = f(row.get("yaw_at_handover"))
    geom = s.get("geometry") or {}
    cyaw = f(geom.get("crossing_yaw"), 0.0)
    wyaw = f(((geom.get("walker") or {}).get("walk_yaw")), None)
    if wyaw is None:
        wyaw = cyaw
    if yaw0 is None:
        yaw0 = cyaw
    res = reconstruct_arrays(frames, th, math.radians(yaw0),
                             math.radians(wyaw), thresh, hl=hl, hw=hw, r=r)
    coll = row.get("collision_pedestrian")
    coll = (str(coll) in ("1", "True", "true")) if not isinstance(coll, bool) else coll
    # fallback from summary if CSV missing
    if row.get("collision_pedestrian") in (None, ""):
        coll = bool(s.get("collision_pedestrian"))
    out.update({
        "collision": int(bool(coll)),
        "min_ttc_s": ("%.4f" % res["min_ttc_s"]) if not math.isinf(res["min_ttc_s"]) else "inf",
        "min_ttc_time_s": ("" if res["min_ttc_time_s"] is None else "%.3f" % res["min_ttc_time_s"]),
        "first_ttc_lt_1_s": ("" if res["first_ttc_lt_1_s"] is None else "%.3f" % res["first_ttc_lt_1_s"]),
        "duration_ttc_lt_1_s": "%.3f" % res["duration_ttc_lt_1_s"],
        "safety_margin_s": ("%.4f" % res["safety_margin_s"]) if not math.isinf(res["safety_margin_s"]) else "inf",
        "min_clearance_m": ("%.3f" % res["min_clearance_m"]) if not math.isinf(res["min_clearance_m"]) else "inf",
        "n_frames_window": res["n_win"],
        "window_start": "" if res["window_start"] is None else "%.3f" % res["window_start"],
        "window_end": "" if res["window_end"] is None else "%.3f" % res["window_end"],
        "heading_fallback_frames": res["heading_fallback_frames"],
        "walker_heading_fallback_frames": res["walker_heading_fallback_frames"],
    })
    nm = (not coll) and (not math.isinf(res["min_ttc_s"])) and (res["min_ttc_s"] < thresh)
    out["near_miss"] = int(bool(nm))
    out["failure"] = int(bool(coll) or bool(nm))
    q = "ok"
    if res["n_win"] == 0:
        q = "no_window"
    elif res["n_win"] < 5:
        q = "short_window"
    out["ttc_quality"] = q
    return out, res


def main():
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--db", default="/home/lab2439/Work/XXL/repo/carla-autodrive-validation/"
                    "ghost_pedestrian_v5c/results/all_runs.csv")
    ap.add_argument("--out", default="/home/lab2439/Work/XXL/repo/carla-autodrive-validation/"
                    "ghost_pedestrian_v6/results/ttc_runs.csv")
    ap.add_argument("--hl", type=float, default=None)
    ap.add_argument("--hw", type=float, default=None)
    ap.add_argument("--r", type=float, default=None)
    args = ap.parse_args()
    global EGO_HL, EGO_HW, PED_R
    if args.hl is not None:
        EGO_HL = args.hl
    if args.hw is not None:
        EGO_HW = args.hw
    if args.r is not None:
        PED_R = args.r
    print("geometry hl=%.4f hw=%.4f r=%.4f" % (EGO_HL, EGO_HW, PED_R), flush=True)
    rows = list(csv.DictReader(open(args.db)))
    out_rows = []
    n_done = 0
    for r in rows:
        o, _ = process_run(r)
        out_rows.append(o)
        n_done += 1
        if n_done % 500 == 0:
            print("processed", n_done, flush=True)
    keys = list(out_rows[0].keys())
    with open(args.out, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=keys)
        w.writeheader()
        w.writerows(out_rows)
    print("wrote", args.out, len(out_rows))


if __name__ == "__main__":
    main()
