#!/usr/bin/env python3
"""P0 offline audit (no CARLA):
1) corrected relative walker-velocity anomaly criterion by phase,
2) verified CARLA local right/left axes,
3) first circle overlap vs first exact bbox overlap,
4) rectangle-rectangle continuous TTC (offline + full-state reference),
5) old vs new failure labels and H/L/U per point comparison.
"""
import csv, json, math, os, sys, collections, statistics as st
R="/home/lab2439/Work/XXL/repo/carla-autodrive-validation/ghost_pedestrian_v6night"
W="/home/lab2439/Work/XXL/v6night_runs"
sys.path.insert(0, R+"/scripts")
import night_ttc as T
from ttc import point_rect_distance, INF

EL, EW = T.EGO_HL, T.EGO_HW
WL, WW = 0.18768, 0.18768   # measured walker bbox half extents (ext logs)
OFFX, OFFY = T.EGO_OFF_X, T.EGO_OFF_Y
THRESH = 1.0

def fnum(x, d=None):
    try: return float(x)
    except Exception: return d

def wrap_deg(a):
    while a > 180: a -= 360
    while a < -180: a += 360
    return a

def center(x, y, yaw, ox, oy):
    cs, sn = math.cos(yaw), math.sin(yaw)
    return x + cs * ox - sn * oy, y + sn * ox + cs * oy

def corners(cx, cy, yaw, hl, hw):
    cs, sn = math.cos(yaw), math.sin(yaw)
    return [(cx + cs * lx - sn * ly, cy + sn * lx + cs * ly)
            for lx, ly in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw))]

def axes(yaw):
    cs, sn = math.cos(yaw), math.sin(yaw)
    return [(cs, sn), (-sn, cs)]

def interval_overlap_pen(p1, p2):
    # smallest translation distance if overlapping; 0 if separated/touching
    best = INF
    for ax, ay in axes_from_poly(p1) + axes_from_poly(p2):
        q1 = [x * ax + y * ay for x, y in p1]
        q2 = [x * ax + y * ay for x, y in p2]
        ov = min(max(q1), max(q2)) - max(min(q1), min(q2))
        if ov <= 0:
            return 0.0
        best = min(best, ov)
    return best

def axes_from_poly(poly):
    out = []
    for i in range(len(poly)):
        x1, y1 = poly[i]; x2, y2 = poly[(i+1) % len(poly)]
        vx, vy = x2 - x1, y2 - y1
        n = math.hypot(vx, vy)
        out.append((-vy / n, vx / n))
    return out

def point_in_poly(p, poly):
    x, y = p; inside = False; n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]; x2, y2 = poly[(i+1) % n]
        if ((y1 > y) != (y2 > y)) and (x < (x2 - x1) * (y - y1) / (y2 - y1 + 1e-30) + x1):
            inside = not inside
    return inside

def seg_pt(p, a, b):
    vx, vy = b[0] - a[0], b[1] - a[1]
    l2 = vx * vx + vy * vy
    t = 0.0 if l2 < 1e-18 else max(0.0, min(1.0, ((p[0] - a[0]) * vx + (p[1] - a[1]) * vy) / l2))
    return math.hypot(p[0] - a[0] - t * vx, p[1] - a[1] - t * vy)

def seg_inter(a, b, c, d):
    def cr(o, p, q): return (p[0] - o[0]) * (q[1] - o[1]) - (p[1] - o[1]) * (q[0] - o[0])
    d1 = cr(c, d, a); d2 = cr(c, d, b); d3 = cr(a, b, c); d4 = cr(a, b, d)
    if ((d1 > 0 and d2 < 0) or (d1 < 0 and d2 > 0)) and ((d3 > 0 and d4 < 0) or (d3 < 0 and d4 > 0)):
        return True
    def on(o, p, q):
        return (abs(cr(o, p, q)) < 1e-12 and
                min(o[0], p[0]) - 1e-12 <= q[0] <= max(o[0], p[0]) + 1e-12 and
                min(o[1], p[1]) - 1e-12 <= q[1] <= max(o[1], p[1]) + 1e-12)
    return on(c, d, a) or on(c, d, b) or on(a, b, c) or on(a, b, d)

def poly_gap(p1, p2):
    if any(point_in_poly(p, p2) for p in p1) or any(point_in_poly(p, p1) for p in p2):
        return 0.0
    best = INF
    for i in range(len(p1)):
        for j in range(len(p2)):
            a, b = p1[i], p1[(i+1) % len(p1)]; c, d = p2[j], p2[(j+1) % len(p2)]
            if not seg_inter(a, b, c, d):
                best = min(best, seg_pt(a, c, d), seg_pt(b, c, d), seg_pt(c, a, b), seg_pt(d, a, b))
    return best

def obb_ttc(c1x, c1y, yaw1, vx1, vy1, hl1, hw1,
            c2x, c2y, yaw2, vx2, vy2, hl2, hw2):
    """Continuous TTC for two translating oriented rectangles (SAT swept)."""
    axes_all = axes(yaw1) + axes(yaw2)
    enter = -INF; exit = INF
    for ax, ay in axes_all:
        # projection radius of each OBB
        def rad(yaw, hl, hw):
            cs, sn = math.cos(yaw), math.sin(yaw)
            # projections of local axes onto axis
            return hl * abs(ax * cs + ay * sn) + hw * abs(-ax * sn + ay * cs)
        a_c = c1x * ax + c1y * ay; b_c = c2x * ax + c2y * ay
        R = rad(yaw1, hl1, hw1) + rad(yaw2, hl2, hw2)
        d = b_c - a_c
        vr = (vx2 - vx1) * ax + (vy2 - vy1) * ay
        if abs(vr) < 1e-12:
            if abs(d) > R + 1e-10:
                return INF
            lo, hi = -INF, INF
        else:
            t1 = (-R - d) / vr; t2 = (R - d) / vr
            lo, hi = (t1, t2) if t1 <= t2 else (t2, t1)
        enter = max(enter, lo); exit = min(exit, hi)
        if enter > exit + 1e-10:
            return INF
    if exit < -1e-9:
        return INF
    if enter <= 1e-9:
        return 0.0
    return enter

def offline_frames(frames, th, yaw0, walk_yaw):
    ts = [fnum(x.get("t"), 0.0) for x in frames]
    ex = [fnum(x.get("ego_x"), 0.0) for x in frames]
    ey = [fnum(x.get("ego_y"), 0.0) for x in frames]
    es = [fnum(x.get("ego_speed")) for x in frames]
    wx = [fnum(x.get("walker_x")) for x in frames]
    wy = [fnum(x.get("walker_y")) for x in frames]
    ws = [fnum(x.get("walker_speed")) for x in frames]
    rel = [bool(x.get("released", x.get("pedestrian_released", False))) for x in frames]
    n = len(frames); yaws = []; last = yaw0
    for i in range(n):
        j = max(0, i - 4)
        if i > j and ts[i] > ts[j]:
            dx, dy = ex[i] - ex[j], ey[i] - ey[j]
            if math.hypot(dx, dy) >= 0.02:
                last = math.atan2(dy, dx)
        yaws.append(last)
    wyaws = []; lastw = walk_yaw
    for i in range(n):
        if rel[i]:
            j = max(0, i - 4)
            if i > j and ts[i] > ts[j]:
                dx, dy = wx[i] - wx[j], wy[i] - wy[j]
                if math.hypot(dx, dy) >= 0.005:
                    lastw = math.atan2(dy, dx)
        wyaws.append(lastw)
    out = []
    for i in range(n):
        if ts[i] < th - 1e-9:
            continue
        ve = es[i] if (es[i] is not None and es[i] > 0.03) else 0.0
        vx_e, vy_e = ve * math.cos(yaws[i]), ve * math.sin(yaws[i])
        if rel[i] and wx[i] is not None and wy[i] is not None:
            sp = ws[i]
            if sp is None or sp < 0:
                j = max(0, i - 1)
                sp = math.hypot(wx[i] - wx[j], wy[i] - wy[j]) / (ts[i] - ts[j]) if ts[i] > ts[j] else 0.0
            if sp < 0.03:
                sp = 0.0
            vx_p, vy_p = sp * math.cos(wyaws[i]), sp * math.sin(wyaws[i])
        else:
            vx_p = vy_p = 0.0
        ecx, ecy = center(ex[i], ey[i], yaws[i], OFFX, OFFY)
        clr = INF
        if wx[i] is not None and wy[i] is not None:
            cs, sn = math.cos(yaws[i]), math.sin(yaws[i])
            dx, dy = wx[i] - ecx, wy[i] - ecy
            lx = dx * cs + dy * sn
            ly = -dx * sn + dy * cs
            clr = point_rect_distance(lx, ly, EL, EW) - T.PED_R
        out.append({"i": i, "t": ts[i], "ex": ex[i], "ey": ey[i], "ecx": ecx, "ecy": ecy,
                    "yaw": yaws[i], "ve": ve, "vx_e": vx_e, "vy_e": vy_e,
                    "wx": wx[i], "wy": wy[i], "ws": ws[i], "wyaw": wyaws[i],
                    "rel": rel[i], "vx_p": vx_p, "vy_p": vy_p, "clr_circle": clr,
                    "lx": lx if wx[i] is not None else None})
    return out, yaws, wyaws, rel, ts, ex, ey, wx, wy

def summ(ts, vals, thresh=THRESH):
    finite = [(t, v) for t, v in zip(ts, vals) if not math.isinf(v)]
    if finite:
        tmin, minv = min(finite, key=lambda x: (x[1], x[0]))
    else:
        tmin, minv = None, INF
    first = next((t for t, v in zip(ts, vals) if v < thresh), None)
    dur = 0.0
    for k in range(1, len(ts)):
        if vals[k] < thresh:
            dur += max(0.0, ts[k] - ts[k-1])
    if vals and vals[0] < thresh:
        dur += 0.05
    return minv, tmin, first, dur

def wilson(k, n, z=1.96):
    if n <= 0: return (float('nan'), float('nan'))
    p = k / float(n); d = 1 + z*z/n; c = (p + z*z/(2*n))/d
    h = z*math.sqrt(p*(1-p)/n + z*z/(4*n*n))/d
    return max(0.0, c-h), min(1.0, c+h)

def lab(k, n):
    if n <= 0: return "N"
    lo, hi = wilson(k, n)
    return "H" if lo >= 0.20 else ("L" if hi < 0.20 else "U")


def obb_self_test(n=300):
    import random
    rng = random.Random(20261220)
    passed = 0; checked = 0; mismatch = 0
    for _ in range(n):
        x1, y1 = rng.uniform(-5, 5), rng.uniform(-5, 5)
        x2, y2 = rng.uniform(-5, 5), rng.uniform(-5, 5)
        yaw1, yaw2 = rng.uniform(-math.pi, math.pi), rng.uniform(-math.pi, math.pi)
        vx1, vy1 = rng.uniform(-8, 8), rng.uniform(-8, 8)
        vx2, vy2 = rng.uniform(-6, 6), rng.uniform(-6, 6)
        hl1, hw1 = 2.4462, 0.9184; hl2, hw2 = 0.1877, 0.1877
        # skip initial overlap
        p1 = corners(x1, y1, yaw1, hl1, hw1); p2 = corners(x2, y2, yaw2, hl2, hw2)
        if interval_overlap_pen(p1, p2) > 0:
            continue
        ttc = obb_ttc(x1, y1, yaw1, vx1, vy1, hl1, hw1, x2, y2, yaw2, vx2, vy2, hl2, hw2)
        if math.isinf(ttc) or ttc > 5:
            continue
        checked += 1
        def pen_at(t):
            a = corners(x1 + vx1*t, y1 + vy1*t, yaw1, hl1, hw1)
            b = corners(x2 + vx2*t, y2 + vy2*t, yaw2, hl2, hw2)
            return interval_overlap_pen(a, b)
        before = pen_at(max(0.0, ttc - 5e-5))
        # Rounded-observer tolerance: a valid first-contact time has separation
        # just before and positive overlap somewhere within 1 ms after ttc
        # (very shallow grazing can have an overlap interval much shorter than 2 ms).
        at = max(pen_at(ttc + dt) for dt in (1e-5, 5e-5, 1e-4, 5e-4, 1e-3))
        if before <= 1e-9 and at > 0:
            passed += 1
        else:
            mismatch += 1
    return {"checked_finite": checked, "passed": passed, "mismatch": mismatch, "n_random": n}

def main():
    ledger = list(csv.DictReader(open(R+"/results/run_ledger.csv")))
    valid = [r for r in ledger if r.get("count_valid") == "1"]
    # dedup logical valid
    seen = set(); vrows = []
    for r in valid:
        k = (r["task"], r["logical_repeat"])
        if k in seen: continue
        seen.add(k); vrows.append(r)
    audit_old = {a["run_id"]: a for a in csv.DictReader(open(R+"/results/ttc_audit.csv"))}
    # tasks info
    tasks = {r["task"]: r for r in csv.DictReader(open(R+"/tasks/V6_tasks.csv"))}
    # validate local axes convention empirically using geometry of a run
    first = vrows[0]; od = first["out_dir"]; s0 = json.load(open(od+"/summary.json"))
    geom0 = s0.get("geometry") or {}
    cross = geom0.get("crossing") or [0,0]; wstart = (geom0.get("walker") or {}).get("start") or [0,0]
    cyaw = math.radians(geom0.get("crossing_yaw", 0.0))
    dx, dy = wstart[0]-cross[0], wstart[1]-cross[1]
    ly_wstart = -dx*math.sin(cyaw) + dy*math.cos(cyaw)
    lx_wstart = dx*math.cos(cyaw) + dy*math.sin(cyaw)
    # In the frozen scenario, walker_start is +4 m along cross_tf.get_right_vector() (CARLA +local y = right)
    axis_check = {"crossing": cross, "walker_start": wstart, "crossing_yaw": geom0.get("crossing_yaw"),
                  "walker_start_local_lx": lx_wstart, "walker_start_local_ly": ly_wstart,
                  "scenario_right_offset_m": geom0.get("walker", {}).get("start_off_m"),
                  "carla_local_plus_y_is_right": bool(geom0.get("walker", {}).get("start_off_m", 0) > 0 and ly_wstart > 0)}
    # per-run rect-rect TTC and old/new comparison
    run_rows = []; zero_rows = []
    per_task = collections.defaultdict(list)
    for r in vrows:
        rid = r["run_id"]; od = r["out_dir"]
        summj = json.load(open(od+"/summary.json"))
        trace = T.load_jsonl(od+"/trace.jsonl"); ext = T.load_jsonl(od+"/trace_ext.jsonl")
        th = fnum(summj.get("t_handover_s"), 0.0)
        yaw0 = math.radians(fnum(summj.get("yaw_at_handover_deg"), 0.0))
        geom = summj.get("geometry") or {}
        wyaw = math.radians(fnum(((geom.get("walker") or {}).get("walk_yaw")), fnum(geom.get("crossing_yaw"), 0.0)))
        ost, _, _, _, ts_tr, _, _, _, _ = offline_frames(trace, th, yaw0, wyaw)
        # offline rectangle TTC per window frame (only frames with walker)
        off_ts = []; off_rect = []; off_circle = []
        for s in ost:
            off_ts.append(s["t"])
            if s["wx"] is None or s["wy"] is None:
                off_rect.append(INF); off_circle.append(INF); continue
            # circle old primary value recomputed (should match audit)
            off_circle.append(T.ttc_ego_ped(s["ecx"], s["ecy"], s["yaw"], s["vx_e"], s["vy_e"],
                                            s["wx"], s["wy"], s["vx_p"], s["vy_p"], EL, EW, T.PED_R))
            ccx, ccy = s["ecx"], s["ecy"]
            rccx, rccy = s["wx"], s["wy"]
            ttc = obb_ttc(ccx, ccy, s["yaw"], s["vx_e"], s["vy_e"], EL, EW,
                          rccx, rccy, s["wyaw"], s["vx_p"], s["vy_p"], WL, WW)
            off_rect.append(ttc)
        # reference ext frames
        ref_ts = []; ref_rect = []
        for e in ext:
            t = fnum(e.get("t"), -1.0)
            if t < th - 1e-9: continue
            if e.get("walker_bbox_cx") is None or e.get("walker_bbox_cy") is None:
                continue
            ref_ts.append(t)
            yaw_e = math.radians(fnum(e.get("ego_yaw_deg"), 0.0))
            yaw_w = math.radians(fnum(e.get("walker_yaw_deg"), 0.0))
            ttc = obb_ttc(fnum(e.get("ego_bbox_cx"), 0.0), fnum(e.get("ego_bbox_cy"), 0.0), yaw_e,
                          fnum(e.get("ego_vx"), 0.0), fnum(e.get("ego_vy"), 0.0),
                          fnum(e.get("ego_bbox_hl"), EL), fnum(e.get("ego_bbox_hw"), EW),
                          fnum(e.get("walker_bbox_cx"), 0.0), fnum(e.get("walker_bbox_cy"), 0.0), yaw_w,
                          fnum(e.get("walker_vx"), 0.0), fnum(e.get("walker_vy"), 0.0),
                          fnum(e.get("walker_bbox_hl"), WL), fnum(e.get("walker_bbox_hw"), WW))
            ref_rect.append(ttc)
        min_off_rect, tmin_off_rect, first_off_rect, dur_off_rect = summ(off_ts, off_rect)
        min_ref_rect, tmin_ref_rect, first_ref_rect, dur_ref_rect = summ(ref_ts, ref_rect)
        old = audit_old.get(rid, {})
        coll = int(r.get("collision_pedestrian") == "1")
        old_off_fail = int(r.get("off_failure") == "1")
        old_ref_fail = int(r.get("ref_failure") == "1")
        new_off_nm = int((not coll) and (not math.isinf(min_off_rect)) and (min_off_rect < THRESH))
        new_ref_nm = int((not coll) and (not math.isinf(min_ref_rect)) and (min_ref_rect < THRESH))
        new_off_fail = int(coll or new_off_nm)
        new_ref_fail = int(coll or new_ref_nm)
        row = {"run_id": rid, "task": r["task"], "group": r["group"], "model": r["model"],
               "kind": r["kind"], "v": r["v_target"], "vp": r["vp"], "dt": r["delta_t_target"],
               "collision": coll,
               "old_min_ttc_off": old.get("min_ttc_off", ""), "old_min_ttc_ref": old.get("min_ttc_ref", ""),
               "new_min_ttc_rect_off": ("%.6f" % min_off_rect) if not math.isinf(min_off_rect) else "inf",
               "new_min_ttc_rect_ref": ("%.6f" % min_ref_rect) if not math.isinf(min_ref_rect) else "inf",
               "new_min_time_rect_off": ("%.3f" % tmin_off_rect) if tmin_off_rect is not None else "",
               "new_first_lt1_rect_off": ("%.3f" % first_off_rect) if first_off_rect is not None else "",
               "new_duration_lt1_rect_off": "%.3f" % dur_off_rect,
               "old_off_failure": old_off_fail, "old_ref_failure": old_ref_fail,
               "new_off_failure": new_off_fail, "new_ref_failure": new_ref_fail,
               "old_off_near_miss": int(not coll and old_off_fail),
               "new_off_near_miss": new_off_nm,
               "off_fail_flip": int(old_off_fail != new_off_fail),
               "ref_fail_flip": int(old_ref_fail != new_ref_fail),
               "old_min_ttc_zero": int(old.get("min_ttc_off") not in ("inf", "", None) and float(old.get("min_ttc_off")) == 0.0),
               "new_rect_ttc_zero": int((not math.isinf(min_off_rect)) and min_off_rect == 0.0),
               "old_near_threshold": old.get("near_threshold_0p9_1p1", "")}
        run_rows.append(row); per_task[r["task"]].append(row)
        # P0 zero-run audit only old circle-zero uncollided
        if row["old_min_ttc_zero"] and not coll:
            # exact bbox overlap frames + first/last (reference boxes)
            bbox_frames = []
            for e in ext:
                t = fnum(e.get("t"), -1.0)
                if t < th - 1e-9: continue
                yaw_e = math.radians(fnum(e.get("ego_yaw_deg"), 0.0))
                yaw_w = math.radians(fnum(e.get("walker_yaw_deg"), 0.0))
                ep = corners(fnum(e.get("ego_bbox_cx"), 0.0), fnum(e.get("ego_bbox_cy"), 0.0), yaw_e,
                             fnum(e.get("ego_bbox_hl"), EL), fnum(e.get("ego_bbox_hw"), EW))
                wp = corners(fnum(e.get("walker_bbox_cx"), 0.0), fnum(e.get("walker_bbox_cy"), 0.0), yaw_w,
                             fnum(e.get("walker_bbox_hl"), WL), fnum(e.get("walker_bbox_hw"), WW))
                pen = interval_overlap_pen(ep, wp)
                if pen > 0:
                    cs, sn = math.cos(yaw_e), math.sin(yaw_e)
                    dx = fnum(e.get("walker_bbox_cx"), 0.0) - fnum(e.get("ego_bbox_cx"), 0.0)
                    dy = fnum(e.get("walker_bbox_cy"), 0.0) - fnum(e.get("ego_bbox_cy"), 0.0)
                    lx = dx * cs + dy * sn; ly = -dx * sn + dy * cs   # +ly is CARLA local +Y = RIGHT
                    # use frame time as key; store pen, lx, ly
                    bbox_frames.append({"t": t, "pen": pen, "lx": lx, "ly": ly})
            # circle overlap frames from offline circle TTC
            circ_idx = [k for k, v in enumerate(off_circle) if v == 0.0]
            t_c_first = off_ts[circ_idx[0]] if circ_idx else None
            t_c_last = off_ts[circ_idx[-1]] if circ_idx else None
            # local coords at first circle overlap (offline)
            st0 = ost[circ_idx[0]] if circ_idx else None
            if st0 and st0["wx"] is not None:
                cs, sn = math.cos(st0["yaw"]), math.sin(st0["yaw"])
                dxc = st0["wx"] - st0["ecx"]; dyc = st0["wy"] - st0["ecy"]
                clx = dxc * cs + dyc * sn; cly = -dxc * sn + dyc * cs
            else:
                clx = cly = None
            def quad_name(lx, ly):
                if lx is None or ly is None: return ""
                f = "front" if lx > 0 else "rear"
                s = "right" if ly > 0 else "left"
                return f + "_" + s
            if bbox_frames:
                t_b_first = bbox_frames[0]["t"]; t_b_last = bbox_frames[-1]["t"]
                first_b = bbox_frames[0]
                b_lx, b_ly = first_b["lx"], first_b["ly"]
                max_pen = max(x["pen"] for x in bbox_frames)
                min_gap = 0.0
                exact_any = 1
            else:
                t_b_first = t_b_last = None; b_lx = b_ly = None; max_pen = 0.0
                # compute min gap over ext frames
                ming = INF
                for e in ext:
                    t = fnum(e.get("t"), -1.0)
                    if t < th - 1e-9: continue
                    yaw_e = math.radians(fnum(e.get("ego_yaw_deg"), 0.0)); yaw_w = math.radians(fnum(e.get("walker_yaw_deg"), 0.0))
                    ep = corners(fnum(e.get("ego_bbox_cx"), 0.0), fnum(e.get("ego_bbox_cy"), 0.0), yaw_e,
                                 fnum(e.get("ego_bbox_hl"), EL), fnum(e.get("ego_bbox_hw"), EW))
                    wp = corners(fnum(e.get("walker_bbox_cx"), 0.0), fnum(e.get("walker_bbox_cy"), 0.0), yaw_w,
                                 fnum(e.get("walker_bbox_hl"), WL), fnum(e.get("walker_bbox_hw"), WW))
                    ming = min(ming, poly_gap(ep, wp))
                min_gap = ming if not math.isinf(ming) else 0.0
                exact_any = 0
            # velocity steps and phase-resolved anomaly
            # build frame list from trace with t, walker pos, released; compute steps between consecutive released frames
            trf = []
            for x in trace:
                t = fnum(x.get("t"), -1.0)
                if t < th - 1e-9: continue
                if x.get("walker_x") is None or x.get("walker_y") is None: continue
                if not bool(x.get("released", x.get("pedestrian_released", False))): continue
                trf.append((t, fnum(x.get("walker_x")), fnum(x.get("walker_y"))))
            steps = []
            for i in range(1, len(trf)):
                t0, x0, y0 = trf[i-1]; t1, x1, y1 = trf[i]
                if t1 <= t0: continue
                steps.append({"t": t1, "t0": t0, "vx": (x1-x0)/(t1-t0), "vy": (y1-y0)/(t1-t0), "x": x1, "y": y1})
            # timeline anchors for phases: use exact bbox interval if exists else circle interval
            a_start = t_b_first if exact_any else t_c_first
            a_end = t_b_last if exact_any else t_c_last
            # Stable pre-contact window: 0.5 s immediately before contact start
            # (excludes the walker's post-release acceleration ramp; baseline is
            # the observed pre-contact velocity, never a fixed m/s threshold).
            if a_start is not None:
                pre_lo = a_start - 0.5
                pre_steps = [st for st in steps if pre_lo - 1e-9 <= st["t"] < a_start - 1e-9]
                if len(pre_steps) < 3:
                    pre_steps = [st for st in steps if st["t"] < a_start - 1e-9][-12:]
            else:
                pre_steps = steps[-12:]
                pre_lo = pre_steps[0]["t"] if pre_steps else -INF
            base = pre_steps if pre_steps else []
            if base:
                bvx = st.median([z["vx"] for z in base]); bvy = st.median([z["vy"] for z in base])
            else:
                vp = fnum(r.get("vp"), 0.0)
                bvx, bvy = vp * math.cos(wyaw), vp * math.sin(wyaw)
            base_speed = math.hypot(bvx, bvy)
            # relative criterion: residual vector norm vs pre-contact baseline
            threshold = max(0.35, 0.25 * base_speed)
            phase_max = {"pre": (0.0, None), "during": (0.0, None), "post": (0.0, None)}
            phase_stats = {"pre": [], "during": [], "post": []}
            for stp in steps:
                t = stp["t"]
                err = math.hypot(stp["vx"] - bvx, stp["vy"] - bvy)
                if a_start is None:
                    ph = "pre" if t >= pre_lo - 1e-9 else None
                elif t < a_start - 1e-9:
                    ph = "pre" if t >= pre_lo - 1e-9 else None
                elif t <= a_end + 1e-9:
                    ph = "during"
                elif t <= a_end + 0.5 + 1e-9:
                    ph = "post"
                else:
                    ph = None
                if ph is None:
                    continue
                phase_stats[ph].append(err)
                if err > phase_max[ph][0]:
                    phase_max[ph] = (err, t)
            # include step that ends just after a_end (post) already; steps after +0.5 ignored
            def phase_flag(ph):
                return int(phase_max[ph][0] > threshold + 1e-9 and phase_max[ph][1] is not None)
            flags = {ph: phase_flag(ph) for ph in phase_max}
            all_errs = [(phase_max[ph][0], ph, phase_max[ph][1]) for ph in phase_max]
            # tie priority: post > during > pre only when above threshold; none otherwise
            max_err = max(x[0] for x in all_errs)
            if max_err > threshold + 1e-9:
                cands = [x for x in all_errs if abs(x[0] - max_err) <= 1e-12]
                pr = {"post": 2, "during": 1, "pre": 0}
                max_err, max_phase, t_anom = max(cands, key=lambda x: pr[x[1]])
            else:
                max_phase, t_anom = "none", None
            lag = (t_anom - a_end) if (t_anom is not None and a_end is not None and max_phase == "post") else None
            post_t = phase_max["post"][1]
            post_lag = (post_t - a_end) if (post_t is not None and a_end is not None) else None
            # old fixed criterion on this run (max speed >2.3 in +-0.45s around first circle overlap OR |dy|>0.02)
            old_bump = 0; old_max_spd = 0.0
            if t_c_first is not None:
                for stp in steps:
                    if abs(stp["t"] - t_c_first) <= 0.45:
                        sp = math.hypot(stp["vx"], stp["vy"])
                        old_max_spd = max(old_max_spd, sp)
                # old also used y jump >0.02 after release in window (from prior script); recompute
                prev = None
                for i in range(len(trf)):
                    t, x, y = trf[i]
                    if abs(t - t_c_first) <= 0.45 and prev is not None:
                        if abs(y - prev[2]) > 0.02: old_bump = 1
                    prev = trf[i]
                if old_max_spd > 2.3: old_bump = 1
            zero_rows.append({
                "run_id": rid, "task": r["task"], "group": r["group"], "model": r["model"],
                "v": r["v_target"], "vp": r["vp"], "dt": r["delta_t_target"],
                "carla_right_side_sign_check": "local +ly = CARLA get_right_vector (+4 m walker start)" if axis_check["carla_local_plus_y_is_right"] else "CHECK_FAILED",
                "t_first_circle_overlap": ("%.3f" % t_c_first) if t_c_first is not None else "",
                "t_last_circle_overlap": ("%.3f" % t_c_last) if t_c_last is not None else "",
                "n_circle_overlap_frames": len(circ_idx),
                "t_first_exact_bbox_overlap": ("%.3f" % t_b_first) if t_b_first is not None else "",
                "t_last_exact_bbox_overlap": ("%.3f" % t_b_last) if t_b_last is not None else "",
                "n_exact_bbox_overlap_frames": len(bbox_frames),
                "first_circle_overlap_delay_vs_bbox_s": (round(t_c_first - t_b_first, 3) if (t_c_first is not None and t_b_first is not None) else ""),
                "quadrant_first_circle": quad_name(clx, cly),
                "quadrant_first_exact_bbox": quad_name(b_lx, b_ly),
                "first_bbox_local_forward_lx": round(b_lx, 4) if b_lx is not None else "",
                "first_bbox_local_right_ly": round(b_ly, 4) if b_ly is not None else "",
                "exact_bbox_overlap_any": exact_any,
                "max_exact_bbox_penetration_mm": round(max_pen * 1000, 2),
                "min_exact_bbox_gap_mm": round(min_gap * 1000, 2),
                "baseline_vx": round(bvx, 4), "baseline_vy": round(bvy, 4),
                "baseline_speed": round(base_speed, 4), "anomaly_threshold_mps": round(threshold, 4),
                "residual_pre_max": round(phase_max["pre"][0], 4), "residual_during_max": round(phase_max["during"][0], 4),
                "residual_post_max": round(phase_max["post"][0], 4),
                "anomaly_pre": flags["pre"], "anomaly_during": flags["during"], "anomaly_post": flags["post"],
                "max_residual": round(max_err, 4), "max_residual_phase": max_phase,
                "t_max_residual": ("%.3f" % t_anom) if t_anom is not None else "",
                "max_residual_lag_after_bbox_end_s": (round(lag, 3) if lag is not None else ""),
                "post_residual_peak_time": ("%.3f" % post_t) if post_t is not None else "",
                "post_residual_lag_after_bbox_end_s": (round(post_lag, 3) if post_lag is not None else ""),
                "during_residual_peak_time": ("%.3f" % phase_max["during"][1]) if phase_max["during"][1] is not None else "",
                "old_fixed_gt2p3_flag": old_bump, "old_max_walker_speed_0p45": round(old_max_spd, 3),
                "old_fixed_delta_vs_new_after": int(old_bump != flags["post"]),
                "new_rect_min_ttc_off": row["new_min_ttc_rect_off"],
                "new_rect_ttc_zero": row["new_rect_ttc_zero"],
                "new_off_failure": row["new_off_failure"],
            })
    # write run table and zero audit table
    with open(R+"/results/ttc_rect_rect_runs.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(run_rows[0].keys())); w.writeheader(); w.writerows(run_rows)
    with open(R+"/results/p0_zero_audit.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(zero_rows[0].keys())); w.writeheader(); w.writerows(zero_rows)
    # per-task labels old/new
    task_rows = []
    for t in sorted(per_task, key=lambda x: (tasks[x]["order"] if x in tasks else 999, x)):
        rs = per_task[t]; n = len(rs)
        k_old = sum(x["old_off_failure"] for x in rs); k_new = sum(x["new_off_failure"] for x in rs)
        k_ref_old = sum(x["old_ref_failure"] for x in rs); k_ref_new = sum(x["new_ref_failure"] for x in rs)
        l_old = lab(k_old, n); l_new = lab(k_new, n)
        l_ref_old = lab(k_ref_old, n); l_ref_new = lab(k_ref_new, n)
        task_rows.append({"task": t, "group": rs[0]["group"], "model": rs[0]["model"],
                          "v": rs[0]["v"], "vp": rs[0]["vp"], "dt": rs[0]["dt"], "n": n,
                          "k_old_off": k_old, "p_old_off": "%.5f" % (k_old / n) if n else "",
                          "label_old_off": l_old, "k_new_off": k_new,
                          "p_new_off": "%.5f" % (k_new / n) if n else "", "label_new_off": l_new,
                          "delta_k_off": k_new - k_old, "changed_off": int(l_old != l_new or k_old != k_new),
                          "label_changed_off": int(l_old != l_new),
                          "k_old_ref": k_ref_old, "k_new_ref": k_ref_new,
                          "label_old_ref": l_ref_old, "label_new_ref": l_ref_new,
                          "label_changed_ref": int(l_ref_old != l_ref_new),
                          "changed_ref": int(l_ref_old != l_ref_new or k_ref_old != k_ref_new)})
    with open(R+"/results/ttc_rect_rect_tasks.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(task_rows[0].keys())); w.writeheader(); w.writerows(task_rows)
    # summaries
    def rc(pred): return sum(1 for x in run_rows if pred(x))
    zr = zero_rows
    nz = len(zr)
    def zc(pred): return sum(1 for x in zr if pred(x))
    summary = {
        "axis_check": axis_check,
        "n_valid_runs": len(run_rows),
        "old_collision": sum(x["collision"] for x in run_rows),
        "old_off_failure": sum(x["old_off_failure"] for x in run_rows),
        "new_off_failure_rect": sum(x["new_off_failure"] for x in run_rows),
        "old_off_near_miss": sum(x["old_off_near_miss"] for x in run_rows),
        "new_off_near_miss_rect": sum(x["new_off_near_miss"] for x in run_rows),
        "run_old_to_new_flips": {
            "off_fail_1_to_0": rc(lambda x: x["old_off_failure"] == 1 and x["new_off_failure"] == 0),
            "off_fail_0_to_1": rc(lambda x: x["old_off_failure"] == 0 and x["new_off_failure"] == 1),
            "ref_fail_1_to_0": rc(lambda x: x["old_ref_failure"] == 1 and x["new_ref_failure"] == 0),
            "ref_fail_0_to_1": rc(lambda x: x["old_ref_failure"] == 0 and x["new_ref_failure"] == 1),
        },
        "tasks_changed_off_label": [x["task"] for x in task_rows if x["label_changed_off"]],
        "tasks_changed_off_any": [x["task"] for x in task_rows if x["changed_off"]],
        "tasks_changed_ref_label": [x["task"] for x in task_rows if x["label_changed_ref"]],
        "tasks_changed_ref_any": [x["task"] for x in task_rows if x["changed_ref"]],
        "obb_ttc_self_test": obb_self_test(),
        "zero_old_circle_n": nz,
        "zero_exact_bbox_overlap_any": zc(lambda x: x["exact_bbox_overlap_any"] == 1),
        "zero_circle_only_no_bbox": zc(lambda x: x["exact_bbox_overlap_any"] == 0),
        "zero_new_rect_ttc_zero": zc(lambda x: x["new_rect_ttc_zero"] == 1),
        "zero_quadrant_first_circle": dict(collections.Counter(x["quadrant_first_circle"] for x in zr)),
        "zero_quadrant_first_bbox": dict(collections.Counter(x["quadrant_first_exact_bbox"] for x in zr)),
        "zero_first_circle_vs_bbox_delay": {
            "n_with_both": sum(1 for x in zr if x["first_circle_overlap_delay_vs_bbox_s"] != ""),
            "median_delay": (st.median([x["first_circle_overlap_delay_vs_bbox_s"] for x in zr if x["first_circle_overlap_delay_vs_bbox_s"] != ""]) if any(x["first_circle_overlap_delay_vs_bbox_s"] != "" for x in zr) else None),
            "min_delay": (min([x["first_circle_overlap_delay_vs_bbox_s"] for x in zr if x["first_circle_overlap_delay_vs_bbox_s"] != ""]) if any(x["first_circle_overlap_delay_vs_bbox_s"] != "" for x in zr) else None),
            "max_delay": (max([x["first_circle_overlap_delay_vs_bbox_s"] for x in zr if x["first_circle_overlap_delay_vs_bbox_s"] != ""]) if any(x["first_circle_overlap_delay_vs_bbox_s"] != "" for x in zr) else None),
        },
        "zero_anomaly_phase_counts": {
            "pre": zc(lambda x: x["anomaly_pre"] == 1),
            "during": zc(lambda x: x["anomaly_during"] == 1),
            "post": zc(lambda x: x["anomaly_post"] == 1),
            "max_phase": dict(collections.Counter(x["max_residual_phase"] for x in zr)),
        },
        "zero_old_fixed_flag": zc(lambda x: x["old_fixed_gt2p3_flag"] == 1),
        "zero_old_fixed_flag_by_vp": dict(collections.Counter(x["vp"] for x in zr if x["old_fixed_gt2p3_flag"] == 1)),
        "zero_new_post_anomaly_by_vp": dict(collections.Counter(x["vp"] for x in zr if x["anomaly_post"] == 1)),
        "zero_old_vs_new_post_disagree": zc(lambda x: x["old_fixed_delta_vs_new_after"] == 1),
        "zero_threshold_median": st.median(x["anomaly_threshold_mps"] for x in zr),
        "zero_old_flag_high_vp_false_positives": zc(lambda x: x["old_fixed_gt2p3_flag"] == 1 and float(x["vp"]) > 2.3),
        "zero_phase_crosstab": {"%s/%s" % k: v for k, v in collections.Counter((x["anomaly_during"], x["anomaly_post"]) for x in zr).items()},
        "zero_anomaly_any": zc(lambda x: x["anomaly_during"] == 1 or x["anomaly_post"] == 1),
        "zero_post_lag_median": (st.median([x["post_residual_lag_after_bbox_end_s"] for x in zr if x["anomaly_post"] == 1]) if any(x["anomaly_post"] == 1 for x in zr) else None),
        "zero_post_lag_min": (min(x["post_residual_lag_after_bbox_end_s"] for x in zr if x["anomaly_post"] == 1) if any(x["anomaly_post"] == 1 for x in zr) else None),
        "zero_post_lag_max": (max(x["post_residual_lag_after_bbox_end_s"] for x in zr if x["anomaly_post"] == 1) if any(x["anomaly_post"] == 1 for x in zr) else None),
    }
    for ph in ("pre", "during", "post"):
        vals = [x["residual_"+ph+"_max"] for x in zr]
        summary["zero_residual_"+ph+"_median"] = st.median(vals)
        summary["zero_residual_"+ph+"_max"] = max(vals)
    # collision side stats from old+new runs
    coll_side = collections.Counter()
    for x in run_rows:
        if x["collision"]:
            pass
    # use p0 zero rows for bbox quadrants and earlier collision geometry not recomputed here; include split old vs new labels
    json.dump(summary, open(R+"/results/p0_summary.json", "w"), indent=1)
    print(json.dumps(summary, indent=1))
    print("TASK CHANGES:", [x for x in task_rows if x["label_changed_off"] or x["changed_off"]][:20])
    # print zero quadrant examples
    print("ZERO QUADS", summary["zero_quadrant_first_circle"])
    print("ZERO BBOX QUADS", summary["zero_quadrant_first_bbox"])
    # counts by old/new zero labels
    print("NEW RECT TTC0 split: exact", summary["zero_exact_bbox_overlap_any"], "circleonly", summary["zero_circle_only_no_bbox"], "new rect zero", summary["zero_new_rect_ttc_zero"])
    print("PHASE", summary["zero_anomaly_phase_counts"], "oldflag", summary["zero_old_fixed_flag"], "byvp", summary["zero_old_fixed_flag_by_vp"], "newpost_byvp", summary["zero_new_post_anomaly_by_vp"])
    print("THRESH median", summary["zero_threshold_median"], "resid medians", {p: summary["zero_residual_"+p+"_median"] for p in ("pre","during","post")})
    # sample zero rows
    for x in zr[:5]: print({k:x[k] for k in ("run_id","task","vp","quadrant_first_circle","quadrant_first_exact_bbox","t_first_circle_overlap","t_first_exact_bbox_overlap","exact_bbox_overlap_any","residual_pre_max","residual_during_max","residual_post_max","anomaly_pre","anomaly_during","anomaly_post","max_residual_phase","max_residual_lag_after_bbox_end_s","old_fixed_gt2p3_flag","new_rect_ttc_zero","new_off_failure")})
if __name__ == "__main__":
    main()
