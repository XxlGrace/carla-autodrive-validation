#!/usr/bin/env python3
"""Independent corrected paper-TTC scorer with handover frame included.

New post-handover scoring convention (fixes the old rounded-time window bug):
  * align trace_ext.jsonl row-by-row to trace.jsonl (trace_ext has no frame field);
  * locate handover as the first trace row with phase == "interaction";
  * verify previous row is warmup and handover t == round(t_handover_s, 5);
  * score indices handover_row .. end (handover frame included, no initialization frames);
  * keep the paper geometry/math (oriented ego rectangle vs pedestrian circle,
    constant current planar velocity, strict min TTC < 1.0 s failure) and the
    original observation end condition unchanged.

Geometry default `paper`: EGO_HL=2.4462 m, EGO_HW=0.9184 m, PED_R=0.2654 m
(frozen V6-A/V7/V8/V9 values). `recorded` uses the trace_ext bbox hl/hw fields
with the same fallbacks as score_v9.py (tiny rounding difference only).

CLI:
  python score_paper_ttc_corrected.py --run-dir /path/to/run
  python score_paper_ttc_corrected.py --ledger run_ledger_v8.csv --out corrected.csv
"""
import argparse, csv, json, math, os, sys

EGO_HL = 2.4462
EGO_HW = 0.9184
EGO_OFF_X = -0.0063
EGO_OFF_Y = 0.0
PED_R = 0.2654
THRESH = 1.0
INF = float("inf")


def fnum(x, d=None):
    try:
        if x is None or x == "": return d
        v = float(x)
        return d if math.isnan(v) else v
    except Exception:
        return d


def load_jsonl(path):
    out = []
    with open(path) as fh:
        for line in fh:
            line = line.strip()
            if line:
                out.append(json.loads(line))
    return out


def point_rect_distance(px, py, hl, hw):
    qx = max(abs(px) - hl, 0.0)
    qy = max(abs(py) - hw, 0.0)
    return math.hypot(qx, qy)


def ttc_rect_circle(dx, dy, vx, vy, hl, hw, r):
    if point_rect_distance(dx, dy, hl, hw) <= r + 1e-12:
        return 0.0
    v2 = vx * vx + vy * vy
    if v2 < 1e-14:
        return INF
    best = INF
    if vx < -1e-12:
        s = ((hl + r) - dx) / vx
        if s >= 0.0 and abs(dy + vy * s) <= hw + 1e-9: best = min(best, s)
    elif vx > 1e-12:
        s = (-(hl + r) - dx) / vx
        if s >= 0.0 and abs(dy + vy * s) <= hw + 1e-9: best = min(best, s)
    if vy < -1e-12:
        s = ((hw + r) - dy) / vy
        if s >= 0.0 and abs(dx + vx * s) <= hl + 1e-9: best = min(best, s)
    elif vy > 1e-12:
        s = (-(hw + r) - dy) / vy
        if s >= 0.0 and abs(dx + vx * s) <= hl + 1e-9: best = min(best, s)
    rr = r * r
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            cx, cy = sx * hl, sy * hw
            ax, ay = dx - cx, dy - cy
            b = ax * vx + ay * vy
            c = ax * ax + ay * ay - rr
            disc = b * b - v2 * c
            if disc < 0.0: continue
            sq = math.sqrt(disc)
            for s in ((-b - sq) / v2, (-b + sq) / v2):
                if s < 0.0: continue
                px = dx + vx * s; py = dy + vy * s
                if (px - cx) * sx >= -1e-9 and (py - cy) * sy >= -1e-9:
                    best = min(best, s); break
    return best if best < INF else INF


def ttc_ego_ped(ex, ey, ego_yaw, vx_e, vy_e, px, py, vx_p, vy_p,
                hl=EGO_HL, hw=EGO_HW, r=PED_R):
    cs, sn = math.cos(ego_yaw), math.sin(ego_yaw)
    dx, dy = px - ex, py - ey
    dvx, dvy = vx_p - vx_e, vy_p - vy_e
    lx = dx * cs + dy * sn
    ly = -dx * sn + dy * cs
    lvx = dvx * cs + dvy * sn
    lvy = -dvx * sn + dvy * cs
    return ttc_rect_circle(lx, ly, lvx, lvy, hl, hw, r)


def frame_ttc(e, geometry="paper"):
    yaw = math.radians(fnum(e.get("ego_yaw_deg")))
    if e.get("ego_bbox_cx") is not None and e.get("ego_bbox_cy") is not None:
        cx, cy = fnum(e.get("ego_bbox_cx")), fnum(e.get("ego_bbox_cy"))
    else:
        ex, ey = fnum(e.get("ego_x")), fnum(e.get("ego_y"))
        if ex is None or ey is None:
            raise ValueError("missing_ego_position")
        offx = fnum(e.get("ego_bbox_off_x"), EGO_OFF_X); offy = fnum(e.get("ego_bbox_off_y"), EGO_OFF_Y)
        cs, sn = math.cos(yaw), math.sin(yaw)
        cx, cy = ex + cs * offx - sn * offy, ey + sn * offx + cs * offy
    vx, vy = fnum(e.get("ego_vx")), fnum(e.get("ego_vy"))
    if e.get("walker_bbox_cx") is not None and e.get("walker_bbox_cy") is not None:
        wcx, wcy = fnum(e.get("walker_bbox_cx")), fnum(e.get("walker_bbox_cy"))
    else:
        wcx, wcy = fnum(e.get("walker_x")), fnum(e.get("walker_y"))
    wvx, wvy = fnum(e.get("walker_vx")), fnum(e.get("walker_vy"))
    if None in (cx, cy, vx, vy, wcx, wcy, wvx, wvy):
        raise ValueError("missing_required_state")
    if geometry == "recorded":
        hl = fnum(e.get("ego_bbox_hl"), EGO_HL)
        hw = fnum(e.get("ego_bbox_hw"), EGO_HW)
    else:
        hl, hw = EGO_HL, EGO_HW
    return ttc_ego_ped(cx, cy, yaw, vx, vy, wcx, wcy, wvx, wvy,
                       hl=hl, hw=hw, r=PED_R)


def summarize(ts, vs, frames):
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
    return {"min_ttc": minv, "min_time": tmin, "min_frame": fmin,
            "first_lt1": first, "duration_lt1": dur,
            "n_frames": len(ts), "start_t": ts[0] if ts else None,
            "end_t": ts[-1] if ts else None,
            "failure_ttc": int((not math.isinf(minv)) and minv < THRESH)}


def score_run_dir(out_dir, geometry="paper"):
    """Score one run directory with the handover frame included."""
    d = json.load(open(os.path.join(out_dir, "summary.json")))
    tr = load_jsonl(os.path.join(out_dir, "trace.jsonl"))
    ext = load_jsonl(os.path.join(out_dir, "trace_ext.jsonl"))
    if len(tr) != len(ext):
        raise ValueError("trace/trace_ext length mismatch %d != %d" % (len(tr), len(ext)))
    for i in range(len(tr)):
        if tr[i].get("t") != ext[i].get("t") or tr[i].get("phase") != ext[i].get("phase"):
            raise ValueError("trace/trace_ext row mismatch at %d" % i)
    h_idx = next((i for i, r in enumerate(tr) if r.get("phase") == "interaction"), None)
    if h_idx is None:
        raise ValueError("no handover interaction row")
    if h_idx == 0 or tr[h_idx - 1].get("phase") != "warmup":
        raise ValueError("handover row not immediately after warmup")
    th_full = float(d["t_handover_s"]); th_round = round(th_full, 5)
    if abs(float(ext[h_idx]["t"]) - th_round) > 1e-9:
        raise ValueError("handover t mismatch: %s vs round(%s,5)=%s" % (ext[h_idx]["t"], th_full, th_round))
    ts, vs, frs = [], [], []
    for i in range(h_idx, len(ext)):
        t = fnum(ext[i].get("t"))
        if t is None:
            raise ValueError("missing t at row %d" % i)
        vs_i = frame_ttc(ext[i], geometry=geometry)
        ts.append(t); vs.append(vs_i); frs.append(tr[i].get("frame"))
    s = summarize(ts, vs, frs)
    hand = frame_ttc(ext[h_idx], geometry=geometry)
    coll = d.get("collisions_all") or []
    ped = any("walker" in (c.get("other") or "") for c in coll)
    return {
        "out_dir": out_dir, "geometry_mode": geometry,
        "geometry": {"ego_hl": EGO_HL, "ego_hw": EGO_HW, "ped_r": PED_R,
                     "threshold": THRESH, "strict_lt": True},
        "handover_row_index": h_idx, "handover_frame": tr[h_idx].get("frame"),
        "handover_t_full_s": th_full, "handover_t_round5_s": ext[h_idx].get("t"),
        "handover_released": bool(ext[h_idx].get("released", tr[h_idx].get("released", False))),
        "handover_walker_speed_mps": math.hypot(fnum(ext[h_idx].get("walker_vx"), 0.0) or 0.0,
                                                fnum(ext[h_idx].get("walker_vy"), 0.0) or 0.0),
        "handover_ttc_s": hand,
        "window_start_t": s["start_t"], "window_end_t": s["end_t"],
        "window_frames": s["n_frames"],
        "minimum_ttc_s": "inf" if math.isinf(s["min_ttc"]) else repr(s["min_ttc"]),
        "minimum_ttc_time_s": s["min_time"], "minimum_ttc_frame": s["min_frame"],
        "first_ttc_lt_1_s": s["first_lt1"], "duration_ttc_lt_1_s": s["duration_lt1"],
        "failure_ttc": s["failure_ttc"],
        "collision_pedestrian": int(ped),
        "failure_joint": int(ped or bool(s["failure_ttc"])),
        "ttc_quality": "ok",
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--run-dir")
    ap.add_argument("--ledger")
    ap.add_argument("--out")
    ap.add_argument("--geometry", choices=["paper", "recorded"], default="paper")
    a = ap.parse_args()
    if a.run_dir:
        print(json.dumps(score_run_dir(a.run_dir, geometry=a.geometry), indent=2, default=str))
        return
    if a.ledger:
        rows = [r for r in csv.DictReader(open(a.ledger)) if r.get("count_valid") == "1"]
        out = []
        for r in rows:
            try:
                res = score_run_dir(r["out_dir"], geometry=a.geometry)
                res.update({
                    "run_id": r.get("run_id", ""), "task": r.get("task", ""),
                    "model": r.get("model", ""), "v_target": r.get("v_target", ""),
                    "vp": r.get("vp", ""), "delta_t_target": r.get("delta_t_target", ""),
                    "seed": r.get("seed", ""), "phase": r.get("phase", ""),
                })
            except Exception as exc:
                res = {"run_id": r.get("run_id", ""), "out_dir": r.get("out_dir", ""),
                       "ttc_quality": "error:%s" % str(exc)[:80], "failure_ttc": "",
                       "failure_joint": ""}
            out.append(res)
        fields = list(out[0].keys()) if out else []
        if a.out:
            with open(a.out, "w", newline="") as fh:
                w = csv.DictWriter(fh, fieldnames=fields, extrasaction="ignore")
                w.writeheader(); w.writerows(out)
            print("wrote", a.out, len(out))
        else:
            print(json.dumps(out, indent=2, default=str))
        return
    ap.print_help()


if __name__ == "__main__":
    main()
