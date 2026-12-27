#!/usr/bin/env python3
"""Read-only offline audit of handover-inclusive TTC windows for all valid V7/V8 runs.

For each valid row in the frozen run ledger:
  * read raw summary.json, trace.jsonl and trace_ext.jsonl (never write);
  * locate the handover frame as the first trace.jsonl row with phase=="interaction"
    and align trace_ext.jsonl row-by-row (trace_ext has no frame field);
  * verify previous row is warmup, handover t == round(t_handover_s,5), state complete;
  * reproduce the original V7/V8 filter (t >= t_handover_full - 1e-9) and the
    handover-inclusive filter (index >= handover_row) using the same paper geometry
    (ego oriented rectangle vs pedestrian circle) and strict min TTC < 1.0 s label;
  * compare min TTC, TTC-only failure labels, stored joint labels and per-config
    counts/H-L-U (alpha=0.20 Wilson rule);
  * report handover-frame pedestrian actual speed and TTC.
"""
import argparse, csv, json, math, os, sys, time
from collections import defaultdict, Counter

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_REPO = os.path.abspath(os.path.join(HERE, ".."))
# Exact paper geometry constants / solver math used by V7/V8/V9 (V6-A measured values).
EGO_HL = 2.4462
EGO_HW = 0.9184
EGO_OFF_X = -0.0063
EGO_OFF_Y = 0.0
PED_R = 0.2654
THRESH = 1.0
INF = float("inf")
ALPHA = 0.20
Z = 1.959963984540054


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
        if s >= 0.0 and abs(dy + vy * s) <= hw + 1e-9:
            best = min(best, s)
    elif vx > 1e-12:
        s = (-(hl + r) - dx) / vx
        if s >= 0.0 and abs(dy + vy * s) <= hw + 1e-9:
            best = min(best, s)
    if vy < -1e-12:
        s = ((hw + r) - dy) / vy
        if s >= 0.0 and abs(dx + vx * s) <= hl + 1e-9:
            best = min(best, s)
    elif vy > 1e-12:
        s = (-(hw + r) - dy) / vy
        if s >= 0.0 and abs(dx + vx * s) <= hl + 1e-9:
            best = min(best, s)
    rr = r * r
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            cx, cy = sx * hl, sy * hw
            ax, ay = dx - cx, dy - cy
            b = ax * vx + ay * vy
            c = ax * ax + ay * ay - rr
            disc = b * b - v2 * c
            if disc < 0.0:
                continue
            sq = math.sqrt(disc)
            for s in ((-b - sq) / v2, (-b + sq) / v2):
                if s < 0.0:
                    continue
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


def frame_ttc(e):
    """Exact V7/V8/V9 reference-TTC frame calculation from trace_ext fields."""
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
    # V7/V8 night_ttc.reference_ttcs uses the frozen paper constants EGO_HL/EGO_HW
    # (not per-frame rounded bbox extents); keep that exact geometry here.
    return ttc_ego_ped(cx, cy, yaw, vx, vy, wcx, wcy, wvx, wvy,
                       hl=EGO_HL, hw=EGO_HW, r=PED_R)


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
            "n": len(ts), "start_t": ts[0] if ts else None,
            "end_t": ts[-1] if ts else None,
            "failure_ttc": int((not math.isinf(minv)) and minv < THRESH)}


def score_indices(ext, trace, indices):
    ts, vs, frs = [], [], []
    missing = 0
    for i in indices:
        e = ext[i]
        t = fnum(e.get("t"))
        if t is None:
            missing += 1; continue
        try:
            v = frame_ttc(e)
        except Exception:
            missing += 1; continue
        ts.append(t); vs.append(v); frs.append(trace[i].get("frame"))
    if missing:
        raise ValueError("missing_state_frames=%d" % missing)
    if not ts:
        raise ValueError("empty_window")
    return summarize(ts, vs, frs)


def score_before(ext, trace, th_full):
    idx = [i for i, e in enumerate(ext)
           if fnum(e.get("t"), -1.0) >= float(th_full) - 1e-9]
    return score_indices(ext, trace, idx)


def wilson(k, n):
    if n <= 0:
        return 0.0, 0.0, 0.0
    p = k / float(n)
    den = 1.0 + Z * Z / n
    c = (p + Z * Z / (2 * n)) / den
    h = Z * math.sqrt(p * (1 - p) / n + Z * Z / (4 * n * n)) / den
    return max(0.0, c - h), min(1.0, c + h), p


def hlu(k, n):
    lo, hi, _ = wilson(k, n)
    return "H" if lo >= ALPHA else ("L" if hi < ALPHA else "U")


def fmt_t(x, nd=9):
    if x is None: return ""
    if math.isinf(x): return "inf"
    return ("%." + str(nd) + "f") % x


def intcol(row, key, default=0):
    try:
        v = row.get(key)
        return default if v in (None, "") else int(float(v))
    except Exception:
        return default


def audit_version(version, repo, outdir):
    ledger_path = os.path.join(repo, f"ghost_pedestrian_{version}", "results", f"run_ledger_{version}.csv")
    ledger = list(csv.DictReader(open(ledger_path)))
    valid = [r for r in ledger if r.get("count_valid") == "1"]
    print(f"[{version}] ledger rows={len(ledger)} valid={len(valid)}", flush=True)
    checks = Counter()
    issues = []
    per_run = []
    cfg = defaultdict(lambda: {"n": 0, "before_k_ttc": 0, "after_k_ttc": 0,
                               "before_k_joint": 0, "after_k_joint": 0,
                               "label_changed": 0, "ttc_changed": 0,
                               "hand_released": 0, "hand_speed_pos": 0,
                               "meta": None})
    changes = []
    t0 = time.time()
    for nidx, r in enumerate(valid, 1):
        out = r["out_dir"]
        rid = r["run_id"]
        model = r.get("model", "")
        if version == "v7":
            cfg_key = (model, r.get("task", ""), r.get("v_target", ""), r.get("vp", ""), r.get("delta_t_target", ""))
        else:
            cfg_key = (model, r.get("v_target", ""), r.get("vp", ""), r.get("delta_t_target", ""))
        g = cfg[cfg_key]
        if g["meta"] is None:
            g["meta"] = {"task": r.get("task", ""), "group": r.get("group", ""),
                         "model": model, "v_target": r.get("v_target", ""),
                         "vp": r.get("vp", ""), "delta_t": r.get("delta_t_target", "")}
        try:
            d = json.load(open(os.path.join(out, "summary.json")))
            tr = load_jsonl(os.path.join(out, "trace.jsonl"))
            ext = load_jsonl(os.path.join(out, "trace_ext.jsonl"))
        except Exception as exc:
            issues.append({"run_id": rid, "issue": "read_error", "detail": str(exc)})
            continue
        checks["summary_final"] += int(d.get("status") == "final")
        checks["same_len_trace_ext"] += int(len(tr) == len(ext))
        if len(tr) != len(ext):
            issues.append({"run_id": rid, "issue": "length_mismatch", "trace": len(tr), "ext": len(ext)})
            continue
        aligned = all(tr[i].get("t") == ext[i].get("t") and tr[i].get("phase") == ext[i].get("phase")
                      for i in range(len(tr)))
        checks["row_aligned"] += int(aligned)
        if not aligned:
            issues.append({"run_id": rid, "issue": "row_alignment_mismatch"})
            continue
        h_idx = next((i for i, x in enumerate(tr) if x.get("phase") == "interaction"), None)
        if h_idx is None:
            issues.append({"run_id": rid, "issue": "no_interaction_row"})
            continue
        checks["handover_row_found"] += 1
        checks["handover_first_interaction"] += int(all(tr[i].get("phase") != "interaction" for i in range(h_idx)))
        prev = tr[h_idx - 1] if h_idx > 0 else None
        prev_warm = bool(prev and prev.get("phase") == "warmup")
        checks["prev_warmup"] += int(prev_warm)
        th_full = float(d["t_handover_s"])
        th_round = round(th_full, 5)
        t_h = ext[h_idx].get("t")
        round_ok = t_h is not None and abs(float(t_h) - th_round) <= 1e-9
        checks["handover_t_round_match"] += int(round_ok)
        try:
            hand_ttc = frame_ttc(ext[h_idx]); state_ok = True
        except Exception:
            hand_ttc = None; state_ok = False
        checks["handover_state_complete"] += int(state_ok)
        released = bool(ext[h_idx].get("released", tr[h_idx].get("released", False)))
        wvx = fnum(ext[h_idx].get("walker_vx"), 0.0); wvy = fnum(ext[h_idx].get("walker_vy"), 0.0)
        wspeed = math.hypot(wvx or 0.0, wvy or 0.0)
        wspeed_field = fnum(ext[h_idx].get("walker_speed_act"))
        try:
            before = score_before(ext, tr, th_full)
        except Exception as exc:
            before = {"min_ttc": None, "min_time": None, "min_frame": None, "n": 0,
                      "start_t": None, "end_t": None, "failure_ttc": None, "error": str(exc)}
        try:
            after = score_indices(ext, tr, list(range(h_idx, len(ext))))
        except Exception as exc:
            after = {"min_ttc": None, "min_time": None, "min_frame": None, "n": 0,
                     "start_t": None, "end_t": None, "failure_ttc": None, "error": str(exc)}
        # original ledger checks
        ledger_min = fnum(r.get("minimum_ttc_s"))
        ledger_fail = intcol(r, "failure_circle", default=None)
        ledger_coll = intcol(r, "collision_pedestrian", default=0)
        before_ok = (before.get("failure_ttc") is not None and ledger_fail is not None and
                     before["failure_ttc"] == ledger_fail and
                     ((math.isinf(before["min_ttc"]) and r.get("minimum_ttc_s") == "inf") or
                      (not math.isinf(before["min_ttc"]) and ledger_min is not None and
                       abs(before["min_ttc"] - ledger_min) <= 1e-4)))
        checks["before_reproduced"] += int(before_ok)
        if not before_ok:
            issues.append({"run_id": rid, "issue": "ledger_reproduction_mismatch",
                           "ledger_min": r.get("minimum_ttc_s"), "ledger_fail": ledger_fail,
                           "calc_min": fmt_t(before.get("min_ttc")), "calc_fail": before.get("failure_ttc")})
        checks["handover_excluded_before"] += int(
            before.get("start_t") is not None and float(before["start_t"]) > float(t_h) + 1e-9)
        checks["handover_included_after"] += int(
            after.get("start_t") is not None and abs(float(after["start_t"]) - float(t_h)) <= 1e-9)
        # window end same & frames +1
        checks["window_frames_added_one"] += int(
            before.get("n") is not None and after.get("n") is not None and int(after["n"]) - int(before["n"]) == 1)
        checks["window_end_same"] += int(
            before.get("end_t") is not None and after.get("end_t") is not None and abs(float(before["end_t"]) - float(after["end_t"])) <= 1e-9)
        # TTC-only and joint failure labels
        before_ttc_fail = before.get("failure_ttc")
        after_ttc_fail = after.get("failure_ttc")
        before_joint = int(bool(ledger_coll) or bool(before_ttc_fail))
        after_joint = int(bool(ledger_coll) or bool(after_ttc_fail))
        checks["ttc_failure_label_changed"] += int(before_ttc_fail is not None and after_ttc_fail is not None and before_ttc_fail != after_ttc_fail)
        checks["joint_failure_label_changed"] += int(before_joint != after_joint)
        mb, ma = before.get("min_ttc"), after.get("min_ttc")
        if mb is None or ma is None:
            min_changed = 0; delta = None
        elif math.isinf(mb) and math.isinf(ma):
            min_changed = 0; delta = None
        elif math.isinf(mb) or math.isinf(ma):
            min_changed = 1; delta = None
        else:
            min_changed = int(abs(mb - ma) > 1e-12); delta = ma - mb
        checks["min_ttc_changed"] += min_changed
        checks["handover_released"] += int(released)
        checks["handover_walker_speed_positive"] += int(wspeed > 0.03)
        checks["handover_ttc_finite"] += int(hand_ttc is not None and not math.isinf(hand_ttc))
        checks["handover_ttc_lt1"] += int(hand_ttc is not None and not math.isinf(hand_ttc) and hand_ttc < THRESH)
        g["n"] += 1
        g["before_k_ttc"] += int(before_ttc_fail or 0)
        g["after_k_ttc"] += int(after_ttc_fail or 0)
        g["before_k_joint"] += int(before_joint or 0)
        g["after_k_joint"] += int(after_joint or 0)
        g["ttc_changed"] += min_changed
        lab_changed = int(before_ttc_fail != after_ttc_fail or before_joint != after_joint)
        g["label_changed"] += lab_changed
        g["hand_released"] += int(released)
        g["hand_speed_pos"] += int(wspeed > 0.03)
        rec = {
            "version": version, "run_id": rid, "task": r.get("task", ""), "group": r.get("group", ""),
            "model": model, "v_target": r.get("v_target", ""), "vp": r.get("vp", ""),
            "delta_t_target": r.get("delta_t_target", ""), "seed": r.get("seed", ""),
            "phase": r.get("phase", ""), "out_dir": out,
            "t_handover_full_s": repr(th_full), "t_handover_round5_s": t_h,
            "handover_row_index": h_idx, "handover_frame": tr[h_idx].get("frame"),
            "prev_t": prev.get("t") if prev else None,
            "prev_phase": prev.get("phase") if prev else None,
            "next_t": tr[h_idx + 1].get("t") if h_idx + 1 < len(tr) else None,
            "trace_len": len(tr), "trace_ext_len": len(ext),
            "trace_ext_row_aligned": int(aligned),
            "handover_state_complete": int(state_ok),
            "handover_released": int(released),
            "handover_walker_vx": wvx, "handover_walker_vy": wvy,
            "handover_walker_speed_mps": round(wspeed, 6),
            "handover_walker_speed_act": wspeed_field,
            "handover_ttc_s": fmt_t(hand_ttc),
            "before_window_start_t": before.get("start_t"),
            "before_window_end_t": before.get("end_t"),
            "before_window_frames": before.get("n"),
            "before_min_ttc_s": fmt_t(mb),
            "before_min_time_s": before.get("min_time"),
            "before_failure_ttc": before_ttc_fail,
            "before_joint_failure": before_joint,
            "after_window_start_t": after.get("start_t"),
            "after_window_end_t": after.get("end_t"),
            "after_window_frames": after.get("n"),
            "after_min_ttc_s": fmt_t(ma),
            "after_min_time_s": after.get("min_time"),
            "after_min_frame": after.get("min_frame"),
            "after_first_ttc_lt_1_s": after.get("first_lt1"),
            "after_failure_ttc": after_ttc_fail,
            "after_joint_failure": after_joint,
            "min_ttc_changed": min_changed,
            "delta_min_ttc_s": fmt_t(delta) if delta is not None else "",
            "ttc_failure_label_changed": int(before_ttc_fail != after_ttc_fail),
            "joint_failure_label_changed": int(before_joint != after_joint),
            "ledger_minimum_ttc_s": r.get("minimum_ttc_s", ""),
            "ledger_failure_circle": r.get("failure_circle", ""),
            "ledger_collision_pedestrian": r.get("collision_pedestrian", ""),
            "before_reproduced_ledger": int(before_ok),
        }
        per_run.append(rec)
        if min_changed or before_ttc_fail != after_ttc_fail or before_joint != after_joint:
            changes.append({
                "version": version, "run_id": rid, "task": r.get("task", ""), "model": model,
                "v_target": r.get("v_target", ""), "vp": r.get("vp", ""),
                "delta_t_target": r.get("delta_t_target", ""), "seed": r.get("seed", ""),
                "handover_frame": tr[h_idx].get("frame"), "handover_released": int(released),
                "handover_walker_speed_mps": round(wspeed, 6),
                "handover_ttc_s": fmt_t(hand_ttc),
                "before_min_ttc_s": fmt_t(mb), "after_min_ttc_s": fmt_t(ma),
                "before_failure_ttc": before_ttc_fail, "after_failure_ttc": after_ttc_fail,
                "before_joint_failure": before_joint, "after_joint_failure": after_joint,
                "after_min_frame": after.get("min_frame"),
                "after_min_time_s": after.get("min_time"),
                "handover_is_after_min_frame": int(after.get("min_frame") == tr[h_idx].get("frame")),
            })
        if nidx % 1000 == 0:
            print(f"[{version}] processed {nidx}/{len(valid)} elapsed={time.time()-t0:.1f}s", flush=True)
    # write per-run CSV
    fields = list(per_run[0].keys()) if per_run else []
    per_path = os.path.join(outdir, f"{version}_per_run_ttc_window_audit.csv")
    with open(per_path, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=fields); w.writeheader(); w.writerows(per_run)
    # config aggregation
    cfg_rows = []
    for key in sorted(cfg):
        g = cfg[key]; meta = g["meta"]; n = g["n"]
        if n == 0: continue
        bl, bh, bp = wilson(g["before_k_ttc"], n)
        al, ah, ap = wilson(g["after_k_ttc"], n)
        bjl, bjh, bjp = wilson(g["before_k_joint"], n)
        ajl, ajh, ajp = wilson(g["after_k_joint"], n)
        cfg_rows.append({
            "task": meta["task"], "group": meta["group"], "model": meta["model"],
            "v_target": meta["v_target"], "vp": meta["vp"], "delta_t_target": meta["delta_t"],
            "n_valid": n,
            "before_k_ttc": g["before_k_ttc"], "before_rate_ttc_pct": round(100 * bp, 2),
            "before_wilson_low_pct": round(100 * bl, 2), "before_wilson_high_pct": round(100 * bh, 2),
            "before_label_ttc": hlu(g["before_k_ttc"], n),
            "after_k_ttc": g["after_k_ttc"], "after_rate_ttc_pct": round(100 * ap, 2),
            "after_wilson_low_pct": round(100 * al, 2), "after_wilson_high_pct": round(100 * ah, 2),
            "after_label_ttc": hlu(g["after_k_ttc"], n),
            "delta_k_ttc": g["after_k_ttc"] - g["before_k_ttc"],
            "before_k_joint": g["before_k_joint"], "before_label_joint": hlu(g["before_k_joint"], n),
            "after_k_joint": g["after_k_joint"], "after_label_joint": hlu(g["after_k_joint"], n),
            "delta_k_joint": g["after_k_joint"] - g["before_k_joint"],
            "ttc_changed_runs": g["ttc_changed"],
            "label_changed_runs": g["label_changed"],
            "handover_released_runs": g["hand_released"],
            "handover_speed_pos_runs": g["hand_speed_pos"],
        })
    cfg_fields = list(cfg_rows[0].keys()) if cfg_rows else []
    with open(os.path.join(outdir, f"{version}_by_config_before_after.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=cfg_fields); w.writeheader(); w.writerows(cfg_rows)
    change_fields = ["version", "run_id", "task", "model", "v_target", "vp", "delta_t_target",
                     "seed", "handover_frame", "handover_released", "handover_walker_speed_mps",
                     "handover_ttc_s", "before_min_ttc_s", "after_min_ttc_s",
                     "before_failure_ttc", "after_failure_ttc", "before_joint_failure",
                     "after_joint_failure", "after_min_frame", "after_min_time_s",
                     "handover_is_after_min_frame"]
    with open(os.path.join(outdir, f"{version}_changes.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=change_fields); w.writeheader(); w.writerows(changes)
    hand_speeds = [float(r["handover_walker_speed_mps"]) for r in per_run]
    hand_finite_ttc = [fnum(r["handover_ttc_s"]) for r in per_run
                       if r["handover_ttc_s"] not in ("", "inf")]
    summary = {
        "version": version, "ledger": ledger_path, "valid_runs": len(valid),
        "audited_runs": len(per_run), "issues": issues,
        "checks": dict(checks),
        "global_before_failures_ttc": sum(int(r["before_failure_ttc"] or 0) for r in per_run),
        "global_after_failures_ttc": sum(int(r["after_failure_ttc"] or 0) for r in per_run),
        "global_before_failures_joint": sum(int(r["before_joint_failure"] or 0) for r in per_run),
        "global_after_failures_joint": sum(int(r["after_joint_failure"] or 0) for r in per_run),
        "config_count": len(cfg_rows),
        "changed_run_count": len(changes),
        "handover_speed_mps_stats": {
            "n_total": len(hand_speeds), "n_gt_0p03": sum(1 for s in hand_speeds if s > 0.03),
            "min": min(hand_speeds) if hand_speeds else None,
            "max": max(hand_speeds) if hand_speeds else None,
            "mean": (sum(hand_speeds) / len(hand_speeds)) if hand_speeds else None,
            "histogram_rounded_0p1": dict(Counter(round(s, 1) for s in hand_speeds)),
        },
        "handover_ttc_stats": {
            "n_finite": len(hand_finite_ttc),
            "n_inf": len(per_run) - len(hand_finite_ttc),
            "n_lt1": sum(1 for v in hand_finite_ttc if v < THRESH),
            "min_finite": min(hand_finite_ttc) if hand_finite_ttc else None,
        },
        "changed_configs": sorted({(c["model"], c["v_target"], c["vp"], c["delta_t_target"], c["task"]) for c in changes}),
    }
    with open(os.path.join(outdir, f"{version}_audit_summary.json"), "w") as fh:
        json.dump(summary, fh, indent=2, default=str)
    print(f"[{version}] DONE audited={len(per_run)} configs={len(cfg_rows)} changed={len(changes)} "
          f"before_ttc={summary['global_before_failures_ttc']} after_ttc={summary['global_after_failures_ttc']} "
          f"before_joint={summary['global_before_failures_joint']} after_joint={summary['global_after_failures_joint']}", flush=True)
    print(f"[{version}] handover speed stats: {summary['handover_speed_mps_stats']} ttc: {summary['handover_ttc_stats']}", flush=True)
    print(f"[{version}] checks: {dict(checks)}", flush=True)
    if changes:
        print(f"[{version}] first changes: {changes[:5]}", flush=True)
    return summary


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--versions", default="v7,v8")
    ap.add_argument("--repo", default=DEFAULT_REPO)
    ap.add_argument("--outdir", default=HERE)
    args = ap.parse_args()
    os.makedirs(args.outdir, exist_ok=True)
    summaries = {}
    for v in [x.strip() for x in args.versions.split(",") if x.strip()]:
        summaries[v] = audit_version(v, args.repo, args.outdir)
    with open(os.path.join(args.outdir, "combined_audit_summary.json"), "w") as fh:
        json.dump(summaries, fh, indent=2, default=str)


if __name__ == "__main__":
    main()
