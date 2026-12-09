#!/usr/bin/env python3
"""D1/D3: independent behaviour features and observed conflict timing.

Reads results/v3c/all_compatible_runs.csv and each run's trace.jsonl.
All times are relative to handover (ts = t - t_handover).

Outputs
  behaviour_features.csv  raw, outcome-independent ego/pedestrian behaviour
  event_timing.csv        conflict-zone occupancy, T_overlap, gap G, censoring
  feature_outcomes.csv    features joined with outcome labels (clearly derived)

Geometry (scheme D, unchanged):
  EGO_HALF_LEN = 2.45 m, EGO_HALF_WID = 0.975 m, PED_R = 0.35 m.
  Longitudinal conflict with the crossing line: |s| <= 2.45 + 0.35 = 2.80 m
  Lateral body overlap: |ped_lateral| <= 0.975 + 0.35 = 1.325 m
"""
import csv
import json
import math
import os

BASE = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
OUT = BASE + "/ghost_pedestrian_v3c/results"
EGO_HALF_LEN = 2.45
EGO_HALF_WID = 0.975
PED_R = 0.35
S_ZONE = EGO_HALF_LEN + PED_R          # 2.80
LAT_ZONE = EGO_HALF_WID + PED_R     # 1.325 body-overlap half width
BRAKE_ON = 0.3
STOP_V = 0.1
RESTART_V = 0.5
WIN = 5                                # 0.25 s at 20 Hz


def f(x, d=None):
    try:
        return float(x)
    except Exception:
        return d


def load_trace(r):
    p = os.path.join(r["out_dir"], "trace.jsonl")
    out = []
    if not os.path.exists(p):
        return out
    for line in open(p):
        try:
            out.append(json.loads(line))
        except Exception:
            pass
    return out


def first(seq, cond):
    return next((i for i in seq if cond(i)), None)


def smooth_brake(br, win=WIN):
    sm = [0.0] * len(br)
    for i in range(len(br)):
        a = max(0, i - win + 1)
        seg = br[a:i + 1]
        sm[i] = sum(seg) / float(len(seg))
    return sm


rows = list(csv.DictReader(open(os.path.join(OUT,
                                            "all_compatible_runs.csv"))))
feat, timing = [], []
for r in rows:
    sp = os.path.join(r["out_dir"], "summary.json")
    d = {}
    if os.path.exists(sp):
        try:
            d = json.load(open(sp))
        except Exception:
            d = {}
    tr = load_trace(r)
    th = d.get("t_handover_s")
    rec = {"run_id": r["run_id"], "source": r["source"],
           "model": r["model"], "v": r["v_target"], "dt": r["delta_t_target"],
           "vp": r["vp"], "config_key": r["config_key"],
           "valid": r["valid"], "outcome": r.get("termination_reason"),
           "t_handover_s": th, "n_records": len(tr)}
    tm = {"run_id": r["run_id"], "source": r["source"],
          "model": r["model"], "v": r["v_target"], "dt": r["delta_t_target"],
          "config_key": r["config_key"], "valid": r["valid"],
          "outcome": r.get("termination_reason")}
    if not tr or th is None:
        rec["note"] = "no_trace"
        feat.append(rec)
        timing.append(tm)
        continue
    ts = [x["t"] - th for x in tr]
    v = [f(x.get("ego_speed"), 0.0) for x in tr]
    br = [f(x.get("applied_brake"), 0.0) for x in tr]
    thr = [f(x.get("applied_throttle"), 0.0) for x in tr]
    s = [f(x.get("ego_longitudinal_distance")) for x in tr]
    ped = [f(x.get("ped_lateral")) for x in tr]
    n = len(tr)
    i0 = min(range(n), key=lambda i: abs(ts[i]))
    v0 = v[i0]
    rec["v0"] = round(v0, 3)
    rec["s0"] = round(s[i0], 3) if s[i0] is not None else None
    for win_t in (0.5, 1.0):
        j = min(range(n), key=lambda i: abs(ts[i] - win_t))
        rec["dv_%.2f" % win_t] = round(v[j] - v0, 3)
    acc = []
    for i in range(1, n):
        if 0.0 <= ts[i] <= 1.0 and ts[i] > ts[i - 1]:
            acc.append((v[i] - v[i - 1]) / (ts[i] - ts[i - 1]))
    rec["max_accel_1s"] = round(max(acc), 3) if acc else None
    rec["min_accel_1s"] = round(min(acc), 3) if acc else None
    seg = [thr[i] for i in range(n) if 0 <= ts[i] <= 0.5]
    rec["throttle_0_0p5"] = round(sum(seg) / len(seg), 3) if seg else None
    # ---- braking (smoothed applied brake) ----
    sm = smooth_brake(br)
    b0 = first(range(n), lambda i: ts[i] >= 0 and sm[i] > BRAKE_ON)
    rec["brake_onset_s"] = round(ts[b0], 3) if b0 is not None else None
    if b0 is not None and s[b0] is not None:
        rec["brake_front_to_line_m"] = round(-s[b0] - EGO_HALF_LEN, 3)
    else:
        rec["brake_front_to_line_m"] = None
    sus = first(range(n), lambda i: ts[i] >= 0 and sm[i] > 0.65)
    rec["sustained_brake_s"] = round(ts[sus], 3) if sus is not None else None
    if sus is not None and s[sus] is not None:
        rec["sustained_front_to_line_m"] = round(-s[sus] - EGO_HALF_LEN, 3)
    else:
        rec["sustained_front_to_line_m"] = None
    dts = [ts[i] - ts[i - 1] for i in range(1, n) if ts[i] > ts[i - 1]]
    dtm = sum(dts) / len(dts) if dts else 0.05
    post = [i for i in range(n) if ts[i] >= 0]
    rec["brake_integral_0_3s"] = round(
        sum(br[i] for i in post if ts[i] <= 3.0) * dtm, 3)
    rec["brake_integral_total"] = round(sum(br[i] for i in post) * dtm, 3)
    w3 = [i for i in post if ts[i] <= 3.0]
    rec["brake_frac_0_3s"] = round(sum(1 for i in w3 if br[i] > 0.3)
                                   / float(len(w3)), 3) if w3 else None
    lb = None
    for i in range(n - 3):
        if ts[i] >= 0 and all(br[i + j] > 0.3 for j in range(3)):
            lb = i
    rec["last_brake_s"] = round(ts[lb], 3) if lb is not None else None
    if lb is not None and s[lb] is not None:
        rec["last_brake_front_to_line_m"] = round(-s[lb] - EGO_HALF_LEN, 3)
    else:
        rec["last_brake_front_to_line_m"] = None
    nbe, prev = 0, False
    for i in range(n):
        if ts[i] < 0:
            continue
        cur = br[i] > 0.3
        if cur and not prev:
            nbe += 1
        prev = cur
    rec["n_brake_events"] = nbe
    # ---- longitudinal motion / stopping ----
    rec["min_s_m"] = round(min(x for x in s if x is not None), 3) if any(
        x is not None for x in s) else None
    rec["min_v_after_0"] = round(min(v[i] for i in range(n) if ts[i] >= 0), 3)
    st = first(range(n - 2),
               lambda i: ts[i] >= 0 and all(v[i + j] < STOP_V
                                            for j in range(3)))
    rec["stop_s"] = round(ts[st], 3) if st is not None else None
    rec["stop_s_long_m"] = round(s[st], 3) if st is not None and \
        s[st] is not None else None
    rec["stop_front_to_line_m"] = round(-s[st] - EGO_HALF_LEN, 3) if st is not \
        None and s[st] is not None else None
    rs = None
    if st is not None:
        rs = first(range(st + 1, n), lambda i: v[i] > RESTART_V)
    rec["restart_s"] = round(ts[rs], 3) if rs is not None else None
    rec["stop_duration_s"] = round(ts[rs] - ts[st], 3) if rs is not None \
        else (round(ts[-1] - ts[st], 3) if st is not None else None)
    # ---- pedestrian ----
    rel = f(d.get("release_time_s"))
    if rel is not None:
        rec["t_release_s"] = round(rel - th, 3)
    else:
        rec["t_release_s"] = None
    pin = first(range(n), lambda i: ped[i] is not None and
                abs(ped[i]) <= LAT_ZONE)
    rec["ped_in_s"] = round(ts[pin], 3) if pin is not None else None
    pout = None
    if pin is not None:
        pout = first(range(pin + 1, n),
                     lambda i: ped[i] is not None and ped[i] < -LAT_ZONE)
    rec["ped_out_s"] = round(ts[pout], 3) if pout is not None else None
    rec["ped_clear_observed"] = int(pout is not None)
    # ego front-bumper crossing and rear clearance
    fc = first(range(n), lambda i: s[i] is not None and
               s[i] + EGO_HALF_LEN >= 0.0)
    rec["ego_front_cross_s"] = round(ts[fc], 3) if fc is not None else None
    cl = first(range(n), lambda i: s[i] is not None and
               s[i] - EGO_HALF_LEN >= 1.0)
    rec["ego_clear_s"] = round(ts[cl], 3) if cl is not None else None
    rec["ego_clear_observed"] = int(cl is not None)
    rec["v_at_front_cross"] = round(v[fc], 3) if fc is not None else None
    if fc is not None and pin is not None:
        rec["reaction_window_s"] = round(ts[fc] - ts[pin], 3)
    else:
        rec["reaction_window_s"] = None
    rec["min_abs_front_to_line_m"] = round(
        min(abs(-x - EGO_HALF_LEN) for x in s if x is not None), 3) \
        if any(x is not None for x in s) else None
    # ---- independent box clearance (D3 cross-check) ----
    geom = d.get("geometry") or {}
    cc = geom.get("crossing")
    if cc is not None and any(x.get("walker_x") is not None for x in tr):
        cyaw = math.radians(geom.get("crossing_yaw", 0.0))
        cs, sn = math.cos(cyaw), math.sin(cyaw)
        best = None
        for i in range(n):
            wx, wy = f(tr[i].get("walker_x")), f(tr[i].get("walker_y"))
            si = s[i]
            if wx is None or wy is None or si is None:
                continue
            u = (wx - cc[0]) * cs + (wy - cc[1]) * sn
            vv = -(wx - cc[0]) * sn + (wy - cc[1]) * cs
            el = f(tr[i].get("ego_lateral_offset"), 0.0)
            dx = max(si - EGO_HALF_LEN - u, 0.0, u - si - EGO_HALF_LEN)
            dy = max(el - EGO_HALF_WID - vv, 0.0, vv - el - EGO_HALF_WID)
            clr = math.hypot(dx, dy) - PED_R
            if best is None or clr < best[0]:
                best = (clr, ts[i])
        if best is not None:
            rec["min_box_clearance_m"] = round(best[0], 3)
            rec["min_box_clearance_s"] = round(best[1], 3)
            rec["box_contact"] = int(best[0] <= 0.0)
        else:
            rec["min_box_clearance_m"] = None
            rec["min_box_clearance_s"] = None
            rec["box_contact"] = None
    else:
        rec["min_box_clearance_m"] = None
        rec["min_box_clearance_s"] = None
        rec["box_contact"] = None
    # ---- D3 conflict-zone occupancy ----
    ein = first(range(n), lambda i: s[i] is not None and abs(s[i]) <= S_ZONE)
    eout = None
    if ein is not None:
        eout = first(range(ein + 1, n),
                     lambda i: s[i] is not None and s[i] > S_ZONE)
    if ein is not None:
        rec["v_at_zone_entry"] = round(v[ein], 3)
        rec["time_to_zone_s"] = round(ts[ein], 3)
        iz = [i for i in range(ein + 1) if ts[i] >= 0]
        rec["brake_integral_to_zone"] = round(
            sum(br[i] for i in iz) * dtm, 3)
        rec["brake_frac_to_zone"] = round(
            sum(1 for i in iz if br[i] > 0.3) / float(len(iz)), 3) \
            if iz else None
    else:
        rec["v_at_zone_entry"] = None
        rec["time_to_zone_s"] = None
        rec["brake_integral_to_zone"] = None
        rec["brake_frac_to_zone"] = None
    tm.update({
        "ego_in_s": round(ts[ein], 3) if ein is not None else None,
        "ego_out_s": round(ts[eout], 3) if eout is not None else None,
        "ego_entered": int(ein is not None),
        "ego_out_observed": int(eout is not None),
        "ped_entered": int(pin is not None),
        "ped_out_observed": int(pout is not None),
        "ped_in_s": round(ts[pin], 3) if pin is not None else None,
        "ped_out_s": round(ts[pout], 3) if pout is not None else None,
        "trace_end_s": round(ts[-1], 3),
    })
    ov = gap = None
    censor = 0
    relation = "none"
    if ein is not None and pin is not None:
        a = max(ts[ein], ts[pin])
        b0_ = min(ts[eout] if eout is not None else ts[-1],
                  ts[pout] if pout is not None else ts[-1])
        if eout is None or pout is None:
            censor = 1
            ov = max(0.0, ts[-1] - a)
        else:
            ov = max(0.0, b0_ - a)
        if eout is not None and pout is not None and ov <= 1e-9:
            gap = round(max(ts[pin] - ts[eout], ts[ein] - ts[pout]), 3)
        relation = "overlap" if ov > 1e-9 else "disjoint"
    elif ein is not None and pin is None:
        relation = "ego_only"
        gap = None
    elif ein is None and pin is not None:
        relation = "ped_only"
    tm["relation"] = relation
    tm["T_overlap_s"] = round(ov, 3) if ov is not None else None
    tm["overlap_censored"] = censor
    tm["G_s"] = gap
    coll = d.get("collisions_all") or []
    if coll:
        ct = coll[0].get("t")
        tm["collision_s"] = round(ct - th, 3) if ct is not None else None
    else:
        tm["collision_s"] = None
    feat.append(rec)
    timing.append(tm)

keys_f, keys_t = [], []
for r in feat:
    for k in r:
        if k not in keys_f:
            keys_f.append(k)
for r in timing:
    for k in r:
        if k not in keys_t:
            keys_t.append(k)
with open(os.path.join(OUT, "behaviour_features.csv"), "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=keys_f)
    w.writeheader()
    w.writerows(feat)
with open(os.path.join(OUT, "event_timing.csv"), "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=keys_t)
    w.writeheader()
    w.writerows(timing)
# joined view (features + outcome labels), labels kept explicit
by_id = {}
for t in timing:
    by_id[(t["run_id"], t["config_key"])] = t
joined = []
for r in feat:
    j = dict(r)
    t = by_id.get((r["run_id"], r.get("config_key")), {})
    for k in ("T_overlap_s", "overlap_censored", "G_s", "relation",
              "collision_s", "ego_entered", "ped_entered"):
        if k in t:
            j[k] = t[k]
    joined.append(j)
with open(os.path.join(OUT, "feature_outcomes.csv"), "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=keys_f + ["T_overlap_s",
                                                "overlap_censored", "G_s",
                                                "relation", "collision_s",
                                                "ego_entered", "ped_entered"])
    w.writeheader()
    w.writerows(joined)
print("features", len(feat), "timing", len(timing))
print("no_trace", sum(1 for r in feat if r.get("note") == "no_trace"))
print("brake missing", sum(1 for r in feat if r.get("brake_onset_s") is None))
print("ped clear censored", sum(1 for r in timing
                                if r.get("ped_out_observed") == 0
                                and r.get("ped_entered") == 1))
print("overlap censored", sum(1 for r in timing
                              if r.get("overlap_censored") == 1))
