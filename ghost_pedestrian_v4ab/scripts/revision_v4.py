#!/usr/bin/env python3
"""V3-D revision features (P1/P2/P3/P8) on the merged database.

P1: independent behaviour states/sequences (accelerate, decelerate, stop,
    restart, steady) and transition times, not defined by collision.
P2: conflict timing classes (ego-first, pedestrian-first, overlap,
    never-entered, censored) from body extents.
P3: fixed post-handover windows 0.5/1.0/1.5 s, only if observed before
    termination; missing windows are censored, never zero-filled.
P8: record completeness and trace/summary alignment audit.
"""
import csv
import json
import math
import os

BASE = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
OUT = BASE + "/ghost_pedestrian_v4ab/results"
EGO_HALF = 2.45
EGO_W = 0.975
PED_R = 0.35
SZ = EGO_HALF + PED_R
LAT = EGO_W + PED_R
STOP_V = 0.1


def f(x, d=None):
    try:
        return float(x)
    except Exception:
        return d


def first(seq, cond):
    return next((i for i in seq if cond(i)), None)


def load(r):
    sp = os.path.join(r["out_dir"], "summary.json")
    tp = os.path.join(r["out_dir"], "trace.jsonl")
    d = {}
    if os.path.exists(sp):
        try:
            d = json.load(open(sp))
        except Exception:
            d = {}
    tr = []
    if os.path.exists(tp):
        for line in open(tp):
            try:
                tr.append(json.loads(line))
            except Exception:
                pass
    return d, tr


def run(r):
    d, tr = load(r)
    rec = {"run_id": r["run_id"], "source": r.get("source", ""),
           "model": r["model"], "v": r["v_target"], "dt": r["delta_t_target"],
           "vp": r["vp"], "valid": r["valid"],
           "outcome": d.get("termination_reason", ""),
           "t_handover_s": d.get("t_handover_s"),
           "n_records": len(tr)}
    # P8 completeness
    rec["has_summary"] = int(bool(d))
    rec["has_trace"] = int(bool(tr))
    if d:
        rec["summary_final"] = int(d.get("status") == "final")
        rec["summary_geom"] = int(bool(d.get("geometry")))
        rec["summary_collisions"] = len(d.get("collisions_all") or [])
    else:
        rec["summary_final"] = 0
        rec["summary_geom"] = 0
        rec["summary_collisions"] = 0
    th = d.get("t_handover_s")
    if not tr or th is None or len(tr) < 5:
        rec["note"] = "no_trace"
        return rec
    ts = [x["t"] - th for x in tr]
    v = [f(x.get("ego_speed"), 0.0) for x in tr]
    br = [f(x.get("applied_brake"), 0.0) for x in tr]
    thr = [f(x.get("applied_throttle"), 0.0) for x in tr]
    s = [f(x.get("ego_longitudinal_distance")) for x in tr]
    ped = [f(x.get("ped_lateral")) for x in tr]
    n = len(tr)
    t_end = ts[-1]
    rec["t_end_s"] = round(t_end, 3)
    i0_v = min(range(n), key=lambda i: abs(ts[i]))
    v0 = v[i0_v]
    rec["trace_monotonic"] = int(all(ts[i] > ts[i - 1] for i in range(1, n)))
    rec["th_in_trace"] = int(ts[0] - 0.5 <= 0 <= t_end + 0.5)
    # P8 controls / poses
    post = [i for i in range(n) if ts[i] >= 0]
    rec["n_post"] = len(post)
    rec["model_controls"] = sum(
        1 for i in post if tr[i].get("model_throttle") is not None)
    rec["applied_controls"] = sum(
        1 for i in post if tr[i].get("applied_throttle") is not None)
    rec["pose_ok"] = sum(1 for i in post if tr[i].get("ego_x") is not None
                         and tr[i].get("walker_x") is not None)
    cols = d.get("collisions_all") or []
    coll = cols[0]["t"] - th if cols else None
    rec["collision_s"] = round(coll, 3) if coll is not None else None
    rec["collision_in_trace"] = ("" if coll is None else
                                 int(ts[0] - 0.2 <= coll <= t_end + 0.2))
    # P2 conflict intervals
    ein = first(range(n), lambda i: s[i] is not None and abs(s[i]) <= SZ)
    eout = None
    if ein is not None:
        eout = first(range(ein + 1, n), lambda i: s[i] is not None
                     and s[i] > SZ)
    pin = first(range(n), lambda i: ped[i] is not None and abs(ped[i]) <= LAT)
    pout = None
    if pin is not None:
        pout = first(range(pin + 1, n), lambda i: ped[i] is not None
                     and ped[i] < -LAT)
    rec["v_zone"] = None if ein is None else round(v[ein], 3)
    rec["t_zone_s"] = None if ein is None else round(ts[ein], 3)
    rec.update({
        "ego_in_s": None if ein is None else round(ts[ein], 3),
        "ego_out_s": None if eout is None else round(ts[eout], 3),
        "ego_entered": int(ein is not None),
        "ego_out_observed": int(eout is not None),
        "ped_in_s": None if pin is None else round(ts[pin], 3),
        "ped_out_s": None if pout is None else round(ts[pout], 3),
        "ped_entered": int(pin is not None),
        "ped_out_observed": int(pout is not None),
    })
    cat, ov, gap, cens = "neither", None, None, 0
    if ein is not None and eout is not None and \
            (pin is None or ts[eout] < ts[pin]):
        cat = "ego_first"
        gap = (ts[pin] - ts[eout]) if pin is not None else None
    elif pin is not None and pout is not None and \
            (ein is None or ts[pout] < ts[ein]):
        cat = "ped_first"
        gap = (ts[ein] - ts[pout]) if ein is not None else None
    elif ein is not None and pin is not None and eout is not None \
            and pout is not None:
        cat = "overlap"
        ov = min(ts[eout], ts[pout]) - max(ts[ein], ts[pin])
    elif ein is not None and pin is not None:
        cat, cens = "overlap_censored", 1
        ov = max(0.0, min(ts[eout] if eout is not None else t_end,
                        ts[pout] if pout is not None else t_end)
                 - max(ts[ein], ts[pin]))
    elif ein is not None and pin is None:
        cat = "ego_first" if eout is not None else "ego_only_censored"
    elif pin is not None and ein is None:
        cat = "ego_never"
    rec.update({"timing_class": cat,
                "T_overlap_s": None if ov is None else round(ov, 3),
                "G_s": None if gap is None else round(gap, 3),
                "timing_censored": cens})
    # P1 states
    acc = [None] * n
    for i in range(1, n):
        if ts[i] > ts[i - 1]:
            acc[i] = (v[i] - v[i - 1]) / (ts[i] - ts[i - 1])
    stop_idx = []
    i = 0
    while i < n - 2:
        if ts[i] >= 0 and all(v[i + j] < STOP_V for j in range(3)):
            j = i + 2
            while j + 1 < n and v[j + 1] < STOP_V:
                j += 1
            stop_idx.append((i, j))
            i = j + 1
        else:
            i += 1
    st = ["H"] * n
    for a, b in stop_idx:
        for i in range(a, b + 1):
            st[i] = "S"
    stop_start = ts[stop_idx[0][0]] if stop_idx else None
    stop_end = ts[stop_idx[-1][1]] if stop_idx else None
    restart = None
    if stop_idx:
        restart = first(range(stop_idx[0][1] + 1, n),
                        lambda i: v[i] > 0.5)
        if restart is not None:
            for i in range(stop_idx[0][1] + 1,
                           min(restart + 3, n)):
                if ts[i] >= 0:
                    st[i] = "R"
    for i in range(n):
        if ts[i] < 0 or st[i] in ("S", "R"):
            continue
        a = acc[i]
        if a is None:
            continue
        if a > 0.3 or (thr[i] > 0.1 and br[i] < 0.1 and a > 0.05):
            st[i] = "A"
        elif a < -0.3 or br[i] > 0.3:
            st[i] = "D"
    # compress
    seq = []
    for i in range(n):
        if ts[i] < 0:
            continue
        if not seq or seq[-1][0] != st[i]:
            seq.append([st[i], ts[i], ts[i]])
        else:
            seq[-1][2] = ts[i]
    rec["state_seq"] = "|".join("%s:%.2f-%.2f" % (a, b, c)
                                for a, b, c in seq)
    # first events
    fa = first(range(n), lambda i: ts[i] >= 0 and st[i] == "A")
    fd = first(range(n), lambda i: ts[i] >= 0 and st[i] == "D")
    fb = first(range(n), lambda i: ts[i] >= 0 and br[i] > 0.3)
    sb = None
    for i in range(n - 4):
        if ts[i] >= 0 and all(br[i + j] > 0.3 for j in range(5)):
            sb = i
            break
    rec["first_accel_s"] = None if fa is None else round(ts[fa], 3)
    rec["first_decel_s"] = None if fd is None else round(ts[fd], 3)
    rec["first_brake_s"] = None if fb is None else round(ts[fb], 3)
    rec["sustained_brake_s"] = None if sb is None else round(ts[sb], 3)
    rec["stop_start_s"] = None if stop_start is None else round(stop_start, 3)
    rec["stop_end_s"] = None if stop_end is None else round(stop_end, 3)
    rec["restart_s"] = None if restart is None else round(ts[restart], 3)
    # fractions over post-handover
    idx = [i for i in range(n) if ts[i] >= 0]
    m = max(1, len(idx))
    rec["frac_accel"] = round(sum(1 for i in idx if st[i] == "A") / m, 3)
    rec["frac_decel"] = round(sum(1 for i in idx if st[i] == "D") / m, 3)
    rec["frac_stop"] = round(sum(1 for i in idx if st[i] == "S") / m, 3)
    rec["frac_steady"] = round(sum(1 for i in idx if st[i] == "H") / m, 3)
    bf = [i for i in idx if br[i] > 0.3]
    rec["brake_frac"] = round(len(bf) / float(m), 3)
    mx = 0.0
    for i in range(max(0, len(idx) - 4)):
        seg = idx[i:i + 5]
        if len(seg) < 5:
            break
        mx = max(mx, sum(1 for j in seg if br[j] > 0.3) / 5.0)
    rec["max_brake_frac_0p5"] = round(mx, 3)
    aa = [acc[i] for i in idx if acc[i] is not None]
    rec["max_decel"] = round(min(aa), 3) if aa else None
    rec["max_accel"] = round(max(aa), 3) if aa else None
    rec["v0"] = round(v0, 3)
    rec["behavior_class"] = ("stop_restart" if stop_start is not None
                             and restart is not None else
                             ("stop_end" if stop_start is not None
                              else "go"))
    rec["stops"] = len(stop_idx)
    # stop position / late stop / restart margin
    if stop_idx:
        i0 = stop_idx[0][0]
        if s[i0] is not None:
            rec["stop_s_long_m"] = round(s[i0], 3)
            rec["stop_front_to_line_m"] = round(-s[i0] - EGO_HALF, 3)
        else:
            rec["stop_s_long_m"] = None
            rec["stop_front_to_line_m"] = None
        rec["late_stop"] = ("" if pin is None else
                            int(stop_start > ts[pin]))
    else:
        rec["stop_s_long_m"] = None
        rec["stop_front_to_line_m"] = None
        rec["late_stop"] = None
    if restart is not None and pout is not None:
        rec["restart_margin_s"] = round(ts[restart] - ts[pout], 3)
    else:
        rec["restart_margin_s"] = None
    # P3 fixed windows
    dts = [ts[i] - ts[i - 1] for i in range(1, n) if ts[i] > ts[i - 1]]
    dtm = sum(dts) / len(dts) if dts else 0.05
    i0 = min(range(n), key=lambda i: abs(ts[i]))
    v0 = v[i0]
    for w in (0.5, 1.0, 1.5):
        tag = "%.1f" % w
        if t_end + 1e-6 < w:
            rec["obs_%s" % tag] = 0
            for k in ("dv", "decel", "brake_int", "thr_int", "state"):
                rec["%s_%s" % (k, tag)] = None
            continue
        j = min(range(n), key=lambda i: abs(ts[i] - w))
        rec["obs_%s" % tag] = 1
        rec["dv_%s" % tag] = round(v[j] - v0, 3)
        rec["decel_%s" % tag] = round((v[j] - v0) / w, 3)
        seg = [i for i in range(n) if 0 <= ts[i] <= w]
        rec["brake_int_%s" % tag] = round(sum(br[i] for i in seg) * dtm, 3)
        rec["thr_int_%s" % tag] = round(sum(thr[i] for i in seg) * dtm, 3)
        rec["state_%s" % tag] = st[j]
    return rec


rows = list(csv.DictReader(open(os.path.join(OUT, "all_v4_runs.csv"))))
out = []
nv = 0
for r in rows:
    try:
        out.append(run(r))
    except Exception as e:
        out.append({"run_id": r["run_id"], "model": r["model"],
                    "v": r["v_target"], "dt": r["delta_t_target"],
                    "vp": r["vp"], "valid": r["valid"],
                    "note": "exception:%s" % e})
    nv += 1
keys = []
for r in out:
    for k in r:
        if k not in keys:
            keys.append(k)
with open(os.path.join(OUT, "revision_v4_runs.csv"), "w",
          newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=keys)
    w.writeheader(); w.writerows(out)
print("revision rows", len(out), "no_trace",
      sum(1 for r in out if r.get("note") == "no_trace"),
      "exceptions", sum(1 for r in out if str(r.get("note", "")).startswith("exception")))
