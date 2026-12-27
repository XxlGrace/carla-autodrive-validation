#!/usr/bin/env python3
"""Independent offline audit of the V9 handover-inclusive TTC scoring window.

Reads the existing 200 formal run directories (read-only), aligns trace_ext.jsonl
to trace.jsonl/bg_trace.jsonl via reliable frame numbers, reproduces the original
score_v9.py window filter, and recomputes the handover-inclusive window using the
exact same geometry solver, strict TTC < 1.0 s criterion, and observation end.
Writes per-run comparison CSV, by-case before/after CSV, alignment checks JSON.
"""
import argparse, csv, json, math, os, sys
from collections import defaultdict

HERE = os.path.dirname(os.path.abspath(__file__))
V9 = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(V9, "scripts"))
import score_v9 as S  # noqa
from ttc import INF  # noqa

ALPHA = 0.20
Z = 1.959963984540054
CASES = {
    "A1": ("vad", "7.50000", "1.50000", "-0.750"),
    "A2": ("vad", "7.50000", "1.50000", "-0.250"),
    "A3": ("vad", "7.50000", "1.50000", "+1.750"),
    "B1": ("lead", "7.53125", "1.50000", "-1.000"),
    "B2": ("lead", "7.56250", "1.50000", "-1.000"),
}


def fnum(x, d=None):
    try:
        if x is None or x == "":
            return d
        v = float(x)
        if math.isnan(v):
            return d
        return v
    except Exception:
        return d


def load_jsonl(path):
    rows = []
    with open(path) as fh:
        for line in fh:
            line = line.strip()
            if line:
                rows.append(json.loads(line))
    return rows


def wilson(k, n):
    if n <= 0:
        return 0.0, 0.0, 0.0
    p = k / float(n)
    den = 1.0 + Z * Z / n
    center = (p + Z * Z / (2 * n)) / den
    half = Z * math.sqrt(p * (1 - p) / n + Z * Z / (4 * n * n)) / den
    return max(0.0, center - half), min(1.0, center + half), p


def hlu(k, n):
    lo, hi, _ = wilson(k, n)
    if lo >= ALPHA:
        return "H"
    if hi < ALPHA:
        return "L"
    return "U"


def fmt_t(x, nd=9):
    if x is None:
        return ""
    if math.isinf(x):
        return "inf"
    return ("%." + str(nd) + "f") % x


def summarize_points(ts, vs, frames):
    finite = [(t, v, fr) for t, v, fr in zip(ts, vs, frames) if not math.isinf(v)]
    if finite:
        tmin, minv, fmin = min(finite, key=lambda x: (x[1], x[0]))
    else:
        tmin, minv, fmin = None, INF, None
    first = next((t for t, v in zip(ts, vs) if v < S.THRESH), None)
    dur = 0.0
    for k in range(1, len(ts)):
        if vs[k] < S.THRESH:
            dur += max(0.0, ts[k] - ts[k - 1])
    if vs and vs[0] < S.THRESH:
        dur += 0.05
    return {
        "min_ttc": minv, "min_time": tmin, "min_frame": fmin,
        "first_lt1": first, "duration_lt1": dur,
        "n_frames": len(ts), "start_t": ts[0] if ts else None,
        "end_t": ts[-1] if ts else None,
        "failure": int((not math.isinf(minv)) and minv < S.THRESH),
    }


def score_window_indices(ext, trace, indices):
    ts, vs, frs = [], [], []
    missing = 0
    for i in indices:
        e = ext[i]
        t = fnum(e.get("t"))
        if t is None:
            missing += 1
            continue
        try:
            v = S.frame_ttc(e)
        except Exception:
            missing += 1
            continue
        ts.append(t); vs.append(v)
        frs.append(trace[i].get("frame") if i < len(trace) else None)
    if missing:
        raise ValueError("missing_state_frames=%d" % missing)
    if not ts:
        raise ValueError("empty_window")
    return summarize_points(ts, vs, frs)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--manifest", default=os.path.join(V9, "configs", "v9_main_all.csv"))
    ap.add_argument("--outdir", default=HERE)
    args = ap.parse_args()
    os.makedirs(args.outdir, exist_ok=True)
    manifest = list(csv.DictReader(open(args.manifest)))
    attempts = list(csv.DictReader(open(os.path.join(V9, "results", "attempts_v9.csv"))))
    expected = {r["run_id"]: r for r in attempts if r.get("phase") == "main"}
    per_run = []
    checks = {
        "manifest_rows": len(manifest),
        "expected_formal_attempts": len(expected),
        "run_dirs_found": 0,
        "summary_final": 0,
        "trace_trace_ext_same_length": 0,
        "trace_bg_same_length": 0,
        "trace_ext_row_aligned": 0,
        "handover_interaction_row_found": 0,
        "handover_prev_warmup": 0,
        "handover_t_matches_round_summary": 0,
        "handover_bg_frame_matches": 0,
        "handover_state_complete": 0,
        "handover_first_interaction": 0,
        "handover_excluded_before": 0,
        "handover_included_after": 0,
        "original_score_reproduced": 0,
        "original_score_mismatch": 0,
        "label_changed": 0,
        "min_ttc_changed": 0,
        "missing_frames_any": 0,
        "handover_ttc_inf": 0,
        "window_start_delta_0p05": 0,
        "window_frames_added_one": 0,
        "window_end_same": 0,
    }
    mismatches = []
    before_after_by_case = defaultdict(lambda: {"before_k": 0, "after_k": 0, "n": 0,
                                                "label_changed": 0, "min_changed": 0})
    changes = []
    for row in manifest:
        out = row["out_dir"]
        rid = row["run_id"]
        checks["run_dirs_found"] += int(os.path.isdir(out))
        d = json.load(open(os.path.join(out, "summary.json")))
        checks["summary_final"] += int(d.get("status") == "final")
        tr = load_jsonl(os.path.join(out, "trace.jsonl"))
        ext = load_jsonl(os.path.join(out, "trace_ext.jsonl"))
        bgp = os.path.join(out, "bg_trace.jsonl")
        bg = load_jsonl(bgp) if os.path.exists(bgp) else []
        checks["trace_trace_ext_same_length"] += int(len(tr) == len(ext))
        checks["trace_bg_same_length"] += int(len(tr) == len(bg))
        aligned = (len(tr) == len(ext) and all(
            tr[i].get("t") == ext[i].get("t") and tr[i].get("phase") == ext[i].get("phase")
            for i in range(len(tr))))
        checks["trace_ext_row_aligned"] += int(aligned)
        if not aligned:
            raise RuntimeError("trace/trace_ext alignment failed: %s" % rid)
        # locate handover frame: first trace row with phase interaction
        h_idx = next((i for i, r in enumerate(tr) if r.get("phase") == "interaction"), None)
        if h_idx is None:
            raise RuntimeError("no interaction phase in trace: %s" % rid)
        checks["handover_interaction_row_found"] += 1
        checks["handover_first_interaction"] += int(
            all(tr[i].get("phase") != "interaction" for i in range(h_idx)))
        prev = tr[h_idx - 1] if h_idx > 0 else None
        prev_warm = bool(prev and prev.get("phase") == "warmup")
        checks["handover_prev_warmup"] += int(prev_warm)
        th_full = float(d["t_handover_s"])
        th_round = round(th_full, 5)
        t_h_ext = ext[h_idx].get("t")
        round_match = (t_h_ext is not None and abs(float(t_h_ext) - th_round) <= 1e-9)
        checks["handover_t_matches_round_summary"] += int(round_match)
        bg_ok = False
        if len(bg) == len(tr):
            bg_ok = (bg[h_idx].get("frame") == tr[h_idx].get("frame") and
                     abs(float(bg[h_idx].get("t")) - float(t_h_ext)) <= 1e-9)
        checks["handover_bg_frame_matches"] += int(bg_ok)
        # state completeness at handover and all post-handover frames
        state_ok = True
        try:
            hand_ttc = S.frame_ttc(ext[h_idx])
        except Exception:
            state_ok = False; hand_ttc = None
        checks["handover_state_complete"] += int(state_ok)
        # original score reproduction via score_v9.score_frames (unchanged)
        try:
            before = S.score_frames(ext, th_full)
        except Exception as exc:
            before = {"min_ttc": None, "min_time_s": None, "window_start_t": None,
                      "window_frames": 0, "failure_ttc": None, "error": str(exc)}
        # original attempt record comparison
        exp = expected.get(rid, {})
        exp_fail = exp.get("failure_ttc")
        exp_min = fnum(exp.get("minimum_ttc_s"))
        exp_start = fnum(exp.get("ttc_window_start_t"))
        orig_ok = (before.get("failure_ttc") is not None and exp_fail not in (None, "") and
                   int(before["failure_ttc"]) == int(float(exp_fail)) and
                   ((math.isinf(before["min_ttc"]) and str(exp.get("minimum_ttc_s")) == "inf") or
                    (not math.isinf(before["min_ttc"]) and exp_min is not None and
                     abs(before["min_ttc"] - exp_min) <= 1e-8)) and
                   exp_start is not None and abs(before["window_start_t"] - exp_start) <= 1e-9)
        checks["original_score_reproduced"] += int(orig_ok)
        if not orig_ok:
            checks["original_score_mismatch"] += 1
            mismatches.append({"run_id": rid, "expected": {
                "failure": exp_fail, "min": exp.get("minimum_ttc_s"), "start": exp_start},
                "recomputed": {"failure": before.get("failure_ttc"),
                               "min": fmt_t(before.get("min_ttc")), "start": before.get("window_start_t")}})
        # corrected handover-inclusive window = indices h_idx .. end
        try:
            after = score_window_indices(ext, tr, list(range(h_idx, len(ext))))
        except Exception as exc:
            after = {"min_ttc": None, "min_time": None, "min_frame": None,
                     "failure": None, "error": str(exc), "start_t": None,
                     "end_t": None, "n_frames": 0}
        # verify handover frame is in before/after window as expected
        checks["handover_excluded_before"] += int(
            before.get("window_start_t") is not None and before.get("window_start_t") > t_h_ext + 1e-9)
        checks["handover_included_after"] += int(
            after.get("start_t") is not None and abs(after["start_t"] - t_h_ext) <= 1e-9)
        if before.get("window_start_t") is not None and t_h_ext is not None:
            checks["window_start_delta_0p05"] += int(
                abs((before["window_start_t"] - float(t_h_ext)) - 0.05) <= 1e-9)
        if before.get("window_frames") is not None and after.get("n_frames") is not None:
            checks["window_frames_added_one"] += int(
                int(after["n_frames"]) - int(before["window_frames"]) == 1)
        # before window end not returned by score_v9; compute from ext aligned filter
        before_end_t = None
        for i in range(len(ext) - 1, -1, -1):
            tt = fnum(ext[i].get("t"))
            if tt is not None and tt >= th_full - 1e-9:
                before_end_t = tt; break
        checks["window_end_same"] += int(
            after.get("end_t") is not None and before_end_t is not None and
            abs(float(after["end_t"]) - float(before_end_t)) <= 1e-9)
        if hand_ttc is not None and math.isinf(hand_ttc):
            checks["handover_ttc_inf"] += 1
        # frame number correspondence for min TTC after
        label_changed = int(before.get("failure_ttc") is not None and after.get("failure") is not None and
                            int(before["failure_ttc"]) != int(after["failure"]))
        mb, ma = before.get("min_ttc"), after.get("min_ttc")
        if mb is None or ma is None:
            min_changed = 0
            delta = None
        elif math.isinf(mb) and math.isinf(ma):
            min_changed = 0; delta = None
        elif math.isinf(mb) or math.isinf(ma):
            min_changed = 1; delta = None
        else:
            min_changed = int(abs(mb - ma) > 1e-12)
            delta = ma - mb
        checks["label_changed"] += label_changed
        checks["min_ttc_changed"] += min_changed
        rec = {
            "run_id": rid, "pair_id": row["pair_id"], "case_id": row["case_id"],
            "model": row["model"], "traffic_condition": row["traffic_condition"],
            "seed": row["seed"], "out_dir": out,
            "summary_status": d.get("status"), "termination_reason": d.get("termination_reason"),
            "t_handover_full_s": repr(th_full), "t_handover_round5_s": t_h_ext,
            "handover_row_index_zero_based": h_idx,
            "handover_frame": tr[h_idx].get("frame"),
            "prev_row_index": h_idx - 1, "prev_t": prev.get("t") if prev else None,
            "prev_phase": prev.get("phase") if prev else None,
            "next_t": tr[h_idx + 1].get("t") if h_idx + 1 < len(tr) else None,
            "trace_len": len(tr), "trace_ext_len": len(ext), "bg_trace_len": len(bg),
            "trace_ext_aligned": int(aligned), "bg_handover_frame_match": int(bg_ok),
            "handover_state_complete": int(state_ok),
            "handover_ttc_s": fmt_t(hand_ttc),
            "before_window_start_t": before.get("window_start_t"),
            "before_window_end_t": before_end_t,
            "before_window_frames": before.get("window_frames"),
            "window_start_delta_s": (
                round(before.get("window_start_t") - float(t_h_ext), 9)
                if before.get("window_start_t") is not None and t_h_ext is not None else None),
            "window_frames_delta": (
                int(after.get("n_frames")) - int(before.get("window_frames"))
                if before.get("window_frames") is not None and after.get("n_frames") is not None else None),
            "before_min_ttc_s": fmt_t(mb), "before_min_time_s": before.get("min_time_s"),
            "before_failure_ttc": before.get("failure_ttc"),
            "after_window_start_t": after.get("start_t"),
            "after_window_end_t": after.get("end_t"),
            "after_window_frames": after.get("n_frames"),
            "after_min_ttc_s": fmt_t(ma), "after_min_time_s": after.get("min_time"),
            "after_min_frame": after.get("min_frame"),
            "after_first_ttc_lt_1_s": after.get("first_lt1"),
            "after_failure_ttc": after.get("failure"),
            "min_ttc_changed": min_changed, "delta_min_ttc_s": fmt_t(delta) if delta is not None else "",
            "failure_label_changed": label_changed,
            "original_score_reproduced": int(orig_ok),
        }
        per_run.append(rec)
        cid = row["case_id"]; cond = row["traffic_condition"]
        g = before_after_by_case[(cid, cond)]
        g["n"] += 1
        g["before_k"] += int(before.get("failure_ttc") or 0)
        g["after_k"] += int(after.get("failure") or 0)
        g["label_changed"] += label_changed
        g["min_changed"] += min_changed
        if label_changed:
            changes.append({
                "run_id": rid, "case_id": cid, "traffic_condition": cond, "seed": row["seed"],
                "handover_frame": tr[h_idx].get("frame"), "handover_t": t_h_ext,
                "handover_ttc_s": fmt_t(hand_ttc),
                "before_min_ttc_s": fmt_t(mb), "after_min_ttc_s": fmt_t(ma),
                "before_failure": before.get("failure_ttc"), "after_failure": after.get("failure"),
                "after_min_time_s": after.get("min_time"),
            })
    # column order
    fields = list(per_run[0].keys())
    with open(os.path.join(args.outdir, "per_run_ttc_window_audit.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=fields); w.writeheader(); w.writerows(per_run)
    # by-case before/after (10 condition groups)
    bc_fields = ["case_id", "model", "traffic_condition", "n",
                 "before_k", "before_rate_pct", "before_wilson_low_pct", "before_wilson_high_pct", "before_label",
                 "after_k", "after_rate_pct", "after_wilson_low_pct", "after_wilson_high_pct", "after_label",
                 "delta_k", "label_changed_runs", "min_ttc_changed_runs"]
    bc_rows = []
    for cid in ("A1", "A2", "A3", "B1", "B2"):
        for cond in ("ON", "OFF"):
            g = before_after_by_case[(cid, cond)]
            n = g["n"]
            blo, bhi, bp = wilson(g["before_k"], n)
            alo, ahi, ap = wilson(g["after_k"], n)
            bc_rows.append({
                "case_id": cid, "model": CASES[cid][0], "traffic_condition": cond, "n": n,
                "before_k": g["before_k"], "before_rate_pct": round(100 * bp, 2),
                "before_wilson_low_pct": round(100 * blo, 2),
                "before_wilson_high_pct": round(100 * bhi, 2),
                "before_label": hlu(g["before_k"], n),
                "after_k": g["after_k"], "after_rate_pct": round(100 * ap, 2),
                "after_wilson_low_pct": round(100 * alo, 2),
                "after_wilson_high_pct": round(100 * ahi, 2),
                "after_label": hlu(g["after_k"], n),
                "delta_k": g["after_k"] - g["before_k"],
                "label_changed_runs": g["label_changed"],
                "min_ttc_changed_runs": g["min_changed"],
            })
    with open(os.path.join(args.outdir, "by_case_before_after.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=bc_fields); w.writeheader(); w.writerows(bc_rows)
    change_fields = ["run_id", "case_id", "traffic_condition", "seed", "handover_frame",
                     "handover_t", "handover_ttc_s", "before_min_ttc_s", "after_min_ttc_s",
                     "before_failure", "after_failure", "after_min_time_s"]
    with open(os.path.join(args.outdir, "label_changes.csv"), "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=change_fields); w.writeheader()
        if changes:
            w.writerows(changes)
    # summaries
    hand_ttcs = [fnum(r["handover_ttc_s"]) for r in per_run]
    finite_hand = [x for x in hand_ttcs if x is not None and not math.isinf(x)]
    summary = {
        "generated_at_script": "audit_ttc_window.py",
        "scorer_geometry": {"ego_hl": S.EGO_HL, "ego_hw": S.EGO_HW, "ped_r": S.PED_R,
                            "threshold": S.THRESH, "strict": True},
        "alignment_checks": checks,
        "original_score_mismatches": mismatches,
        "failure_label_changes": changes,
        "global_before_k": sum(int(r["before_failure_ttc"] or 0) for r in per_run),
        "global_after_k": sum(int(r["after_failure_ttc"] or 0) for r in per_run),
        "handover_ttc_stats": {
            "n_total": len(hand_ttcs),
            "n_finite": len(finite_hand),
            "n_inf": sum(1 for x in hand_ttcs if x is not None and math.isinf(x)),
            "n_lt_1": sum(1 for x in finite_hand if x < S.THRESH),
            "min_finite": min(finite_hand) if finite_hand else None,
            "n_at_handover_becomes_min_after": sum(
                1 for r in per_run if r["after_min_frame"] == r["handover_frame"]),
        },
        "by_case": bc_rows,
    }
    with open(os.path.join(args.outdir, "alignment_checks.json"), "w") as fh:
        json.dump(summary, fh, indent=2)
    print(json.dumps({
        "checks": checks,
        "global_before_k": summary["global_before_k"],
        "global_after_k": summary["global_after_k"],
        "label_changes": len(changes),
        "min_ttc_changed": checks["min_ttc_changed"],
        "handover_stats": summary["handover_ttc_stats"],
    }, indent=2))
    print("by_case:")
    for r in bc_rows:
        print(r["case_id"], r["traffic_condition"], "before", r["before_k"], r["before_label"],
              "after", r["after_k"], r["after_label"], "delta", r["delta_k"],
              "min_changed", r["min_ttc_changed_runs"], "label_changed", r["label_changed_runs"])
    if changes:
        print("LABEL CHANGES:")
        for c in changes:
            print(c)


if __name__ == "__main__":
    main()
