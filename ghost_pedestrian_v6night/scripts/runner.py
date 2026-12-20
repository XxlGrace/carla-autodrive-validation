#!/usr/bin/env python3
"""V6 overnight orchestrator: queue -> chunked 3-worker execution -> collect ->
ledger -> progress -> queue; respects 8 h budget, 20 min dispatch cutoff,
1465 valid-run hard cap, unique attempts/logical IDs and failure retries."""
import argparse
import csv
import datetime
import fcntl
import json
import os
import shutil
import signal
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import v6night_lib as L  # noqa: E402
import collect_night  # noqa: E402

WORK = L.WORK
NIGHT = L.NIGHT
SCRIPTS = NIGHT + "/scripts"
TASKS_CSV = NIGHT + "/tasks/V6_tasks.csv"
QUEUE = NIGHT + "/tasks/V6_queue.py"
BLOCKED_FILE = NIGHT + "/tasks/blocked_tasks.txt"
PROGRESS = WORK + "/progress.csv"
NEXT = WORK + "/next.csv"
LEDGER = WORK + "/run_ledger.csv"
DECISIONS = WORK + "/decisions.csv"
STATE = WORK + "/state/experiment_state.json"
RESTORE_META = WORK + "/state/scenario_restore.json"
RUN_V4 = L.REPO + "/ghost_pedestrian_v4ab/scripts/run_v4.py"
PY = sys.executable
BUDGET_S = 8 * 3600
CUTOFF_BEFORE_END_S = 20 * 60
HARD_CAP = 1465
WAVE_TARGET_WORK = 3600.0
RUN_TIMEOUT = 600
N_WORKERS = 3
BASE_PORT = 2500
BASE_TM = 9900

DEC_FIELDS = ["time", "chunk", "event", "task", "group", "detail"]


def now_s():
    return time.time()


def iso(ts=None):
    return datetime.datetime.fromtimestamp(ts if ts is not None else now_s()).strftime("%Y-%m-%dT%H:%M:%S")


def mkdirs():
    for d in ["", "/runs", "/routes", "/logs", "/logs/chunks", "/logs/manifests",
              "/waves", "/state", "/snapshots"]:
        os.makedirs(WORK + d, exist_ok=True)
    for m in ("lead", "vad"):
        os.makedirs(WORK + "/runs/" + m, exist_ok=True)
        os.makedirs(WORK + "/routes/" + m, exist_ok=True)
    os.makedirs(NIGHT + "/results", exist_ok=True)
    os.makedirs(NIGHT + "/configs", exist_ok=True)


def atomic_write_text(path, text):
    tmp = path + ".tmp.%d" % os.getpid()
    with open(tmp, "w") as fh:
        fh.write(text)
        fh.flush()
        os.fsync(fh.fileno())
    os.replace(tmp, path)


def load_json(path, default):
    try:
        with open(path) as fh:
            return json.load(fh)
    except Exception:
        return default


def save_state(state):
    atomic_write_text(STATE, json.dumps(state, indent=1))


def decision(state, event, task="", group="", detail="", chunk=None):
    row = {"time": iso(), "chunk": chunk if chunk is not None else state.get("chunk", ""),
           "event": event, "task": task, "group": group, "detail": detail}
    exists = os.path.exists(DECISIONS)
    if not exists:
        with open(DECISIONS, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=DEC_FIELDS)
            w.writeheader()
    with open(DECISIONS, "a", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=DEC_FIELDS)
        w.writerow(row)


def init_files():
    if not os.path.exists(PROGRESS):
        atomic_write_text(PROGRESS, "task,k,n\n")
    if not os.path.exists(LEDGER):
        with open(LEDGER, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=collect_night.FIELDS)
            w.writeheader()
    if not os.path.exists(DECISIONS):
        with open(DECISIONS, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=DEC_FIELDS)
            w.writeheader()
    if not os.path.exists(BLOCKED_FILE):
        atomic_write_text(BLOCKED_FILE, "")


def read_ledger():
    if not os.path.exists(LEDGER):
        return []
    with open(LEDGER) as fh:
        return list(csv.DictReader(fh))


def append_ledger(rows):
    if not rows:
        return
    existing = read_ledger()
    fields = collect_night.FIELDS
    tmp = LEDGER + ".tmp.%d" % os.getpid()
    with open(tmp, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=fields, extrasaction="ignore")
        w.writeheader()
        for r in existing:
            w.writerow({k: r.get(k, "") for k in fields})
        for r in rows:
            w.writerow({k: r.get(k, "") for k in fields})
        fh.flush()
        os.fsync(fh.fileno())
    os.replace(tmp, LEDGER)


def ledger_state(ledger, task_order):
    """Return progress count maps and attempts per (task, repeat)."""
    valid = {t: {} for t in task_order}
    attempts = {}
    duplicates = []
    for r in ledger:
        t = r.get("task", "")
        try:
            rep = int(r.get("logical_repeat"))
        except Exception:
            continue
        attempts.setdefault((t, rep), []).append(r)
        if r.get("count_valid") == "1":
            if rep in valid.setdefault(t, {}):
                duplicates.append((t, rep, r.get("run_id")))
            else:
                valid[t][rep] = r
    prog = {}
    for t in task_order:
        reps = sorted(valid.get(t, {}).keys())
        n = len(reps)
        k = sum(1 for rep in reps if str(valid[t][rep].get("off_failure")) == "1")
        prog[t] = {"k": k, "n": n, "reps": reps, "valid": valid.get(t, {})}
    return prog, attempts, duplicates


def write_progress_and_snapshots(prog, tasks_rows):
    lines = ["task,k,n"]
    for r in tasks_rows:
        t = r["task"]
        if prog[t]["n"] > 0:
            lines.append("%s,%d,%d" % (t, prog[t]["k"], prog[t]["n"]))
    atomic_write_text(PROGRESS, "\n".join(lines) + "\n")
    # snapshot of the first 15 valid logical repeats per point
    lines15 = ["task,k,n"]
    for r in tasks_rows:
        t = r["task"]
        reps = [x for x in prog[t]["reps"] if x < 15]
        if not reps:
            continue
        k15 = sum(1 for x in reps if str(prog[t]["valid"][x].get("off_failure")) == "1")
        lines15.append("%s,%d,%d" % (t, k15, len(reps)))
    atomic_write_text(WORK + "/snapshots/progress_first15.csv", "\n".join(lines15) + "\n")


def run_queue(state, logger=None):
    r = subprocess.run([PY, QUEUE, PROGRESS], capture_output=True, text=True)
    if r.stderr:
        sys.stderr.write(r.stderr)
        sys.stderr.flush()
    if r.returncode != 0:
        decision(state, "queue_error", detail="rc=%s stderr=%s" % (r.returncode, r.stderr[-400:]))
        return None, r.stderr
    text = r.stdout
    try:
        rd = csv.DictReader(text.splitlines())
        if rd.fieldnames is None or "next_valid" not in rd.fieldnames:
            raise ValueError("bad next.csv header")
        rows = list(rd)
        for x in rows:
            int(x["next_valid"])
            int(x["new_done"])
            int(x["new_valid"])
    except Exception as exc:
        decision(state, "queue_parse_error", detail=str(exc))
        return None, r.stderr
    tmp = NEXT + ".tmp.%d" % os.getpid()
    atomic_write_text(tmp, text)
    os.replace(tmp, NEXT)
    return rows, r.stderr


def update_blocked_from_ledger(state, prog, attempts, next_rows, task_rows):
    blocked = set()
    if os.path.exists(BLOCKED_FILE):
        with open(BLOCKED_FILE) as fh:
            blocked = {x.strip() for x in fh if x.strip()}
    changed = False
    tasks_map = L.load_tasks()[1]
    want = {r["task"]: int(r["next_valid"]) for r in next_rows}
    for t, nv in want.items():
        if t in blocked or nv <= 0:
            continue
        n = prog[t]["n"]
        att = attempts.get((t, n), [])
        # exhausted 2 allowed technical retries (3 total attempts), no valid run
        if len(att) >= 3 and not any(a.get("count_valid") == "1" for a in att):
            blocked.add(t)
            changed = True
            tr = tasks_map[t]
            decision(state, "blocked_task", task=t, group=tr["group"],
                     detail="logical_repeat=%d exhausted %d attempts; branch skipped" % (n, len(att)))
    # Label disagreement handling per guide: record every disagreement; only
    # freeze a path/task when the reference label would change the point's
    # H/L/U class (or hence a trigger) at its current valid sample.  A run-level
    # finite/inf near-miss difference that leaves the same H/L/U label is kept
    # in the audit/review list and does not stop further independent sampling.
    by_task = {}
    for a in state.get("_ledger", []):
        if a.get("count_valid") == "1":
            by_task.setdefault(a.get("task", ""), []).append(a)
    for t, rows_t in by_task.items():
        disag = [a for a in rows_t if a.get("ttc_agree") == "0"]
        if not disag:
            continue
        n = len(rows_t)
        k_off = sum(1 for a in rows_t if str(a.get("off_failure")) == "1")
        k_ref = sum(1 for a in rows_t if str(a.get("ref_failure")) == "1")
        if n <= 0:
            continue
        def wilson_lab(k, nn):
            z = 1.96; p = k / float(nn); d = 1 + z * z / nn
            c = (p + z * z / (2 * nn)) / d
            h = z * (max(0.0, p * (1 - p) / nn + z * z / (4 * nn * nn)) ** 0.5) / d
            lo, hi = max(0.0, c - h), min(1.0, c + h)
            return "H" if lo >= 0.20 else ("L" if hi < 0.20 else "U")
        lo_lab, lr_lab = wilson_lab(k_off, n), wilson_lab(k_ref, n)
        key = "%s:%s:%s:%s:%d" % (t, lo_lab, lr_lab, n, len(disag))
        logged = set(state.get("reviewed_disagreements", []))
        grp = tasks_map.get(t, {}).get("group", "")
        # Only adaptive path/key-point tasks can be frozen; always-on
        # measurement/boundary/validation groups keep their pre-registered
        # sample size and report both labels instead (no trigger depends on them).
        freeze_groups = {"C1", "C2", "D0", "D1", "D2", "D3", "D2R", "D4", "X1", "X2"}
        changed_decision = (lo_lab != lr_lab)
        if changed_decision and grp in freeze_groups:
            if t not in blocked and t in want:
                blocked.add(t)
                changed = True
                decision(state, "disagreement_stop_path", task=t, group=grp,
                         detail="run %s; n=%d k_off=%d(%s) k_ref=%d(%s); path frozen" % (
                             disag[0].get("run_id"), n, k_off, lo_lab, k_ref, lr_lab))
        else:
            if key not in logged:
                logged.add(key)
                state["reviewed_disagreements"] = sorted(logged)
                detail = "run %s; n=%d k_off=%d k_ref=%d label_off=%s label_ref=%s; " % (
                    disag[0].get("run_id"), n, k_off, k_ref, lo_lab, lr_lab)
                if changed_decision:
                    detail += "always-on group %s: no trigger depends; both labels kept in audit, continue planned sample" % grp
                else:
                    detail += "label unchanged; offline primary retained, review list"
                decision(state, "ttc_disagreement_reviewed", task=t, group=grp, detail=detail)
    if changed:
        atomic_write_text(BLOCKED_FILE, "\n".join(sorted(blocked)) + ("\n" if blocked else ""))
    return blocked


def prepare_chunk(state, next_rows, prog, attempts, blocked, tasks, cap_remaining):
    # Filter selectable queue rows
    sel_rows = [r for r in next_rows if int(r["next_valid"]) > 0 and r["task"] not in blocked]
    if not sel_rows or cap_remaining <= 0:
        return []
    next_valid = {r["task"]: int(r["next_valid"]) for r in sel_rows}
    by_task = {r["task"]: r for r in sel_rows}
    # observed duration estimates (wall_s excludes CARLA restart, add ~8 s)
    lead = [float(x["wall_s"]) + 8 for x in state.get("_ledger", [])
            if x.get("model") == "lead" and x.get("wall_s") not in ("", None)]
    vad = [float(x["wall_s"]) + 8 for x in state.get("_ledger", [])
           if x.get("model") == "vad" and x.get("wall_s") not in ("", None)]
    mean = {"lead": (sum(lead)/len(lead) if lead else 62.0),
            "vad": (sum(vad)/len(vad) if vad else 200.0)}
    selected = []  # (task, est)
    sel_count = {}
    first5 = (int(state.get("chunks_done", 0)) == 0 and
              any(int(r["priority"]) == 10 for r in sel_rows))
    if first5:
        for r in sorted([x for x in sel_rows if int(x["priority"]) == 10],
                        key=lambda x: (int(x["order"]), x["task"])):
            t = r["task"]
            cur = prog[t]["n"]
            need = max(0, 5 - cur)
            take = min(need, next_valid[t])
            for _ in range(take):
                selected.append((t, mean[r["model"]]))
                sel_count[t] = sel_count.get(t, 0) + 1
    else:
        # target chunk work; shorten if close to cutoff
        cutoff_left = state["cutoff_ts"] - now_s()
        budget = WAVE_TARGET_WORK
        if cutoff_left < 1500:
            budget = max(mean["vad"], 3.0 * max(0.0, cutoff_left - 180.0) * 0.80)
        work = 0.0
        levels = sorted(set(int(r["priority"]) for r in sel_rows))
        max_runs = cap_remaining
        for lvl in levels:
            lvl_rows = [r for r in sel_rows if int(r["priority"]) == lvl]
            level_has = True
            while level_has and len(selected) < max_runs and work < budget:
                level_has = False
                # fairness: smaller current done + selected first
                order_rows = sorted(lvl_rows, key=lambda r: (
                    prog[r["task"]]["n"] + sel_count.get(r["task"], 0),
                    int(r["order"]), r["task"]))
                for r in order_rows:
                    t = r["task"]
                    if len(selected) >= max_runs or work >= budget:
                        break
                    used = sel_count.get(t, 0)
                    if used >= next_valid[t]:
                        continue
                    est = mean[r["model"]]
                    if selected and work + est > budget:
                        # stop filling this chunk once next run would exceed budget
                        break
                    selected.append((t, est))
                    sel_count[t] = sel_count.get(t, 0) + 1
                    work += est
                    level_has = True
            if work >= budget or len(selected) >= max_runs:
                break
    # trim to cap
    selected = selected[:cap_remaining]
    # Build run rows
    runs = []
    seq = 0
    for t, _est in selected:
        r = by_task[t]
        tr = tasks[t]
        m_total = sel_count[t]
        # selected slots per task appear consecutively due to construction;
        # derive how many of this task we have already assigned
        # (recompute simple counter)
    counters = {}
    # Assign the lowest missing valid logical_repeat slots in [0, target).
    # This fills an invalid attempt's slot (instead of skipping it) and
    # continues topups from new_done=20 exactly as the queue reports.
    missing_by_task = {}
    for t, r in by_task.items():
        target = int(r["new_valid"])
        have = set(prog[t]["reps"])
        missing_by_task[t] = [x for x in range(target) if x not in have]
    for t, _est in selected:
        r = by_task[t]
        tr = tasks[t]
        j = counters.get(t, 0)
        counters[t] = j + 1
        miss = missing_by_task.get(t, [])
        if j >= len(miss):
            continue
        rep = miss[j]
        existing = attempts.get((t, rep), [])
        if len(existing) >= 3:
            continue  # safety; task should be blocked
        attempt = len(existing)
        seed = L.seed_for(tr, rep, attempt)
        runs.append((tr, rep, attempt, seed, r["model"], r["task"]))
    return runs


def assign_and_write_chunk(state, chunk_id, runs, active_slots):
    # Estimate-based greedy balancing across active worker slots
    loads = {s: 0.0 for s in active_slots}
    est_by_model = {"lead": 62.0, "vad": 200.0}
    # refine from ledger
    lead = [float(x["wall_s"]) + 8 for x in state.get("_ledger", [])
            if x.get("model") == "lead" and x.get("wall_s") not in ("", None)]
    vad = [float(x["wall_s"]) + 8 for x in state.get("_ledger", [])
           if x.get("model") == "vad" and x.get("wall_s") not in ("", None)]
    if lead:
        est_by_model["lead"] = sum(lead) / len(lead)
    if vad:
        est_by_model["vad"] = sum(vad) / len(vad)
    # LPT: VAD tasks first
    indexed = list(enumerate(runs))
    indexed.sort(key=lambda z: (-est_by_model[z[1][4]], z[0]))
    assign = {s: [] for s in active_slots}
    for idx, item in indexed:
        s = min(active_slots, key=lambda x: (loads[x], x))
        assign[s].append((idx, item))
        loads[s] += est_by_model[item[4]]
    all_rows = []
    for s in active_slots:
        rows_s = []
        for idx, (tr, rep, attempt, seed, model, task) in sorted(assign[s], key=lambda z: z[0]):
            mr = L.manifest_row(tr, rep, attempt, seed, chunk_id,
                                worker="w%d" % s)
            rows_s.append(mr)
            all_rows.append(mr)
        mp = "%s/logs/manifests/%s_w%d.csv" % (WORK, chunk_id, s)
        with open(mp, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=L.MANIFEST_FIELDS)
            w.writeheader()
            w.writerows(rows_s)
        assign[s] = (mp, rows_s)
    mp_all = "%s/logs/manifests/%s.csv" % (WORK, chunk_id)
    # order all_rows by selection order? manifest row creation happened grouped
    # by slot; keep full manifest grouped by slot but run collection uses it.
    with open(mp_all, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=L.MANIFEST_FIELDS)
        w.writeheader()
        w.writerows(all_rows)
    return assign, mp_all


def launch_chunk(state, chunk_id, assign, active_slots, is_first=False):
    procs = {}
    stagger = 20.0 if is_first else 4.0
    for i, s in enumerate(active_slots):
        mp, rows = assign[s]
        if not rows:
            continue
        logp = "%s/logs/chunks/%s_w%d.log" % (WORK, chunk_id, s)
        port = BASE_PORT + 10 * s
        tm = BASE_TM + 10 * s
        cmd = [PY, RUN_V4, "--manifest", mp, "--port", str(port),
               "--tm-port", str(tm), "--timeout", str(RUN_TIMEOUT)]
        fh = open(logp, "a")
        p = subprocess.Popen(cmd, stdout=fh, stderr=subprocess.STDOUT)
        procs[s] = (p, fh, logp, len(rows))
        decision(state, "worker_launch", task="", group="",
                 detail="worker=w%d pid=%d rows=%d port=%d log=%s" % (
                     s, p.pid, len(rows), port, logp), chunk=chunk_id)
        if i < len(active_slots) - 1:
            time.sleep(stagger)
    # Wait for settlement, do not kill in-flight jobs
    last_log = 0.0
    while any(p.poll() is None for p, _, _, _ in procs.values()):
        time.sleep(10)
        if now_s() - last_log > 300:
            alive = [s for s, (p, _, _, _) in procs.items() if p.poll() is None]
            decision(state, "chunk_wait", detail="alive_workers=%s" % alive, chunk=chunk_id)
            last_log = now_s()
    for s, (p, fh, logp, n) in procs.items():
        fh.close()
        decision(state, "worker_exit", detail="worker=w%d rc=%s" % (s, p.returncode), chunk=chunk_id)


def run_collection(state, chunk_id, manifest_all, wave_csv):
    cmd = [PY, SCRIPTS + "/collect_night.py", "--manifest", manifest_all,
           "--out", wave_csv]
    r = subprocess.run(cmd, capture_output=True, text=True)
    with open("%s/logs/chunks/%s_collect.log" % (WORK, chunk_id), "w") as fh:
        fh.write(r.stdout + "\n" + r.stderr)
    if r.returncode != 0:
        decision(state, "collect_error", detail=(r.stderr or r.stdout)[-400:], chunk=chunk_id)
        raise RuntimeError("collect failed: " + r.stderr[-400:])
    return list(csv.DictReader(open(wave_csv)))


def recalc_eta(state, prog, task_rows):
    if now_s() - state.get("last_eta_ts", 0) < 1800:
        return
    state["last_eta_ts"] = now_s()
    total_valid = sum(prog[t]["n"] for t in prog)
    # remaining next.csv work by model
    rem = {"lead": 0, "vad": 0}
    try:
        for r in csv.DictReader(open(NEXT)):
            rem[r["model"]] += int(r["next_valid"])
    except Exception:
        pass
    lead = [float(x["wall_s"]) + 8 for x in state.get("_ledger", [])
            if x.get("model") == "lead" and x.get("wall_s") not in ("", None)]
    vad = [float(x["wall_s"]) + 8 for x in state.get("_ledger", [])
           if x.get("model") == "vad" and x.get("wall_s") not in ("", None)]
    ml = sum(lead) / len(lead) if lead else 62.0
    mv = sum(vad) / len(vad) if vad else 200.0
    rem_s = (rem["lead"] * ml + rem["vad"] * mv) / float(N_WORKERS)
    eta = iso(now_s() + rem_s)
    decision(state, "eta", detail="valid_total=%d pending_lead=%d pending_vad=%d "
             "mean_wall_lead=%.1f mean_wall_vad=%.1f eta_if_no_new_triggers=%s" % (
                 total_valid, rem["lead"], rem["vad"], ml, mv, eta))


def restore_scenarios(state):
    meta = load_json(RESTORE_META, None)
    if not meta:
        return
    for item in meta.get("files", []):
        src = item.get("backup")
        dst = item.get("installed_path")
        if src and dst and os.path.exists(src):
            shutil.copyfile(src, dst)
            decision(state, "scenario_restored", detail="%s sha256=%s" % (
                dst, item.get("original_sha256", "")))
    decision(state, "scenario_restore_done", detail="restored frozen scenarios")


def run_smoke(args):
    mkdirs()
    init_files()
    state = load_json(STATE, {})
    if "start_ts" not in state:
        state["start_ts"] = now_s()
        state["end_ts"] = state["start_ts"] + BUDGET_S
        state["cutoff_ts"] = state["end_ts"] - CUTOFF_BEFORE_END_S
        state["chunks_done"] = 0
        state["smoke_done"] = False
        state["paused_workers"] = {}
        state["last_eta_ts"] = 0
        save_state(state)
    task_rows, tasks = L.load_tasks()
    ledger = read_ledger()
    state["_ledger"] = ledger
    prog, attempts, _ = ledger_state(ledger, [r["task"] for r in task_rows])
    if state.get("smoke_done"):
        decision(state, "smoke_skip", detail="smoke already marked done")
        return
    # C1_01 r=0 and C2_01 r=0 (or current n if a previous invalid attempt exists)
    runs = []
    for t in ("C1_01", "C2_01"):
        rep = prog[t]["n"]
        att = len(attempts.get((t, rep), []))
        seed = L.seed_for(tasks[t], rep, att)
        runs.append((tasks[t], rep, att, seed, tasks[t]["model"], t))
    active = [0, 1]
    assign, mp_all = assign_and_write_chunk(state, "smoke", runs, active)
    decision(state, "smoke_start", detail="2 runs C1_01 + C2_01, ports 2500/2510",
             chunk="smoke")
    launch_chunk(state, "smoke", assign, active, is_first=True)
    rows = run_collection(state, "smoke", mp_all, WORK + "/waves/smoke_runs.csv")
    append_ledger(rows)
    state["smoke_done"] = True
    save_state(state)
    ledger = read_ledger()
    state["_ledger"] = ledger
    prog, attempts, _ = ledger_state(ledger, [r["task"] for r in task_rows])
    write_progress_and_snapshots(prog, task_rows)
    nxt, _ = run_queue(state)
    decision(state, "smoke_done", detail="valid=%d invalid=%d" % (
        sum(1 for r in rows if r.get("count_valid") == "1"),
        sum(1 for r in rows if r.get("count_valid") != "1")), chunk="smoke")
    print("SMOKE DONE", json.dumps({k: rows[i].get(k) for k in
          ("run_id", "valid", "count_valid", "ttc_quality", "off_failure",
           "ref_failure", "min_ttc_s", "ref_min_ttc_s", "wall_s", "invalid_reason")
          for i in range(len(rows))}, indent=1))


def main_loop(args):
    mkdirs()
    init_files()
    state = load_json(STATE, {})
    if "start_ts" not in state:
        state["start_ts"] = now_s()
        state["end_ts"] = state["start_ts"] + BUDGET_S
        state["cutoff_ts"] = state["end_ts"] - CUTOFF_BEFORE_END_S
        state["chunks_done"] = 0
        state["smoke_done"] = False
        state["paused_workers"] = {}
        state["last_eta_ts"] = 0
        save_state(state)
    # lock to prevent duplicate dispatch on accidental double launch
    lock_path = WORK + "/state/runner.lock"
    lf = open(lock_path, "w")
    try:
        fcntl.flock(lf.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except Exception:
        print("another runner holds lock; exiting")
        return
    task_rows, tasks = L.load_tasks()
    stop_reason = None
    max_chunks = args.max_chunks
    while True:
        ledger = read_ledger()
        state["_ledger"] = ledger
        prog, attempts, duplicates = ledger_state(ledger, [r["task"] for r in task_rows])
        if duplicates:
            decision(state, "duplicate_valid_detected", detail=str(duplicates[:3]))
        write_progress_and_snapshots(prog, task_rows)
        total_valid = sum(prog[t]["n"] for t in prog)
        total_invalid = sum(1 for r in ledger if r.get("count_valid") != "1")
        # terminal checks
        if os.path.exists(WORK + "/state/STOP"):
            stop_reason = "STOP file"
        elif total_valid >= HARD_CAP:
            stop_reason = "hard_cap_1465_valid reached"
        elif now_s() >= state["cutoff_ts"]:
            stop_reason = "dispatch_cutoff_20min_before_end"
        if stop_reason:
            decision(state, "budget_stop", detail="%s; valid=%d invalid=%d" % (
                stop_reason, total_valid, total_invalid))
            break
        nxt, qerr = run_queue(state)
        if nxt is None:
            stop_reason = "queue_error"
            break
        blocked = update_blocked_from_ledger(state, prog, attempts, nxt, task_rows)
        recalc_eta(state, prog, task_rows)
        if not nxt:
            stop_reason = "queue_empty_all_triggered_groups_complete"
            decision(state, "queue_empty", detail="all triggerable groups settled")
            break
        # log newly available decision groups/topups (once per rule signature)
        try:
            sig = sorted(set((r["group"], r["rule"], r["priority"]) for r in nxt))
        except Exception:
            sig = []
        prev_sig = set(tuple(x) for x in state.get("last_queue_sig", []))
        for item in sig:
            if item not in prev_sig:
                decision(state, "queue_available", group=item[0],
                         detail="priority=%s rule=%s next_valid_sum=%d" % (
                             item[2], item[1], sum(int(x["next_valid"]) for x in nxt
                                                   if x["group"] == item[0])))
        state["last_queue_sig"] = [list(x) for x in sig]
        # active workers (paused ones excluded)
        active = [s for s in range(N_WORKERS) if state.get("paused_workers", {}).get(str(s), 0) <= now_s()]
        if not active:
            stop_reason = "all_workers_paused"
            break
        # save next snapshot before chunk
        chunk_num = int(state.get("chunks_done", 0)) + 1
        chunk_id = "c%04d" % chunk_num
        cap_remaining = HARD_CAP - total_valid
        runs = prepare_chunk(state, nxt, prog, attempts, blocked, tasks, cap_remaining)
        if not runs:
            # all queue rows are blocked/no progress: stop honestly
            stop_reason = "no_dispatchable_runs"
            decision(state, "no_dispatchable_runs", detail="next rows all blocked or cap reached")
            break
        shutil.copyfile(NEXT, "%s/logs/manifests/%s_next_snapshot.csv" % (WORK, chunk_id))
        assign, mp_all = assign_and_write_chunk(state, chunk_id, runs, active)
        n_runs = sum(len(v[1]) for v in assign.values())
        decision(state, "chunk_dispatch", detail="runs=%d active_slots=%s valid_so_far=%d "
                 "invalid_so_far=%d blocked=%s" % (
                     n_runs, active, total_valid, total_invalid, sorted(blocked)),
                 chunk=chunk_id)
        # persist state before launching (crash recovery metadata)
        state["current_chunk"] = chunk_id
        save_state(state)
        launch_chunk(state, chunk_id, assign, active, is_first=(chunk_num == 1 and not state.get("smoke_done")))
        wave_csv = WORK + "/waves/%s_runs.csv" % chunk_id
        rows = run_collection(state, chunk_id, mp_all, wave_csv)
        append_ledger(rows)
        # worker failure bookkeeping
        for s in range(N_WORKERS):
            srows = [r for r in rows if str(r.get("worker")) == "w%d" % s]
            if not srows:
                continue
            if all(r.get("count_valid") != "1" for r in srows):
                prev = state.get("worker_consec_invalid", {}).get(str(s), 0)
                # per-chunk all-invalid: accumulate by number of runs
                cur = prev + len(srows)
            else:
                cur = 0
            state.setdefault("worker_consec_invalid", {})[str(s)] = cur
            if cur >= 3:
                state.setdefault("paused_workers", {})[str(s)] = now_s() + 900
                state["worker_consec_invalid"][str(s)] = 0
                decision(state, "worker_paused_3_invalid", detail="worker=w%d paused 15 min" % s,
                         chunk=chunk_id)
        # new chunk tally and decisions
        ledger = read_ledger()
        state["_ledger"] = ledger
        prog2, attempts2, _ = ledger_state(ledger, [r["task"] for r in task_rows])
        state["chunks_done"] = chunk_num
        state["current_chunk"] = ""
        save_state(state)
        write_progress_and_snapshots(prog2, task_rows)
        nv = sum(1 for r in rows if r.get("count_valid") == "1")
        # log per-run summary and disagreements/retries
        for r in rows:
            if r.get("count_valid") != "1":
                decision(state, "invalid_run", task=r.get("task", ""),
                         group=r.get("group", ""),
                         detail="run_id=%s repeat=%s attempt=%s reason=%s ttc_quality=%s" % (
                             r.get("run_id"), r.get("logical_repeat"), r.get("attempt"),
                             r.get("invalid_reason"), r.get("ttc_quality")), chunk=chunk_id)
            elif r.get("ttc_agree") == "0":
                decision(state, "ttc_disagreement", task=r.get("task", ""),
                         group=r.get("group", ""),
                         detail="run_id=%s off_fail=%s ref_fail=%s" % (
                             r.get("run_id"), r.get("off_failure"), r.get("ref_failure")),
                         chunk=chunk_id)
            elif r.get("near_threshold") == "1":
                decision(state, "near_threshold", task=r.get("task", ""),
                         group=r.get("group", ""),
                         detail="run_id=%s min_ttc=%s ref_min_ttc=%s" % (
                             r.get("run_id"), r.get("minimum_ttc_off_s"),
                             r.get("minimum_ttc_ref_s")), chunk=chunk_id)
        # immediately regenerate next.csv after settlement
        nxt2, _ = run_queue(state)
        decision(state, "chunk_settled", detail="runs=%d new_valid=%d new_invalid=%d "
                 "total_valid=%d total_invalid=%d next_rows=%s" % (
                     len(rows), nv, len(rows) - nv,
                     sum(prog2[t]["n"] for t in prog2),
                     sum(1 for r in ledger if r.get("count_valid") != "1"),
                     len(nxt2) if nxt2 is not None else "ERR"), chunk=chunk_id)
        print("[%s] %s settled: runs=%d new_valid=%d total_valid=%d next_rows=%s" % (
            iso(), chunk_id, len(rows), nv, sum(prog2[t]["n"] for t in prog2),
            len(nxt2) if nxt2 is not None else "ERR"), flush=True)
        if max_chunks and chunk_num >= max_chunks:
            stop_reason = "max_chunks_test"
            break
    decision(state, "runner_exit", detail="reason=%s" % stop_reason)
    save_state(state)
    if stop_reason not in ("max_chunks_test",) and not args.no_restore:
        restore_scenarios(state)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--smoke", action="store_true")
    ap.add_argument("--max-chunks", type=int, default=0)
    ap.add_argument("--no-restore", action="store_true")
    args = ap.parse_args()
    if args.smoke:
        run_smoke(args)
    else:
        main_loop(args)


if __name__ == "__main__":
    main()
