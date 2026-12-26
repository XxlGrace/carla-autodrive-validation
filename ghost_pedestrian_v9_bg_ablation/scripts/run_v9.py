#!/usr/bin/env python3
"""Run one V9 manifest shard with independent evaluator copies.

Each run starts a fresh CARLA server on --port (existing helper scripts), passes
--background-mode default|off to the copied evaluator, and records full audit
metadata. VAD and LEAD use separate copied evaluator trees under XXL/v9_eval.
Original V7/V8 code and data are never touched.
"""
import argparse, csv, datetime, json, os, signal, subprocess, sys, time

ROOT = "/home/lab2439/Work/XXL"
CARLA_ROOT = ROOT + "/CARLA_0.9.16"
VAD_EVAL = ROOT + "/v9_eval/bench2drive"
LEAD_EVAL = ROOT + "/v9_eval/lead"
LEAD_PY = ROOT + "/envs/lead/bin/python"
VAD_PY = ROOT + "/envs/vad/vad-b2d-310/bin/python"
ZOO = ROOT + "/code/Bench2DriveZoo"
VAD_CFG = ZOO + "/adzoo/vad/configs/VAD/VAD_base_e2e_b2d.py"
VAD_CKPT = ROOT + "/code/bench2drive/ckpts/vad_b2d_base.pth"
LEAD_CKPT = ROOT + "/code/lead/checkpoints/transfuser"
STOP_MARKER = ROOT + "/v9_runs/state/STOP_OFF_VIOLATION"

PORT = "2700"
TM_PORT = "9700"


def log(msg):
    print("[%s] %s" % (datetime.datetime.now().strftime("%H:%M:%S"), msg), flush=True)


def carla_down():
    subprocess.run(["bash", ROOT + "/v4_kill_carla_port.sh", PORT],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def carla_up():
    carla_down()
    subprocess.run(["bash", ROOT + "/v4_start_carla.sh", PORT, "Low"],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    rc = subprocess.run([VAD_PY, ROOT + "/v4_wait.py", PORT, "120"],
                        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return rc.returncode == 0


def _terminate(p):
    try:
        os.killpg(p.pid, signal.SIGTERM)
    except Exception:
        pass
    time.sleep(3)
    try:
        os.killpg(p.pid, signal.SIGKILL)
    except Exception:
        pass


def run_cmd(cmd, cwd, env, log_path, timeout, summary_path=None,
            trace_path=None, startup_timeout=120):
    t0 = time.time()
    fh = open(log_path, "w")
    p = subprocess.Popen(cmd, cwd=cwd, env=env, stdout=fh,
                         stderr=subprocess.STDOUT, preexec_fn=os.setsid)
    rc = None
    stopped = ""
    final_seen = 0
    while True:
        rc = p.poll()
        if rc is not None:
            break
        if time.time() - t0 > timeout:
            rc, stopped = 124, "timeout"
            _terminate(p)
            break
        if (trace_path is not None and time.time() - t0 > startup_timeout):
            try:
                stalled = (not os.path.exists(trace_path)
                           or os.path.getsize(trace_path) == 0)
            except Exception:
                stalled = False
            if stalled:
                rc, stopped = -9, "startup_stall"
                _terminate(p)
                break
        if summary_path:
            try:
                done = (os.path.exists(summary_path)
                        and json.load(open(summary_path)).get("status") == "final")
            except Exception:
                done = False
            if done:
                final_seen += 1
                if final_seen >= 2:
                    rc, stopped = 0, "summary_final"
                    _terminate(p)
                    break
            else:
                final_seen = 0
        time.sleep(2)
    fh.close()
    return rc, round(time.time() - t0, 1), stopped


def clean_env():
    env = dict(os.environ)
    for key in list(env):
        if key.lower().endswith("_proxy"):
            env.pop(key, None)
    for key in ("PYTHONPATH", "SCENARIO_RUNNER_ROOT", "LEADERBOARD_ROOT",
                "CARLA_ROOT", "IS_BENCH2DRIVE", "VAD_EXTERNAL_CARLA"):
        env.pop(key, None)
    env.update({"PYTHONUNBUFFERED": "1", "HF_HUB_OFFLINE": "1",
                "WANDB_MODE": "offline"})
    return env


def base_vad_env():
    env = clean_env()
    env.update({
        "CARLA_ROOT": CARLA_ROOT,
        "SCENARIO_RUNNER_ROOT": VAD_EVAL + "/scenario_runner",
        "LEADERBOARD_ROOT": VAD_EVAL + "/leaderboard",
        "PYTHONPATH": ":".join([
            CARLA_ROOT + "/PythonAPI/carla",
            ROOT + "/code",
            ZOO,
            VAD_EVAL,
            VAD_EVAL + "/leaderboard",
            VAD_EVAL + "/scenario_runner",
        ]),
    })
    return env


def row_env(row):
    env_updates = {
        "V1_SEED": str(row.get("seed", "0") or "0"),
        "V9_BACKGROUND_MODE": str(row.get("background_mode", "default") or "default"),
        "V9_AUDIT_DIR": row["out_dir"],
    }
    cap = (row.get("capture_dir") or "").strip()
    if cap:
        env_updates["V9_CAPTURE_DIR"] = cap
    return env_updates


def run_vad(row, timeout):
    env = base_vad_env()
    seed = str(row.get("seed", "0") or "0")
    mode = str(row.get("background_mode", "default") or "default")
    env.update(row_env(row))
    env.update({
        "VAD_EXTERNAL_CARLA": "1",
        "IS_BENCH2DRIVE": "1",
        "VAD_COMPASS_0916": "1",
        "VAD_TRACE_JSONL": os.path.join(row["out_dir"], "vad_trace.jsonl"),
        "OMP_NUM_THREADS": "8",
    })
    cmd = [VAD_PY, VAD_EVAL + "/leaderboard/leaderboard/leaderboard_evaluator.py",
           "--routes", row["route_xml"], "--repetitions", "1",
           "--track", "SENSORS",
           "--checkpoint", os.path.join(row["out_dir"], "checkpoint.json"),
           "--debug-checkpoint", os.path.join(row["out_dir"], "live.txt"),
           "--agent", ZOO + "/team_code/vad_b2d_agent.py",
           "--agent-config", "%s+%s+%s" % (VAD_CFG, VAD_CKPT, row["run_id"]),
           "--port", PORT, "--traffic-manager-port", TM_PORT,
           "--traffic-manager-seed", seed,
           "--background-mode", mode,
           "--debug", "0"]
    return cmd, VAD_EVAL, env


def run_lead(row, timeout):
    env = clean_env()
    seed = str(row.get("seed", "0") or "0")
    mode = str(row.get("background_mode", "default") or "default")
    env.update(row_env(row))
    env.update({
        "PYTHONPATH": LEAD_EVAL + "/src",
        "NUMBA_NUM_THREADS": "16",
        "OMP_NUM_THREADS": "16",
    })
    cmd = [LEAD_PY, "-m", "lead",
           "--checkpoint", LEAD_CKPT,
           "--routes", row["route_xml"],
           "--port", PORT, "--traffic-manager-port", TM_PORT,
           "--traffic-manager-seed", seed,
           "--timeout", "300",
           "--output-dir", os.path.join(row["out_dir"], "lead_output"),
           "--background-mode", mode]
    return cmd, LEAD_EVAL, env


def check_off_violation(out_dir):
    """Return a reason string if an OFF run shows any background/extra vehicle evidence."""
    sp = os.path.join(out_dir, "summary.json")
    if not os.path.exists(sp):
        return ""
    try:
        d = json.load(open(sp))
    except Exception:
        return ""
    if d.get("status") != "final":
        return ""
    reasons = []
    if d.get("background_mode") != "off":
        reasons.append("summary_background_mode=%r" % d.get("background_mode"))
    bga = d.get("bg_audit") or {}
    if bga.get("off_violation") or int(bga.get("max_extra_vehicles") or 0) > 0:
        reasons.append("summary_bg_audit max_extra=%s off_violation=%s" % (
            bga.get("max_extra_vehicles"), bga.get("off_violation")))
    ev_path = os.path.join(out_dir, "v9_bg_events.jsonl")
    if os.path.exists(ev_path):
        for line in open(ev_path):
            try:
                ev = json.loads(line)
            except Exception:
                continue
            evn = ev.get("event")
            if evn in ("background_dynamic_spawn", "parked_spawned",
                       "background_behavior_added") or evn.startswith("background_spawn"):
                reasons.append("event=%s" % evn)
                break
    bg_path = os.path.join(out_dir, "bg_trace.jsonl")
    if os.path.exists(bg_path):
        max_extra = 0
        try:
            for line in open(bg_path):
                r = json.loads(line)
                max_extra = max(max_extra, int(r.get("extra_vehicle_count") or 0))
                if r.get("background_mode") != "off":
                    reasons.append("bg_trace_mode=%r" % r.get("background_mode"))
                    break
            if max_extra > 0:
                reasons.append("bg_trace_max_extra=%d" % max_extra)
        except Exception as exc:
            reasons.append("bg_trace_parse_error=%s" % str(exc)[:80])
    return "; ".join(reasons)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--manifest", required=True)
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--only", default="")
    ap.add_argument("--timeout", type=float, default=0.0)
    ap.add_argument("--force", action="store_true")
    ap.add_argument("--no-restart", action="store_true")
    ap.add_argument("--port", default="2700")
    ap.add_argument("--tm-port", default="9700")
    args = ap.parse_args()

    global PORT, TM_PORT
    PORT = str(args.port)
    TM_PORT = str(args.tm_port)
    rows = list(csv.DictReader(open(args.manifest)))
    log("manifest %s: %d rows, port=%s tm=%s" % (args.manifest, len(rows), PORT, TM_PORT))
    done = 0
    for row in rows:
        if args.only and args.only not in row["run_id"]:
            continue
        if os.path.exists(STOP_MARKER):
            log("STOP marker present (%s); refusing to continue" % STOP_MARKER)
            sys.exit(99)
        out = row["out_dir"]
        os.makedirs(out, exist_ok=True)
        summary = os.path.join(out, "summary.json")
        if args.force and os.path.exists(summary):
            os.remove(summary)
        if not args.force and os.path.exists(summary):
            try:
                if json.load(open(summary)).get("status") == "final":
                    log("skip completed %s" % row["run_id"])
                    continue
            except Exception:
                pass
        trace_path = os.path.join(out, "trace.jsonl")
        timeout = args.timeout if args.timeout > 0 else float(row.get("timeout") or 480.0)
        rc = wall = None
        stopped = ""
        started = time.strftime("%Y-%m-%dT%H:%M:%S")
        for attempt in range(3):
            if args.no_restart:
                ok = True
            else:
                ok = carla_up()
            if not ok:
                log("CARLA NOT READY attempt %d: %s" % (attempt, row["run_id"]))
                time.sleep(10)
                continue
            if row["model"] == "lead":
                cmd, cwd, env = run_lead(row, timeout)
            else:
                cmd, cwd, env = run_vad(row, timeout)
            rc, wall, stopped = run_cmd(
                cmd, cwd, env, os.path.join(out, "eval.log"), timeout,
                summary_path=summary, trace_path=trace_path,
                startup_timeout=180 if row["model"] == "vad" else 120)
            if stopped != "startup_stall":
                break
            log("startup stall attempt %d: %s" % (attempt, row["run_id"]))
        if rc is None:
            with open(os.path.join(out, "carla_failed"), "w") as fh:
                fh.write("carla not ready\n")
            continue
        meta = {"run_id": row["run_id"], "model": row["model"],
                "case_id": row.get("case_id", ""), "traffic_condition": row.get("traffic_condition", ""),
                "background_mode": row.get("background_mode", ""),
                "seed": row.get("seed", ""), "attempt": row.get("attempt", ""),
                "phase": row.get("phase", ""), "pair_id": row.get("pair_id", ""),
                "pair_order": row.get("pair_order", ""),
                "rc": rc, "wall_s": wall, "started": started,
                "stopped": stopped, "cmd": cmd, "route_xml": row["route_xml"],
                "out_dir": out, "cwd": cwd,
                "evaluator_dir": VAD_EVAL if row["model"] != "lead" else LEAD_EVAL}
        with open(os.path.join(out, "run_meta.json"), "w") as fh:
            json.dump(meta, fh, indent=2)
        final = "?"
        try:
            final = json.load(open(summary)).get("status")
        except Exception:
            pass
        log("%s rc=%s wall=%.1fs summary=%s" % (row["run_id"], rc, wall, final))
        if row.get("background_mode") == "off":
            viol = check_off_violation(out)
            if viol:
                os.makedirs(os.path.dirname(STOP_MARKER), exist_ok=True)
                with open(STOP_MARKER, "w") as fh:
                    fh.write("%s\n%s\n" % (row["run_id"], viol))
                log("OFF VIOLATION %s: %s -> STOP" % (row["run_id"], viol))
                sys.exit(99)
        done += 1
        if args.limit and done >= args.limit:
            log("limit reached")
            break
    carla_down()
    log("batch finished (%d runs this invocation)" % done)


if __name__ == "__main__":
    main()
