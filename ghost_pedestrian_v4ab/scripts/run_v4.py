#!/usr/bin/env python3
"""Run a V1 manifest: restart CARLA, run one route, record wall time.

Resumable: a run whose summary.json is final is skipped.

Usage:
  run_v1.py --manifest /home/lab2439/Work/XXL/v1_runs/lead/manifest_lead.csv
  run_v1.py --manifest ... --limit 3 --only e1_dtm1p00_s0
"""
import argparse
import csv
import datetime
import json
import os
import signal
import subprocess
import sys
import time

ROOT = "/home/lab2439/Work/XXL"
CARLA_ROOT = ROOT + "/CARLA_0.9.16"
LEAD_DIR = ROOT + "/code/lead"
LEAD_PY = ROOT + "/envs/lead/bin/python"
VAD_PY = ROOT + "/envs/vad/vad-b2d-310/bin/python"
VAD_DIR = ROOT + "/code/bench2drive"
ZOO = ROOT + "/code/Bench2DriveZoo"
VAD_CFG = ZOO + "/adzoo/vad/configs/VAD/VAD_base_e2e_b2d.py"
VAD_CKPT = VAD_DIR + "/ckpts/vad_b2d_base.pth"

PORT = "2000"
TM_PORT = "9100"


def log(msg):
    print("[%s] %s" % (datetime.datetime.now().strftime("%H:%M:%S"), msg),
          flush=True)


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
    """Run the evaluator, stop it once the scenario summary is final.

    The leaderboard keeps ticking after the scenario finishes when the ego
    never reaches the route end; polling the summary bounds every run.
    """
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
        if (trace_path is not None
                and time.time() - t0 > startup_timeout):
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
                        and json.load(open(summary_path)).get("status")
                        == "final")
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


def base_env():
    env = dict(os.environ)
    for key in list(env):
        if key.lower().endswith("_proxy"):
            env.pop(key, None)
    env.update({
        "PYTHONUNBUFFERED": "1",
        "HF_HUB_OFFLINE": "1",
        "WANDB_MODE": "offline",
        "CARLA_ROOT": CARLA_ROOT,
        "SCENARIO_RUNNER_ROOT": VAD_DIR + "/scenario_runner",
        "LEADERBOARD_ROOT": VAD_DIR + "/leaderboard",
        "PYTHONPATH": ":".join([
            CARLA_ROOT + "/PythonAPI/carla",
            ROOT + "/code",
            ZOO,
            VAD_DIR,
            VAD_DIR + "/leaderboard",
            VAD_DIR + "/scenario_runner",
        ]),
    })
    return env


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


def run_lead(row, timeout):
    env = clean_env()
    env.update({"NUMBA_NUM_THREADS": "16", "OMP_NUM_THREADS": "16"})
    seed = str(row.get("seed", "0") or "0")
    env["V1_SEED"] = seed
    cmd = [LEAD_PY, "-m", "lead",
           "--checkpoint", LEAD_DIR + "/checkpoints/transfuser",
           "--routes", row["route_xml"],
           "--port", PORT, "--traffic-manager-port", TM_PORT,
           "--traffic-manager-seed", seed,
           "--timeout", "300"]
    return cmd, LEAD_DIR, env


def run_vad(row, timeout):
    env = base_env()
    seed = str(row.get("seed", "0") or "0")
    env.update({
        "V1_SEED": seed,
        "VAD_EXTERNAL_CARLA": "1",
        "IS_BENCH2DRIVE": "1",
        "VAD_COMPASS_0916": "1",
        "VAD_TRACE_JSONL": os.path.join(row["out_dir"], "vad_trace.jsonl"),
        "OMP_NUM_THREADS": "8",
    })
    cmd = [VAD_PY, VAD_DIR + "/leaderboard/leaderboard/leaderboard_evaluator.py",
           "--routes", row["route_xml"], "--repetitions", "1",
           "--track", "SENSORS",
           "--checkpoint", os.path.join(row["out_dir"], "checkpoint.json"),
           "--debug-checkpoint", os.path.join(row["out_dir"], "live.txt"),
           "--agent", ZOO + "/team_code/vad_b2d_agent.py",
           "--agent-config", "%s+%s+%s" % (VAD_CFG, VAD_CKPT, row["run_id"]),
           "--port", PORT, "--traffic-manager-port", TM_PORT,
           "--traffic-manager-seed", seed,
           "--debug", "0"]
    return cmd, VAD_DIR, env


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--manifest", required=True)
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--only", default="")
    ap.add_argument("--timeout", type=float, default=480.0)
    ap.add_argument("--force", action="store_true")
    ap.add_argument("--no-restart", action="store_true")
    ap.add_argument("--port", default="2000")
    ap.add_argument("--tm-port", default="9100")
    args = ap.parse_args()

    global PORT, TM_PORT
    PORT = str(args.port)
    TM_PORT = str(args.tm_port)
    rows = list(csv.DictReader(open(args.manifest)))
    log("manifest %s: %d rows" % (args.manifest, len(rows)))
    done = 0
    for row in rows:
        if args.only and args.only not in row["run_id"]:
            continue
        out = row["out_dir"]
        os.makedirs(out, exist_ok=True)
        summary = os.path.join(out, "summary.json")
        if args.force and os.path.exists(summary):  # force_remove
            os.remove(summary)
        if not args.force and os.path.exists(summary):
            try:
                if json.load(open(summary)).get("status") == "final":
                    continue
            except Exception:
                pass
        trace_path = os.path.join(out, "trace.jsonl")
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
                cmd, cwd, env = run_lead(row, args.timeout)
            else:
                cmd, cwd, env = run_vad(row, args.timeout)
            rc, wall, stopped = run_cmd(
                cmd, cwd, env, os.path.join(out, "eval.log"), args.timeout,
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
                "rc": rc, "wall_s": wall, "started": started,
                "stopped": stopped,
                "cmd": cmd, "route_xml": row["route_xml"]}
        with open(os.path.join(out, "run_meta.json"), "w") as fh:
            json.dump(meta, fh, indent=2)
        final = "?"
        try:
            final = json.load(open(summary)).get("status")
        except Exception:
            pass
        log("%s rc=%s wall=%.1fs summary=%s" % (row["run_id"], rc, wall, final))
        done += 1
        if args.limit and done >= args.limit:
            log("limit reached")
            break
    carla_down()
    log("batch finished (%d runs this invocation)" % done)


if __name__ == "__main__":
    main()
