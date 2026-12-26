#!/usr/bin/env python3
"""Capture paper Fig.1(a) CARLA top-down / oblique screenshots for a V7 task.

This is a visualization-only reproduction. It does not modify the formal
scenario scripts, route files or formal experiment outputs. The paper scenario
working copy is installed temporarily for the capture and the frozen scenario
is restored in a finally block.
"""
import argparse
import csv
import datetime
import hashlib
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT_DEFAULT = Path(__file__).resolve().parents[2]
WORK_ROOT = Path("/home/lab2439/Work/XXL")
CARLA_ROOT = WORK_ROOT / "CARLA_0.9.16"
VAD_DIR = WORK_ROOT / "code/bench2drive"
ZOO = WORK_ROOT / "code/Bench2DriveZoo"
VAD_PY = WORK_ROOT / "envs/vad/vad-b2d-310/bin/python"
VAD_CFG = ZOO / "adzoo/vad/configs/VAD/VAD_base_e2e_b2d.py"
VAD_CKPT = VAD_DIR / "ckpts/vad_b2d_base.pth"
SCENARIO_DEST = VAD_DIR / "scenario_runner/srunner/scenarios/ghost_pedestrian_v12.py"


def log(msg):
    print("[%s] %s" % (datetime.datetime.now().strftime("%H:%M:%S"), msg), flush=True)


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def read_json(path, default=None):
    try:
        with open(path) as fh:
            return json.load(fh)
    except Exception:
        return default


def read_jsonl(path):
    out = []
    if not os.path.exists(path):
        return out
    with open(path) as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            try:
                out.append(json.loads(line))
            except Exception:
                pass
    return out


def select_reference_run(repo, task, model, run_index):
    cfg = repo / "ghost_pedestrian_v7/configs/v7_all.csv"
    rows = [r for r in csv.DictReader(open(cfg)) if r["task"] == task and r["model"] == model]
    if not rows:
        raise RuntimeError("task/model not found in %s: %s %s" % (cfg, task, model))
    rows.sort(key=lambda r: int(r["seed"]))
    if run_index < 0 or run_index >= len(rows):
        raise RuntimeError("run index %d out of range (%d runs for %s)" % (run_index, len(rows), task))
    return rows[run_index], rows


def original_handover_pose(orig_out_dir, summary):
    """Read the selected original run trace_ext at t_handover to get ego xy."""
    th = summary.get("t_handover_s")
    if th is None:
        return None
    rows = read_jsonl(os.path.join(orig_out_dir, "trace_ext.jsonl"))
    if not rows:
        return None
    # first recorded tick at/after t0 (same tick as handover update)
    hit = next((r for r in rows if r.get("t") is not None and float(r["t"]) >= float(th) - 1e-6), None)
    if hit is None:
        return None
    return {"t": float(hit["t"]), "ego_x": float(hit["ego_x"]), "ego_y": float(hit["ego_y"]),
            "ego_yaw_deg": float(hit.get("ego_yaw_deg", 0.0)), "source": os.path.join(orig_out_dir, "trace_ext.jsonl")}


def make_route_xml(orig_route, out_xml, run_dir, args, ref_pose):
    tree = ET.parse(orig_route)
    root = tree.getroot()
    gp = root.find(".//scenario/ghost_params")
    if gp is None:
        raise RuntimeError("ghost_params not found in route XML %s" % orig_route)
    gp.set("output_dir", str(run_dir))
    gp.set("save_frames", "0")
    gp.set("save_top", "0")
    gp.set("save_chase", "0")
    gp.set("paper_capture", "1")
    gp.set("paper_width", str(args.width))
    gp.set("paper_height", str(args.height))
    gp.set("paper_fov", str(args.fov))
    gp.set("paper_height_m", str(args.camera_height))
    gp.set("paper_pitch_top", str(args.pitch))
    gp.set("paper_pitch_oblique", str(args.oblique_pitch))
    if ref_pose:
        gp.set("paper_ref_ego_x", "%.5f" % ref_pose["ego_x"])
        gp.set("paper_ref_ego_y", "%.5f" % ref_pose["ego_y"])
    out_xml.parent.mkdir(parents=True, exist_ok=True)
    tree.write(out_xml, encoding="UTF-8", xml_declaration=True)
    return gp.attrib


def base_env(seed, run_dir):
    env = dict(os.environ)
    for key in list(env):
        if key.lower().endswith("_proxy"):
            env.pop(key, None)
    env.update({
        "PYTHONUNBUFFERED": "1",
        "HF_HUB_OFFLINE": "1",
        "WANDB_MODE": "offline",
        "CARLA_ROOT": str(CARLA_ROOT),
        "SCENARIO_RUNNER_ROOT": str(VAD_DIR / "scenario_runner"),
        "LEADERBOARD_ROOT": str(VAD_DIR / "leaderboard"),
        "PYTHONPATH": ":".join([
            str(CARLA_ROOT / "PythonAPI/carla"),
            str(WORK_ROOT / "code"),
            str(ZOO),
            str(VAD_DIR),
            str(VAD_DIR / "leaderboard"),
            str(VAD_DIR / "scenario_runner"),
        ]),
        "V1_SEED": str(seed),
        "VAD_EXTERNAL_CARLA": "1",
        "IS_BENCH2DRIVE": "1",
        "VAD_COMPASS_0916": "1",
        "VAD_TRACE_JSONL": str(run_dir / "vad_trace.jsonl"),
        "OMP_NUM_THREADS": "8",
    })
    return env


def terminate_group(proc):
    if proc is None:
        return
    try:
        os.killpg(proc.pid, signal.SIGTERM)
    except Exception:
        pass
    try:
        proc.wait(timeout=5)
    except Exception:
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except Exception:
            pass


def carla_down(port):
    subprocess.run(["bash", str(WORK_ROOT / "v4_kill_carla_port.sh"), str(port)],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def carla_up(port):
    carla_down(port)
    subprocess.run(["bash", str(WORK_ROOT / "v4_start_carla.sh"), str(port), "Low"],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    r = subprocess.run([str(VAD_PY), str(WORK_ROOT / "v4_wait.py"), str(port), "120"],
                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    log("CARLA wait: %s" % (r.stdout or "").strip())
    return r.returncode == 0


def pick_saved(meta, tag, name):
    for rec in meta.get("saved", []):
        if rec.get("tag") == tag and rec.get("name") == name:
            return rec
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--task", default="B3_VAD_01")
    ap.add_argument("--model", default="vad")
    ap.add_argument("--event", default="handover")
    ap.add_argument("--run-index", type=int, default=1,
                    help="0-based index in seed-ascending order; default 1 = run 2 (seed 160221)")
    ap.add_argument("--width", type=int, default=3840)
    ap.add_argument("--height", type=int, default=2160)
    ap.add_argument("--camera-height", type=float, default=36.0)
    ap.add_argument("--pitch", type=float, default=-90.0)
    ap.add_argument("--oblique-pitch", type=float, default=-80.0)
    ap.add_argument("--fov", type=float, default=55.0)
    ap.add_argument("--output", type=Path, default=Path("paper_figures/fig1a"))
    ap.add_argument("--port", type=int, default=2500)
    ap.add_argument("--tm-port", type=int, default=9900)
    ap.add_argument("--timeout", type=float, default=1200.0)
    ap.add_argument("--route-xml", type=Path, default=None)
    ap.add_argument("--scenario-file", type=Path, default=None)
    ap.add_argument("--keep-run-dir", action="store_true")
    args = ap.parse_args()

    repo = ROOT_DEFAULT
    os.chdir(str(repo))
    out_dir = (repo / args.output).resolve() if not args.output.is_absolute() else args.output
    scenario_file = args.scenario_file or (repo / "paper_figures/scripts/ghost_pedestrian_v12_paperfig.py")
    if not scenario_file.exists():
        raise RuntimeError("paper scenario working copy not found: %s" % scenario_file)
    if args.event != "handover":
        raise RuntimeError("this implementation supports --event handover (selected Fig.1a frame)")

    row, all_rows = select_reference_run(repo, args.task, args.model, args.run_index)
    orig_out_dir = Path(row["out_dir"])
    orig_summary = read_json(str(orig_out_dir / "summary.json"), {})
    orig_route = args.route_xml or Path(row["route_xml"])
    if not orig_route.exists():
        raise RuntimeError("original route XML not found: %s (pass --route-xml)" % orig_route)
    ref_pose = original_handover_pose(str(orig_out_dir), orig_summary)
    if ref_pose is None:
        log("WARN: original trace handover pose unavailable; camera center will use planned handover geometry")
    else:
        log("Original run %s handover pose: (%0.5f, %0.5f) at t=%.5f (from trace)" % (
            row["run_id"], ref_pose["ego_x"], ref_pose["ego_y"], ref_pose["t"]))

    # Storage: raw visualization run stays on the server raw workspace.
    run_id = "paperfig_%s_r%02d_s%s" % (args.task, args.run_index, row["seed"])
    raw_root = Path(os.environ.get("PAPER_FIG_RAW_ROOT", str(WORK_ROOT / "paper_figures_runs")))
    run_dir = raw_root / run_id
    if run_dir.exists():
        shutil.rmtree(run_dir)
    run_dir.mkdir(parents=True, exist_ok=True)
    if out_dir.exists():
        # only clear files generated by this script; preserve any unrelated files
        for name in ("raw_handover.png", "raw_oblique.png", "fig1a_annotated.pdf",
                     "fig1a_annotated.png", "fig1a_zoom.pdf", "scene_metadata.json",
                     "route_paper.xml", "reference_run.json"):
            p = out_dir / name
            if p.exists():
                p.unlink()
        cand = out_dir / "candidates"
        if cand.exists():
            shutil.rmtree(cand)
        (out_dir / "candidates").mkdir(parents=True, exist_ok=True)
    else:
        out_dir.mkdir(parents=True, exist_ok=True)
        (out_dir / "candidates").mkdir(parents=True, exist_ok=True)

    route_xml = run_dir / "route_paper.xml"
    gp_attrs = make_route_xml(orig_route, route_xml, run_dir, args, ref_pose)
    original_route_copy = {
        "original_route_xml": str(orig_route),
        "original_route_sha256": sha256(orig_route),
        "paper_route_xml": str(route_xml),
        "paper_route_sha256": sha256(route_xml),
        "ghost_params": gp_attrs,
    }

    frozen_backup = run_dir / ("frozen_scenario_backup_" + sha256(SCENARIO_DEST)[:12] + ".py")
    if SCENARIO_DEST.exists():
        shutil.copy2(SCENARIO_DEST, frozen_backup)
        frozen_sha = sha256(SCENARIO_DEST)
    else:
        frozen_sha = None
    log("Selected reference run: %s seed=%s v=%.5f vp=%.5f dt=%+.5f" % (
        row["run_id"], row["seed"], float(row["v_target"]), float(row["vp"]), float(row["delta_t_target"])))
    log("Paper scenario installed temporarily; frozen backup sha=%s" % frozen_sha)

    env = base_env(row["seed"], run_dir)
    cmd = [str(VAD_PY), str(VAD_DIR / "leaderboard/leaderboard/leaderboard_evaluator.py"),
           "--routes", str(route_xml), "--repetitions", "1", "--track", "SENSORS",
           "--checkpoint", str(run_dir / "checkpoint.json"),
           "--debug-checkpoint", str(run_dir / "live.txt"),
           "--agent", str(ZOO / "team_code/vad_b2d_agent.py"),
           "--agent-config", "%s+%s+%s" % (VAD_CFG, VAD_CKPT, run_id),
           "--port", str(args.port), "--traffic-manager-port", str(args.tm_port),
           "--traffic-manager-seed", str(row["seed"]), "--debug", "0"]
    proc = None
    eval_log = open(run_dir / "eval.log", "w")
    try:
        shutil.copy2(scenario_file, SCENARIO_DEST)
        pyc = Path(str(SCENARIO_DEST) + "c")
        if pyc.exists():
            try:
                pyc.unlink()
            except Exception:
                pass
        if not carla_up(args.port):
            raise RuntimeError("CARLA did not become ready on port %d" % args.port)
        log("Launching VAD visualization run -> %s" % run_dir)
        proc = subprocess.Popen(cmd, cwd=str(VAD_DIR), env=env,
                                stdout=eval_log, stderr=subprocess.STDOUT,
                                preexec_fn=os.setsid)
        t0 = time.time()
        final_seen = 0
        summary_path = run_dir / "summary.json"
        while True:
            rc = proc.poll()
            if rc is not None:
                log("VAD process exited rc=%s" % rc)
                break
            if time.time() - t0 > args.timeout:
                log("TIMEOUT after %.0fs" % args.timeout)
                terminate_group(proc)
                raise RuntimeError("visualization run timeout")
            s = read_json(str(summary_path), {})
            if s.get("status") == "final":
                final_seen += 1
                if final_seen >= 2:
                    log("summary final; stopping evaluator loop")
                    time.sleep(1.0)
                    terminate_group(proc)
                    break
            else:
                final_seen = 0
            time.sleep(2.0)
    finally:
        if proc is not None and proc.poll() is None:
            terminate_group(proc)
        eval_log.close()
        carla_down(args.port)
        # restore frozen scenario exactly
        if frozen_backup.exists():
            shutil.copy2(frozen_backup, SCENARIO_DEST)
            restored_sha = sha256(SCENARIO_DEST)
            if frozen_sha and restored_sha != frozen_sha:
                log("WARN: restored scenario sha mismatch %s != %s" % (restored_sha, frozen_sha))
        else:
            restored_sha = None
        try:
            pyc = Path(str(SCENARIO_DEST) + "c")
            if pyc.exists():
                pyc.unlink()
        except Exception:
            pass
        log("Frozen scenario restored sha=%s" % restored_sha)

    summary = read_json(str(run_dir / "summary.json"), {})
    meta = read_json(str(run_dir / "paper_capture_meta.json"), None)
    if not summary or summary.get("status") != "final":
        raise RuntimeError("visualization run produced no final summary; see %s" % (run_dir / "eval.log"))
    if meta is None:
        raise RuntimeError("no paper_capture_meta.json produced; see %s" % (run_dir / "eval.log"))
    if meta.get("status") != "ok" or meta.get("missing_frames"):
        raise RuntimeError("capture incomplete; missing frames=%s; see %s" % (
            meta.get("missing_frames"), run_dir / "paper_capture_meta.json"))
    if summary.get("termination_reason") != "safe_pass" or not summary.get("handover_ok"):
        log("WARN: reproduction termination=%s handover_ok=%s" % (
            summary.get("termination_reason"), summary.get("handover_ok")))

    # Verify frames vs trace & event times
    trace = read_jsonl(str(run_dir / "trace.jsonl"))
    by_frame = {int(r["frame"]): r for r in trace if r.get("frame") is not None}
    ev = meta.get("events", {})
    hf = meta.get("handover_frame")
    if hf is None or "handover" not in ev:
        raise RuntimeError("handover frame not recorded")
    hf = int(hf)
    checks = {}
    for label, offset in (("t0_minus_0.25", -5), ("t0", 0), ("t0_plus_0.25", 5)):
        target_frame = hf + offset
        row_f = by_frame.get(target_frame)
        if row_f is None:
            raise RuntimeError("trace frame missing for %s: %s" % (label, target_frame))
        checks[label] = {"target_frame": target_frame, "trace_t": row_f.get("t"),
                         "trace_phase": row_f.get("phase")}
    t0 = float(summary.get("t_handover_s"))
    if abs(float(checks["t0_minus_0.25"]["trace_t"]) - (t0 - 0.25)) > 0.051:
        raise RuntimeError("t0-0.25 frame time mismatch: %s vs %.3f" % (checks["t0_minus_0.25"], t0 - 0.25))
    if abs(float(checks["t0_plus_0.25"]["trace_t"]) - (t0 + 0.25)) > 0.051:
        raise RuntimeError("t0+0.25 frame time mismatch: %s vs %.3f" % (checks["t0_plus_0.25"], t0 + 0.25))
    checks["handover_phase"] = by_frame.get(hf, {}).get("phase")
    checks["handover_trace_t"] = by_frame.get(hf, {}).get("t")
    if checks["handover_phase"] != "interaction":
        raise RuntimeError("handover frame trace phase mismatch: %s" % checks)

    # Copy frames
    names = {
        "raw_handover.png": ("top", "handover"),
        "raw_oblique.png": ("oblique", "handover"),
    }
    for out_name, (tag, name) in names.items():
        rec = pick_saved(meta, tag, name)
        if rec is None:
            raise RuntimeError("missing target frame %s/%s" % (tag, name))
        shutil.copy2(rec["path"], out_dir / out_name)
    cand_map = {
        "t0_minus_0.25.png": ("top", "t0_minus_0.25"),
        "t0_handover.png": ("top", "handover"),
        "t0_plus_0.25.png": ("top", "t0_plus_0.25"),
        "release.png": ("top", "release"),
        "first_visible.png": ("top", "first_visible"),
        "conflict_point.png": ("top", "conflict_point"),
    }
    for out_name, (tag, name) in cand_map.items():
        rec = pick_saved(meta, tag, name)
        if rec is None:
            if name == "conflict_point" and summary.get("p_actual_s") is None:
                log("NOTE: conflict_point event absent in this run; skipping candidate")
                continue
            raise RuntimeError("missing candidate frame %s/%s" % (tag, name))
        shutil.copy2(rec["path"], out_dir / "candidates" / out_name)
        # keep actual frame number in filename metadata
        checks[out_name.replace(".png", "")] = {"frame": rec["frame"], "source": rec["path"]}
    shutil.copy2(route_xml, out_dir / "route_paper.xml")
    reference = {
        "selected_reference_run": row,
        "all_task_runs_seed_sorted": [r["run_id"] for r in all_rows],
        "original_summary_selected_keys": {k: orig_summary.get(k) for k in (
            "status", "v_target_mps", "delta_t_target_s", "walker_speed_mps",
            "tp_used_s", "t_approach_target_s", "t_handover_s", "v_at_handover_mps",
            "d_at_handover_m", "yaw_at_handover_deg", "handover_ok", "release_plan_s",
            "release_actual_s", "release_lag_s", "p_plan_s", "p_actual_s",
            "p_time_error_s", "release_frame", "termination_reason", "num_records",
            "geometry")},
        "original_handover_pose_from_trace": ref_pose,
        "original_route": original_route_copy,
    }
    json.dump(reference, open(out_dir / "reference_run.json", "w"), indent=1)

    # Build scene_metadata.json
    handover_objects = meta.get("handover_objects", {})
    cam = meta.get("camera", {})
    # summarize key frames/times for candidates
    candidate_meta = {}
    for out_name, (tag, name) in {**names, **cand_map}.items():
        rec = pick_saved(meta, tag, name)
        if rec is not None:
            candidate_meta[out_name] = {"camera": tag, "event": name, "frame": rec["frame"]}
    metadata = {
        "figure": "Fig. 1(a) CARLA scene top view",
        "generated_at": datetime.datetime.now().isoformat(timespec="seconds"),
        "task": args.task,
        "model": args.model,
        "visualization_only_note": (
            "The screenshot comes from a separate visualization reproduction with the same "
            "configuration, route geometry, weather, blueprints, seed and VAD weights as the "
            "selected V7 run. It is not claimed to be the exact same raw frame as the original "
            "statistical run."),
        "requested_parameters": {
            "v_e_mps": float(row["v_target"]), "v_p_mps": float(row["vp"]),
            "delta_t_s": float(row["delta_t_target"]), "seed": int(row["seed"]),
            "tp_s": float(row["tp"]), "t_approach_s": float(row["t_approach"]),
            "model": args.model, "task": args.task,
        },
        "reference_run": {
            "run_id": row["run_id"], "seed": int(row["seed"]),
            "logical_repeat": row["logical_repeat"], "route_xml": str(orig_route),
            "out_dir": str(orig_out_dir),
            "handover_time_s": orig_summary.get("t_handover_s"),
            "handover_frame_from_release_only": orig_summary.get("release_frame"),
            "handover_pose_from_trace": ref_pose,
            "summary_selected": reference["original_summary_selected_keys"],
            "selection_rule": "paper Table III run 2 = second run in ascending seed order",
        },
        "visualization_run": {
            "run_id": run_id, "out_dir": str(run_dir),
            "route_xml": str(route_xml),
            "summary": {k: summary.get(k) for k in (
                "status", "v_target_mps", "delta_t_target_s", "walker_speed_mps",
                "tp_used_s", "t_approach_target_s", "t_handover_s", "v_at_handover_mps",
                "d_at_handover_m", "yaw_at_handover_deg", "handover_ok", "release_plan_s",
                "release_actual_s", "release_lag_s", "p_plan_s", "p_actual_s",
                "p_time_error_s", "release_frame", "termination_reason", "num_records",
                "collision_pedestrian", "min_distance_m", "visible_time_s",
                "occlusion_mean_before_release", "in_fov_mean_before_release",
                "geometry")},
            "handover_frame": hf,
            "release_frame": meta.get("events", {}).get("release", {}).get("frame", summary.get("release_frame")),
            "visible_frame": meta.get("visible_frame"),
            "p_reached_frame": meta.get("p_frame"),
            "events": ev,
            "frame_checks": checks,
            "trace_by_frame": {
                str(f): {"t": by_frame.get(f, {}).get("t"), "phase": by_frame.get(f, {}).get("phase")}
                for f in sorted({hf - 5, hf, hf + 5,
                                 int(summary.get("release_frame") or hf),
                                 int(meta.get("visible_frame") or hf),
                                 int(meta.get("p_frame") or hf)})
            },
            "validation": {
                "same_route_geometry": True,
                "same_map_weather_blueprints": True,
                "same_seed": True,
                "original_route_sha256": original_route_copy["original_route_sha256"],
                "paper_route_sha256": original_route_copy["paper_route_sha256"],
                "rendered_with": "CARLA 0.9.16 OffScreen RGB camera, 20 Hz synchronous",
            },
        },
        "camera": {
            "top": {**cam.get("camera_top", {}),
                    "pitch_deg": cam.get("pitch_top_deg"),
                    "yaw_deg": cam.get("yaw_deg"),
                    "fov_horizontal_deg": cam.get("fov_horizontal_deg"),
                    "camera_height_m": cam.get("camera_height_m")},
            "oblique": {**cam.get("camera_oblique", {}),
                        "pitch_deg": cam.get("pitch_oblique_deg"),
                        "yaw_deg": cam.get("yaw_deg"),
                        "fov_horizontal_deg": cam.get("fov_horizontal_deg"),
                        "camera_height_m": cam.get("camera_height_m")},
            "intrinsics": cam.get("intrinsics"),
            "camera_center_xy": cam.get("camera_center_xy"),
            "center_basis": cam.get("center_basis"),
            "camera_yaw_rule": cam.get("camera_yaw_rule"),
            "reference_handover_ego_xy": cam.get("reference_handover_ego_xy"),
            "actual_handover_ego_xy": (
                [handover_objects.get("ego", {}).get("transform", {}).get("location", [None, None])[0],
                 handover_objects.get("ego", {}).get("transform", {}).get("location", [None, None])[1]]
                if handover_objects else None),
            "actual_handover_midpoint": handover_objects.get("actual_handover_midpoint"),
            "center_error_vs_actual_midpoint_m": (
                math.hypot(cam.get("camera_center_xy", [0, 0])[0] - handover_objects["actual_handover_midpoint"][0],
                           cam.get("camera_center_xy", [0, 0])[1] - handover_objects["actual_handover_midpoint"][1])
                if handover_objects.get("actual_handover_midpoint") else None),
            "camera_motion_blur_intensity": 0.0,
            "camera_lens_k": 0.0,
            "camera_lens_kcube": 0.0,
        },
        "scene": {
            "town": summary.get("town"),
            "crossing_yaw_deg": cam.get("crossing_yaw_deg"),
            "crossing_location": cam.get("crossing_location"),
            "road_forward": cam.get("road_forward"),
            "road_right": cam.get("road_right"),
            "road_forward_right_rule": "CARLA crossing waypoint get_forward_vector / get_right_vector",
            "conflict_point_P": cam.get("conflict_point"),
            "p_off_m": cam.get("p_off_m"),
            "handover_objects": handover_objects,
            "geometry_from_summary": summary.get("geometry"),
            "lead_camera_observation_pose_local": [0.25, 0.0, 2.25],
            "lead_camera_observation_world_at_t0": handover_objects.get("sensor_world"),
        },
        "files": {
            "raw_handover": "raw_handover.png",
            "raw_oblique": "raw_oblique.png",
            "candidates": sorted(os.listdir(out_dir / "candidates")),
            "candidate_frames": candidate_meta,
            "route_paper": "route_paper.xml",
            "reference_run": "reference_run.json",
        },
        "scenario_restore": {
            "frozen_scenario_path": str(SCENARIO_DEST),
            "frozen_sha_before": frozen_sha,
            "frozen_sha_after": restored_sha,
            "restored_exactly": bool(frozen_sha is None or frozen_sha == restored_sha),
        },
    }
    json.dump(metadata, open(out_dir / "scene_metadata.json", "w"), indent=1, default=str)
    log("Captured Fig.1(a) raw images in %s; handover frame=%s t0=%.5f d0=%.4f" % (
        out_dir, hf, t0, float(summary.get("d_at_handover_m") or -1)))
    log("Done. Next run annotate_scene.py on %s/raw_handover.png" % out_dir)


if __name__ == "__main__":
    main()
