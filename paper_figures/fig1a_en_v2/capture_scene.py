#!/usr/bin/env python3
"""Capture Fig.1(a) v2 CARLA candidate views at the actual handover frame.

Runs fresh visualization-only VAD reproductions with the same reference run
(B3_VAD_01, seed 160221) and captures 4K RGB images from multi-camera batches.
The frozen formal scenario is backed up and restored byte-for-byte in a finally
block. Existing V7/V8 experimental data and old Fig.1(a) artifacts are read-only.
"""
import argparse, csv, datetime, hashlib, json, math, os, shutil, signal, subprocess, sys, time
import xml.etree.ElementTree as ET
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

ROOT_DEFAULT = Path(__file__).resolve().parents[2]
WORK_ROOT = Path("/home/lab2439/Work/XXL")
CARLA_ROOT = WORK_ROOT / "CARLA_0.9.16"
VAD_DIR = WORK_ROOT / "code/bench2drive"
ZOO = WORK_ROOT / "code/Bench2DriveZoo"
VAD_PY = WORK_ROOT / "envs/vad/vad-b2d-310/bin/python"
VAD_CFG = ZOO / "adzoo/vad/configs/VAD/VAD_base_e2e_b2d.py"
VAD_CKPT = VAD_DIR / "ckpts/vad_b2d_base.pth"
SCENARIO_DEST = VAD_DIR / "scenario_runner/srunner/scenarios/ghost_pedestrian_v12.py"
SCENARIO_SRC_REL = "paper_figures/fig1a_en_v2/ghost_pedestrian_v12_paperfig_multi.py"
FROZEN_SHA_EXPECT = "ce96114ff8c676e87a414c9235f5456f900dc71eafcf802cf89f85504cce499b"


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
        raise RuntimeError("task/model not found: %s %s" % (task, model))
    rows.sort(key=lambda r: int(r["seed"]))
    if run_index < 0 or run_index >= len(rows):
        raise RuntimeError("run index out of range")
    return rows[run_index], rows


def original_handover_pose(orig_out_dir, summary):
    th = summary.get("t_handover_s")
    if th is None:
        return None
    rows = read_jsonl(os.path.join(orig_out_dir, "trace_ext.jsonl"))
    hit = next((r for r in rows if r.get("t") is not None and float(r["t"]) >= float(th) - 1e-6), None)
    if hit is None:
        return None
    return {"t": float(hit["t"]), "ego_x": float(hit["ego_x"]), "ego_y": float(hit["ego_y"]),
            "ego_yaw_deg": float(hit.get("ego_yaw_deg", 0.0)),
            "source": os.path.join(orig_out_dir, "trace_ext.jsonl")}


def camera_defs(tag_filter=None):
    """Predefined candidate views A-F + lateral shifts of D/E/F."""
    defs = [
        dict(tag="A", height_m=33.0, pitch_deg=-90.0, fov_h_deg=55.0,
             shift_right_m=0.0, shift_forward_m=0.0, aim_mode="road_aligned",
             label="A 33 m -90° FOV 55°"),
        dict(tag="B", height_m=28.0, pitch_deg=-90.0, fov_h_deg=62.0,
             shift_right_m=0.0, shift_forward_m=0.0, aim_mode="road_aligned",
             label="B 28 m -90° FOV 62°"),
        dict(tag="C", height_m=25.0, pitch_deg=-90.0, fov_h_deg=69.0,
             shift_right_m=0.0, shift_forward_m=0.0, aim_mode="road_aligned",
             label="C 25 m -90° FOV 69°"),
        dict(tag="D", height_m=25.0, pitch_deg=-85.0, fov_h_deg=69.0,
             shift_right_m=0.0, shift_forward_m=0.0, aim_mode="road_aligned",
             label="D 25 m -85° FOV 69°"),
        dict(tag="E", height_m=25.0, pitch_deg=-80.0, fov_h_deg=69.0,
             shift_right_m=0.0, shift_forward_m=0.0, aim_mode="road_aligned",
             label="E 25 m -80° FOV 69°"),
        dict(tag="F", height_m=20.0, pitch_deg=-75.0, fov_h_deg=82.0,
             shift_right_m=0.0, shift_forward_m=0.0, aim_mode="road_aligned",
             label="F 20 m -75° FOV 82° (adaptive)"),
    ]
    skipped_extreme = {"E_p4", "E_p6", "F_op_m6", "F_op_m4", "F_op_m2", "F_p2", "F_p4", "F_p6"}
    for base in ("D", "E", "F"):
        b = [d for d in defs if d["tag"] == base][0]
        Hm = float(b["height_m"]); p0 = float(b["pitch_deg"])
        dxy = Hm / max(1e-9, math.tan(math.radians(-p0)))
        # Opposite (road-left/up-side) view across the road; roll=180 keeps the
        # required left-to-right / parking-below image orientation.
        d_op = dict(b)
        d_op.update({"tag": base + "_op", "aim_mode": "aim_road", "side": "opposite",
                     "shift_right_m": 0.0,
                     "label": "%s_op h=%.0f m pitch=%.0f deg FOV=%.0f deg opposite side (aimed)" % (
                         base, b["height_m"], b["pitch_deg"], b["fov_h_deg"])})
        defs.append(d_op)
        for s in (-6.0, -4.0, -2.0, 2.0, 4.0, 6.0):
            # road-right side camera shifted along road-transverse vector
            if dxy + s > 1.0:
                tag = "%s_%s" % (base, ("m%d" % int(abs(s))) if s < 0 else ("p%d" % int(s)))
                d = dict(b)
                d.update({"tag": tag, "shift_right_m": s, "aim_mode": "aim_road",
                          "side": "right",
                          "label": "%s h=%.0f m pitch=%.0f deg FOV=%.0f deg shift_right=%+.0f m (aimed)" % (
                              tag, b["height_m"], b["pitch_deg"], b["fov_h_deg"], s)})
                if tag not in skipped_extreme:
                    defs.append(d)
            # opposite-side camera shifted along road-transverse vector
            if dxy - s > 1.0:
                tag = "%s_op_%s" % (base, ("m%d" % int(abs(s))) if s < 0 else ("p%d" % int(s)))
                d = dict(b)
                d.update({"tag": tag, "shift_right_m": s, "aim_mode": "aim_road",
                          "side": "opposite",
                          "label": "%s_op h=%.0f m pitch=%.0f deg FOV=%.0f deg shift_right=%+.0f m (aimed)" % (
                              tag, b["height_m"], b["pitch_deg"], b["fov_h_deg"], s)})
                if tag not in skipped_extreme:
                    defs.append(d)
    if tag_filter:
        wanted = [x.strip() for x in tag_filter.split(",") if x.strip()]
        by_tag = {d["tag"]: d for d in defs}
        missing = [t for t in wanted if t not in by_tag]
        if missing:
            raise RuntimeError("unknown tags: %s" % missing)
        return [by_tag[t] for t in wanted]
    return defs


def make_route_xml(orig_route, out_xml, run_dir, width, height, ref_pose):
    tree = ET.parse(orig_route)
    root = tree.getroot()
    gp = root.find(".//scenario/ghost_params")
    if gp is None:
        raise RuntimeError("ghost_params missing in %s" % orig_route)
    gp.set("output_dir", str(run_dir))
    gp.set("save_frames", "0")
    gp.set("save_top", "0")
    gp.set("save_chase", "0")
    gp.set("paper_capture", "1")
    gp.set("paper_width", str(width))
    gp.set("paper_height", str(height))
    gp.set("paper_height_m", "33.0")
    gp.set("paper_pitch_top", "-90.0")
    gp.set("paper_pitch_oblique", "-80.0")
    gp.set("paper_fov", "55.0")
    if ref_pose:
        gp.set("paper_ref_ego_x", "%.5f" % ref_pose["ego_x"])
        gp.set("paper_ref_ego_y", "%.5f" % ref_pose["ego_y"])
    out_xml.parent.mkdir(parents=True, exist_ok=True)
    tree.write(out_xml, encoding="UTF-8", xml_declaration=True)
    return gp.attrib


def base_env(seed, run_dir, cams_json):
    env = dict(os.environ)
    for key in list(env):
        if key.lower().endswith("_proxy"):
            env.pop(key, None)
    env.update({
        "PYTHONUNBUFFERED": "1", "HF_HUB_OFFLINE": "1", "WANDB_MODE": "offline",
        "CARLA_ROOT": str(CARLA_ROOT),
        "SCENARIO_RUNNER_ROOT": str(VAD_DIR / "scenario_runner"),
        "LEADERBOARD_ROOT": str(VAD_DIR / "leaderboard"),
        "PYTHONPATH": ":".join([
            str(CARLA_ROOT / "PythonAPI/carla"), str(WORK_ROOT / "code"), str(ZOO),
            str(VAD_DIR), str(VAD_DIR / "leaderboard"), str(VAD_DIR / "scenario_runner")]),
        "V1_SEED": str(seed), "VAD_EXTERNAL_CARLA": "1", "IS_BENCH2DRIVE": "1",
        "VAD_COMPASS_0916": "1", "VAD_TRACE_JSONL": str(run_dir / "vad_trace.jsonl"),
        "OMP_NUM_THREADS": "8",
        "PAPER_CAMS_JSON": str(cams_json),
        "PAPER_BUFFER_LEN": os.environ.get("PAPER_BUFFER_LEN", "30"),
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


def run_batch(repo, row, orig_summary, orig_route, ref_pose, defs, batch_idx, args, raw_root, out_dir):
    batch_tags = [d["tag"] for d in defs]
    run_id = "fig1a_en_v2_b%02d_%s" % (batch_idx, "_".join(batch_tags))
    run_dir = raw_root / run_id
    if run_dir.exists():
        shutil.rmtree(run_dir)
    run_dir.mkdir(parents=True, exist_ok=True)
    (run_dir / "paper_frames").mkdir(exist_ok=True)
    route_xml = run_dir / "route_paper.xml"
    gp_attrs = make_route_xml(orig_route, route_xml, run_dir, args.width, args.height, ref_pose)
    cams_json = run_dir / "cameras.json"
    with open(cams_json, "w") as fh:
        json.dump(defs, fh, indent=2)
    shutil.copy2(route_xml, out_dir / "route_paper.xml")
    env = base_env(row["seed"], run_dir, cams_json)
    cmd = [str(VAD_PY), str(VAD_DIR / "leaderboard/leaderboard/leaderboard_evaluator.py"),
           "--routes", str(route_xml), "--repetitions", "1", "--track", "SENSORS",
           "--checkpoint", str(run_dir / "checkpoint.json"),
           "--debug-checkpoint", str(run_dir / "live.txt"),
           "--agent", str(ZOO / "team_code/vad_b2d_agent.py"),
           "--agent-config", "%s+%s+%s" % (VAD_CFG, VAD_CKPT, run_id),
           "--port", str(args.port), "--traffic-manager-port", str(args.tm_port),
           "--traffic-manager-seed", str(row["seed"]), "--debug", "0"]

    scenario_src = repo / SCENARIO_SRC_REL
    if not scenario_src.exists():
        raise RuntimeError("missing multi-camera scenario %s" % scenario_src)
    frozen_backup = run_dir / ("frozen_scenario_backup_" + sha256(SCENARIO_DEST)[:12] + ".py")
    frozen_sha = sha256(SCENARIO_DEST)
    shutil.copy2(SCENARIO_DEST, frozen_backup)
    log("Batch %d tags=%s run_dir=%s frozen_sha=%s" % (batch_idx, batch_tags, run_dir, frozen_sha))
    proc = None
    eval_log = open(run_dir / "eval.log", "w")
    try:
        shutil.copy2(scenario_src, SCENARIO_DEST)
        pyc = Path(str(SCENARIO_DEST) + "c")
        if pyc.exists():
            pyc.unlink()
        if not carla_up(args.port):
            raise RuntimeError("CARLA not ready")
        proc = subprocess.Popen(cmd, cwd=str(VAD_DIR), env=env, stdout=eval_log,
                                stderr=subprocess.STDOUT, preexec_fn=os.setsid)
        t0 = time.time()
        final_seen = 0
        summary_path = run_dir / "summary.json"
        while True:
            rc = proc.poll()
            if rc is not None:
                log("Batch %d VAD exited rc=%s" % (batch_idx, rc))
                break
            if time.time() - t0 > args.timeout:
                terminate_group(proc)
                raise RuntimeError("batch %d timeout" % batch_idx)
            s = read_json(str(summary_path), {})
            if s.get("status") == "final":
                final_seen += 1
                if final_seen >= 2:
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
        shutil.copy2(frozen_backup, SCENARIO_DEST)
        restored = sha256(SCENARIO_DEST)
        if restored != frozen_sha:
            raise RuntimeError("scenario restore mismatch %s != %s" % (restored, frozen_sha))
        try:
            pyc = Path(str(SCENARIO_DEST) + "c")
            if pyc.exists():
                pyc.unlink()
        except Exception:
            pass
        log("Frozen scenario restored sha=%s" % restored)

    summary = read_json(str(run_dir / "summary.json"), {})
    meta = read_json(str(run_dir / "paper_capture_meta.json"), None)
    if not summary or summary.get("status") != "final":
        raise RuntimeError("no final summary in %s" % run_dir)
    if not meta or meta.get("status") != "ok":
        raise RuntimeError("paper capture incomplete in %s: %s" % (run_dir, meta and meta.get("missing_frames")))
    if meta.get("camera", {}).get("camera_tags") != batch_tags:
        raise RuntimeError("camera tags mismatch in meta: %s" % meta.get("camera", {}).get("camera_tags"))
    hf = meta.get("handover_frame")
    trace = read_jsonl(str(run_dir / "trace.jsonl"))
    byframe = {int(r["frame"]): r for r in trace if r.get("frame") is not None}
    if hf is None or int(hf) not in byframe:
        raise RuntimeError("handover frame missing from trace")
    if byframe[int(hf)].get("phase") != "interaction":
        raise RuntimeError("handover frame phase %s" % byframe[int(hf)].get("phase"))
    # compare reproduction state with reference run
    comp = {}
    for k, ok in (("t_handover_s", "handover_time_s"), ("d_at_handover_m", "handover_distance_m"),
                  ("v_at_handover_mps", "handover_speed_mps"), ("release_actual_s", "release_time_s"),
                  ("p_actual_s", "conflict_point_time_s"), ("yaw_at_handover_deg", "handover_yaw_deg")):
        try:
            a = float(summary.get(k)); b = float(orig_summary.get(k))
            comp[ok] = {"vis": a, "orig": b, "diff": a - b}
        except Exception:
            comp[ok] = {"vis": summary.get(k), "orig": orig_summary.get(k), "diff": None}
    # copy candidate raw images and write candidate metadata
    saved = {(rec["tag"], int(rec["frame"]), rec["name"]): rec for rec in meta.get("saved", [])}
    out_cands = {}
    for d in defs:
        tag = d["tag"]
        rec = saved.get((tag, int(hf), "handover"))
        if rec is None:
            raise RuntimeError("missing raw handover frame for %s" % tag)
        dst = out_dir / "candidates" / ("%s.png" % tag)
        shutil.copy2(rec["path"], dst)
        cam_meta = meta.get("camera", {}).get("cameras", {}).get(tag)
        cand_rec = {
            "tag": tag, "definition": d, "run_id": run_id, "run_dir": str(run_dir),
            "route_xml": str(route_xml), "raw_path": str(dst), "raw_source": rec["path"],
            "frame": int(hf), "handover_time_s": summary.get("t_handover_s"),
            "summary": {k: summary.get(k) for k in (
                "status", "t_handover_s", "d_at_handover_m", "v_at_handover_mps",
                "yaw_at_handover_deg", "release_plan_s", "release_actual_s",
                "p_plan_s", "p_actual_s", "release_frame", "termination_reason",
                "num_records", "collision_pedestrian", "geometry")},
            "camera": cam_meta,
            "comparison_to_reference": comp,
            "scenario_restore": {"frozen_sha_before": frozen_sha, "frozen_sha_after": restored,
                                 "restored_exactly": restored == frozen_sha},
            "trace_frame": byframe[int(hf)],
        }
        with open(out_dir / "candidates" / ("%s.json" % tag), "w") as fh:
            json.dump(cand_rec, fh, indent=2)
        out_cands[tag] = cand_rec
        log("Batch %d captured %s frame=%s t0=%.5f d0=%.4f v0=%.4f raw=%s" % (
            batch_idx, tag, hf, float(summary.get("t_handover_s") or -1),
            float(summary.get("d_at_handover_m") or -1),
            float(summary.get("v_at_handover_mps") or -1), dst))
    return {
        "batch_index": batch_idx, "run_id": run_id, "run_dir": str(run_dir),
        "tags": batch_tags, "handover_frame": int(hf),
        "summary": {k: summary.get(k) for k in (
            "status", "v_target_mps", "delta_t_target_s", "walker_speed_mps",
            "tp_used_s", "t_approach_target_s", "t_handover_s", "v_at_handover_mps",
            "d_at_handover_m", "yaw_at_handover_deg", "handover_ok", "release_plan_s",
            "release_actual_s", "release_lag_s", "p_plan_s", "p_actual_s",
            "p_time_error_s", "release_frame", "termination_reason", "num_records",
            "collision_pedestrian", "min_distance_m", "geometry")},
        "comparison_to_reference": comp,
        "events": meta.get("events"),
        "handover_objects": meta.get("handover_objects"),
        "camera": meta.get("camera"),
        "scenario_restore": {"frozen_sha_before": frozen_sha, "frozen_sha_after": restored,
                             "restored_exactly": restored == frozen_sha},
        "meta": meta,
    }


def make_candidates_preview(out_dir, tags):
    cards = []
    font = None
    for fp in ("/usr/share/fonts/truetype/liberation2/LiberationSans-Regular.ttf",
               "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"):
        if os.path.exists(fp):
            try:
                font = ImageFont.truetype(fp, 20)
                break
            except Exception:
                pass
    if font is None:
        font = ImageFont.load_default()
    for tag in tags:
        p = out_dir / "candidates" / ("%s.png" % tag)
        if not p.exists():
            continue
        rec = read_json(str(out_dir / "candidates" / ("%s.json" % tag)), {})
        im = Image.open(p).convert("RGB").resize((640, 360))
        cv = Image.new("RGB", (640, 445), "white")
        cv.paste(im, (0, 78))
        d = ImageDraw.Draw(cv)
        sub = rec.get("definition", {})
        cam = rec.get("camera", {}) or {}
        small = ImageFont.truetype(
            "/usr/share/fonts/truetype/liberation2/LiberationSans-Regular.ttf", 14) if os.path.exists(
            "/usr/share/fonts/truetype/liberation2/LiberationSans-Regular.ttf") else font
        d.text((8, 3), "%s  (nominal h=%.0f m, pitch=%.0f°, FOV=%.0f°)" % (
            tag, sub.get("height_m", 0), sub.get("pitch_deg", -90), sub.get("fov_h_deg", 0)),
            fill="black", font=small)
        extra = "actual pitch=%.1f°, yaw=%.1f°, roll=%.0f°, h=%.1f m, shift_right=%+.1f m, %s" % (
            cam.get("pitch_deg", -90), cam.get("yaw_deg", 0), cam.get("roll_deg", 0),
            cam.get("camera_height_m", 0), cam.get("shift_right_m", 0),
            "opposite side" if cam.get("aim_mode") == "aim_road" and abs(cam.get("yaw_deg", 0)) > 90 else "road-right side")
        d.text((8, 25), extra, fill="black", font=small)
        d.text((8, 45), "raw frame %s  t0=%s s  d0=%.4f m" % (
            rec.get("frame"), rec.get("handover_time_s"),
            float(rec.get("summary", {}).get("d_at_handover_m") or 0)), fill="black", font=small)
        cards.append(cv)
    ncol = 4
    nrow = int(math.ceil(len(cards) / float(ncol))) if cards else 1
    sheet = Image.new("RGB", (ncol * 640, nrow * 445), "white")
    for i, cv in enumerate(cards):
        sheet.paste(cv, ((i % ncol) * 640, (i // ncol) * 445))
    sheet.save(out_dir / "candidates_preview.png")
    log("wrote candidates_preview.png (%d candidates)" % len(cards))


def finalize_scene(repo, row, orig_summary, ref_pose, orig_route, tags, best_tag, selection_reason, out_dir):
    cand_path = out_dir / "candidates" / ("%s.json" % best_tag)
    cand = read_json(str(cand_path), None)
    if cand is None:
        raise RuntimeError("candidate metadata missing for best tag %s" % best_tag)
    raw_src = out_dir / "candidates" / ("%s.png" % best_tag)
    if not raw_src.exists():
        raise RuntimeError("candidate image missing for %s" % best_tag)
    shutil.copy2(raw_src, out_dir / "raw_handover.png")
    shutil.copy2(cand["route_xml"], out_dir / "route_paper.xml")
    cam = cand["camera"]
    meta = {
        "figure": "Fig. 1(a) CARLA scene — English vector annotation v2",
        "generated_at": datetime.datetime.now().isoformat(timespec="seconds"),
        "task": "B3_VAD_01", "model": "vad",
        "visualization_only_note": (
            "Screenshot from an independent visualization reproduction using the same configuration, "
            "route geometry, weather, blueprints, seed (160221), VAD weights and handover rule as the "
            "selected V7 run v7_B3_VAD_01_r01_s160221. It is not claimed to be the same raw frame as "
            "the original statistical run."),
        "reference_run": {
            "run_id": row["run_id"], "seed": int(row["seed"]),
            "route_xml": str(orig_route),
            "out_dir": str(row["out_dir"]),
            "selection_rule": "paper Table III run 2 = second run in ascending seed order",
            "original_summary_selected": {k: orig_summary.get(k) for k in (
                "status", "v_target_mps", "delta_t_target_s", "walker_speed_mps",
                "tp_used_s", "t_approach_target_s", "t_handover_s",
                "v_at_handover_mps", "d_at_handover_m", "yaw_at_handover_deg",
                "handover_ok", "release_plan_s", "release_actual_s", "release_lag_s",
                "p_plan_s", "p_actual_s", "p_time_error_s", "release_frame",
                "termination_reason", "num_records", "geometry")},
            "original_handover_pose_from_trace": ref_pose,
        },
        "selected_candidate": best_tag,
        "selection_reason": selection_reason,
        "visualization_run": {
            "run_id": cand["run_id"], "run_dir": cand["run_dir"],
            "route_xml": cand["route_xml"], "summary": cand["summary"],
            "handover_frame": cand["frame"],
            "handover_time_s": cand["handover_time_s"],
            "comparison_to_reference": cand["comparison_to_reference"],
            "trace_frame_at_handover": cand["trace_frame"],
            "scenario_restore": cand["scenario_restore"],
        },
        "camera": {
            "tag": best_tag,
            "nominal": cam.get("nominal"),
            "location": cam["location"],
            "rotation": cam["rotation"],
            "pitch_deg": cam["pitch_deg"],
            "yaw_deg": cam["yaw_deg"],
            "roll_deg": cam.get("roll_deg", cam["rotation"][2] if len(cam.get("rotation", [])) >= 3 else 0.0),
            "fov_horizontal_deg": cam["fov_horizontal_deg"],
            "camera_height_m": cam["camera_height_m"],
            "shift_right_m": cam.get("shift_right_m", 0.0),
            "shift_forward_m": cam.get("shift_forward_m", 0.0),
            "aim_mode": cam.get("aim_mode"),
            "intrinsics": cam["intrinsics"],
            "road_forward": None, "road_right": None,
            "crossing_location": None, "crossing_yaw_deg": None,
            "conflict_point_P": None,
            "camera_center_xy": None,
            "reference_handover_ego_xy": None,
            "optical_axis_ground_point": cam.get("optical_axis_ground_point"),
            "target_center": cam.get("target_center"),
            "camera_yaw_rule": "road-aligned yaw (crossing waypoint yaw - 90 deg); aim_center recomputes yaw/pitch toward target center",
        },
        "scene": {
            "town": cand["summary"].get("geometry", {}).get("town"),
            "crossing_yaw_deg": None,
            "crossing_location": None,
            "road_forward": None,
            "road_right": None,
            "p_off_m": None,
            "conflict_point_P": None,
            "handover_objects": None,
            "geometry_from_summary": cand["summary"].get("geometry"),
        },
        "all_candidates": {},
        "scenario_restore": cand["scenario_restore"],
    }
    # pull camera geometry fields from candidate camera config; need full cfg from batch run meta
    run_meta = read_json(os.path.join(cand["run_dir"], "paper_capture_meta.json"), {})
    cam_cfg = (run_meta.get("camera") or {})
    ho = run_meta.get("handover_objects") or {}
    sc = meta["scene"]
    sc["crossing_yaw_deg"] = cam_cfg.get("crossing_yaw_deg")
    sc["crossing_location"] = cam_cfg.get("crossing_location")
    sc["road_forward"] = cam_cfg.get("road_forward")
    sc["road_right"] = cam_cfg.get("road_right")
    sc["p_off_m"] = cam_cfg.get("p_off_m")
    sc["conflict_point_P"] = cam_cfg.get("conflict_point")
    sc["handover_objects"] = ho
    meta["camera"].update({
        "road_forward": cam_cfg.get("road_forward"),
        "road_right": cam_cfg.get("road_right"),
        "crossing_location": cam_cfg.get("crossing_location"),
        "crossing_yaw_deg": cam_cfg.get("crossing_yaw_deg"),
        "conflict_point_P": cam_cfg.get("conflict_point"),
        "camera_center_xy": cam_cfg.get("camera_center_xy"),
        "reference_handover_ego_xy": cam_cfg.get("reference_handover_ego_xy"),
        "target_center": cam_cfg.get("camera_center_xy"),
        "center_basis": cam_cfg.get("center_basis"),
    })
    for t in tags:
        r = read_json(str(out_dir / "candidates" / ("%s.json" % t)), None)
        if r:
            meta["all_candidates"][t] = {
                "definition": r["definition"], "run_id": r["run_id"],
                "frame": r["frame"], "handover_time_s": r["handover_time_s"],
                "summary_keys": {k: r["summary"].get(k) for k in (
                    "t_handover_s", "d_at_handover_m", "v_at_handover_mps", "termination_reason")},
                "comparison_to_reference": r["comparison_to_reference"],
                "camera": r["camera"], "raw_source": r["raw_source"],
            }
    with open(out_dir / "scene_metadata.json", "w") as fh:
        json.dump(meta, fh, indent=2, default=str)
    log("wrote scene_metadata.json selected=%s" % best_tag)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--task", default="B3_VAD_01")
    ap.add_argument("--model", default="vad")
    ap.add_argument("--run-index", type=int, default=1)
    ap.add_argument("--width", type=int, default=3840)
    ap.add_argument("--height", type=int, default=2160)
    ap.add_argument("--tags", default="", help="comma separated subset of candidate tags (default all)")
    ap.add_argument("--batch-size", type=int, default=4)
    ap.add_argument("--output", default="paper_figures/fig1a_en_v2")
    ap.add_argument("--port", type=int, default=2500)
    ap.add_argument("--tm-port", type=int, default=9900)
    ap.add_argument("--timeout", type=float, default=1200.0)
    ap.add_argument("--reuse-existing", action="store_true")
    ap.add_argument("--best-tag", default="")
    ap.add_argument("--selection-reason", default="")
    a = ap.parse_args()
    repo = ROOT_DEFAULT
    os.chdir(str(repo))
    out_dir = (repo / a.output).resolve() if not Path(a.output).is_absolute() else Path(a.output)
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "candidates").mkdir(parents=True, exist_ok=True)
    defs = camera_defs(a.tags if a.tags else None)
    tags = [d["tag"] for d in defs]
    row, all_rows = select_reference_run(repo, a.task, a.model, a.run_index)
    orig_out_dir = Path(row["out_dir"])
    orig_summary = read_json(str(orig_out_dir / "summary.json"), {})
    orig_route = Path(row["route_xml"])
    if not orig_route.exists():
        raise RuntimeError("original route missing: %s" % orig_route)
    ref_pose = original_handover_pose(str(orig_out_dir), orig_summary)
    if ref_pose is None:
        raise RuntimeError("reference handover pose unavailable")
    frozen_before = sha256(SCENARIO_DEST)
    frozen_backup = WORK_ROOT / "paper_figures_runs" / "fig1a_en_v2_frozen_backup.py"
    frozen_backup.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(SCENARIO_DEST, frozen_backup)
    raw_root = WORK_ROOT / "paper_figures_runs" / "fig1a_en_v2"
    raw_root.mkdir(parents=True, exist_ok=True)
    runs = []
    try:
        for bi in range(0, len(defs), a.batch_size):
            batch_defs = defs[bi:bi + a.batch_size]
            bt = [d["tag"] for d in batch_defs]
            if a.reuse_existing and all((out_dir / "candidates" / ("%s.png" % t)).exists()
                                        and (out_dir / "candidates" / ("%s.json" % t)).exists()
                                        for t in bt):
                log("reuse existing candidates: %s" % bt)
                # reconstruct minimal runs entry not needed
                continue
            r = run_batch(repo, row, orig_summary, orig_route, ref_pose, batch_defs,
                          bi // a.batch_size, a, raw_root, out_dir)
            runs.append(r)
    finally:
        shutil.copy2(frozen_backup, SCENARIO_DEST)
        restored = sha256(SCENARIO_DEST)
        if restored != frozen_before:
            raise RuntimeError("final restore mismatch: %s != %s" % (restored, frozen_before))
        log("final frozen scenario restore verified sha=%s" % restored)
    make_candidates_preview(out_dir, [d["tag"] for d in camera_defs(None)])
    if a.best_tag:
        finalize_scene(repo, row, orig_summary, ref_pose, orig_route,
                       [d["tag"] for d in camera_defs(None)], a.best_tag,
                       a.selection_reason, out_dir)
    log("DONE capture_scene.py")


if __name__ == "__main__":
    main()
