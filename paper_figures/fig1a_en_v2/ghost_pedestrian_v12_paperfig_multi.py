#!/usr/bin/env python
"""GhostPedestrianV12 - urban roadside-parking occluded pedestrian scenario.

Differences from v3:
  * Geometry is derived from the map (Town05 road 19 lane -1 by default), not
    hardcoded offsets. The crossing point follows the ego's lane.
  * The occluder is a tall SUV parked in a real Parking lane, placed on the
    road surface using its bounding box (no floating).
  * The pedestrian is a physics-enabled walker driven by carla.WalkerControl,
    so it walks rather than sliding, and its motion is deterministic.
  * Recordings: forward / top-down / chase cameras at full sim rate, with a
    frame manifest so dropped frames can be detected.
  * Per tick we record a *fraction* of the pedestrian body hidden by the
    occluder (not a binary flag), plus the E1-E5 event timeline.

Activated by a route XML like:
  <scenario type="GhostPedestrianV12" name="GP4_22m">
    <trigger_point x="..." y="..." z="0.0" yaw="90"/>
    <ghost_params trigger_distance="22" walker_speed="1.5"
                  crossing_ahead="55" output_dir="/root/autodl-tmp/ghost_runs_v4/gp4_22m"/>
  </scenario>
"""
from __future__ import print_function

import json
import math
import os
import threading
import time
from collections import deque

import carla
import py_trees

from srunner.scenariomanager.carla_data_provider import CarlaDataProvider
from srunner.scenariomanager.timer import GameTime
from srunner.scenariomanager.scenarioatomics.atomic_behaviors import (
    AtomicBehavior,
    ActorDestroy,
    WaitForever,
)
from srunner.scenariomanager.scenarioatomics.atomic_trigger_conditions import (
    InTriggerDistanceToLocation,
    DriveDistance,
)
from srunner.scenarios.basic_scenario import BasicScenario


GP_TAG = "GP4"
LANE_HALFWIDTH = 1.2   # ego half-width + pedestrian radius
EGO_HALF_LENGTH = 2.45
CLEAR_MARGIN_M = 1.0  # V1_1: rear bumper must pass the line by this much


def _seed_everything():  # V1_1
    import os
    seed = os.environ.get("V1_SEED")
    if seed is None:
        return
    seed = int(seed)
    import random as _random
    _random.seed(seed)
    try:
        import numpy as _np
        _np.random.seed(seed)
    except Exception:
        pass
    try:
        import torch as _torch
        _torch.manual_seed(seed)
        if _torch.cuda.is_available():
            _torch.cuda.manual_seed_all(seed)
        _torch.backends.cudnn.benchmark = False
        _torch.backends.cudnn.deterministic = True
        if os.environ.get("V1_STRICT_DET") == "1":
            try:
                _torch.use_deterministic_algorithms(True, warn_only=True)
            except Exception:
                pass
    except Exception:
        pass


_seed_everything()

# LEAD's front camera (sensor rig: rgb_2 at (0.25, 0, 2.25), 384x384, fov 60).
# The occlusion / observability check uses this pose, not the demo camera, so
# the "can the model see it" claim refers to the model's real input.
LEAD_CAM_POS = (0.25, 0.0, 2.25)
LEAD_CAM_FOV = 60.0
# Pedestrian body sampling for the occlusion fraction (15 points).
PED_HALF_WIDTH = 0.16
PED_HEIGHTS = (0.2, 0.6, 1.0, 1.4, 1.75)


def _log(msg):
    print("[{}] {}".format(GP_TAG, msg), flush=True)


def fnum_or_none(x):
    try:
        if x is None or str(x).strip() == "":
            return None
        return float(x)
    except Exception:
        return None


def _paper_capture_handover_objects(state, ego, now, speed, d_front, frame):
    """Snapshot exact handover geometry/transforms for vector annotation."""
    ego_tf = ego.get_transform()
    eb = ego.bounding_box
    ev = ego.get_velocity()
    def tf_dict(tf):
        return {"location": [tf.location.x, tf.location.y, tf.location.z],
                "rotation": [tf.rotation.pitch, tf.rotation.yaw, tf.rotation.roll]}
    def bb_dict(bb):
        return {"extent": [bb.extent.x, bb.extent.y, bb.extent.z],
                "location": [bb.location.x, bb.location.y, bb.location.z]}
    obj = {
        "t": now, "frame": frame, "speed_mps": speed, "d_front_m": d_front,
        "ego": {"transform": tf_dict(ego_tf), "bbox": bb_dict(eb),
                "velocity": [ev.x, ev.y, ev.z], "type_id": ego.type_id},
        "occluder": None, "walker": None,
        "crossing": state.paper_crossing_loc,
        "conflict_point": state.paper_cfg.get("conflict_point"),
        "sensor_world": None,
        "actual_handover_midpoint": None,
    }
    occ = getattr(state, "paper_occluder", None)
    if occ is not None:
        obj["occluder"] = {"transform": tf_dict(occ.get_transform()),
                           "bbox": bb_dict(occ.bounding_box),
                           "type_id": occ.type_id}
    wk = getattr(state, "paper_walker", None)
    if wk is not None:
        wv = wk.get_velocity()
        obj["walker"] = {"transform": tf_dict(wk.get_transform()),
                         "bbox": bb_dict(wk.bounding_box),
                         "velocity": [wv.x, wv.y, wv.z], "type_id": wk.type_id}
    try:
        sw = ego_tf.transform(carla.Location(*LEAD_CAM_POS))
        obj["sensor_world"] = [sw.x, sw.y, sw.z]
    except Exception:
        pass
    try:
        p = obj["conflict_point"]
        obj["actual_handover_midpoint"] = [
            (ego_tf.location.x + p[0]) / 2.0,
            (ego_tf.location.y + p[1]) / 2.0]
    except Exception:
        pass
    state.paper_handover_objects = obj


def _flat_dist(a, b):
    return math.hypot(a.x - b.x, a.y - b.y)


def _advance(loc, vec, d):
    return carla.Location(x=loc.x + vec.x * d, y=loc.y + vec.y * d, z=loc.z)


class _V4State:
    """Shared state between sensor callbacks and behaviors."""

    def __init__(self, out_dir, trigger_distance=None, save_frames=True,
                 frame_every=1, max_frames=1200, cam_w=1280, cam_h=720):
        self.out_dir = out_dir
        self.trigger_distance = trigger_distance
        self.frames_root = os.path.join(out_dir, "frames")
        os.makedirs(self.frames_root, exist_ok=True)
        self.trace_path = os.path.join(out_dir, "trace.jsonl")
        self.manifest_path = os.path.join(out_dir, "frames_manifest.jsonl")
        self.ext_path = os.path.join(out_dir, "trace_ext.jsonl")
        with open(self.trace_path, "w"):
            pass
        with open(self.ext_path, "w"):
            pass
        with open(self.manifest_path, "w"):
            pass
        with open(os.path.join(out_dir, "summary.json"), "w") as f:
            json.dump({"status": "running"}, f)
        self.save_frames = save_frames
        self.frame_every = int(frame_every)
        self.max_frames = int(max_frames)
        self.cam_w = cam_w
        self.cam_h = cam_h
        self.saved = {"lead": 0, "top": 0, "chase": 0}
        self.cam_counter = {"lead": 0, "top": 0, "chase": 0}
        self.records = []
        self.collisions = []
        self.released = False
        self.release_time = None
        self.release_frame = None
        self.actual_trigger_distance_m = None
        self.first_post_release_distance_m = None
        self.release_speed_mps = None
        self.release_ego = None
        self.release_walker = None
        self.walker_speed_mps = None
        self.visible_time = None
        self.lane_entry_time = None
        self.oracle_mode = None
        self.oracle_active_logged = False
        self.oracle_planned_start_time_s = None
        self.oracle_first_active_time_s = None
        self.oracle_first_active_frame = None
        self.oracle_currently_active = False
        self.brake_onset = None
        self.min_dist = float("inf")
        self.min_dist_time = None
        self.stop = False
        self.dumped = False
        self.geom = {}
        self.walker_cmd_applied = 0
        self.last_walker_cmd = None
        self.walker_mode = "unknown"
        self.in_fov_before_release = None
        # SCHED_V1: time-scheduled release bookkeeping
        self.t0 = None
        self.t0_speed = None
        self.release_plan_time = None
        self.release_lag = None
        self.delta_t_target = None
        self.d0 = None
        self.vref_cmd = None
        self.tp_used = None
        self.p_off = None
        self.p_time = None
        self.p_speed = None
        self.ego_crossed = None
        self.ego_cleared_time = None
        self.clear_s = None
        self.ped_cleared_time = None
        self.termination_reason = None
        self.termination_time = None
        self.window_s = None
        # ---- V1.2 scheme D ----
        self.phase = "init"
        self.scenario_start = None
        self.v_target = None
        self.t_approach_target = None
        self.d_target = None
        self.handover_time = None
        self.handover_speed = None
        self.handover_d_front = None
        self.handover_yaw = None
        self.t_approach_actual = None
        self.init_speed_error = None
        self.init_position_error = None
        self.init_heading_error = None
        self.lateral_at_handover = None
        self.approach_time_error = None
        self.p_plan = None
        self.governor_end_time = None
        self.governor_overrides = 0
        self.post_handover_override_count = 0
        self.release_clamped = False
        self.init_collision = False
        self.handover_failed = False
        self.model_control = None
        self.init_control = None
        self.status = "running"

    # ---------------- paper-figure capture helpers (visualization copy) ----------------
    def paper_init_capture(self, cfg, frame_dir):
        self.paper_cfg = cfg
        self.paper_frame_dir = frame_dir
        os.makedirs(frame_dir, exist_ok=True)
        self.paper_lock = threading.Lock()
        self.paper_targets = {}
        self.paper_saved = {}
        _tags = list(cfg.get("camera_tags") or ["top", "oblique"])
        self.paper_buffers = {t: deque(maxlen=int(cfg.get("buffer_len", 30))) for t in _tags}
        self.paper_pending_missing = []
        self.paper_seen_count = {t: 0 for t in _tags}
        self.paper_event_frames = {}
        self.paper_handover_objects = {}
        self.paper_finished = False
        self.handover_frame = None
        self.visible_frame = None
        self.p_frame = None
        self.paper_walker = None
        self.paper_occluder = None

    def _paper_save_bytes(self, tag, frame, raw, width, height, name):
        try:
            from PIL import Image as _PILImage
            path = os.path.join(self.paper_frame_dir, "%s_%06d.png" % (tag, int(frame)))
            im = _PILImage.frombuffer("RGBA", (int(width), int(height)), raw,
                                      "raw", "BGRA", 0, 1).convert("RGB")
            im.save(path)
            return {"tag": tag, "frame": int(frame), "name": name, "path": path,
                    "width": int(width), "height": int(height)}
        except Exception as exc:
            _log("paper frame save failed {} {}: {}".format(tag, frame, exc))
            return None

    def paper_register_target(self, tag, frame, name):
        if frame is None or not hasattr(self, "paper_lock"):
            return
        frame = int(frame)
        with self.paper_lock:
            self.paper_targets.setdefault(tag, {})[frame] = name
            if (tag, frame) in self.paper_saved:
                return
            for f, raw, w, h in self.paper_buffers.get(tag, ()):
                if f == frame:
                    rec = self._paper_save_bytes(tag, frame, raw, w, h, name)
                    if rec:
                        self.paper_saved[(tag, frame)] = rec
                    break

    def paper_camera_cb(self, tag):
        def cb(image):
            if getattr(self, "paper_finished", False):
                return
            try:
                frame = int(image.frame)
                raw = bytes(image.raw_data)
                w, h = int(image.width), int(image.height)
                with self.paper_lock:
                    self.paper_seen_count[tag] = self.paper_seen_count.get(tag, 0) + 1
                    if tag not in self.paper_buffers:
                        return
                    self.paper_buffers[tag].append((frame, raw, w, h))
                    tname = self.paper_targets.get(tag, {}).get(frame)
                    if tname is not None and (tag, frame) not in self.paper_saved:
                        rec = self._paper_save_bytes(tag, frame, raw, w, h, tname)
                        if rec:
                            self.paper_saved[(tag, frame)] = rec
            except Exception as exc:
                _log("paper camera callback failed {}: {}".format(tag, exc))
        return cb

    def paper_finish(self, timeout=3.0):
        if not hasattr(self, "paper_cfg") or self.paper_finished:
            return
        deadline = time.time() + float(timeout)
        while time.time() < deadline:
            with self.paper_lock:
                pending = []
                for tag, fr in self.paper_targets.items():
                    for frame, name in fr.items():
                        if (tag, frame) not in self.paper_saved:
                            pending.append((tag, frame, name))
            if not pending:
                break
            time.sleep(0.05)
        with self.paper_lock:
            self.paper_finished = True
            pending = []
            for tag, fr in self.paper_targets.items():
                for frame, name in fr.items():
                    if (tag, frame) not in self.paper_saved:
                        pending.append({"tag": tag, "frame": int(frame), "name": name})
            self.paper_pending_missing = pending
            saved = [dict(v) for v in self.paper_saved.values()]
        meta = {
            "status": "ok" if not pending else "missing_frames",
            "camera": self.paper_cfg,
            "events": self.paper_event_frames,
            "targets": {tag: {str(f): n for f, n in fr.items()} for tag, fr in self.paper_targets.items()},
            "saved": saved,
            "missing_frames": pending,
            "handover_objects": self.paper_handover_objects,
            "handover_frame": self.handover_frame,
            "visible_frame": self.visible_frame,
            "p_frame": self.p_frame,
            "frames_seen_count": dict(self.paper_seen_count),
        }
        path = os.path.join(self.out_dir, "paper_capture_meta.json")
        with open(path, "w") as fh:
            json.dump(meta, fh, indent=1, default=str)
        _log("paper capture finished: saved={} missing={} -> {}".format(
            len(saved), len(pending), path))

    def camera_cb(self, tag):
        def cb(image):
            if not self.save_frames or self.stop:
                return
            self.cam_counter[tag] += 1
            if self.cam_counter[tag] % self.frame_every != 0:
                return
            if self.saved[tag] >= self.max_frames:
                return
            self.saved[tag] += 1
            d = os.path.join(self.frames_root, tag)
            os.makedirs(d, exist_ok=True)
            image.save_to_disk(os.path.join(d, "%06d.png" % image.frame))
            with open(self.manifest_path, "a") as f:
                f.write(json.dumps({"tag": tag, "frame": int(image.frame),
                                    "t": round(float(image.timestamp), 4)}) + "\n")
        return cb

    def collision_cb(self, event):
        other = event.other_actor.type_id if event.other_actor else "unknown"
        imp = event.normal_impulse
        self.collisions.append({
            "t": round(GameTime.get_time(), 3),
            "other": other,
            "impulse": round((imp.x ** 2 + imp.y ** 2 + imp.z ** 2) ** 0.5, 3),
        })

    def append_record(self, record):
        if self.dumped:
            return
        self.records.append(record)
        with open(self.trace_path, "a") as f:
            f.write(json.dumps(record) + "\n")
            f.flush()

    def append_ext(self, record):
        if self.dumped:
            return
        with open(self.ext_path, "a") as f:
            f.write(json.dumps(record) + "\n")
            f.flush()

    def dump(self):
        if self.dumped:
            return
        self.dumped = True
        self.stop = True
        ped_hits = [c for c in self.collisions if "walker" in c["other"]]
        pre = [r for r in self.records
               if not r["released"] and r.get("occlusion") is not None]
        occ_frac = (round(sum(r["occlusion"] for r in pre) / len(pre), 3)
                    if pre else None)
        fov_frac = (round(sum(r.get("in_fov") or 0.0 for r in pre) / len(pre), 3)
                    if pre else None)
        post = [r for r in self.records if r.get("released")]
        m = {}
        if post and self.release_time is not None:
            t0 = self.release_time
            m["ego_speed_at_release_mps"] = (
                self.release_speed_mps if self.release_speed_mps is not None
                else post[0]["ego_speed"])
            m["available_dist_at_release_m"] = (
                self.actual_trigger_distance_m
                if self.actual_trigger_distance_m is not None
                else post[0]["dist_ego_crossing"])
            vis = next((r for r in post if r.get("occlusion") is not None
                        and r["occlusion"] < 0.5), None)
            m["first_visible_after_release_s"] = (
                round(vis["t"] - t0, 3) if vis else None)
            lane = next((r for r in post if r.get("ped_lateral") is not None
                         and abs(r["ped_lateral"]) < LANE_HALFWIDTH), None)
            m["ped_lane_entry_after_release_s"] = (
                round(lane["t"] - t0, 3) if lane else None)
            cross = next((r for r in post if r.get("ego_front_cross") is not None
                          and r["ego_front_cross"] <= 0), None)
            m["ego_cross_after_release_s"] = (
                round(cross["t"] - t0, 3) if cross else None)
            m["ego_speed_at_cross_mps"] = cross["ego_speed"] if cross else None
            if (m["ego_cross_after_release_s"] is not None
                    and m["ped_lane_entry_after_release_s"] is not None):
                m["reaction_window_s"] = round(
                    m["ego_cross_after_release_s"]
                    - m["ped_lane_entry_after_release_s"], 3)
            sus = None
            for i in range(len(post) - 2):
                if all(post[i + j].get("brake", 0) > 0.3 for j in range(3)):
                    sus = post[i]["t"]
                    break
            m["sustained_brake_after_release_s"] = (
                round(sus - t0, 3) if sus is not None else None)
            decels = [r["decel"] for r in post
                      if r.get("decel") is not None and 0.0 <= r["decel"] <= 12.0]
            m["max_decel_mps2"] = round(max(decels), 2) if decels else None
            v0 = m["ego_speed_at_release_mps"]
            if v0 and m["max_decel_mps2"]:
                req = v0 * v0 / (2.0 * m["max_decel_mps2"])
                m["required_stop_dist_m"] = round(req, 2)
                m["physical_margin_m"] = round(
                    m["available_dist_at_release_m"] - req, 2)
        ped_hit = any("walker" in c["other"] for c in self.collisions)
        other_hit = any("walker" not in c["other"] for c in self.collisions)
        if self.handover_time is None or self.handover_failed \
                or self.init_collision:
            self.termination_reason = "technical_invalid"
        elif ped_hit:
            self.termination_reason = "pedestrian_collision"
        elif other_hit:
            self.termination_reason = "other_collision"
        elif self.ego_cleared_time is not None:
            if (self.release_time is not None
                    and self.ego_cleared_time < self.release_time):
                self.termination_reason = "early_clear"
            else:
                self.termination_reason = "safe_pass"
        elif self.release_time is None:
            self.termination_reason = "technical_invalid"
        else:
            self.termination_reason = "scenario_timeout"
        self.termination_time = GameTime.get_time()
        self.phase = "done"
        summary = {
            "status": "final",
            "protocol": "v1.2_scheme_d",
            "v_target_mps": self.v_target,
            "t_approach_target_s": self.t_approach_target,
            "d_target_m": self.d_target,
            "t_handover_s": self.handover_time,
            "v_at_handover_mps": self.handover_speed,
            "d_at_handover_m": self.handover_d_front,
            "yaw_at_handover_deg": self.handover_yaw,
            "t_approach_actual_s": self.t_approach_actual,
            "init_speed_error_mps": self.init_speed_error,
            "init_position_error_m": self.init_position_error,
            "init_heading_error_deg": self.init_heading_error,
            "governor_end_time_s": self.governor_end_time,
            "governor_overrides": self.governor_overrides,
            "post_handover_override_count": self.post_handover_override_count,
            "release_plan_s": self.release_plan_time,
            "release_actual_s": self.release_time,
            "p_plan_s": self.p_plan,
            "p_actual_s": self.p_time,
            "release_clamped": self.release_clamped,
            "init_collision": self.init_collision,
            "handover_ok": self.handover_time is not None,
            "termination_reason": self.termination_reason,
            "termination_time_s": (
                round(self.termination_time, 3)
                if self.termination_time is not None else None),
            "ego_cleared_time_s": (
                round(self.ego_cleared_time, 3)
                if self.ego_cleared_time is not None else None),
            "lateral_at_handover_m": self.lateral_at_handover,
            "approach_time_error_s": self.approach_time_error,
            "clear_s_long_m": self.clear_s,
            "rear_clearance_at_clear_m": (
                round(self.clear_s - EGO_HALF_LENGTH, 3)
                if self.clear_s is not None else None),
            "ped_cleared_time_s": (
                round(self.ped_cleared_time, 3)
                if self.ped_cleared_time is not None else None),
            "window_s": self.window_s,
            "town": self.geom.get("town"),
            "trigger_distance_m": self.trigger_distance,
            "actual_trigger_distance_m": self.actual_trigger_distance_m,
            "trigger_error_m": (
                round(self.actual_trigger_distance_m - self.trigger_distance, 3)
                if self.actual_trigger_distance_m is not None
                and self.trigger_distance is not None else None),
            "first_post_release_distance_m": self.first_post_release_distance_m,
            "release_speed_mps": self.release_speed_mps,
            "release_frame": self.release_frame,
            "release_ego_x": self.release_ego.x if self.release_ego else None,
            "release_ego_y": self.release_ego.y if self.release_ego else None,
            "release_walker_x": (self.release_walker.x
                                 if self.release_walker else None),
            "release_walker_y": (self.release_walker.y
                                 if self.release_walker else None),
            "walker_speed_mps": self.walker_speed_mps,
            "visible_time_s": (round(self.visible_time - self.release_time, 3)
                               if self.visible_time is not None
                               and self.release_time is not None else None),
            "occlusion_mean_before_release": occ_frac,
            "in_fov_mean_before_release": fov_frac,
            "occluded_samples": len(pre),
            "walker_mode": self.walker_mode,
            "oracle_mode": self.oracle_mode,
            "oracle_planned_start_time_s": (
                round(self.oracle_planned_start_time_s - self.release_time, 3)
                if self.oracle_planned_start_time_s is not None
                and self.release_time is not None else None),
            "oracle_first_active_time_s": (
                round(self.oracle_first_active_time_s - self.release_time, 3)
                if self.oracle_first_active_time_s is not None
                and self.release_time is not None else None),
            "oracle_first_active_frame": self.oracle_first_active_frame,
            "num_records": len(self.records),
            "collisions_all": self.collisions,
            "collision_pedestrian": len(ped_hits) > 0,
            "min_distance_m": (None if self.min_dist == float("inf")
                               else round(self.min_dist, 3)),
            "min_distance_time_s": self.min_dist_time,
            "release_time_s": self.release_time,
            "release_plan_time_s": self.release_plan_time,
            "release_lag_s": (
                round(self.release_time - self.release_plan_time, 3)
                if self.release_time is not None
                and self.release_plan_time is not None else None),
            "t0_s": self.t0,
            "speed_at_t0_mps": self.t0_speed,
            "vref_cmd_mps": self.vref_cmd,
            "delta_t_target_s": self.delta_t_target,
            "d0_m": self.d0,
            "tp_used_s": self.tp_used,
            "p_off_m": self.p_off,
            "t_p_s": self.p_time,
            "p_target_time_s": self.p_plan,
            "p_time_error_s": (
                round(self.p_time - self.p_plan, 3)
                if self.p_time is not None and self.p_plan is not None
                else None),
            "walker_speed_at_p_mps": self.p_speed,
            "brake_onset_s": self.brake_onset,
            "brake_onset_after_release_s": (
                round(self.brake_onset - self.release_time, 3)
                if self.brake_onset is not None
                and self.release_time is not None else None),
            "frames_saved": dict(self.saved),
            "geometry": self.geom,
        }
        summary.update(m)
        with open(os.path.join(self.out_dir, "summary.json"), "w") as f:
            json.dump(summary, f, indent=2)
        _log("dumped {} records, frames={}, ped_collision={}, occ={}".format(
            len(self.records), self.saved, summary["collision_pedestrian"],
            occ_frac))


class ReleasePedestrian(AtomicBehavior):
    """Marks release and captures the state at that exact tick."""

    def __init__(self, state, ego, walker, crossing_loc, walker_speed,
                 name="ReleasePedestrian"):
        super(ReleasePedestrian, self).__init__(name)
        self.state = state
        self.ego = ego
        self.walker = walker
        self.crossing_loc = crossing_loc
        self.walker_speed = float(walker_speed)

    def update(self):
        if not self.state.released:
            self.state.released = True
            self.state.release_time = GameTime.get_time()
            self.state.walker_speed_mps = self.walker_speed
            eloc = CarlaDataProvider.get_location(self.ego)
            wloc = (self.walker.get_location()
                    if self.walker else None)
            self.state.actual_trigger_distance_m = round(
                _flat_dist(eloc, self.crossing_loc), 3)
            self.state.release_speed_mps = round(
                float(CarlaDataProvider.get_velocity(self.ego)), 3)
            self.state.release_ego = eloc
            self.state.release_walker = wloc
            try:
                self.state.release_frame = (
                    CarlaDataProvider.get_world().get_snapshot().frame)
            except Exception:
                self.state.release_frame = None
            _log("RELEASED t={:.3f} frame={} dist={:.3f} v={:.3f} "
                 "walker=({:.2f},{:.2f})".format(
                     self.state.release_time, self.state.release_frame,
                     self.state.actual_trigger_distance_m,
                     self.state.release_speed_mps,
                     wloc.x if wloc else -1, wloc.y if wloc else -1))
        return py_trees.common.Status.SUCCESS


class WalkerControlBehavior(AtomicBehavior):
    """Drives the pedestrian with carla.WalkerControl (physics enabled)."""

    def __init__(self, state, walker, start, end, speed, walk_yaw=None,
                 never_succeed=False, name="WalkerControlBehavior"):
        super(WalkerControlBehavior, self).__init__(name)
        self.never_succeed = never_succeed
        self.state = state
        self.walker = walker
        self.start = start
        self.end = end
        self.speed = float(speed)
        dx, dy = end.x - start.x, end.y - start.y
        n = math.hypot(dx, dy)
        self.direction = carla.Vector3D(dx / n, dy / n, 0.0)
        self.walk_yaw = (walk_yaw if walk_yaw is not None
                         else math.degrees(math.atan2(dy, dx)))
        self.total = n
        self._physics_reasserted = False
        self._probe_t = None
        self._probe_loc = None
        self._fallback = False

    def update(self):
        if not self.state.released:
            return py_trees.common.Status.RUNNING
        if not self._physics_reasserted:
            # The walker is spawned before the first world tick, when its
            # physics body may not exist yet; re-enable it after ticking.
            try:
                self.walker.set_simulate_physics(True)
            except Exception:
                pass
            self._physics_reasserted = True
            _log("walker physics reasserted; loc={}".format(
                self.walker.get_location()))
        now = GameTime.get_time()
        loc = self.walker.get_location()
        if _flat_dist(loc, self.end) < 0.6:
            if not self._fallback and self.state.walker_mode == "unknown":
                self.state.walker_mode = "physics"
            if self.state.ped_cleared_time is None:
                self.state.ped_cleared_time = GameTime.get_time()
            if self.never_succeed:
                return py_trees.common.Status.RUNNING
            return py_trees.common.Status.SUCCESS
        # Verify that physics actually moves the walker; if not, fall back to
        # a deterministic path so the scenario remains reproducible.
        if not self._fallback:
            if self._probe_t is None:
                self._probe_t = now
                self._probe_loc = loc
            elif now - self._probe_t >= 1.0:
                if _flat_dist(loc, self._probe_loc) < 0.3:
                    self._fallback = True
                    self.state.walker_mode = "fallback"
                    _log("walker physics ineffective (moved {:.2f}m in 1s); "
                         "switching to deterministic path".format(
                             _flat_dist(loc, self._probe_loc)))
        if self._fallback:
            elapsed = max(0.0, now - self.state.release_time)
            frac = (min(1.0, elapsed * self.speed / self.total)
                    if self.total > 0 else 1.0)
            new = carla.Location(
                self.start.x + (self.end.x - self.start.x) * frac,
                self.start.y + (self.end.y - self.start.y) * frac,
                self.start.z + (self.end.z - self.start.z) * frac)
            tf = self.walker.get_transform()
            tf.location = new
            tf.rotation = carla.Rotation(0, self.walk_yaw, 0)
            self.walker.set_transform(tf)
        try:
            self.walker.apply_control(carla.WalkerControl(
                direction=self.direction, speed=self.speed, jump=False))
            self.state.walker_cmd_applied += 1
            self.state.last_walker_cmd = self.speed
        except Exception as exc:
            _log("walker control failed: {}".format(exc))
        return py_trees.common.Status.RUNNING


class RecordMetrics(AtomicBehavior):
    """Per-tick telemetry, including pedestrian body occlusion fraction."""

    def __init__(self, state, ego, walker, camera, occluder, crossing_loc,
                 right=None, name="RecordMetrics"):
        super(RecordMetrics, self).__init__(name)
        self.state = state
        self.ego = ego
        self.walker = walker
        self.camera = camera
        self.occluder = occluder
        self.crossing_loc = crossing_loc
        self.right = right if right is not None else carla.Vector3D(1, 0, 0)
        self._prev_speed = None
        self._prev_t = None
        self._prev_wloc = None

    def _visibility(self, wloc):
        """Fraction of the pedestrian body hidden from LEAD's front camera.

        Returns (occlusion, in_fov): occlusion is 1 - (body points that are
        both inside the 60 deg front-camera frustum and not blocked by the
        parked occluder). Points outside the frustum count as not visible,
        which is what "the model cannot see it" means.
        """
        if self.ego is None or wloc is None:
            return None, None
        try:
            ego_tf = self.ego.get_transform()
            cam = ego_tf.transform(carla.Location(*LEAD_CAM_POS))
            fwd = ego_tf.get_forward_vector()
            right = ego_tf.get_right_vector()
            up = ego_tf.get_up_vector()
            feet_z = wloc.z
            if self.walker is not None:
                bb = self.walker.bounding_box
                feet_z = wloc.z + bb.location.z - bb.extent.z
            occ_box = None
            if self.occluder is not None:
                occ_box = (self.occluder.get_transform(),
                           self.occluder.bounding_box)
            half = math.tan(math.radians(LEAD_CAM_FOV) / 2.0)
            total = 0
            visible = 0
            infov = 0
            for dl in (-PED_HALF_WIDTH, 0.0, PED_HALF_WIDTH):
                for h in PED_HEIGHTS:
                    total += 1
                    px = wloc.x + right.x * dl
                    py = wloc.y + right.y * dl
                    pz = feet_z + h
                    vx, vy, vz = px - cam.x, py - cam.y, pz - cam.z
                    depth = vx * fwd.x + vy * fwd.y + vz * fwd.z
                    if depth <= 1e-3:
                        continue
                    lat = vx * right.x + vy * right.y + vz * right.z
                    vert = vx * up.x + vy * up.y + vz * up.z
                    if abs(lat) > half * depth or abs(vert) > half * depth:
                        continue
                    infov += 1
                    if occ_box is not None and self._ray_hits_obb(
                            cam, carla.Location(px, py, pz), occ_box[0],
                            occ_box[1]):
                        continue
                    visible += 1
            occ = 1.0 - visible / float(max(1, total))
            return round(occ, 3), round(infov / float(max(1, total)), 3)
        except Exception:
            return None, None

    @staticmethod
    def _ray_hits_obb(a, b, otf, bb):
        yaw = math.radians(otf.rotation.yaw)
        cs, sn = math.cos(yaw), math.sin(yaw)
        ext = bb.extent
        ctr_z = bb.location.z
        for i in range(1, 50):
            f = i / 50.0
            x = a.x + (b.x - a.x) * f - otf.location.x
            y = a.y + (b.y - a.y) * f - otf.location.y
            z = a.z + (b.z - a.z) * f - otf.location.z - ctr_z
            lx = cs * x + sn * y
            ly = -sn * x + cs * y
            if abs(lx) <= ext.x and abs(ly) <= ext.y and abs(z) <= ext.z:
                return True
        return False

    def update(self):
        if self.state.dumped:
            return py_trees.common.Status.SUCCESS
        eloc = CarlaDataProvider.get_location(self.ego)
        wloc = self.walker.get_location() if self.walker else None
        ego_speed = float(CarlaDataProvider.get_velocity(self.ego))
        ctrl = self.ego.get_control()
        t = GameTime.get_time()
        try:
            _cur_frame = CarlaDataProvider.get_world().get_snapshot().frame
        except Exception:
            _cur_frame = None
        prev_t = self._prev_t
        prev_wloc = self._prev_wloc
        walker_speed = None
        if (wloc is not None and prev_wloc is not None
                and prev_t is not None and t > prev_t):
            walker_speed = round(_flat_dist(wloc, prev_wloc) / (t - prev_t), 3)
        dist = _flat_dist(eloc, wloc) if wloc else None
        cross_dist = _flat_dist(eloc, self.crossing_loc)
        if (self.state.released
                and self.state.first_post_release_distance_m is None):
            self.state.first_post_release_distance_m = round(cross_dist, 3)
        if wloc is not None and dist < self.state.min_dist:
            self.state.min_dist = dist
            self.state.min_dist_time = round(t, 3)
        if (self.state.released and self.state.brake_onset is None
                and ctrl.brake > 0.3):
            self.state.brake_onset = t
        decel = None
        if (self._prev_speed is not None and self._prev_t is not None
                and t > self._prev_t):
            decel = round((self._prev_speed - ego_speed) / (t - self._prev_t), 3)
        self._prev_speed = ego_speed
        self._prev_t = t
        occ, infov = self._visibility(wloc)
        ped_lateral = None if wloc is None else round(
            (wloc.x - self.crossing_loc.x) * self.right.x
            + (wloc.y - self.crossing_loc.y) * self.right.y, 3)
        self._prev_wloc = wloc
        if (self.state.released and self.state.p_time is None
                and ped_lateral is not None and self.state.p_off is not None
                and ped_lateral <= self.state.p_off):
            self.state.p_time = t
            self.state.p_speed = walker_speed
            self.state.p_frame = _cur_frame
            if getattr(self.state, "paper_cfg", None):
                self.state.paper_event_frames["conflict_point"] = {"frame": _cur_frame, "t": t}
                if "top" in (self.state.paper_cfg.get("camera_tags") or ["top", "oblique"]):
                    self.state.paper_register_target("top", _cur_frame, "conflict_point")
            _log("P reached t={:.3f} lateral={:.3f} walker_v={}".format(
                t, ped_lateral, walker_speed))
        ego_front_cross = round(cross_dist - EGO_HALF_LENGTH, 3)
        if (self.state.released and self.state.visible_time is None
                and wloc is not None and occ is not None and occ < 0.5):
            self.state.visible_time = t
            self.state.visible_frame = _cur_frame
            if getattr(self.state, "paper_cfg", None):
                self.state.paper_event_frames["first_visible"] = {"frame": _cur_frame, "t": t}
                if "top" in (self.state.paper_cfg.get("camera_tags") or ["top", "oblique"]):
                    self.state.paper_register_target("top", _cur_frame, "first_visible")
            _log("VISIBLE (occ<0.5) t={:.3f} occ={:.2f} fov={:.2f}".format(
                t, occ, infov or 0.0))
        if (self.state.released and self.state.lane_entry_time is None
                and ped_lateral is not None
                and abs(ped_lateral) < LANE_HALFWIDTH):
            self.state.lane_entry_time = t
        try:
            road_yaw = math.radians(
                self.state.geom.get("crossing_yaw", 0.0))
            s_long = ((eloc.x - self.crossing_loc.x) * math.cos(road_yaw)
                      + (eloc.y - self.crossing_loc.y) * math.sin(road_yaw))
        except Exception:
            s_long = 0.0
        if (self.state.ego_cleared_time is None
                and s_long - EGO_HALF_LENGTH >= CLEAR_MARGIN_M):
            self.state.ego_cleared_time = t
            self.state.clear_s = round(s_long, 3)
            _log("EGO CLEARED t={:.3f} s={:.2f}".format(t, s_long))
        try:
            model_ctrl = py_trees.blackboard.Blackboard().get("AV_control")
        except Exception:
            model_ctrl = None
        if self.state.phase == "warmup" and self.state.init_control:
            app_t, app_b, app_s = self.state.init_control
        elif model_ctrl is not None:
            app_t = round(model_ctrl.throttle, 3)
            app_b = round(model_ctrl.brake, 3)
            app_s = round(model_ctrl.steer, 3)
        else:
            app_t = round(ctrl.throttle, 3)
            app_b = round(ctrl.brake, 3)
            app_s = round(ctrl.steer, 3)
        try:
            rec_frame = CarlaDataProvider.get_world().get_snapshot().frame
        except Exception:
            rec_frame = None
        self.state.append_record({
            "t": round(t, 5), "frame": rec_frame,
            "phase": self.state.phase,
            "ego_x": round(eloc.x, 5), "ego_y": round(eloc.y, 5),
            "ego_speed": round(ego_speed, 5),
            "ego_longitudinal_distance": round(s_long, 3),
            "ego_lateral_offset": round(
                (eloc.x - self.crossing_loc.x) * self.right.x
                + (eloc.y - self.crossing_loc.y) * self.right.y, 3),
            "throttle": app_t, "brake": app_b, "steer": app_s,
            "applied_throttle": app_t,
            "applied_brake": app_b,
            "applied_steer": app_s,
            "model_throttle": None if model_ctrl is None
            else round(model_ctrl.throttle, 3),
            "model_brake": None if model_ctrl is None
            else round(model_ctrl.brake, 3),
            "model_steer": None if model_ctrl is None
            else round(model_ctrl.steer, 3),
            "governor_active": self.state.governor_end_time is None,
            "pedestrian_released": self.state.released,
            "pedestrian_at_p": self.state.p_time is not None,
            "walker_x": None if wloc is None else round(wloc.x, 5),
            "walker_y": None if wloc is None else round(wloc.y, 5),
            "dist_ego_walker": None if dist is None else round(dist, 3),
            "dist_ego_crossing": round(cross_dist, 3),
            "released": self.state.released,
            "oracle_active": self.state.oracle_currently_active,
            "occlusion": occ,
            "in_fov": infov,
            "decel": decel,
            "ped_lateral": ped_lateral,
            "ego_front_cross": ego_front_cross,
            "walker_speed": walker_speed,
            "walker_cmd": self.state.last_walker_cmd,
            "walker_cmd_n": self.state.walker_cmd_applied,
        })
        try:
            et = self.ego.get_transform()
            ev = self.ego.get_velocity()
            eb = self.ego.bounding_box
            eyaw = math.radians(et.rotation.yaw)
            ecx = et.location.x + eb.location.x * math.cos(eyaw) - eb.location.y * math.sin(eyaw)
            ecy = et.location.y + eb.location.x * math.sin(eyaw) + eb.location.y * math.cos(eyaw)
            ext = {
                "t": round(t, 5), "phase": self.state.phase,
                "released": bool(self.state.released),
                "ego_x": round(et.location.x, 5),
                "ego_y": round(et.location.y, 5),
                "ego_yaw_deg": round(et.rotation.yaw, 5),
                "ego_vx": round(ev.x, 5), "ego_vy": round(ev.y, 5),
                "ego_speed_act": round(math.hypot(ev.x, ev.y), 4),
                "ego_bbox_hl": round(eb.extent.x, 5),
                "ego_bbox_hw": round(eb.extent.y, 5),
                "ego_bbox_hz": round(eb.extent.z, 5),
                "ego_bbox_off_x": round(eb.location.x, 5),
                "ego_bbox_off_y": round(eb.location.y, 5),
                "ego_bbox_cx": round(ecx, 5), "ego_bbox_cy": round(ecy, 5),
            }
            if self.walker is not None:
                wt = self.walker.get_transform()
                wv = self.walker.get_velocity()
                wb = self.walker.bounding_box
                wyaw = math.radians(wt.rotation.yaw)
                wcx = wt.location.x + wb.location.x * math.cos(wyaw) - wb.location.y * math.sin(wyaw)
                wcy = wt.location.y + wb.location.x * math.sin(wyaw) + wb.location.y * math.cos(wyaw)
                ext.update({
                    "walker_x": round(wt.location.x, 5),
                    "walker_y": round(wt.location.y, 5),
                    "walker_yaw_deg": round(wt.rotation.yaw, 5),
                    "walker_vx": round(wv.x, 5), "walker_vy": round(wv.y, 5),
                    "walker_speed_act": round(math.hypot(wv.x, wv.y), 4),
                    "walker_bbox_hl": round(wb.extent.x, 5),
                    "walker_bbox_hw": round(wb.extent.y, 5),
                    "walker_bbox_hz": round(wb.extent.z, 5),
                    "walker_bbox_off_x": round(wb.location.x, 5),
                    "walker_bbox_off_y": round(wb.location.y, 5),
                    "walker_bbox_cx": round(wcx, 5),
                    "walker_bbox_cy": round(wcy, 5),
                })
            self.state.append_ext(ext)
        except Exception:
            pass
        return py_trees.common.Status.RUNNING


class OracleBrake(AtomicBehavior):
    """Counterfactual full brake, applied before RecordMetrics ticks."""

    def __init__(self, state, ego, mode, brake=1.0, delay=0.0,
                 name="OracleBrake"):
        super(OracleBrake, self).__init__(name)
        self.state = state
        self.ego = ego
        self.mode = mode
        self.brake_cmd = float(brake)
        self.delay = float(delay)

    def _resolve_start(self):
        if self.mode == "immediate":
            return self.state.release_time
        if self.mode in ("visible", "visible_delay"):
            if self.state.visible_time is None:
                return None
            extra = self.delay if self.mode == "visible_delay" else 0.0
            return self.state.visible_time + extra
        return None

    def update(self):
        if not self.state.released:
            return py_trees.common.Status.RUNNING
        start = self._resolve_start()
        if start is None:
            return py_trees.common.Status.RUNNING
        now = GameTime.get_time()
        if now < start:
            self.state.oracle_currently_active = False
            return py_trees.common.Status.RUNNING
        try:
            ctrl = self.ego.get_control()
            ctrl.throttle = 0.0
            ctrl.brake = self.brake_cmd
            self.ego.apply_control(ctrl)
            self.state.oracle_currently_active = True
            if not self.state.oracle_active_logged:
                self.state.oracle_active_logged = True
                self.state.oracle_planned_start_time_s = start
                self.state.oracle_first_active_time_s = now
                try:
                    self.state.oracle_first_active_frame = (
                        CarlaDataProvider.get_world().get_snapshot().frame)
                except Exception:
                    self.state.oracle_first_active_frame = None
                _log("ORACLE active t={:.3f} mode={} brake={:.2f} lag={:.3f}".format(
                    now, self.mode, self.brake_cmd, now - start))
        except Exception as exc:
            self.state.oracle_currently_active = False
            _log("ORACLE apply failed: {}".format(exc))
        return py_trees.common.Status.RUNNING


class Finalize(AtomicBehavior):
    def __init__(self, state, sensors=(), name="Finalize"):
        super(Finalize, self).__init__(name)
        self.state = state
        self.sensors = sensors

    def update(self):
        try:
            self.state.paper_finish()
        except Exception as exc:
            _log("paper_finish error: {}".format(exc))
        self.state.dump()
        for s in self.sensors:
            try:
                s.stop()
            except Exception:
                pass
            try:
                s.destroy()
            except Exception:
                pass
        return py_trees.common.Status.SUCCESS


class GhostTimeout(AtomicBehavior):
    def __init__(self, duration, name="GhostTimeout"):
        super(GhostTimeout, self).__init__(name)
        self.duration = float(duration)
        self.start = None
        self.fired = False

    def initialise(self):
        self.start = None
        self.fired = False

    def update(self):
        if self.fired:
            return py_trees.common.Status.SUCCESS
        now = GameTime.get_time()
        if self.start is None:
            self.start = now
        if now - self.start >= self.duration:
            self.fired = True
            _log("TIMEOUT after {:.1f}s".format(self.duration))
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.RUNNING


class HandoverSpeed(AtomicBehavior):
    """SCHED_V1: t0 = first scenario tick; inject vref and plan the release."""

    def __init__(self, state, ego, vref, d0, delta_t, tp,
                 name="HandoverSpeed"):
        super(HandoverSpeed, self).__init__(name)
        self.state = state
        self.ego = ego
        self.vref = float(vref)
        self.d0 = float(d0)
        self.delta_t = float(delta_t)
        self.tp = float(tp)

    def update(self):
        if self.state.t0 is None:
            self.state.t0 = GameTime.get_time()
            self.state.vref_cmd = self.vref
            self.state.release_plan_time = (
                self.state.t0 + self.d0 / self.vref + self.delta_t - self.tp)
            try:
                fwd = self.ego.get_transform().get_forward_vector()
                self.ego.set_target_velocity(carla.Vector3D(
                    fwd.x * self.vref, fwd.y * self.vref, 0.0))
            except Exception as exc:
                _log("handover velocity failed: {}".format(exc))
            _log("HANDOVER t0={:.5f} vref={:.5f} d0={:.5f} dt={:+.5f} "
                 "tp={:.5f} plan_release={:.5f}".format(
                     self.state.t0, self.vref, self.d0, self.delta_t,
                     self.tp, self.state.release_plan_time))
            return py_trees.common.Status.RUNNING
        if self.state.t0_speed is None:
            self.state.t0_speed = round(
                float(CarlaDataProvider.get_velocity(self.ego)), 3)
            _log("HANDOVER speed_at_t0={:.3f}".format(self.state.t0_speed))
        return py_trees.common.Status.SUCCESS


class WaitReleaseTime(AtomicBehavior):
    """SCHED_V1: hold until the planned sim-clock release time."""

    def __init__(self, state, name="WaitReleaseTime"):
        super(WaitReleaseTime, self).__init__(name)
        self.state = state

    def update(self):
        if self.state.release_plan_time is None:
            return py_trees.common.Status.RUNNING
        if GameTime.get_time() >= self.state.release_plan_time:
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.RUNNING


class PedCollisionTrigger(AtomicBehavior):
    def __init__(self, state, name="PedCollisionTrigger"):
        super(PedCollisionTrigger, self).__init__(name)
        self.state = state

    def update(self):
        if any("walker" in c["other"] for c in self.state.collisions):
            _log("PED COLLISION t={:.3f}".format(GameTime.get_time()))
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.RUNNING


class EgoCleared(AtomicBehavior):
    """V1_1: the ego's REAR bumper left the conflict zone by CLEAR_MARGIN_M."""

    def __init__(self, state, ego, crossing_loc, name="EgoCleared"):
        super(EgoCleared, self).__init__(name)
        self.state = state
        self.ego = ego
        self.crossing_loc = crossing_loc

    def update(self):
        if self.state.ego_cleared_time is not None:
            return py_trees.common.Status.SUCCESS
        try:
            loc = CarlaDataProvider.get_location(self.ego)
        except Exception:
            return py_trees.common.Status.RUNNING
        # V1_1b: the road/crossing direction, NOT the ego heading.  The ego
        # can yaw while manoeuvring; projecting on its own forward axis made
        # the clearance flip sign and ended runs before the ego arrived.
        yaw = math.radians(self.state.geom.get("crossing_yaw", 0.0))
        s = ((loc.x - self.crossing_loc.x) * math.cos(yaw)
             + (loc.y - self.crossing_loc.y) * math.sin(yaw))
        if s - EGO_HALF_LENGTH >= CLEAR_MARGIN_M:
            self.state.ego_cleared_time = GameTime.get_time()
            self.state.clear_s = round(s, 3)
            _log("EGO CLEARED t={:.3f} s={:.2f} m".format(
                self.state.ego_cleared_time, s))
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.RUNNING


def _signed_s(state, loc):
    """Signed road coordinate: >0 past the crossing line."""
    yaw = math.radians(state.geom.get("crossing_yaw", 0.0))
    c = state.geom.get("crossing")
    if not c:
        return None
    return (loc.x - c[0]) * math.cos(yaw) + (loc.y - c[1]) * math.sin(yaw)


class WarmupHandover(AtomicBehavior):
    """S1/S2: longitudinal PID holds v_target; hand over on measured state."""

    def __init__(self, state, ego, v_target, t_approach, delta_t, tp,
                 name="WarmupHandover"):
        super(WarmupHandover, self).__init__(name)
        self.state = state
        self.ego = ego
        self.v_target = float(v_target)
        self.t_approach = float(t_approach)
        self.delta_t = float(delta_t)
        self.tp = float(tp)
        self.integral = 0.0
        self.lat_integral = 0.0
        self.stable = 0
        self.kp = 0.45
        self.ki = 0.30

    def update(self):
        now = GameTime.get_time()
        if self.state.scenario_start is None:
            self.state.scenario_start = now
        if self.state.d_target is None:
            self.state.d_target = self.v_target * self.t_approach
        try:
            loc = CarlaDataProvider.get_location(self.ego)
            speed = float(CarlaDataProvider.get_velocity(self.ego))
            yaw = float(self.ego.get_transform().rotation.yaw)
        except Exception:
            return py_trees.common.Status.RUNNING
        if self.state.phase == "init":
            self.state.phase = "warmup"
        s = _signed_s(self.state, loc)
        if s is None:
            return py_trees.common.Status.RUNNING
        d_front = -(s + EGO_HALF_LENGTH)

        # An initialization collision invalidates the run.
        if self.state.collisions:
            self.state.init_collision = True
            self.state.handover_failed = True
            self.state.phase = "technical"
            _log("INIT COLLISION t={:.3f}; run invalid".format(now))
            return py_trees.common.Status.SUCCESS

        err = self.v_target - speed
        if abs(err) <= 0.1:
            self.stable += 1
        else:
            self.stable = 0

        # V1.2b: hand over at the FIRST frame at the position trigger.  If the
        # speed is not settled by then the run is invalid (checked later);
        # we never drive past the target to wait for stability.
        if d_front <= self.state.d_target:
            self.state.handover_time = now
            self.state.t0 = now
            self.state.handover_speed = round(speed, 4)
            self.state.t0_speed = round(speed, 4)
            self.state.handover_d_front = round(d_front, 4)
            self.state.d0 = round(d_front, 4)
            self.state.t_approach_actual = round(d_front / max(1e-3, speed), 4)
            self.state.handover_yaw = round(yaw, 3)
            self.state.governor_end_time = now
            self.state.init_speed_error = round(abs(err), 4)
            self.state.init_position_error = round(
                abs(d_front - self.state.d_target), 4)
            try:
                wp = CarlaDataProvider.get_map().get_waypoint(
                    loc, project_to_road=True)
                road_yaw = wp.transform.rotation.yaw
            except Exception:
                road_yaw = self.state.geom.get("crossing_yaw", 0.0)
            dh = (yaw - road_yaw + 180.0) % 360.0 - 180.0
            self.state.init_heading_error = round(abs(dh), 3)
            lat_h = None
            try:
                wp_h = CarlaDataProvider.get_map().get_waypoint(
                    loc, project_to_road=True,
                    lane_type=carla.LaneType.Driving)
                wl_h = wp_h.transform.location
                wr_h = wp_h.transform.get_right_vector()
                lat_h = ((loc.x - wl_h.x) * wr_h.x
                         + (loc.y - wl_h.y) * wr_h.y)
            except Exception:
                lat_h = None
            self.state.lateral_at_handover = (
                None if lat_h is None else round(lat_h, 3))
            self.state.approach_time_error = round(
                abs(self.state.t_approach_actual - self.t_approach), 4)
            self.state.release_plan_time = (
                now + self.state.t_approach_actual + self.delta_t - self.tp)
            self.state.p_plan = (
                now + self.state.t_approach_actual + self.delta_t)
            self.state.phase = "interaction"
            if getattr(self.state, "paper_cfg", None):
                try:
                    _hf = CarlaDataProvider.get_world().get_snapshot().frame
                except Exception:
                    _hf = None
                self.state.handover_frame = _hf
                self.state.paper_event_frames["handover"] = {"frame": _hf, "t": now}
                _tags = list(self.state.paper_cfg.get("camera_tags") or ["top", "oblique"])
                for _tag in _tags:
                    self.state.paper_register_target(_tag, _hf, "handover")
                if "top" in _tags:
                    self.state.paper_register_target("top", None if _hf is None else _hf - 5, "t0_minus_0.25")
                    self.state.paper_register_target("top", None if _hf is None else _hf + 5, "t0_plus_0.25")
                try:
                    _paper_capture_handover_objects(self.state, self.ego, now, speed, d_front, _hf)
                except Exception as exc:
                    _log("paper handover snapshot failed: {}".format(exc))
            _log("HANDOVER t={:.5f} v={:.5f} d={:.5f} Ta={:.5f} "
                 "release_plan={:.5f} p_plan={:.5f}".format(
                     now, speed, d_front, self.state.t_approach_actual,
                     self.state.release_plan_time, self.state.p_plan))
            return py_trees.common.Status.SUCCESS

        # Longitudinal PID; steering stays the model's command.  get_control()
        # returns the control used by the previous physics step, so the
        # model's current command must come from the blackboard.
        self.integral = max(-0.5, min(0.5, self.integral + err * 0.05))
        u = 0.30 + self.kp * err + self.ki * self.integral
        try:
            ctrl = py_trees.blackboard.Blackboard().get("AV_control")
        except Exception:
            ctrl = self.ego.get_control()
        self.state.model_control = (round(ctrl.throttle, 3),
                                    round(ctrl.brake, 3),
                                    round(ctrl.steer, 3))
        # Lane keeping by the initialization controller: Stanley on the
        # crossing road axis (the map waypoint direction is not used: this
        # route runs against the lane direction, which flipped every sign).
        try:
            cyaw = math.radians(self.state.geom.get("crossing_yaw", 0.0))
            cpt = self.state.geom.get("crossing")
            # CARLA right(yaw) = (-sin yaw, cos yaw); +x is the ego's left
            # on this northbound road.  Positive steer turns right.
            rx, ry = -math.sin(cyaw), math.cos(cyaw)
            lat = (loc.x - cpt[0]) * rx + (loc.y - cpt[1]) * ry
            h = math.radians((yaw - math.degrees(cyaw) + 180.0)
                             % 360.0 - 180.0)
            self.lat_integral = max(-0.3, min(0.3,
                                             self.lat_integral + lat * 0.05))
            steer = (-0.06 * lat - 0.6 * h - 0.02 * self.lat_integral)
            steer = max(-0.7, min(0.7, steer))
        except Exception:
            steer = ctrl.steer
        gov = carla.VehicleControl(steer=steer)
        if u >= 0.0:
            gov.throttle = min(1.0, u)
            gov.brake = 0.0
        else:
            gov.throttle = 0.0
            gov.brake = min(1.0, -u)
        self.ego.apply_control(gov)
        self.state.init_control = (round(gov.throttle, 3),
                                   round(gov.brake, 3),
                                   round(gov.steer, 3))
        self.state.governor_overrides += 1
        return py_trees.common.Status.RUNNING


class ReleaseAtTime(AtomicBehavior):
    """S3: release the pedestrian at the planned handover-relative time."""

    def __init__(self, state, ego, walker, crossing_loc, walker_speed,
                 name="ReleaseAtTime"):
        super(ReleaseAtTime, self).__init__(name)
        self.state = state
        self.ego = ego
        self.walker = walker
        self.crossing_loc = crossing_loc
        self.walker_speed = float(walker_speed)

    def update(self):
        if self.state.handover_time is None:
            return py_trees.common.Status.SUCCESS   # aborted handover
        if self.state.release_time is not None:
            return py_trees.common.Status.SUCCESS
        plan = self.state.release_plan_time
        if plan is None:
            return py_trees.common.Status.SUCCESS
        now = GameTime.get_time()
        if now + 1e-9 < plan:
            return py_trees.common.Status.RUNNING
        if plan < self.state.handover_time:
            self.state.release_clamped = True
        self.state.released = True
        self.state.release_time = now
        self.state.walker_speed_mps = self.walker_speed
        eloc = CarlaDataProvider.get_location(self.ego)
        wloc = self.walker.get_location() if self.walker else None
        try:
            s = _signed_s(self.state, eloc)
            self.state.actual_trigger_distance_m = round(
                -(s + EGO_HALF_LENGTH), 3)
        except Exception:
            self.state.actual_trigger_distance_m = None
        self.state.release_speed_mps = round(
            float(CarlaDataProvider.get_velocity(self.ego)), 3)
        self.state.release_ego = eloc
        self.state.release_walker = wloc
        try:
            self.state.release_frame = (
                CarlaDataProvider.get_world().get_snapshot().frame)
        except Exception:
            self.state.release_frame = None
        if getattr(self.state, "paper_cfg", None):
            self.state.paper_event_frames["release"] = {"frame": self.state.release_frame, "t": now}
            if "top" in (self.state.paper_cfg.get("camera_tags") or ["top", "oblique"]):
                self.state.paper_register_target("top", self.state.release_frame, "release")
        _log("RELEASED t={:.3f} plan={:.3f} lag={:.3f} v={:.3f} "
             "d={:.3f} clamped={}".format(
                 now, plan, now - plan, self.state.release_speed_mps,
                 self.state.actual_trigger_distance_m or -1,
                 self.state.release_clamped))
        return py_trees.common.Status.SUCCESS


class AnyCollisionTrigger(AtomicBehavior):
    def __init__(self, state, name="AnyCollisionTrigger"):
        super(AnyCollisionTrigger, self).__init__(name)
        self.state = state

    def update(self):
        if self.state.collisions:
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.RUNNING


class PhaseTimeout(AtomicBehavior):
    """Ends the interaction 25 s after handover; aborts a stuck warmup."""

    def __init__(self, state, duration, handover_timeout=60.0,
                 name="PhaseTimeout"):
        super(PhaseTimeout, self).__init__(name)
        self.state = state
        self.duration = float(duration)
        self.handover_timeout = float(handover_timeout)

    def update(self):
        now = GameTime.get_time()
        if self.state.handover_time is None:
            if (self.state.scenario_start is not None
                    and now - self.state.scenario_start
                    >= self.handover_timeout):
                _log("HANDOVER TIMEOUT after {:.1f}s".format(
                    self.handover_timeout))
                return py_trees.common.Status.SUCCESS
            return py_trees.common.Status.RUNNING
        if now - self.state.handover_time >= self.duration:
            _log("INTERACTION TIMEOUT after {:.1f}s".format(self.duration))
            return py_trees.common.Status.SUCCESS
        return py_trees.common.Status.RUNNING


class GhostPedestrianV12(BasicScenario):
    """Urban roadside-parking ghost pedestrian (map-derived, physics walker)."""

    def __init__(self, world, ego_vehicles, config, debug_mode=False,
                 criteria_enable=True, timeout=180):
        p = config.other_parameters.get("ghost_params", {})

        def gf(key, default):
            return float(p.get(key, default))

        self.trigger_distance = gf("trigger_distance", 22.0)
        self.release_mode = (p.get("release_mode", "") or "distance").strip()
        self.d0 = gf("d0", 55.0)
        self.delta_t = gf("delta_t", 0.0)
        self.vref = gf("vref", 7.5)
        self.t_approach = gf("t_approach", 3.0)
        self.gov_kp = gf("governor_kp", 0.45)
        self.gov_ki = gf("governor_ki", 0.12)
        self.walker_blueprint = (p.get("walker_blueprint", "")
                                 or "walker.pedestrian.0022").strip()
        self.p_off = gf("p_off", 1.75)
        self.walker_speed = gf("walker_speed", 1.5)
        self.crossing_ahead = gf("crossing_ahead", 55.0)
        self.occluder_before = gf("occluder_before", 2.0)
        self.occluder_nose = gf("occluder_nose", 1.2)
        self.walker_start_off = gf("walker_start_off", 4.0)
        self.walker_end_off = gf("walker_end_off", -5.0)
        _tp = p.get("tp")
        self.tp = (float(_tp) if _tp not in (None, "")
                   else (self.walker_start_off - self.p_off)
                   / max(1e-3, self.walker_speed))
        self.end_after = gf("end_after", 18.0)
        self.walker_enabled = int(gf("walker_enabled", 1)) == 1
        self.occluder_enabled = int(gf("occluder_enabled", 1)) == 1
        self.save_frames = int(gf("save_frames", 1)) == 1
        self.frame_every = int(gf("frame_every", 1))
        self.max_frames = int(gf("max_frames", 1200))
        self.cam_w = int(gf("cam_w", 1280))
        self.cam_h = int(gf("cam_h", 720))
        self.paper_capture = int(gf("paper_capture", 0)) == 1
        self.paper_width = int(gf("paper_width", 3840))
        self.paper_height = int(gf("paper_height", 2160))
        self.paper_fov = gf("paper_fov", 55.0)
        self.paper_height_m = gf("paper_height_m", 36.0)
        self.paper_pitch_top = gf("paper_pitch_top", -90.0)
        self.paper_pitch_oblique = gf("paper_pitch_oblique", -80.0)
        self.paper_ref_ego_x = fnum_or_none(p.get("paper_ref_ego_x"))
        self.paper_ref_ego_y = fnum_or_none(p.get("paper_ref_ego_y"))
        self.save_top = int(gf("save_top", 1)) == 1
        self.save_chase = int(gf("save_chase", 1)) == 1
        self.seed = int(gf("seed", 0))
        self.oracle_mode = (p.get("oracle_mode", "") or "").strip()
        self.oracle_brake = gf("oracle_brake", 1.0)
        self.oracle_delay = gf("oracle_delay", 0.0)
        out_dir = p.get("output_dir") or \
            "/root/autodl-tmp/ghost_runs_v4/{}".format(config.name)
        self.out_dir = out_dir

        self.state = _V4State(out_dir, trigger_distance=self.trigger_distance,
                              save_frames=self.save_frames,
                              frame_every=self.frame_every,
                              max_frames=self.max_frames,
                              cam_w=self.cam_w, cam_h=self.cam_h)
        self.state.oracle_mode = self.oracle_mode or None
        self.state.p_off = self.p_off
        self.state.d0 = self.d0
        self.state.delta_t_target = self.delta_t
        self.state.vref_cmd = self.vref
        self.state.tp_used = self.tp
        self.state.window_s = 20.0
        self.state.v_target = self.vref
        self.state.t_approach_target = self.t_approach
        self._trigger_location = config.trigger_points[0].location
        self._wmap = CarlaDataProvider.get_map()
        self._walker = None
        self._occluder = None
        self._cameras = []
        self._camera = None
        self._camera_top = None
        self._camera_chase = None
        self._paper_cameras = []
        self._collision_sensor = None
        self._crossing_right = carla.Vector3D(1, 0, 0)
        self._walker_walk_yaw = 0.0
        _log("init name={} trigger={} speed={:.5f} out={}".format(
            config.name, self.trigger_distance, self.walker_speed, out_dir))

        super(GhostPedestrianV12, self).__init__(
            "GhostPedestrianV12", ego_vehicles, config, world, debug_mode,
            criteria_enable=criteria_enable)

    # ------------------------------------------------------------------
    def _crossing_waypoint(self):
        wp0 = self._wmap.get_waypoint(
            self._trigger_location, project_to_road=True,
            lane_type=carla.LaneType.Driving)
        nxt = wp0.next(self.crossing_ahead)
        return nxt[0] if nxt else wp0

    def _find_parking_waypoint(self, cross_wp):
        before = cross_wp.previous(self.occluder_before)
        base = before[0] if before else cross_wp
        park = base.get_right_lane()
        while park is not None and park.lane_type not in (
                carla.LaneType.Parking, carla.LaneType.Shoulder):
            park = park.get_right_lane()
        return park if park is not None else base.get_right_lane()

    def _setup_paper_capture(self, cross_tf, ego, world, bp_lib):
        """Spawn fixed world-frame RGB cameras for paper Fig.1(a) v2.

        If PAPER_CAMS_JSON is set, load a list of camera definitions and build
        road-aligned / aim-centre transforms from the actual crossing geometry.
        Otherwise fall back to the original top+oblique 4K pair.
        """
        if not self.paper_capture:
            return
        fwd = cross_tf.get_forward_vector()
        right = cross_tf.get_right_vector()
        cloc = cross_tf.location
        ground_z = float(cloc.z)
        # Conflict point P = crossing line + right * p_off (experiment geometry)
        px = cloc.x + right.x * self.p_off
        py = cloc.y + right.y * self.p_off
        pz = ground_z
        if self.paper_ref_ego_x is not None and self.paper_ref_ego_y is not None:
            ex, ey = self.paper_ref_ego_x, self.paper_ref_ego_y
            center_source = "midpoint of selected reference handover ego position and conflict point"
        else:
            d_target = self.vref * self.t_approach
            ex = cloc.x - fwd.x * (d_target + EGO_HALF_LENGTH)
            ey = cloc.y - fwd.y * (d_target + EGO_HALF_LENGTH)
            center_source = "midpoint of planned handover ego position and conflict point"
        cx = (ex + px) / 2.0
        cy = (ey + py) / 2.0
        yaw = cross_tf.rotation.yaw - 90.0
        yaw_n = (yaw + 180.0) % 360.0 - 180.0
        W = self.paper_width
        Himg = self.paper_height
        base_cfg = {
            "width": W, "height": Himg,
            "fov_horizontal_deg": self.paper_fov,
            "camera_height_m": self.paper_height_m,
            "ground_z_m": ground_z,
            "pitch_top_deg": self.paper_pitch_top,
            "pitch_oblique_deg": self.paper_pitch_oblique,
            "yaw_deg": yaw_n,
            "road_forward": [fwd.x, fwd.y, fwd.z],
            "road_right": [right.x, right.y, right.z],
            "crossing_yaw_deg": cross_tf.rotation.yaw,
            "crossing_location": [cloc.x, cloc.y, cloc.z],
            "conflict_point": [px, py, pz],
            "reference_handover_ego_xy": [ex, ey],
            "camera_center_xy": [cx, cy],
            "center_basis": center_source,
            "p_off_m": self.p_off,
            "camera_yaw_rule": "crossing waypoint yaw - 90 deg (forward=image right, right=image down)",
            "buffer_len": int(os.environ.get("PAPER_BUFFER_LEN", "30")),
        }
        cams_json = os.environ.get("PAPER_CAMS_JSON", "").strip()
        self._paper_cameras = []
        if cams_json and os.path.exists(cams_json):
            with open(cams_json) as fh:
                defs = json.load(fh)
            cams_meta = {}
            for d in defs:
                tag = str(d["tag"])
                Hm = float(d["height_m"])
                fov = float(d["fov_h_deg"])
                p0 = float(d.get("pitch_deg", -90.0))
                shift_r = float(d.get("shift_right_m", 0.0))
                shift_f = float(d.get("shift_forward_m", 0.0))
                aim_mode = str(d.get("aim_mode", "road_aligned"))
                yaw_rad = math.radians(yaw_n)
                Fhx, Fhy = math.cos(yaw_rad), math.sin(yaw_rad)
                dxy = Hm / max(1e-9, math.tan(math.radians(-p0)))
                roll_use = 0.0
                if aim_mode == "opposite_side":
                    # Mirror the camera to the opposite (road-left/up) side and
                    # keep the correct image orientation with roll=180 deg.
                    cam_x = cx + Fhx * dxy + right.x * shift_r + fwd.x * shift_f
                    cam_y = cy + Fhy * dxy + right.y * shift_r + fwd.y * shift_f
                    cam_z = ground_z + Hm
                    yaw_use = yaw_n + 180.0
                    pitch_use = p0
                    roll_use = 180.0
                elif aim_mode == "aim_road":
                    # Shift along the road transverse (right) vector and re-aim
                    # vertically so the target centre stays centred while the
                    # road remains horizontal in the image.
                    side = str(d.get("side", "right"))
                    if side == "opposite":
                        dist_h = dxy - shift_r
                        cam_x = cx - right.x * dist_h + fwd.x * shift_f
                        cam_y = cy - right.y * dist_h + fwd.y * shift_f
                        yaw_use = yaw_n + 180.0
                        roll_use = 180.0
                        if dist_h <= 0.5:
                            raise ValueError("invalid opposite-side shift %s dist=%.3f" % (tag, dist_h))
                    else:
                        dist_h = dxy + shift_r
                        cam_x = cx + right.x * dist_h + fwd.x * shift_f
                        cam_y = cy + right.y * dist_h + fwd.y * shift_f
                        yaw_use = yaw_n
                        roll_use = 0.0
                        if dist_h <= 0.5:
                            raise ValueError("invalid right-side shift %s dist=%.3f" % (tag, dist_h))
                    cam_z = ground_z + Hm
                    pitch_use = -math.degrees(math.atan2(Hm, dist_h))
                else:
                    cam_x = cx - Fhx * dxy + right.x * shift_r + fwd.x * shift_f
                    cam_y = cy - Fhy * dxy + right.y * shift_r + fwd.y * shift_f
                    cam_z = ground_z + Hm
                    if aim_mode == "aim_center":
                        dx, dy = cx - cam_x, cy - cam_y
                        dist = math.hypot(dx, dy)
                        yaw_use = math.degrees(math.atan2(dy, dx))
                        pitch_use = -math.degrees(math.atan2(Hm, dist))
                    else:
                        yaw_use = yaw_n
                        pitch_use = p0
                yaw_u = (yaw_use + 180.0) % 360.0 - 180.0
                loc = [cam_x, cam_y, cam_z]
                rot = [pitch_use, yaw_u, roll_use]
                fx = (W / 2.0) / math.tan(math.radians(fov) / 2.0)
                intr = {"fx": fx, "fy": fx, "cx": W / 2.0, "cy": Himg / 2.0,
                        "width": W, "height": Himg}
                # optical axis ground point (for audit)
                yaw_rad_u = math.radians(yaw_u)
                pr = math.radians(pitch_use)
                Fvec = [math.cos(pr) * math.cos(yaw_rad_u),
                        math.cos(pr) * math.sin(yaw_rad_u),
                        math.sin(pr)]
                t_hit = Hm / max(1e-9, -Fvec[2]) if Fvec[2] < 0 else None
                gx = cam_x + Fvec[0] * t_hit if t_hit else None
                gy = cam_y + Fvec[1] * t_hit if t_hit else None
                meta_cam = {
                    "tag": tag,
                    "nominal": d,
                    "location": loc,
                    "rotation": rot,
                    "pitch_deg": pitch_use,
                    "yaw_deg": yaw_u,
                    "roll_deg": roll_use,
                    "fov_horizontal_deg": fov,
                    "camera_height_m": Hm,
                    "shift_right_m": shift_r,
                    "shift_forward_m": shift_f,
                    "aim_mode": aim_mode,
                    "intrinsics": intr,
                    "optical_axis_ground_point": [gx, gy, ground_z] if gx is not None else None,
                    "target_center": [cx, cy, ground_z],
                }
                cams_meta[tag] = meta_cam
                bp = bp_lib.find("sensor.camera.rgb")
                bp.set_attribute("image_size_x", str(W))
                bp.set_attribute("image_size_y", str(Himg))
                bp.set_attribute("fov", str(fov))
                bp.set_attribute("sensor_tick", "0.0")
                for attr, val in (("motion_blur_intensity", "0.0"),
                                  ("lens_k", "0.0"), ("lens_kcube", "0.0")):
                    try:
                        if bp.has_attribute(attr):
                            bp.set_attribute(attr, val)
                    except Exception:
                        pass
                cam = world.spawn_actor(bp, carla.Transform(
                    carla.Location(cam_x, cam_y, cam_z),
                    carla.Rotation(pitch_use, yaw_u, roll_use)))
                cam.listen(self.state.paper_camera_cb(tag))
                self._paper_cameras.append(cam)
                _log("V2 PAPER cam {}: loc=({:.3f},{:.3f},{:.3f}) rot=({:.3f},{:.3f},{:.3f}) fov={:.2f} shift_r={:.1f} shift_f={:.1f} mode={} aim=({},{})".format(
                    tag, cam_x, cam_y, cam_z, pitch_use, yaw_u, roll_use, fov, shift_r, shift_f,
                    aim_mode, gx, gy))
            cfg = dict(base_cfg)
            cfg["camera_tags"] = [str(d["tag"]) for d in defs]
            cfg["cameras"] = cams_meta
            cfg["camera_mode"] = "multi"
            self.state.paper_crossing_loc = [cloc.x, cloc.y, cloc.z]
            self.state.paper_init_capture(cfg, os.path.join(self.state.out_dir, "paper_frames"))
            self._paper_cameras = list(self._paper_cameras)
            _log("V2 PAPER cameras spawned: {} tags={} center=({:.3f},{:.3f}) yaw={:.3f}".format(
                len(self._paper_cameras), cfg["camera_tags"], cx, cy, yaw_n))
            return
        # original fallback (top + oblique)
        cz = ground_z + self.paper_height_m
        top_tf = carla.Transform(
            carla.Location(cx, cy, cz),
            carla.Rotation(self.paper_pitch_top, yaw_n, 0.0))
        p_rad = math.radians(self.paper_pitch_oblique)
        yaw_rad = math.radians(yaw_n)
        dxy = self.paper_height_m / max(1e-6, math.tan(math.radians(-self.paper_pitch_oblique)))
        ox = cx - math.cos(yaw_rad) * dxy
        oy = cy - math.sin(yaw_rad) * dxy
        obl_tf = carla.Transform(
            carla.Location(ox, oy, cz),
            carla.Rotation(self.paper_pitch_oblique, yaw_n, 0.0))
        fx = (self.paper_width / 2.0) / math.tan(math.radians(self.paper_fov) / 2.0)
        cfg = dict(base_cfg)
        cfg.update({
            "camera_top": {"location": [cx, cy, cz], "rotation": [self.paper_pitch_top, yaw_n, 0.0]},
            "camera_oblique": {"location": [ox, oy, cz], "rotation": [self.paper_pitch_oblique, yaw_n, 0.0]},
            "intrinsics": {"fx": fx, "fy": fx, "cx": self.paper_width / 2.0,
                           "cy": self.paper_height / 2.0, "width": self.paper_width, "height": self.paper_height},
            "camera_tags": ["top", "oblique"],
            "camera_mode": "legacy",
        })
        self.state.paper_crossing_loc = [cloc.x, cloc.y, cloc.z]
        self.state.paper_init_capture(cfg, os.path.join(self.state.out_dir, "paper_frames"))
        self._paper_cameras = []
        for tag, tf in (("top", top_tf), ("oblique", obl_tf)):
            bp = bp_lib.find("sensor.camera.rgb")
            bp.set_attribute("image_size_x", str(self.paper_width))
            bp.set_attribute("image_size_y", str(self.paper_height))
            bp.set_attribute("fov", str(self.paper_fov))
            bp.set_attribute("sensor_tick", "0.0")
            for attr, val in (("motion_blur_intensity", "0.0"),
                              ("lens_k", "0.0"), ("lens_kcube", "0.0")):
                try:
                    if bp.has_attribute(attr):
                        bp.set_attribute(attr, val)
                except Exception:
                    pass
            cam = world.spawn_actor(bp, tf)
            cam.listen(self.state.paper_camera_cb(tag))
            self._paper_cameras.append(cam)
        self._paper_cameras = list(self._paper_cameras)
        _log("PAPER cameras spawned: top={} oblique={} center=({:.3f},{:.3f}) yaw={:.3f} h={:.1f} fov={:.1f}".format(
            [cx, cy, cz], [ox, oy, cz], cx, cy, yaw_n, self.paper_height_m, self.paper_fov))

    def _initialize_actors(self, config):
        try:
            town = CarlaDataProvider.get_world().get_map().name.split("/")[-1]
        except Exception:
            town = None
        cross_wp = self._crossing_waypoint()
        cross_tf = cross_wp.transform
        self._crossing_loc = cross_tf.location
        right = cross_tf.get_right_vector()
        self._crossing_right = right
        bp_lib = CarlaDataProvider.get_world().get_blueprint_library()

        self.state.geom = {
            "town": town,
            "crossing": [round(cross_tf.location.x, 2),
                         round(cross_tf.location.y, 2)],
            "crossing_yaw": round(cross_tf.rotation.yaw, 1),
            "crossing_road_id": cross_wp.road_id,
            "crossing_lane_id": cross_wp.lane_id,
            "crossing_ahead_m": self.crossing_ahead,
            "walker_start_off_m": self.walker_start_off,
            "walker_end_off_m": self.walker_end_off,
            "occluder_before_m": self.occluder_before,
        }

        # Parked SUV in the real parking lane, on the road surface. Its nose is
        # placed `occluder_nose` metres before the crossing line, and the
        # pedestrian waits just past that nose on the walkable strip, so the
        # sight line from LEAD's front camera passes through the vehicle.
        if self.occluder_enabled:
            park_wp = self._find_parking_waypoint(cross_wp)
            if park_wp is None:
                raise ValueError("GhostPedestrianV12: no parking/shoulder lane")
            pt = park_wp.transform
            occ_bp = bp_lib.find("vehicle.nissan.patrol")
            if occ_bp is None:
                occ_bp = bp_lib.filter("vehicle.*suv*")[0]
            occ_bp.set_attribute("role_name", "gp4_occluder")
            occluder = CarlaDataProvider.request_new_actor(
                occ_bp.id, carla.Transform(
                    carla.Location(pt.location.x, pt.location.y,
                                   pt.location.z),
                    carla.Rotation(0, pt.rotation.yaw, 0)))
            if occluder is None:
                raise ValueError("GhostPedestrianV12: occluder spawn failed")
            occluder.set_simulate_physics(False)
            # Re-place on the road surface with the nose rule (map-derived
            # lateral offset, vehicle-derived longitudinal offset).
            right_c = cross_tf.get_right_vector()
            fwd_c = cross_tf.get_forward_vector()
            lat_off = ((pt.location.x - cross_tf.location.x) * right_c.x
                       + (pt.location.y - cross_tf.location.y) * right_c.y)
            bb = occluder.bounding_box
            back = bb.extent.x + self.occluder_nose
            occ_x = cross_tf.location.x + right_c.x * lat_off - fwd_c.x * back
            occ_y = cross_tf.location.y + right_c.y * lat_off - fwd_c.y * back
            occluder.set_transform(carla.Transform(
                carla.Location(occ_x, occ_y, pt.location.z),
                carla.Rotation(0, cross_tf.rotation.yaw, 0)))
            self.other_actors.append(occluder)
            self._occluder = occluder
            self.state.geom["occluder"] = {
                "x": round(occ_x, 2), "y": round(occ_y, 2),
                "yaw": round(cross_tf.rotation.yaw, 1),
                "lane_type": str(park_wp.lane_type),
                "blueprint": occ_bp.id,
                "length_m": round(bb.extent.x * 2, 2),
                "width_m": round(bb.extent.y * 2, 2),
                "height_m": round(bb.extent.z * 2, 2),
                "bbox_bottom_z": round(pt.location.z + bb.location.z
                                       - bb.extent.z, 3),
                "road_z": round(pt.location.z, 3),
                "nose_gap_m": self.occluder_nose,
            }
            _log("occluder {} at ({:.2f},{:.2f}) yaw={:.1f} lane={} "
                 "nose_gap={:.2f}".format(
                     occ_bp.id, occ_x, occ_y, cross_tf.rotation.yaw,
                     park_wp.lane_type, self.occluder_nose))

        # Pedestrian: find a free spawn behind the occluder on the far side.
        world = CarlaDataProvider.get_world()
        if self.walker_enabled:
            _walkers = bp_lib.filter("walker.pedestrian.*")
            try:
                walker_bp = bp_lib.find(self.walker_blueprint)
            except Exception:
                walker_bp = _walkers[0] if _walkers else bp_lib.filter(
                    "walker.*")[0]
            walker_bp.set_attribute("role_name", "gp4_walker")
            ground = cross_tf.location.z
            chosen = None
            for s_off in (0.0, 1.0, -1.0, 2.0, -2.0):
                base_wp = self._wmap.get_waypoint(
                    _advance(cross_tf.location, cross_tf.get_forward_vector(),
                             s_off), project_to_road=True,
                    lane_type=carla.LaneType.Driving)
                b = base_wp.transform
                r = b.get_right_vector()
                walk_yaw = math.degrees(math.atan2(-r.y, -r.x))
                for off in (self.walker_start_off, self.walker_start_off - 0.3,
                            self.walker_start_off + 0.3,
                            self.walker_start_off - 0.6):
                    start = carla.Location(
                        b.location.x + r.x * off, b.location.y + r.y * off,
                        ground + 0.94)
                    try:
                        walker = world.spawn_actor(
                            walker_bp, carla.Transform(
                                start, carla.Rotation(0, walk_yaw, 0)))
                    except Exception:
                        walker = None
                    if walker is not None:
                        chosen = (walker, start, b, r, off, s_off, walk_yaw)
                        break
                if chosen:
                    break
            if not chosen:
                raise ValueError("GhostPedestrianV12: walker spawn failed")
            self.state.geom["walker_spawn_fallback"] = bool(
                chosen and (abs(chosen[4] - self.walker_start_off) > 1e-6
                            or abs(chosen[5]) > 1e-6))
            walker, start, b, r, off, s_off, walk_yaw = chosen
            try:
                walker.set_simulate_physics(True)
            except Exception:
                pass
            # The actor transform is a placeholder until the next world tick,
            # so derive the walk line from the requested spawn location.
            end = carla.Location(
                b.location.x + r.x * self.walker_end_off,
                b.location.y + r.y * self.walker_end_off,
                start.z)
            self.other_actors.append(walker)
            self._walker = walker
            self._walker_start = start
            self._walker_end = end
            self._walker_walk_yaw = walk_yaw
            self.state.geom["walker"] = {
                "start": [round(start.x, 2), round(start.y, 2)],
                "end": [round(end.x, 2), round(end.y, 2)],
                "start_off_m": off, "s_offset_m": s_off,
                "walk_yaw": round(walk_yaw, 1),
                "blueprint": walker_bp.id,
                "walk_distance_m": round(_flat_dist(start, end), 2),
            }
            _log("walker at ({:.2f},{:.2f})->({:.2f},{:.2f}) off={:.1f} "
                 "dist={:.2f}m".format(
                     start.x, start.y, end.x, end.y, off,
                     _flat_dist(start, end)))

        # Cameras + collision sensor (kept out of other_actors).
        # The primary view is LEAD's *actual* front camera pose (rgb_2:
        # (0.25, 0, 2.25), 384x384, fov 60), so the video shows what the model
        # really gets, not a proxy. top/chase are extra observation views.
        # Experiments (save_frames=0) spawn no extra camera at all: rendering
        # them costs VRAM and destabilises the headless renderer.
        world = CarlaDataProvider.get_world()
        ego = self.ego_vehicles[0]
        if self.save_frames:
            lead_bp = bp_lib.find("sensor.camera.rgb")
            lead_bp.set_attribute("image_size_x", "384")
            lead_bp.set_attribute("image_size_y", "384")
            lead_bp.set_attribute("fov", str(int(LEAD_CAM_FOV)))
            lead_bp.set_attribute("sensor_tick", "0.0")
            lead_tf = carla.Transform(
                carla.Location(*LEAD_CAM_POS), carla.Rotation(0, 0, 0))
            self._camera = world.spawn_actor(lead_bp, lead_tf, attach_to=ego)
            self._camera.listen(self.state.camera_cb("lead"))
            self._cameras.append(self._camera)
            if self.save_top:
                top_bp = bp_lib.find("sensor.camera.rgb")
                top_bp.set_attribute("image_size_x", "800")
                top_bp.set_attribute("image_size_y", "450")
                top_bp.set_attribute("fov", "100")
                top_bp.set_attribute("sensor_tick", "0.0")
                top_tf = carla.Transform(carla.Location(-6.0, 0.0, 18.0),
                                         carla.Rotation(-70, 0, 0))
                self._camera_top = world.spawn_actor(top_bp, top_tf,
                                                     attach_to=ego)
                self._camera_top.listen(self.state.camera_cb("top"))
                self._cameras.append(self._camera_top)
            if self.save_chase:
                chase_bp = bp_lib.find("sensor.camera.rgb")
                chase_bp.set_attribute("image_size_x", "960")
                chase_bp.set_attribute("image_size_y", "540")
                chase_bp.set_attribute("fov", "80")
                chase_bp.set_attribute("sensor_tick", "0.0")
                chase_tf = carla.Transform(carla.Location(-8.0, 0.0, 4.0),
                                           carla.Rotation(-12, 0, 0))
                self._camera_chase = world.spawn_actor(chase_bp, chase_tf,
                                                       attach_to=ego)
                self._camera_chase.listen(self.state.camera_cb("chase"))
                self._cameras.append(self._camera_chase)
        col_bp = bp_lib.find("sensor.other.collision")
        self._collision_sensor = world.spawn_actor(
            col_bp, carla.Transform(), attach_to=ego)
        self._collision_sensor.listen(self.state.collision_cb)
        if self.paper_capture:
            self._setup_paper_capture(cross_tf, ego, world, bp_lib)
            self.state.paper_walker = self._walker
            self.state.paper_occluder = self._occluder

    def _create_behavior(self):
        root = py_trees.composites.Parallel(
            name="GhostPedestrianV12",
            policy=py_trees.common.ParallelPolicy.SUCCESS_ON_ONE)
        # Backstop only: all normal endings go through the sequence.
        root.add_child(GhostTimeout(120.0, name="ScenarioGuardTimeout"))
        if self.oracle_mode:
            # diagnostic only (empty in all formal runs): force a full stop
            root.add_child(OracleBrake(
                self.state, self.ego_vehicles[0], self.oracle_mode,
                brake=self.oracle_brake, delay=self.oracle_delay))
        seq = py_trees.composites.Sequence(name="V12Sequence")
        if self.walker_enabled:
            seq.add_child(WarmupHandover(
                self.state, self.ego_vehicles[0], self.vref, self.t_approach,
                self.delta_t, self.tp))
            seq.add_child(ReleaseAtTime(
                self.state, self.ego_vehicles[0], self._walker,
                self._crossing_loc, self.walker_speed))
            move = py_trees.composites.Parallel(
                name="CrossAndPass",
                policy=py_trees.common.ParallelPolicy.SUCCESS_ON_ONE)
            move.add_child(WalkerControlBehavior(
                self.state, self._walker, self._walker_start,
                self._walker_end, self.walker_speed,
                walk_yaw=self._walker_walk_yaw, never_succeed=True))
            wait = py_trees.composites.Parallel(
                name="WaitEnd",
                policy=py_trees.common.ParallelPolicy.SUCCESS_ON_ONE)
            wait.add_child(EgoCleared(
                self.state, self.ego_vehicles[0], self._crossing_loc))
            wait.add_child(AnyCollisionTrigger(self.state))
            wait.add_child(PhaseTimeout(self.state, 25.0))
            move.add_child(wait)
            seq.add_child(move)
            seq.add_child(ActorDestroy(self._walker, name="DestroyWalker"))
        seq.add_child(Finalize(self.state,
                               [self._camera, self._collision_sensor]
                               + self._cameras[1:]
                               + list(getattr(self, "_paper_cameras", []))))
        seq.add_child(WaitForever())
        # RecordMetrics ticks after the sequence, so applied_* is the control
        # that actually reached the vehicle (governor or model).
        root.add_child(seq)
        root.add_child(RecordMetrics(
            self.state, self.ego_vehicles[0], self._walker, self._camera,
            self._occluder, self._crossing_loc, self._crossing_right))
        return root

    def _create_test_criteria(self):
        return []

    def _stop_sensors(self):
        for s in self._cameras + [self._collision_sensor] + list(getattr(self, "_paper_cameras", [])):
            if s is None:
                continue
            try:
                s.stop()
            except Exception:
                pass

    def __del__(self):
        try:
            self.state.dump()
        except Exception:
            pass
        try:
            self.remove_all_actors()
        except Exception:
            pass
