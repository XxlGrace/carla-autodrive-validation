#!/usr/bin/env python3
"""Boundary tests required for the V9 paper TTC scorer."""
import json, math, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from ttc import ttc_ego_ped, ttc_rect_circle, INF
import score_v9 as S

out = []

def rec(name, ok, detail):
    out.append({"test": name, "ok": bool(ok), "detail": detail})

# 1. initial overlap -> TTC 0 -> failure
v = ttc_ego_ped(0, 0, 0.0, 5.0, 0.0, 0.0, 0.0, 0.0, 0.0)
res = S.score_frames([{"t": 0.0, "frame": 1, "ego_bbox_cx": 0, "ego_bbox_cy": 0,
                       "ego_yaw_deg": 0, "ego_vx": 5, "ego_vy": 0,
                       "walker_bbox_cx": 0, "walker_bbox_cy": 0,
                       "walker_vx": 0, "walker_vy": 0}], 0.0)
rec("initial_overlap", v == 0.0 and res["min_ttc"] == 0.0 and res["failure_ttc"] == 1,
    {"ttc": v, "min_ttc": res["min_ttc"], "failure": res["failure_ttc"]})

# 2. no future intersection -> inf -> not failure
v = ttc_ego_ped(0, 0, 0.0, 5.0, 0.0, 100.0, 50.0, 0.0, 1.0)
res = S.score_frames([{"t": 0.0, "frame": 1, "ego_bbox_cx": 0, "ego_bbox_cy": 0,
                       "ego_yaw_deg": 0, "ego_vx": 0, "ego_vy": 0,
                       "walker_bbox_cx": 100, "walker_bbox_cy": 50,
                       "walker_vx": 0, "walker_vy": 1}], 0.0)
rec("no_future_intersection", math.isinf(v) and math.isinf(res["min_ttc"]) and res["failure_ttc"] == 0,
    {"ttc": str(v), "min_ttc": str(res["min_ttc"]), "failure": res["failure_ttc"]})

# 3. threshold exactly 1.0 -> not failure; just below -> failure; just above -> not failure
v_exact = ttc_rect_circle(2.0, 0.0, -1.0, 0.0, 1.0, 1.0, 0.0)
exact_fail = int(v_exact < S.THRESH)
below_fail = int(0.999999999 < S.THRESH)
above_fail = int(1.000000001 < S.THRESH)
rec("threshold_exactly_1s", v_exact == 1.0 and exact_fail == 0 and below_fail == 1 and above_fail == 0,
    {"ttc_exact": v_exact, "exact_failure": exact_fail,
     "below_failure": below_fail, "above_failure": above_fail})
# also through score_frames with a real geometry frame whose exact face TTC is 1.0
hl, hw, r = 2.4462, 0.9184, 0.2654
dx0 = hl + r + 10.0  # ego frame: circle ahead at dx0, relative vx=-10 -> reach face at t=1.0? dx0-(hl+r)=10 -> v=10 gives 1.0
v_pipe = ttc_rect_circle(dx0, 0.0, -10.0, 0.0, hl, hw, r)
res_exact = S.score_frames([{"t": 0.0, "frame": 1, "ego_bbox_cx": 0, "ego_bbox_cy": 0,
                             "ego_yaw_deg": 0, "ego_vx": 0, "ego_vy": 0,
                             "walker_bbox_cx": dx0, "walker_bbox_cy": 0,
                             "walker_vx": -10, "walker_vy": 0,
                             "ego_bbox_hl": hl, "ego_bbox_hw": hw}], 0.0)
rec("pipeline_exact_1s", v_pipe == 1.0 and res_exact["failure_ttc"] == 0,
    {"ttc": v_pipe, "failure": res_exact["failure_ttc"]})

# 4. missing required state must not be counted as safe
try:
    S.score_frames([{"t": 0.0, "frame": 1, "ego_bbox_cx": 0, "ego_bbox_cy": 0}], 0.0)
    missing_rejected = False
except Exception:
    missing_rejected = True
rec("missing_state_rejected", missing_rejected, {"rejected": missing_rejected})

# 5. only post-handover frames count
res_win = S.score_frames([
    {"t": 0.0, "frame": 1, "ego_bbox_cx": 0, "ego_bbox_cy": 0, "ego_yaw_deg": 0,
     "ego_vx": 5, "ego_vy": 0, "walker_bbox_cx": 0, "walker_bbox_cy": 0,
     "walker_vx": 0, "walker_vy": 0},
    {"t": 2.0, "frame": 2, "ego_bbox_cx": 0, "ego_bbox_cy": 0, "ego_yaw_deg": 0,
     "ego_vx": 5, "ego_vy": 0, "walker_bbox_cx": 100, "walker_bbox_cy": 50,
     "walker_vx": 0, "walker_vy": 0}], 1.0)
rec("post_handover_window", math.isinf(res_win["min_ttc"]) and res_win["failure_ttc"] == 0 and res_win["window_frames"] == 1,
    {"min_ttc": str(res_win["min_ttc"]), "failure": res_win["failure_ttc"], "frames": res_win["window_frames"]})

ok = all(x["ok"] for x in out)
print(json.dumps(out, indent=2))
outdir = sys.argv[1] if len(sys.argv) > 1 else None
if outdir:
    os.makedirs(outdir, exist_ok=True)
    with open(os.path.join(outdir, "ttc_boundary_tests.json"), "w") as fh:
        json.dump({"scorer": S.SCORER_VERSION, "geometry": {"ego_hl": S.EGO_HL, "ego_hw": S.EGO_HW, "ped_r": S.PED_R, "threshold": S.THRESH}, "tests": out, "all_ok": ok}, fh, indent=2)
assert ok, "boundary tests failed"
