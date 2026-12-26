#!/usr/bin/env python3
"""Assemble V9 audit JSON: switch environment, trials, formal verification, screenshots."""
import argparse, csv, hashlib, json, os

def sha(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--repo", default="/home/breddy/v8work/push_repo/ghost_pedestrian_v9_bg_ablation")
    ap.add_argument("--deploy", default="/home/lab2439/Work/XXL/v9_eval")
    ap.add_argument("--runs", default="/home/lab2439/Work/XXL/v9_runs")
    a = ap.parse_args()
    V9 = a.repo
    # trial rows
    trials = []
    tp = os.path.join(V9, "results", "trials_attempts.csv")
    if os.path.exists(tp):
        trials = list(csv.DictReader(open(tp)))
    analysis = {}
    apath = os.path.join(V9, "results", "analysis_summary.json")
    if os.path.exists(apath):
        analysis = json.load(open(apath))
    shots = []
    smp = os.path.join(V9, "audit", "trials", "shots", "screenshot_manifest.json")
    if os.path.exists(smp):
        shots = json.load(open(smp))
    # hashes of deployed switch files (if accessible locally)
    deployed = {}
    dh = os.path.join(V9, "audit", "deployed_evaluator_hashes.txt")
    if not os.path.isdir(a.deploy) and os.path.exists(dh):
        for line in open(dh):
            parts = line.strip().split()
            if len(parts) == 2:
                deployed[parts[1].lstrip("./")] = {"deployed_relative_path": parts[1], "sha256": parts[0]}
    for rel in [
        "bench2drive/leaderboard/leaderboard/leaderboard_evaluator.py",
        "bench2drive/leaderboard/leaderboard/scenarios/route_scenario.py",
        "bench2drive/leaderboard/leaderboard/scenarios/scenario_manager.py",
        "bench2drive/scenario_runner/srunner/scenarios/background_activity.py",
        "bench2drive/scenario_runner/srunner/scenarios/ghost_pedestrian_v12.py",
        "lead/src/lead/__main__.py",
        "lead/3rd_party/leaderboard/standard/leaderboard/leaderboard/leaderboard_evaluator.py",
        "lead/3rd_party/leaderboard/standard/leaderboard/leaderboard/scenarios/route_scenario.py",
        "lead/3rd_party/leaderboard/standard/leaderboard/leaderboard/scenarios/scenario_manager.py",
        "lead/3rd_party/leaderboard/standard/scenario_runner/srunner/scenarios/background_activity.py",
        "lead/3rd_party/leaderboard/standard/scenario_runner/srunner/scenarios/ghost_pedestrian_v12.py",
    ]:
        p = os.path.join(a.deploy, rel)
        if os.path.exists(p):
            deployed[rel] = {"path": p, "sha256": sha(p)}
    out = {
        "version": "V9_bg_ablation_phase1",
        "created": "2026-12-26",
        "original_data_policy": "V7/V8 scripts, configs, ledgers and raw data read-only; V9 in independent dir",
        "switch_interface": "--background-mode default|off (passed to both copied evaluator trees; env V9_BACKGROUND_MODE)",
        "deployed_evaluator_hashes": deployed,
        "trial_rows": trials,
        "trials_attempt_count": len(trials),
        "trial_all_valid": all(r.get("count_valid") == "1" for r in trials),
        "trial_screenshots": shots,
        "formal_background_summary": analysis.get("background", {}),
        "static_parked_mesh_note": (
            "Town05_Opt has no entry in leaderboard/utils/parked_vehicles.py; "
            "ON default branch logged parked_spawn_call_default with available_slots=0 and spawned 0 meshes; "
            "OFF skipped the call chain (parked_spawn_loop_skipped=1) and spawned 0 meshes; "
            "per-frame static.prop.mesh count was 0 in both conditions."
        ),
    }
    outp = os.path.join(V9, "audit", "background_verification.json")
    os.makedirs(os.path.dirname(outp), exist_ok=True)
    with open(outp, "w") as fh:
        json.dump(out, fh, indent=2)
    print("wrote", outp)

if __name__ == "__main__":
    main()
