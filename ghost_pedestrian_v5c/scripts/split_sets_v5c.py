import csv, os
B = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/ghost_pedestrian_v5c"
R = B + "/results"
runs = {r["run_id"]: r for r in csv.DictReader(open(R + "/all_v5c_runs.csv"))}
dirs = {
    "c2": "global_refinement",
    "c3a": "vad_phase_refinement",
    "c3b": "vad_phase_extension",
    "c3c": "vad_phase_extension",
    "c4a": "lead_local_refinement",
    "c4b": "lead_local_refinement",
    "c4c": "connectivity_validation",
    "c5": "model_comparison",
    "c1": "fix",
}
for setname, sub in dirs.items():
    ids = [r["run_id"] for r in csv.DictReader(open(B + "/configs/%s.csv" % setname))]
    rows = [runs[i] for i in ids if i in runs]
    d = os.path.join(R, sub)
    os.makedirs(d, exist_ok=True)
    if rows:
        with open(os.path.join(d, setname + "_runs.csv"), "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
            w.writeheader(); w.writerows(rows)
    print(setname, sub, len(rows), sum(1 for r in rows if r["valid"] == "1"))
