import csv, os
B = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/ghost_pedestrian_v5_3d"
R = B + "/results"
runs = {r["run_id"]: r for r in csv.DictReader(open(R + "/v5all_runs.csv"))}
for setname, man in (("pilot", "pilot"), ("v5a1", "v5a1"), ("v5a2", "v5a2")):
    ids = [r["run_id"] for r in csv.DictReader(open(B + "/configs/%s.csv" % man))]
    rows = [runs[i] for i in ids if i in runs]
    d = os.path.join(R, setname)
    os.makedirs(d, exist_ok=True)
    if rows:
        with open(os.path.join(d, setname + "_runs.csv"), "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
            w.writeheader(); w.writerows(rows)
        with open(os.path.join(d, setname + "_manifest.csv"), "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
            w.writeheader(); w.writerows(rows)
    print(setname, len(rows),
          sum(1 for r in rows if r["valid"] == "1"))
