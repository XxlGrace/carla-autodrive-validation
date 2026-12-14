import csv, json, os
B = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/ghost_pedestrian_v5_3d"
rows = list(csv.DictReader(open(B + "/configs/v5_vad_rest.csv")))
left = []
for r in rows:
    p = os.path.join(r["out_dir"], "summary.json")
    done = False
    if os.path.exists(p):
        try:
            s = json.load(open(p))
            done = (s.get("status") == "final"
                    and s.get("termination_reason") != "technical_invalid")
        except Exception:
            done = False
    if not done:
        left.append(r)
with open(B + "/configs/v5_vad_left.csv", "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
    w.writeheader(); w.writerows(left)
print("vad rest", len(rows), "left", len(left))
