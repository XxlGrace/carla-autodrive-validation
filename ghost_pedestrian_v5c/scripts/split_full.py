import csv, os
B = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation/ghost_pedestrian_v5c/configs"
rows = list(csv.DictReader(open(B + "/v5c_full.csv")))
order = {"c1": 0, "c3a": 1, "c3b": 1, "c2": 2, "c4a": 3, "c4b": 4,
         "c5": 5, "c4c": 6}
def key(r):
    s = r["run_id"].split("_")[1]
    return (order.get(s, 9), r["run_id"])
for m in ("vad", "lead"):
    rs = sorted([r for r in rows if r["model"] == m], key=key)
    with open(B + "/v5c_%s.csv" % m, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader(); w.writerows(rs)
    print(m, len(rs))
