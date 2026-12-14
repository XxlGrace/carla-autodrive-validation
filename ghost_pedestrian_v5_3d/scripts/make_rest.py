import csv
B="/home/lab2439/Work/XXL/repo/carla-autodrive-validation/ghost_pedestrian_v5_3d/configs"
pilot={r["run_id"] for r in csv.DictReader(open(B+"/pilot.csv"))}
for name in ("v5all","v5a1","v5a2"):
    rows=[r for r in csv.DictReader(open("%s/%s.csv"%(B,name))) if r["run_id"] not in pilot]
    with open("%s/%s_rest.csv"%(B,name),"w",newline="") as fh:
        w=csv.DictWriter(fh,fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
    print(name,"rest",len(rows))
