import csv
B="/home/lab2439/Work/XXL/repo/carla-autodrive-validation/ghost_pedestrian_v5_3d/configs"
R=list(csv.DictReader(open(B+"/v5all_rest.csv")))
for m in ("lead","vad"):
    rows=[r for r in R if r["model"]==m]
    with open("%s/v5_%s_rest.csv"%(B,m),"w",newline="") as fh:
        w=csv.DictWriter(fh,fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
    print(m,len(rows))
