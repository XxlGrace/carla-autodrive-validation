#!/usr/bin/env python3
"""V7 first-batch manifest: B1-B4 + C candidates, 20 repeats per point-model.
Updated first-batch budget 920; one LEAD C cross-section point equals B1_LEAD_01
and is reused rather than duplicated -> 900 new runs (440 B + 460 C)."""
import csv, os, sys, collections
REPO="/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
NIGHT=REPO+"/ghost_pedestrian_v6night"
sys.path.insert(0, NIGHT+"/scripts")
import v6night_lib as L
ROOT="/home/lab2439/Work/XXL/v7_runs"
OUT=REPO+"/ghost_pedestrian_v7/configs"
REPEATS=20
ALLOWED_VP={1.0,1.5,1.75,2.0,2.25,2.5,3.0}

def add_task(tasks, task_id, group, model, v, vp, dt, reason, endpoints="", alias_of=""):
    assert round(float(vp),5) in ALLOWED_VP, (task_id, vp)
    tasks.append({"task":task_id,"group":group,"model":model,
                  "v":"%.5f"%float(v),"vp":"%.5f"%float(vp),"dt":"%+.5f"%float(dt),
                  "reason":reason,"endpoints":endpoints,"alias_of":alias_of})

def main():
    tasks=[]
    # B1 time non-monotonic candidate, v=7.5 vp=1.5
    for i,dt in enumerate([-0.75,-0.25,1.75]):
        for m in ("lead","vad"):
            add_task(tasks,"B1_%s_%02d"%(m.upper(),i+1),"B1",m,7.5,1.5,dt,
                     "B1 time non-monotonic candidate dt=%+.2f; formal B1 comparison n=20"%dt,
                     "comparison point")
    # B2 speed local mutation vp=1.5 dt=-1
    for i,v in enumerate([7.53125,7.56250]):
        for m in ("lead","vad"):
            add_task(tasks,"B2_%s_%02d"%(m.upper(),i+1),"B2",m,v,1.5,-1.0,
                     "B2 speed mutation point v=%.5f; formal B2 comparison n=20"%v,
                     "speed boundary")
    # B3 time-window boundary v=7.5 vp=1.5
    for i,dt in enumerate([-0.625,-0.375,1.625]):
        for m in ("lead","vad"):
            add_task(tasks,"B3_%s_%02d"%(m.upper(),i+1),"B3",m,7.5,1.5,dt,
                     "B3 time-window boundary dt=%+.3f; screen/resolve with n=20"%dt,
                     "window boundary")
    # B4 high-failure path midpoint vp=2 dt=+0.5
    for i,v in enumerate([6.25,6.75,7.25]):
        for m in ("lead","vad"):
            add_task(tasks,"B4_%s_%02d"%(m.upper(),i+1),"B4",m,v,2.0,0.5,
                     "B4 midpoint between original high-failure path points v=%.2f"%v,
                     "path midpoint")
    # C boundary midpoints
    lead_bnd=[
      (7.75,1.5,-1.0,"H-L edge axis v: (7.5,1.5,-1)H-(8,1.5,-1)L diff=1.0"),
      (7.5,1.75,0.5,"H-L edge axis vp: (7.5,1.5,0.5)L-(7.5,2,0.5)H diff=1.0"),
      (7.5,3.0,0.75,"H-L edge axis dt: (7.5,3,0.5)H-(7.5,3,1)L diff=1.0"),
      (7.75,1.5,0.5,"H-L edge axis v: (7.5,1.5,0.5)L-(8,1.5,0.5)H diff=1.0 (4th, covers remaining high-diff)")]
    vad_bnd=[
      (6.0,2.5,-0.25,"H-L edge axis dt: (6,2.5,-0.5)L-(6,2.5,0)H diff=1.0"),
      (7.0,1.5,-0.75,"H-L edge axis dt: (7,1.5,-1)L-(7,1.5,-0.5)H diff=0.8"),
      (6.5,1.5,-0.75,"H-L edge axis dt: (6.5,1.5,-1)L-(6.5,1.5,-0.5)H diff=0.6"),
      (5.75,2.0,0.0,"H-U fallback axis v: (5.5,2,0)U-(6,2,0)H diff=1.0; covers v axis")]
    for i,(v,vp,dt,reason) in enumerate(lead_bnd,1):
        add_task(tasks,"C_BND_LEAD_%02d"%i,"C_boundary","lead",v,vp,dt,reason,"H-L/H-U edge")
    for i,(v,vp,dt,reason) in enumerate(vad_bnd,1):
        add_task(tasks,"C_BND_VAD_%02d"%i,"C_boundary","vad",v,vp,dt,reason,"H-L/H-U edge")
    # C bridge/bottleneck U
    lead_br=[
      (5.5,2.0,0.0,"only U on shortest possible-graph path connecting isolated H (5.5,2,0.5) to main H component"),
      (7.0,1.5,0.0,"U with 3 H face-neighbours (p=0.20), possible bridge/route-switch candidate"),
      (6.0,1.5,-0.5,"U with 3 H face-neighbours (p=0.00), possible bridge"),
      (6.5,2.0,0.0,"U with 3 H face-neighbours (p=0.40), possible bridge/within-face uncertainty")]
    vad_br=[
      (7.0,1.0,1.0,"U with 4 H face-neighbours (p=0.40), highest-degree possible bridge"),
      (7.5,2.0,1.5,"U with 4 H face-neighbours (p=0.40), highest-degree possible bridge"),
      (5.5,1.5,1.0,"U with 3 H face-neighbours (p=0.40), boundary/bridge uncertainty"),
      (5.5,2.0,0.0,"U with 3 H face-neighbours (p=0.00), possible 3D shortcut/volume bridge")]
    for i,(v,vp,dt,reason) in enumerate(lead_br,1):
        add_task(tasks,"C_BR_LEAD_%02d"%i,"C_bridge","lead",v,vp,dt,reason,"U bottleneck/bridge")
    for i,(v,vp,dt,reason) in enumerate(vad_br,1):
        add_task(tasks,"C_BR_VAD_%02d"%i,"C_bridge","vad",v,vp,dt,reason,"U bottleneck/bridge")
    # C cross-section out-neighbours (2 orthogonal directions at strongest mutation)
    lead_cross=[
      (7.5,1.75,-1.0,"out-neighbour +0.25 vp at LEAD speed mutation high point (7.5,1.5,-1); orthogonal to v-edge"),
      (7.5,1.5,-0.75,"out-neighbour +0.25 dt at LEAD speed mutation high point (7.5,1.5,-1); equals B1_LEAD_01 -> reuse")]
    vad_cross=[
      (7.25,1.5,-0.5,"out-neighbour +0.25 v at VAD time mutation high point (7,1.5,-0.5); orthogonal to dt-edge"),
      (7.0,1.75,-0.5,"out-neighbour +0.25 vp at VAD time mutation high point (7,1.5,-0.5); orthogonal to dt-edge")]
    for i,(v,vp,dt,reason) in enumerate(lead_cross,1):
        add_task(tasks,"C_CROSS_LEAD_%02d"%i,"C_cross","lead",v,vp,dt,reason,"cross-section out-neighbour",
                 alias_of="B1_LEAD_03" if abs(dt+0.75)<1e-9 else "")
    for i,(v,vp,dt,reason) in enumerate(vad_cross,1):
        add_task(tasks,"C_CROSS_VAD_%02d"%i,"C_cross","vad",v,vp,dt,reason,"cross-section out-neighbour")
    # C model difference: same pair of coordinates for both models, H vs L diff=1.0, lexicographic
    for i,(v,vp,dt) in enumerate([(6.0,2.5,-0.5),(6.5,1.5,-1.0)],1):
        reason="model-diff H-L pair at same coord: LEAD H vs VAD L, probability diff=1.0; both models run same pair"
        for m in ("lead","vad"):
            add_task(tasks,"C_DIFF_%s_%02d"%(m.upper(),i),"C_diff",m,v,vp,dt,reason,"model difference")
    # verify duplicate coordinate per model and drop alias duplicates from dispatch
    seen={}; dispatch=[]; reused=[]
    for t in tasks:
        if t["alias_of"]:
            t["reused_task"]=t["alias_of"]; reused.append(t); continue
        key=(t["model"],round(float(t["v"]),5),round(float(t["vp"]),5),round(float(t["dt"]),5))
        if key in seen:
            raise SystemExit("duplicate coord %s %s"%(key,t["task"]))
        seen[key]=t["task"]; dispatch.append(t)
    # build manifest rows with unique global seeds 160000+
    rows=[]; seed=160000; run_idx=0
    for t in dispatch:
        for k in range(REPEATS):
            rid="v7_%s_r%02d_s%d"%(t["task"],k,seed)
            model=t["model"]; v=float(t["v"]); vp=float(t["vp"]); dt=float(t["dt"])
            out=os.path.join(ROOT,"runs",model,rid); os.makedirs(out,exist_ok=True)
            rp=os.path.join(ROOT,"routes",model,rid+".xml"); os.makedirs(os.path.dirname(rp),exist_ok=True)
            tp=L.TP[L.vp_key(vp)]
            open(rp,"w").write(L.build_xml("GP7_%s_%s"%(model,rid),out,vp,dt,v,tp,seed,3.0))
            keycfg="v1.2_scheme_d_b130736|%s|v=%.5f|dt=%+.5f|vp=%.5f|T=3.00000"%(model,v,dt,vp)
            rows.append({"task":t["task"],"group":t["group"],"model":model,
                "logical_repeat":k,"attempt":0,"kind":"v7","batch":"v7",
                "route_xml":rp,"out_dir":out,"run_id":rid,"seed":seed,"repeat":k,
                "carla_version":"0.9.16","variable":"vref","target_value":"%.5f"%v,
                "v_target":"%.5f"%v,"delta_t_target":"%+.5f"%dt,"vp":"%.5f"%vp,
                "tp":"%.5f"%tp,"t_approach":"3.00000","config_key":keycfg,
                "reason":t["reason"],"endpoints":t["endpoints"]})
            seed+=1; run_idx+=1
    fields=["task","group","model","v_target","vp","delta_t_target","logical_repeat","repeat",
            "seed","run_id","tp","route_xml","out_dir","carla_version","variable","target_value",
            "t_approach","config_key","reason","endpoints","kind","batch","attempt"]
    os.makedirs(OUT,exist_ok=True)
    with open(OUT+"/v7_all.csv","w",newline="") as fh:
        w=csv.DictWriter(fh,fieldnames=fields); w.writeheader(); w.writerows(rows)
    with open(OUT+"/v7_candidate_selection.csv","w",newline="") as fh:
        keys=["task","group","model","v","vp","dt","reason","endpoints","alias_of","reused_task"]
        w=csv.DictWriter(fh,fieldnames=keys,extrasaction="ignore"); w.writeheader()
        for t in tasks: w.writerow(t)
    # greedy balance shards by estimated runtime
    est={"vad":195.0,"lead":55.0}
    loads=[0.0,0.0,0.0]; shards=[[],[],[]]
    # group rows by task so shards get full task blocks, assign each task block
    by_task=collections.OrderedDict()
    for r in rows: by_task.setdefault(r["task"],[]).append(r)
    for task,rs in sorted(by_task.items(),key=lambda kv:(-est[kv[1][0]["model"]],kv[0])):
        k=min(range(3),key=lambda i:loads[i])
        shards[k].extend(rs); loads[k]+=len(rs)*est[rs[0]["model"]]
    for k,sh in enumerate(shards):
        with open(OUT+"/v7_shard%d.csv"%k,"w",newline="") as fh:
            w=csv.DictWriter(fh,fieldnames=fields); w.writeheader(); w.writerows(sh)
        print("shard",k,"rows",len(sh),"est_s",round(loads[k]),"models",dict(collections.Counter(x["model"] for x in sh)))
    # smoke manifest: one LEAD fine B2 and one VAD B3 boundary (different models/workers)
    smoke=[r for r in rows if r["task"]=="B2_LEAD_01" and r["logical_repeat"]==0][:1] + [r for r in rows if r["task"]=="B3_VAD_01" and r["logical_repeat"]==0][:1]
    with open(OUT+"/v7_smoke.csv","w",newline="") as fh:
        w=csv.DictWriter(fh,fieldnames=fields); w.writeheader(); w.writerows(smoke)
    print("tasks",len(dispatch),"reused",[(t["task"],t["alias_of"]) for t in reused],
          "runs",len(rows),"points_total",len(tasks),"seeds",rows[0]["seed"],rows[-1]["seed"])
    print("by group",dict(collections.Counter((r["group"],r["model"]) for r in rows)))
if __name__=="__main__": main()
