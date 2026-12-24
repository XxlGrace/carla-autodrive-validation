#!/usr/bin/env python3
"""V8 readback/quality audit and raw inventory."""
import csv, json, os, glob, hashlib, collections, math
REPO="/home/lab2439/Work/XXL/repo/carla-autodrive-validation"; V8=REPO+"/ghost_pedestrian_v8"; RES=V8+"/results"
ROOT="/home/lab2439/Work/XXL/v8_runs"
led=list(csv.DictReader(open(RES+"/run_ledger_v8.csv")))
man={}
for fn in ("v8_ledger_manifest.csv","v8_all.csv","v8_retry.csv","v8_retry2.csv","v8_cond.csv","v8_keyu.csv","v8_keyu_retry.csv"):
    p=V8+"/configs/"+fn
    if os.path.exists(p):
        for r in csv.DictReader(open(p)): man[r["run_id"]]=r
def f5(x): return "%.5f"%float(x)
def wilson(k,n,z=1.96):
    p=k/n; d=1+z*z/n; c=(p+z*z/(2*n))/d; h=z*math.sqrt(p*(1-p)/n+z*z/(4*n*n))/d
    return max(0,c-h),min(1,c+h)
def lab(k,n):
    lo,hi=wilson(k,n); return 'H' if lo>=.2 else ('L' if hi<.2 else 'U')
bad_cfg=[]; bad_seed=[]; missing=[]; nonempty_frames=0; rows=[]; sizes=0
for r in led:
    rid=r["run_id"]; m=man.get(rid)
    if not m: missing.append(rid+":manifest_missing"); continue
    od=r["out_dir"]
    if (r["route_xml_vref"]!=f5(m["v_target"]) or r["route_xml_vp"]!=f5(m["vp"]) or
        abs(float(r["route_xml_dt"])-float(m["delta_t_target"]))>1e-9 or r["route_xml_seed"]!=m["seed"]):
        bad_cfg.append(rid)
    if r["seed"]!=m["seed"]: bad_seed.append(rid)
    if r["count_valid"]=="1":
        if r["vref_cmd_mps"] and abs(float(r["vref_cmd_mps"])-float(m["v_target"]))>1e-6: bad_cfg.append(rid+":vref")
        if r["delta_t_target_s"] and abs(float(r["delta_t_target_s"])-float(m["delta_t_target"]))>1e-6: bad_cfg.append(rid+":dt")
        if r["walker_speed_mps"] and abs(float(r["walker_speed_mps"])-float(m["vp"]))>1e-6: bad_cfg.append(rid+":vp")
    if r["count_valid"]=="1":
        for fn in ("summary.json","trace.jsonl","trace_ext.jsonl"):
            p=os.path.join(od,fn)
            if not os.path.exists(p) or os.path.getsize(p)==0:
                missing.append(rid+":"+fn)
    fm=os.path.join(od,"frames_manifest.jsonl")
    if os.path.exists(fm) and os.path.getsize(fm)>0: nonempty_frames+=1
    rec={"task":r["task"],"group":r["group"],"model":r["model"],"run_id":rid,"seed":r["seed"],"phase":r["phase"],"count_valid":r["count_valid"],"out_dir":od}
    for fn in ("summary.json","trace.jsonl","trace_ext.jsonl"):
        p=os.path.join(od,fn)
        if os.path.exists(p):
            rec[fn+"_bytes"]=os.path.getsize(p); rec[fn+"_sha256"]=hashlib.sha256(open(p,"rb").read()).hexdigest(); sizes+=rec[fn+"_bytes"]
        else: rec[fn+"_bytes"]=""; rec[fn+"_sha256"]=""
    rows.append(rec)
with open(RES+"/raw_inventory_v8.csv","w",newline="") as fh:
    w=csv.DictWriter(fh,fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
valid=[r for r in led if r["count_valid"]=="1"]
# first-batch grouping (main/retry/cond)
agg=collections.defaultdict(list); app=collections.defaultdict(list)
for r in led:
    if r["count_valid"]!="1": continue
    key=(r["model"],round(float(r["v_target"]),5),round(float(r["vp"]),5),round(float(r["delta_t_target"]),5))
    (app if r["phase"]=="keyU_followup" else agg)[key].append(r)
main_coords=set()
for p in csv.DictReader(open(V8+"/configs/v8_points.csv")):
    main_coords.add((round(float(p["v_target"]),5),round(float(p["vp"]),5),round(float(p["delta_t_target"]),5)))
main_expected={(m,)+c for c in main_coords for m in ("lead","vad")}
bad_n=[k for k in main_expected if len(agg.get(k,[]))!=20]
viol=[]; labels_map={}
for k,rs in agg.items():
    n=len(rs); kC=sum(int(r["C_collision"]) for r in rs); kF=sum(int(r["F_joint"]) for r in rs); kT=sum(int(r["T_only_ttc"]) for r in rs)
    if not (kF>=kC and kF==kC+kT): viol.append((k,"kF=kC+kT",kC,kF,kT))
    lc,lf=lab(kC,n),lab(kF,n)
    if lc=='H' and lf!='H': viol.append((k,"C_H_not_F_H",kC,n,kF,n))
    labels_map[k]=(kC,n,kF,n,lc,lf)
audit={
 "ledger_rows":len(led),"valid":len(valid),"invalid_retained":len(led)-len(valid),
 "invalid_rows":[{"run_id":r["run_id"],"task":r["task"],"phase":r["phase"],"invalid_reason":r["invalid_reason"]} for r in led if r["count_valid"]!="1"],
 "bad_xml_summary_targets":len(bad_cfg),"bad_seeds":len(bad_seed),"missing_or_empty_files":missing[:30],
 "runs_with_nonempty_frames":nonempty_frames,
 "phase_counts":dict(collections.Counter(r["phase"] for r in valid)),
 "main_model_coord_expected":len(main_expected),"main_model_coord_with_20_valid":len(main_expected)-len(bad_n),
 "main_incomplete":["%s|%.3f|%.3f|%+.3f|n=%d"%(k[0],k[1],k[2],k[3],len(agg.get(k,[]))) for k in sorted(bad_n)][:30],
 "self_check_violations":viol,
 "collision_runs":sum(int(r["C_collision"]) for r in valid),
 "ttc_only_runs":sum(int(r["T_only_ttc"]) for r in valid),
 "joint_failure_runs":sum(int(r["F_joint"]) for r in valid),
 "termination_reasons":dict(collections.Counter(r["termination_reason"] for r in valid)),
 "raw_key_file_bytes":sizes,"raw_runs_dirs":len(glob.glob(ROOT+"/runs/*/*")),
}
json.dump(audit,open(RES+"/quality_audit_v8.json","w"),indent=1)
print(json.dumps({k:audit[k] for k in ("ledger_rows","valid","invalid_retained","bad_xml_summary_targets","bad_seeds","missing_or_empty_files","runs_with_nonempty_frames","phase_counts","main_model_coord_expected","main_model_coord_with_20_valid","main_incomplete","self_check_violations","collision_runs","ttc_only_runs","joint_failure_runs","termination_reasons","raw_key_file_bytes","raw_runs_dirs")},indent=1))
