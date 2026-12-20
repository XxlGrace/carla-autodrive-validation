#!/usr/bin/env python3
"""V7 readback/quality audit and raw inventory."""
import csv, json, os, glob, hashlib, collections, math
REPO="/home/lab2439/Work/XXL/repo/carla-autodrive-validation"; V7=REPO+"/ghost_pedestrian_v7"; RES=V7+"/results"
ROOT="/home/lab2439/Work/XXL/v7_runs"
led=list(csv.DictReader(open(RES+"/run_ledger_v7.csv")))
man={}
for f in ("v7_all.csv","v7_topup.csv","v7_followup.csv","v7_followup2.csv"):
    for r in csv.DictReader(open(V7+"/configs/"+f)):
        man[r["run_id"]]=r
bad_cfg=[]; bad_seed=[]; missing_files=[]; nonempty_frames=0; sizes=0; rows=[]
def f5(x): return "%.5f"%float(x)
for r in led:
    rid=r["run_id"]; m=man.get(rid)
    if not m: missing_files.append(rid+":manifest_missing"); continue
    od=r["out_dir"]
    # target/XML readback
    if (r["route_xml_vref"]!=f5(m["v_target"]) or r["route_xml_vp"]!=f5(m["vp"]) or
        abs(float(r["route_xml_dt"])-float(m["delta_t_target"]))>1e-9 or r["route_xml_seed"]!=m["seed"]):
        bad_cfg.append((rid,r["route_xml_vref"],r["route_xml_vp"],r["route_xml_dt"],r["route_xml_seed"],m["v_target"],m["vp"],m["delta_t_target"],m["seed"]))
    if r["seed"]!=m["seed"]: bad_seed.append(rid)
    if r["count_valid"]=="1":
        if r["vref_cmd_mps"] and abs(float(r["vref_cmd_mps"])-float(m["v_target"]))>1e-6: bad_cfg.append((rid,"summary_vref",r["vref_cmd_mps"],m["v_target"]))
        if r["delta_t_target_s"] and abs(float(r["delta_t_target_s"])-float(m["delta_t_target"]))>1e-6: bad_cfg.append((rid,"summary_dt",r["delta_t_target_s"],m["delta_t_target"]))
        if r["walker_speed_mps"] and abs(float(r["walker_speed_mps"])-float(m["vp"]))>1e-6: bad_cfg.append((rid,"summary_vp",r["walker_speed_mps"],m["vp"]))
    for fn in ("summary.json","trace.jsonl","trace_ext.jsonl"):
        p=os.path.join(od,fn)
        if not os.path.exists(p) or os.path.getsize(p)==0:
            if not (fn=="summary.json" and r["summary_ok"]=="0" and not os.path.exists(p)):
                missing_files.append(rid+":"+fn)
    fm=os.path.join(od,"frames_manifest.jsonl")
    if os.path.exists(fm) and os.path.getsize(fm)>0: nonempty_frames+=1
    # sha + bytes of key files
    rec={"task":r["task"],"model":r["model"],"run_id":rid,"seed":r["seed"],"count_valid":r["count_valid"],"out_dir":od}
    for fn in ("summary.json","trace.jsonl","trace_ext.jsonl"):
        p=os.path.join(od,fn)
        if os.path.exists(p):
            rec[fn+"_bytes"]=os.path.getsize(p)
            h=hashlib.sha256(open(p,"rb").read()).hexdigest()
            rec[fn+"_sha256"]=h; sizes+=rec[fn+"_bytes"]
        else:
            rec[fn+"_bytes"]=""; rec[fn+"_sha256"]=""
    rows.append(rec)
with open(RES+"/raw_inventory_v7.csv","w",newline="") as fh:
    w=csv.DictWriter(fh,fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
valid=[r for r in led if r["count_valid"]=="1"]
def cnt(field,val): return sum(1 for r in valid if r.get(field)==val)
audit={
 "ledger_rows":len(led),"valid":len(valid),"invalid_retained":len(led)-len(valid),
 "invalid_rows":[{"run_id":r["run_id"],"task":r["task"],"invalid_reason":r["invalid_reason"],"out_dir":r["out_dir"]} for r in led if r["count_valid"]!="1"],
 "bad_xml_summary_targets":len(bad_cfg),"bad_seeds":len(bad_seed),"missing_or_empty_files":missing_files[:20],
 "runs_with_nonempty_frames":nonempty_frames,
 "task_count":len(set(r["task"] for r in valid)),
 "task_min_valid":min(collections.Counter(r["task"] for r in valid).values()),
 "task_max_valid":max(collections.Counter(r["task"] for r in valid).values()),
 "tasks_gt20": {k:v for k,v in collections.Counter(r["task"] for r in valid).items() if v>20},
 "collision_pedestrian_runs":sum(int(r["collision_pedestrian"]) for r in valid),
 "near_miss_circle_runs":sum(int(r["near_miss_circle"]) for r in valid),
 "near_miss_rect_runs":sum(int(r["near_miss_rect"]) for r in valid),
 "circle_rect_run_failure_diff":sum(int(r["rect_vs_circle_diff_failure"] or 0) for r in valid),
 "trace_vs_ext_circle_agree":sum(1 for r in valid if r["ttc_agree"]=="1"),
 "trace_vs_ext_circle_disagree":sum(1 for r in valid if r["ttc_agree"]=="0"),
 "near_threshold_runs_0p9_1p1":sum(1 for r in valid if r["near_threshold"]=="1"),
 "termination_reasons":dict(collections.Counter(r["termination_reason"] for r in valid)),
 "raw_key_file_bytes":sizes,
 "raw_runs_dirs": len(glob.glob(ROOT+"/runs/*/*")),
 "figures_png": len(glob.glob(RES+"/figures/*.png")), "figures_pdf": len(glob.glob(RES+"/figures/*.pdf")),
}
json.dump(audit,open(RES+"/quality_audit_v7.json","w"),indent=1)
print(json.dumps({k:audit[k] for k in ("ledger_rows","valid","invalid_retained","bad_xml_summary_targets","bad_seeds","missing_or_empty_files","runs_with_nonempty_frames","task_count","task_min_valid","task_max_valid","tasks_gt20","collision_pedestrian_runs","near_miss_circle_runs","near_miss_rect_runs","circle_rect_run_failure_diff","trace_vs_ext_circle_agree","trace_vs_ext_circle_disagree","near_threshold_runs_0p9_1p1","termination_reasons","raw_key_file_bytes","raw_runs_dirs")},indent=1))
