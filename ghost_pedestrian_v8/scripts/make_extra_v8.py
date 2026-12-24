#!/usr/bin/env python3
"""Generate V8 extra manifests: retry missing/invalid slots to n=20, conditional B2/C2 routes, key-U followup.
Seed ranges: retry 186000+, conditional 188000+, keyU 190000+.
Usage:
  make_extra_v8.py retry --ledger results/run_ledger_v8.csv --out configs/v8_retry.csv --seed-start 186000
  make_extra_v8.py cond --spec 'B2:6.125,-0.875;...' ...  (or --coords-file specs.json)
  make_extra_v8.py keyu --spec 'C_BR:lead:5.5,2,0|...' --out configs/v8_keyu.csv --seed-start 190000
"""
import argparse, csv, os, sys, collections, json, math
HERE=os.path.dirname(os.path.abspath(__file__))
REPO="/home/lab2439/Work/XXL/repo/carla-autodrive-validation"; V8=REPO+"/ghost_pedestrian_v8"
sys.path.insert(0,HERE); sys.path.insert(0,REPO+"/ghost_pedestrian_v6night/scripts")
import v6night_lib as L
ROOT="/home/lab2439/Work/XXL/v8_runs"
FIELDS=["task","group","groups","model","v_target","vp","delta_t_target","logical_repeat","repeat","attempt",
        "kind","batch","phase","retry_of","run_id","seed","tp","route_xml","out_dir","carla_version","variable",
        "target_value","t_approach","config_key","reason","endpoints"]
def read_csv(p):
    with open(p,newline="") as fh: return list(csv.DictReader(fh))
def wilson(k,n,z=1.96):
    if n<=0: return (float('nan'),float('nan'))
    p=k/n; d=1+z*z/n; c=(p+z*z/(2*n))/d; h=z*math.sqrt(p*(1-p)/n+z*z/(4*n*n))/d
    return max(0,c-h),min(1,c+h)
def mkrow(group, model, v, vp, dt, k, seed, phase, batch, retry_of="", attempt=0, task_override=""):
    code="v%.3f_vp%.3f_dt%+.3f"%(v,vp,dt)
    rid="v8_%s_%s_%s_r%02d_s%d"%(group,model,code,k,seed)
    out=os.path.join(ROOT,"runs",model,rid); rp=os.path.join(ROOT,"routes",model,rid+".xml")
    os.makedirs(out,exist_ok=True); os.makedirs(os.path.dirname(rp),exist_ok=True)
    tp=L.TP[L.vp_key(vp)]
    open(rp,"w").write(L.build_xml("GP8_%s_%s"%(model,rid),out,vp,dt,v,tp,seed,3.0))
    keycfg="v1.2_scheme_d_b130736|%s|v=%.5f|dt=%+.5f|vp=%.5f|T=3.00000"%(model,v,dt,vp)
    return {"task":task_override or ("%s_%s_%s"%(group,model,code)),"group":group,"groups":group,"model":model,
            "v_target":"%.5f"%v,"vp":"%.5f"%vp,"delta_t_target":"%+.5f"%dt,"logical_repeat":k,"repeat":k,
            "attempt":attempt,"kind":"v8","batch":batch,"phase":phase,"retry_of":retry_of,"run_id":rid,"seed":seed,
            "tp":"%.5f"%tp,"route_xml":rp,"out_dir":out,"carla_version":"0.9.16","variable":"vref","target_value":"%.5f"%v,
            "t_approach":"3.00000","config_key":keycfg,"reason":"V8 %s"%phase,"endpoints":""}
def write(rows,out):
    with open(out,"w",newline="") as fh:
        w=csv.DictWriter(fh,fieldnames=FIELDS); w.writeheader(); w.writerows(rows)
    print("wrote",out,len(rows),"rows")
def main():
    ap=argparse.ArgumentParser(); ap.add_argument("mode",choices=["retry","cond","keyu"]); ap.add_argument("--ledger",required=True)
    ap.add_argument("--out",required=True); ap.add_argument("--seed-start",type=int,required=True)
    ap.add_argument("--spec",default=""); ap.add_argument("--target-valid",type=int,default=20)
    args=ap.parse_args()
    led=read_csv(args.ledger)
    points=[r for r in read_csv(V8+"/configs/v8_points.csv")]
    rows=[]; seed=args.seed_start
    if args.mode=="retry":
        # count valid non-keyU rows per model+coord (phase main/retry/cond_route)
        valid=collections.Counter(); attempts=collections.Counter()
        for r in led:
            if r.get("phase")=="keyU_followup": continue
            key=(r["model"],round(float(r["v_target"]),5),round(float(r["vp"]),5),round(float(r["delta_t_target"]),5))
            attempts[key]+=1
            if r.get("count_valid")=="1": valid[key]+=1
        # main points + any cond points from ledger
        coords={}
        for p in points:
            k=(round(float(p["v_target"]),5),round(float(p["vp"]),5),round(float(p["delta_t_target"]),5))
            coords[k]={"group":p["group"],"groups":p["groups"]}
        for r in led:
            k=(round(float(r["v_target"]),5),round(float(r["vp"]),5),round(float(r["delta_t_target"]),5))
            if k not in coords: coords[k]={"group":r.get("group","extra"),"groups":r.get("groups",r.get("group","extra"))}
        for k,meta in sorted(coords.items()):
            for model in ("lead","vad"):
                key=(model,)+k; have=valid.get(key,0); need=max(0,args.target_valid-have)
                if need==0: continue
                group=meta["group"]
                for j in range(need):
                    rows.append(mkrow(group,model,k[0],k[1],k[2],have+j,seed,"retry","v8_retry",
                                      retry_of="missing_or_invalid_slot",attempt=attempts.get(key,0)+j)); seed+=1
    elif args.mode=="cond":
        # spec string "B2:lead,vad:coords...;C2_dt+0.25:..." simpler: --spec JSON file? use json in spec if starts with { else lines task:group:model:coords
        # Accept JSON string: [{"group":"B2","coords":[[6.125,-0.875],...],"models":["lead","vad"],"vp":1.5},...]
        spec=json.loads(args.spec)
        for item in spec:
            group=item["group"]; models=item.get("models",["lead","vad"]); vp=item["vp"]
            for model in models:
                for sub in item["lines"]:
                    for (v,dt) in sub["coords"]:
                        for k in range(item.get("repeats",20)):
                            rows.append(mkrow(group,model,v,vp,dt,k,seed,"cond_route","v8_cond")); seed+=1
    else:  # keyu
        spec=json.loads(args.spec)
        for item in spec:
            group=item.get("group","KEYU"); model=item["model"]; v,vp,dt=item["coord"]; need=item.get("repeats",40)
            for j in range(need):
                rows.append(mkrow(group,model,v,vp,dt,20+j,seed,"keyU_followup","v8_keyu")); seed+=1
    write(rows,args.out)
    print("seeds",args.seed_start,seed-1)
if __name__=="__main__": main()
