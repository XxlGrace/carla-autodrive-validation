#!/usr/bin/env python3
"""P1 physical-contact validation analysis (3D state, both collision sensors, videos)."""
import csv, json, math, os, sys, collections, statistics as st
REPO="/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
NIGHT=REPO+"/ghost_pedestrian_v6night"
ROOT="/home/lab2439/Work/XXL/v6p1_runs"
RES=NIGHT+"/p1_contact_audit/results"
sys.path.insert(0, NIGHT+"/scripts")
import p0_offline_audit as P0
import night_ttc as T

def fnum(x,d=None):
    try: return float(x)
    except Exception: return d

def main():
    os.makedirs(RES,exist_ok=True)
    rows=list(csv.DictReader(open(NIGHT+"/p1_contact_audit/manifests/p1_all.csv")))
    out=[]; events=[]
    for m in rows:
        od=m["out_dir"]; sp=os.path.join(od,"summary.json")
        rec={"task":m["task"],"group":"P1","model":m["model"],"v":m["v_target"],"vp":m["vp"],
             "dt":m["delta_t_target"],"repeat":m["repeat"],"seed":m["seed"],"run_id":m["run_id"],
             "out_dir":od,"summary_ok":0,"termination_reason":"","collision_pedestrian_ego_sensor":0,
             "n_events_ego_sensor":0,"n_events_walker_sensor":0,"n_events_any":0,
             "events_other_types":"","video_top":"","video_side":""}
        for tag,fn in (("top","video_top.mp4"),("side","video_side.mp4")):
            p=os.path.join(od,fn)
            rec["video_"+tag]=("%d" % os.path.getsize(p)) if os.path.exists(p) and os.path.getsize(p)>0 else ""
        if not os.path.exists(sp):
            out.append(rec); continue
        try: s=json.load(open(sp))
        except Exception: out.append(rec); continue
        if s.get("status")!="final":
            out.append(rec); continue
        rec["summary_ok"]=1
        rec["termination_reason"]=s.get("termination_reason","")
        ce=s.get("collision_events")
        if ce is None:
            cp=os.path.join(od,"collisions.jsonl")
            ce=[json.loads(x) for x in open(cp) if x.strip()] if os.path.exists(cp) else []
        eg=[x for x in ce if x.get("sensor_side")=="ego"]
        wk=[x for x in ce if x.get("sensor_side")=="walker"]
        rec["collision_pedestrian_ego_sensor"]=int(bool(s.get("collision_pedestrian")))
        rec["n_events_ego_sensor"]=len(eg); rec["n_events_walker_sensor"]=len(wk); rec["n_events_any"]=len(ce)
        rec["events_other_types"]="|".join(sorted(set(str(x.get("other")) for x in ce)))
        for x in ce:
            events.append({"run_id":m["run_id"],"model":m["model"],"v":m["v_target"],"vp":m["vp"],
                           "dt":m["delta_t_target"],"repeat":m["repeat"],"sensor_side":x.get("sensor_side"),
                           "t":x.get("t"),"frame":x.get("frame"),"actor_id":x.get("actor_id"),
                           "actor_type":x.get("actor_type"),"other_id":x.get("other_id"),
                           "other":x.get("other"),"impulse_x":x.get("impulse_x"),
                           "impulse_y":x.get("impulse_y"),"impulse_z":x.get("impulse_z"),
                           "impulse":x.get("impulse"),"ego_x":x.get("ego_x"),"ego_y":x.get("ego_y"),
                           "ego_z":x.get("ego_z"),"walker_x":x.get("walker_x"),"walker_y":x.get("walker_y"),
                           "walker_z":x.get("walker_z")})
        # ext data
        ext=[json.loads(x) for x in open(os.path.join(od,"trace_ext.jsonl")) if x.strip()]
        trace=[json.loads(x) for x in open(os.path.join(od,"trace.jsonl")) if x.strip()]
        # assign local quadrant to each collision event using nearest ext frame
        qcols=set()
        for x in ce:
            t_ev=fnum(x.get("t"))
            if t_ev is None or not ext: continue
            fr=min(ext,key=lambda e:abs(fnum(e.get("t"),-999)-t_ev))
            yy=math.radians(fnum(fr.get("ego_yaw_deg"),0.0)); cs,sn=math.cos(yy),math.sin(yy)
            dx=fnum(fr.get("walker_bbox_cx"),0.0)-fnum(fr.get("ego_bbox_cx"),0.0)
            dy=fnum(fr.get("walker_bbox_cy"),0.0)-fnum(fr.get("ego_bbox_cy"),0.0)
            lx=dx*cs+dy*sn; ly=-dx*sn+dy*cs
            q=("front" if lx>0 else "rear")+"_"+("right" if ly>0 else "left")
            qcols.add(q)
            for ev in events:
                if ev["run_id"]==m["run_id"] and ev["t"]==x.get("t") and ev["sensor_side"]==x.get("sensor_side"):
                    ev["local_lx"]=round(lx,4); ev["local_ly"]=round(ly,4); ev["quadrant"]=q
        rec["collision_quadrants"]="|".join(sorted(qcols))
        th=fnum(s.get("t_handover_s"),0.0)
        geom=s.get("geometry") or {}
        yaw0=math.radians(fnum(s.get("yaw_at_handover_deg"),0.0))
        wyaw=math.radians(fnum((geom.get("walker") or {}).get("walk_yaw"),fnum(geom.get("crossing_yaw"),0.0)))
        ost,_,_,_,_,_,_,_,_=P0.offline_frames(trace,th,yaw0,wyaw)
        # circle first/last using offline primary
        circ=[x["t"] for x in ost if x["wx"] is not None and x["clr_circle"]<=0]
        t_c_first=circ[0] if circ else None; t_c_last=circ[-1] if circ else None
        # exact bbox overlap on reference ext, plus z overlap
        bf=[]; min_z_overlap=None; max_z_overlap=None; z_at_first=None
        for e in ext:
            t=fnum(e.get("t"),-1.0)
            if t<th-1e-9: continue
            yaw_e=math.radians(fnum(e.get("ego_yaw_deg"),0.0)); yaw_w=math.radians(fnum(e.get("walker_yaw_deg"),0.0))
            ep=P0.corners(fnum(e.get("ego_bbox_cx"),0.0),fnum(e.get("ego_bbox_cy"),0.0),yaw_e,
                          fnum(e.get("ego_bbox_hl"),2.4462),fnum(e.get("ego_bbox_hw"),0.9184))
            wp=P0.corners(fnum(e.get("walker_bbox_cx"),0.0),fnum(e.get("walker_bbox_cy"),0.0),yaw_w,
                          fnum(e.get("walker_bbox_hl"),0.1877),fnum(e.get("walker_bbox_hw"),0.1877))
            pen=P0.interval_overlap_pen(ep,wp)
            ez=fnum(e.get("ego_bbox_cz")); ehz=fnum(e.get("ego_bbox_hz"),0.7451)
            wz=fnum(e.get("walker_bbox_cz")); whz=fnum(e.get("walker_bbox_hz"),0.93)
            zov = (min(ez+ehz,wz+whz)-max(ez-ehz,wz-whz)) if (ez is not None and wz is not None) else None
            if pen>0:
                cs,sn=math.cos(yaw_e),math.sin(yaw_e)
                dx=fnum(e.get("walker_bbox_cx"),0.0)-fnum(e.get("ego_bbox_cx"),0.0)
                dy=fnum(e.get("walker_bbox_cy"),0.0)-fnum(e.get("ego_bbox_cy"),0.0)
                lx=dx*cs+dy*sn; ly=-dx*sn+dy*cs
                bf.append({"t":t,"pen":pen,"lx":lx,"ly":ly,"zov":zov})
                if zov is not None:
                    min_z_overlap=zov if min_z_overlap is None else min(min_z_overlap,zov)
                    max_z_overlap=zov if max_z_overlap is None else max(max_z_overlap,zov)
                    if z_at_first is None: z_at_first=zov
        t_b_first=bf[0]["t"] if bf else None; t_b_last=bf[-1]["t"] if bf else None
        rec["exact_bbox_overlap_any"]=int(bool(bf))
        rec["n_exact_bbox_overlap_frames"]=len(bf)
        rec["t_first_circle_overlap"]=("%.3f"%t_c_first) if t_c_first is not None else ""
        rec["t_first_exact_bbox_overlap"]=("%.3f"%t_b_first) if t_b_first is not None else ""
        rec["t_last_exact_bbox_overlap"]=("%.3f"%t_b_last) if t_b_last is not None else ""
        rec["circle_first_vs_bbox_delay_s"]=round(t_c_first-t_b_first,3) if (t_c_first is not None and t_b_first is not None) else ""
        if bf:
            rec["quadrant_first_exact_bbox"]=("front" if bf[0]["lx"]>0 else "rear")+"_" + ("right" if bf[0]["ly"]>0 else "left")
            rec["first_bbox_lx"]=round(bf[0]["lx"],4); rec["first_bbox_ly"]=round(bf[0]["ly"],4)
            rec["max_exact_bbox_penetration_mm"]=round(1000*max(x["pen"] for x in bf),2)
        else:
            rec["quadrant_first_exact_bbox"]=""; rec["first_bbox_lx"]=""; rec["first_bbox_ly"]=""; rec["max_exact_bbox_penetration_mm"]=""
        rec["z_overlap_at_first_mm"]=round(1000*z_at_first,2) if z_at_first is not None else ""
        rec["z_overlap_min_mm"]=round(1000*min_z_overlap,2) if min_z_overlap is not None else ""
        rec["z_overlap_max_mm"]=round(1000*max_z_overlap,2) if max_z_overlap is not None else ""
        # min 3D gap/overlap z for all interaction frames
        # walker anomaly phase-resolved relative to baseline
        trf=[]
        for x in trace:
            t=fnum(x.get("t"),-1.0)
            if t<th-1e-9 or x.get("walker_x") is None or x.get("walker_y") is None: continue
            if not bool(x.get("released", x.get("pedestrian_released", False))): continue
            trf.append((t,fnum(x.get("walker_x")),fnum(x.get("walker_y"))))
        steps=[]
        for i in range(1,len(trf)):
            t0,x0,y0=trf[i-1]; t1,x1,y1=trf[i]
            if t1>t0: steps.append({"t":t1,"vx":(x1-x0)/(t1-t0),"vy":(y1-y0)/(t1-t0)})
        a_start=t_b_first if bf else t_c_first; a_end=t_b_last if bf else t_c_last
        if a_start is not None:
            pre_steps=[z for z in steps if a_start-0.5-1e-9<=z["t"]<a_start-1e-9]
            if len(pre_steps)<3: pre_steps=[z for z in steps if z["t"]<a_start-1e-9][-12:]
            plo=a_start-0.5
        else:
            pre_steps=steps[-12:]; plo=pre_steps[0]["t"] if pre_steps else -1e9
        if pre_steps:
            bvx=st.median(z["vx"] for z in pre_steps); bvy=st.median(z["vy"] for z in pre_steps)
        else:
            vp=fnum(m["vp"],0.0); bvx,bvy=vp*math.cos(wyaw),vp*math.sin(wyaw)
        bs=math.hypot(bvx,bvy); thr=max(0.35,0.25*bs)
        pm={"pre":(0.0,None),"during":(0.0,None),"post":(0.0,None)}
        for z in steps:
            t=z["t"]; err=math.hypot(z["vx"]-bvx,z["vy"]-bvy)
            if a_start is None: ph="pre" if t>=plo else None
            elif t<a_start-1e-9: ph="pre" if t>=plo else None
            elif t<=a_end+1e-9: ph="during"
            elif t<=a_end+0.5+1e-9: ph="post"
            else: ph=None
            if ph and err>pm[ph][0]: pm[ph]=(err,t)
        flags={ph:int(pm[ph][0]>thr+1e-9 and pm[ph][1] is not None) for ph in pm}
        rec.update({"baseline_speed":round(bs,4),"anomaly_threshold_mps":round(thr,4),
                    "residual_pre_max":round(pm["pre"][0],4),"residual_during_max":round(pm["during"][0],4),
                    "residual_post_max":round(pm["post"][0],4),"anomaly_pre":flags["pre"],
                    "anomaly_during":flags["during"],"anomaly_post":flags["post"],
                    "post_residual_lag_after_bbox_end_s": round(pm["post"][1]-a_end,3) if (flags["post"] and pm["post"][1] is not None and a_end is not None) else ""})
        # walker speed controls
        ext_rel=[e for e in ext if e.get("released") and e.get("t",0)>=th-1e-9 and e.get("walker_vx") is not None]
        rec["walker_speed_max_act"]=round(max(math.hypot(fnum(e.get("walker_vx"),0.0),fnum(e.get("walker_vy"),0.0)) for e in ext_rel),3) if ext_rel else ""
        rec["walker_cmd_speed_values"]="|".join(sorted(set(str(e.get("walker_cmd")) for e in ext_rel if e.get("walker_cmd") is not None)))
        rec["has_3d_fields"]=int(all(k in (ext[len(ext)//2] if ext else {}) for k in ("ego_z","ego_vz","ego_ax","ego_roll_deg","walker_z","walker_ax","walker_pitch_deg","ego_bbox_cz","walker_bbox_cz")))
        out.append(rec)
    # write per-run and events
    if out:
        with open(RES+"/p1_runs.csv","w",newline="") as fh:
            w=csv.DictWriter(fh,fieldnames=list(out[0].keys())); w.writeheader(); w.writerows(out)
    if events:
        with open(RES+"/p1_collisions.csv","w",newline="") as fh:
            w=csv.DictWriter(fh,fieldnames=list(events[0].keys())); w.writeheader(); w.writerows(events)
    else:
        open(RES+"/p1_collisions.csv","w").write("")
    # aggregates by config
    groups=collections.defaultdict(list)
    for r in out:
        if r["summary_ok"]==1: groups[(r["model"],r["v"],r["vp"],r["dt"])].append(r)
    agg=[]
    for key,rs in sorted(groups.items()):
        def cnt(fn): return sum(1 for r in rs if fn(r))
        agg.append({"model":key[0],"v":key[1],"vp":key[2],"dt":key[3],"n":len(rs),
                    "ego_sensor_collision":cnt(lambda r:r["collision_pedestrian_ego_sensor"]==1),
                    "walker_sensor_events_runs":cnt(lambda r:r["n_events_walker_sensor"]>0),
                    "any_sensor_event_runs":cnt(lambda r:r["n_events_any"]>0),
                    "exact_bbox_overlap_runs":cnt(lambda r:r["exact_bbox_overlap_any"]==1),
                    "post_anomaly_runs":cnt(lambda r:r["anomaly_post"]==1),
                    "quadrants":json.dumps(dict(collections.Counter(r["quadrant_first_exact_bbox"] for r in rs if r["exact_bbox_overlap_any"]==1)))})
    with open(RES+"/p1_configs.csv","w",newline="") as fh:
        if agg:
            w=csv.DictWriter(fh,fieldnames=list(agg[0].keys())); w.writeheader(); w.writerows(agg)
    summ={"n_manifest":len(rows),"n_summary_ok":sum(1 for r in out if r["summary_ok"]==1),
          "n_valid_3d":sum(1 for r in out if r.get("has_3d_fields")==1),
          "n_video_top":sum(1 for r in out if r["video_top"]!=""),"n_video_side":sum(1 for r in out if r["video_side"]!=""),
          "n_ego_sensor_collision":sum(1 for r in out if r.get("collision_pedestrian_ego_sensor")==1),
          "n_runs_walker_sensor_events":sum(1 for r in out if r.get("n_events_walker_sensor",0)>0),
          "n_runs_any_sensor_event":sum(1 for r in out if r.get("n_events_any",0)>0),
          "n_events_total":len(events),
          "events_by_sensor":dict(collections.Counter(e["sensor_side"] for e in events)),
          "collision_quadrants":dict(collections.Counter(q for r in out for q in (r.get("collision_quadrants","").split("|") if r.get("collision_quadrants") else []))),
          "post_anomaly_quadrants":dict(collections.Counter(r.get("quadrant_first_exact_bbox") for r in out if r.get("anomaly_post")==1)),
          "exact_bbox_quadrants":dict(collections.Counter(r.get("quadrant_first_exact_bbox") for r in out if r.get("exact_bbox_overlap_any")==1)),
          "collision_vs_post": {str(k):v for k,v in collections.Counter((r.get("collision_pedestrian_ego_sensor"), r.get("anomaly_post")) for r in out if r.get("summary_ok")==1).items()},
          "n_exact_bbox_overlap_runs":sum(1 for r in out if r.get("exact_bbox_overlap_any")==1),
          "n_post_anomaly_runs":sum(1 for r in out if r.get("anomaly_post")==1),
          "quadrants_exact_bbox":dict(collections.Counter(r.get("quadrant_first_exact_bbox") for r in out if r.get("exact_bbox_overlap_any")==1)),
          "z_overlap_at_first_mm_median":st.median([r["z_overlap_at_first_mm"] for r in out if r.get("z_overlap_at_first_mm","")!=""]) if any(r.get("z_overlap_at_first_mm","")!="" for r in out) else None,
          "z_overlap_min_mm":min([r["z_overlap_min_mm"] for r in out if r.get("z_overlap_min_mm","")!=""], default=None),
          "z_overlap_max_mm":max([r["z_overlap_max_mm"] for r in out if r.get("z_overlap_max_mm","")!=""], default=None),
          "agg":agg,"runs":out,"events":events}
    json.dump(summ,open(RES+"/p1_summary.json","w"),indent=1,default=str)
    print(json.dumps({k:v for k,v in summ.items() if k not in ("agg","runs","events")},indent=1))
    for a in agg: print(a)
if __name__=="__main__": main()
