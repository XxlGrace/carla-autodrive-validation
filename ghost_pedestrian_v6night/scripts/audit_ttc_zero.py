import csv,json,os,math,sys,collections,statistics as st
R="/home/lab2439/Work/XXL/repo/carla-autodrive-validation/ghost_pedestrian_v6night"; W="/home/lab2439/Work/XXL/v6night_runs"
sys.path.insert(0,R+"/scripts"); import night_ttc as T
# reuse geometry functions by exec from audit_penetration? copy minimal
def corners(cx,cy,yaw,hl,hw):
    cs,sn=math.cos(yaw),math.sin(yaw)
    return [(cx+cs*lx-sn*ly, cy+sn*lx+cs*ly) for lx,ly in ((hl,hw),(hl,-hw),(-hl,-hw),(-hl,hw))]
def axes(poly):
    out=[]
    for i in range(len(poly)):
        x1,y1=poly[i];x2,y2=poly[(i+1)%len(poly)];vx,vy=x2-x1,y2-y1;n=math.hypot(vx,vy);out.append((-vy/n,vx/n))
    return out
def sat_pen(p1,p2):
    best=1e9
    for ax,ay in axes(p1)+axes(p2):
        q1=[x*ax+y*ay for x,y in p1]; q2=[x*ax+y*ay for x,y in p2]
        ov=min(max(q1),max(q2))-max(min(q1),min(q2))
        if ov<=0: return 0.0
        best=min(best,ov)
    return best
def seg_pt(p,a,b):
    vx=b[0]-a[0];vy=b[1]-a[1];l2=vx*vx+vy*vy
    t=0 if l2<1e-18 else max(0,min(1,((p[0]-a[0])*vx+(p[1]-a[1])*vy)/l2))
    return math.hypot(p[0]-a[0]-t*vx,p[1]-a[1]-t*vy)
def seg_inter(a,b,c,d):
    def cr(o,p,q): return (p[0]-o[0])*(q[1]-o[1])-(p[1]-o[1])*(q[0]-o[0])
    d1=cr(c,d,a);d2=cr(c,d,b);d3=cr(a,b,c);d4=cr(a,b,d)
    if ((d1>0 and d2<0) or (d1<0 and d2>0)) and ((d3>0 and d4<0) or (d3<0 and d4>0)): return True
    def on(o,p,q): return abs(cr(o,p,q))<1e-12 and min(o[0],p[0])-1e-12<=q[0]<=max(o[0],p[0])+1e-12 and min(o[1],p[1])-1e-12<=q[1]<=max(o[1],p[1])+1e-12
    return on(c,d,a) or on(c,d,b) or on(a,b,c) or on(a,b,d)
def poly_dist(p1,p2):
    def pip(p,poly):
        x,y=p; ins=False; n=len(poly)
        for i in range(n):
            x1,y1=poly[i];x2,y2=poly[(i+1)%n]
            if ((y1>y)!=(y2>y)) and (x < (x2-x1)*(y-y1)/(y2-y1+1e-30)+x1): ins=not ins
        return ins
    if any(pip(p,p2) for p in p1) or any(pip(p,p1) for p in p2): return 0.0
    best=1e9
    for i in range(len(p1)):
        for j in range(len(p2)):
            a,b=p1[i],p1[(i+1)%len(p1)];c,d=p2[j],p2[(j+1)%len(p2)]
            if not seg_inter(a,b,c,d): best=min(best,seg_pt(a,c,d),seg_pt(b,c,d),seg_pt(c,a,b),seg_pt(d,a,b))
    return best
lg={r["run_id"]:r for r in csv.DictReader(open(R+"/results/run_ledger.csv")) if r["count_valid"]=="1"}
zrows=list(csv.DictReader(open(R+"/results/ttc_zero_audit.csv")))
out=[]
for z in zrows:
    rid=z["run_id"]; od=lg[rid]["out_dir"]
    s=json.load(open(od+"/summary.json")); th=float(s.get("t_handover_s") or 0.0)
    tr=[json.loads(x) for x in open(od+"/trace.jsonl") if x.strip()]
    ext=[json.loads(x) for x in open(od+"/trace_ext.jsonl") if x.strip()]
    emap={round(e["t"],5):e for e in ext}
    # max penetration / min gap and overlap frame coords
    maxpen=0.0; maxpen_info=None; mingap=1e9
    for e in ext:
        if e["t"]<th-1e-9: continue
        yaw=math.radians(e["ego_yaw_deg"]); ep=corners(e["ego_bbox_cx"],e["ego_bbox_cy"],yaw,T.EGO_HL,T.EGO_HW)
        wp=corners(e["walker_bbox_cx"],e["walker_bbox_cy"],math.radians(e["walker_yaw_deg"]),e["walker_bbox_hl"],e["walker_bbox_hw"])
        pen=sat_pen(ep,wp)
        if pen>0:
            if pen>maxpen:
                cs,sn=math.cos(yaw),math.sin(yaw); dx=e["walker_bbox_cx"]-e["ego_bbox_cx"]; dy=e["walker_bbox_cy"]-e["ego_bbox_cy"]
                maxpen=pen; maxpen_info=(e["t"],dx*cs+dy*sn,-dx*sn+dy*cs)
        else: mingap=min(mingap,poly_dist(ep,wp))
    # walker bump detection after release: speed spike >2.3 or |dy|>0.02 within 0.4s after first overlap
    t0=float(z["t_first_overlap"]); bump=False; maxspd=0; maxdy=0; tbump=None
    prev=None
    for r in tr:
        if not r.get("released") or r.get("walker_x") is None:
            prev=r; continue
        if prev is not None and r["t"]>prev["t"] and abs(r["t"]-t0)<=0.45:
            sp=abs(r["walker_x"]-prev["walker_x"])/(r["t"]-prev["t"])
            dy=abs(r["walker_y"]-prev["walker_y"])
            if sp>maxspd: maxspd=sp
            if dy>maxdy: maxdy=dy
            if (sp>2.3 or dy>0.02) and not bump:
                bump=True; tbump=r["t"]
        prev=r
    quad = ("front" if float(z["ego_lx"])>0 else "rear") + ("_lypos" if float(z["ego_ly"])>0 else "_lyneg")
    out.append({"run_id":rid,"task":z["task"],"group":z["group"],"model":z["model"],"v":z["v"],"vp":z["vp"],"dt":z["dt"],
                "quadrant_first_overlap":quad,"n_overlap_frames":z["n_overlap_frames"],
                "max_exact_bbox_penetration_mm":round(maxpen*1000,2),
                "max_pen_lx":round(maxpen_info[1],3) if maxpen_info else "",
                "max_pen_ly":round(maxpen_info[2],3) if maxpen_info else "",
                "min_exact_bbox_gap_mm":round(mingap*1000,2) if maxpen==0 else 0.0,
                "walker_bump_near_overlap":int(bump),"max_walker_speed_near_overlap":round(maxspd,3),
                "max_walker_y_jump_near_overlap":round(maxdy,4),"t_bump":tbump,
                "exact_bbox_overlap_any":int(maxpen>0),"ref_min_ttc_zero":1,"yaw_err_deg":z["yaw_err_off_minus_ref_deg"],
                "center_dist_at_first_overlap":z["center_dist_at_overlap"],
                "min_distance_m":z["min_distance_m"]})
print("N",len(out))
print("quadrants",collections.Counter(r["quadrant_first_overlap"] for r in out))
print("exact overlap",collections.Counter(r["exact_bbox_overlap_any"] for r in out))
print("bump",collections.Counter(r["walker_bump_near_overlap"] for r in out))
print("bump by exact overlap",collections.Counter((r["exact_bbox_overlap_any"],r["walker_bump_near_overlap"]) for r in out))
print("bump by quadrant",collections.Counter((r["quadrant_first_overlap"],r["walker_bump_near_overlap"]) for r in out))
for k in ["max_exact_bbox_penetration_mm","min_exact_bbox_gap_mm","max_walker_speed_near_overlap","max_walker_y_jump_near_overlap","center_dist_at_first_overlap","min_distance_m"]:
    vals=[float(r[k]) for r in out if r[k] not in ("",None)]
    print(k,"n",len(vals),"min/med/max",round(min(vals),3),round(st.median(vals),3),round(max(vals),3))
print("bump runs speed spike median",st.median([r["max_walker_speed_near_overlap"] for r in out if r["walker_bump_near_overlap"]]))
# collisions side stats
au=list(csv.DictReader(open(R+"/results/ttc_audit.csv")))
coll=[a for a in au if a["count_valid"]=="1" and a["collision"]=="1"]
def collision_geom(a):
    l=lg[a["run_id"]]; od=l["out_dir"]; s=json.load(open(od+"/summary.json")); ct=s["collisions_all"][0]["t"]
    tr=[json.loads(x) for x in open(od+"/trace.jsonl") if x.strip()]; ext={round(json.loads(x)["t"],5):json.loads(x) for x in open(od+"/trace_ext.jsonl") if x.strip()}
    cand=min(tr,key=lambda r:abs(r["t"]-ct)); t=round(cand["t"],5); e=ext.get(t)
    if not e: return None
    yaw=math.radians(e["ego_yaw_deg"]); cs,sn=math.cos(yaw),math.sin(yaw); dx=cand["walker_x"]-e["ego_bbox_cx"]; dy=cand["walker_y"]-e["ego_bbox_cy"]
    return dx*cs+dy*sn, -dx*sn+dy*cs
cg=[collision_geom(a) for a in coll]; cg=[x for x in cg if x]
print("coll n",len(cg),"front/rear",collections.Counter("front" if x[0]>0 else "rear" for x in cg),"lypos/neg",collections.Counter("lypos" if x[1]>0 else "lyneg" for x in cg))
print("coll quadrant",collections.Counter(("front" if x[0]>0 else "rear")+("_lypos" if x[1]>0 else "_lyneg") for x in cg))
with open(R+"/results/ttc_zero_audit_full.csv","w",newline="") as fh:
    w=csv.DictWriter(fh,fieldnames=list(out[0].keys())); w.writeheader(); w.writerows(out)
for r in out[:3]: print(r)
