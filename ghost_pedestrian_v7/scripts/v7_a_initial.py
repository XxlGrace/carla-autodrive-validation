#!/usr/bin/env python3
"""V7-A offline initial figures and structural scan (no new simulation needed)."""
import csv, json, math, os, sys, collections, statistics as st
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from mpl_toolkits.mplot3d import Axes3D  # noqa

REPO="/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
V6=REPO+"/ghost_pedestrian_v6/results"
NIGHT=REPO+"/ghost_pedestrian_v6night"
OUT=REPO+"/ghost_pedestrian_v7/results/a_initial"
os.makedirs(OUT,exist_ok=True)
os.makedirs(OUT+"/figures",exist_ok=True)
plt.rcParams.update({"font.size":8.5,"axes.titlesize":9.5,"axes.labelsize":8.5,
                     "pdf.fonttype":42,"ps.fonttype":42,"figure.dpi":150})

# ---------- load base cells ----------
base={}
for r in csv.DictReader(open(V6+"/all_cells_v6.csv")):
    if r["on_base_grid"]=="1" and r["feasible"]=="1":
        key=(r["model"],round(float(r["v"]),5),round(float(r["vp"]),5),round(float(r["dt"]),5))
        base[key]={"v":round(float(r["v"]),5),"vp":round(float(r["vp"]),5),"dt":round(float(r["dt"]),5),
                   "k":int(r["k_failure"]),"n":int(r["n_valid"]),"p":float(r["p_failure"]),
                   "label":{"high":"H","low":"L","uncertain":"U"}[r["fail_class20"]],
                   "k_col":int(r["k_collision"]),"k_nm":int(r["k_near_miss"])}
# infeasible base configs (vp=1, dt=-1/-0.5)
infeasible=set()
for m in ("lead","vad"):
    for v in [5.5+0.5*i for i in range(6)]:
        for dt in (-1.0,-0.5):
            infeasible.add((m,round(v,5),1.0,round(dt,5)))

def wilson(k,n,z=1.96):
    if n<=0: return float('nan'),float('nan')
    p=k/n; d=1+z*z/n; c=(p+z*z/(2*n))/d
    h=z*math.sqrt(p*(1-p)/n+z*z/(4*n*n))/d
    return max(0,c-h),min(1,c+h)
def lab_from_kn(k,n):
    if n<=0: return "N"
    lo,hi=wilson(k,n)
    return "H" if lo>=.2 else ("L" if hi<.2 else "U")

# ---------- load V6night independent overlay (exclude E fixed/newseed diagnostics) ----------
night=collections.defaultdict(list)
for r in csv.DictReader(open(NIGHT+"/results/run_ledger.csv")):
    if r["count_valid"]!="1" or r["group"]=="E": continue
    key=(r["model"],round(float(r["v_target"]),5),round(float(r["vp"]),5),round(float(r["delta_t_target"]),5))
    night[key].append(int(r["off_failure"]))
night_labels={}
for key,rs in night.items():
    k=sum(rs); n=len(rs)
    night_labels[key]={"k":k,"n":n,"p":k/float(n),"label":lab_from_kn(k,n)}

# ---------- structural metrics ----------
def pts_model(m):
    return set(k for k in base if k[0]==m)
def edges_model(m):
    pts=pts_model(m); es=[]
    for k in pts:
        for d in (1,2,3):
            for s in (1,-1):
                kk=list(k);kk[d]=round(kk[d]+s*.5,5);kk=tuple(kk)
                if kk in pts and k<kk: es.append((k,kk))
    return es
def h_components(m):
    H=set(k for k in pts_model(m) if base[k]["label"]=="H")
    adj={k:[] for k in H}
    for a,b in edges_model(m):
        if a in H and b in H: adj[a].append(b);adj[b].append(a)
    seen=set(); comps=[]
    for x in sorted(H):
        if x in seen: continue
        stck=[x]; seen.add(x); comp=set([x])
        while stck:
            q=stck.pop()
            for y in adj[q]:
                if y not in seen: seen.add(y);comp.add(y);stck.append(y)
        comps.append(comp)
    return H,comps
struct_rows=[]
for m in ("lead","vad"):
    pts=pts_model(m); es=edges_model(m)
    H,comps=h_components(m)
    L=set(k for k in pts if base[k]["label"]=="L")
    U=set(k for k in pts if base[k]["label"]=="U")
    hl=[e for e in es if {base[e[0]]["label"],base[e[1]]["label"]}=={"H","L"}]
    hu=[e for e in es if {base[e[0]]["label"],base[e[1]]["label"]}=={"H","U"}]
    struct_rows.append({"model":m,"n_cells":len(pts),"n_H":len(H),"n_L":len(L),"n_U":len(U),
                        "H_components":len(comps),"H_component_sizes":"|".join(str(x) for x in sorted([len(c) for c in comps],reverse=True)),
                        "HL_edges":len(hl),"HU_edges":len(hu),
                        "infeasible_cells":sum(1 for k in infeasible if k[0]==m)})
with open(OUT+"/structure_base.csv","w",newline="") as fh:
    w=csv.DictWriter(fh,fieldnames=list(struct_rows[0].keys())); w.writeheader(); w.writerows(struct_rows)

# ---------- line scan along each axis ----------
line_rows=[]
axes_def=[("v",1,0.5,5.5,8.0),("vp",2,0.5,1.0,3.0),("dt",3,0.5,-1.0,1.5)]
for m in ("lead","vad"):
    pts=pts_model(m)
    for axname,aidx,step,lo,hi in axes_def:
        # group by fixed other two coords
        groups=collections.defaultdict(list)
        for k in pts:
            key=tuple(k[i] for i in (1,2,3) if i!=aidx)
            groups[key].append(k)
        for fixed,ks in groups.items():
            ks=sorted(ks,key=lambda k:k[aidx])
            if len(ks)<3: continue
            probs=[base[k]["p"] for k in ks]; labels=[base[k]["label"] for k in ks]
            diffs=[abs(probs[i+1]-probs[i]) for i in range(len(probs)-1)]
            # peaks/valleys using probability neighbours
            peaks=[]; valleys=[]
            for i in range(1,len(probs)-1):
                if probs[i]>probs[i-1] and probs[i]>probs[i+1]: peaks.append(ks[i][aidx])
                if probs[i]<probs[i-1] and probs[i]<probs[i+1]: valleys.append(ks[i][aidx])
            # label transitions
            trans=[(ks[i][aidx],labels[i],labels[i+1],round(probs[i+1]-probs[i],3)) for i in range(len(labels)-1) if labels[i]!=labels[i+1]]
            if max(diffs)>=0.4-1e-9 or trans or peaks or valleys:
                line_rows.append({"model":m,"axis":axname,"fixed_other":"%s=%s,%s=%s"%(("vp" if aidx!=2 else "v"),fixed[0],("dt" if aidx!=3 else "v"),fixed[1]) if False else str(fixed),
                                  "coords":"|".join("%.3f"%k[aidx] for k in ks),
                                  "labels":"".join(labels),
                                  "probs":"|".join("%.2f"%p for p in probs),
                                  "max_adjacent_diff":"%.3f"%(max(diffs) if diffs else 0.0),
                                  "transitions":"|".join("%.3f:%s>%s(%+.3f)"%t for t in trans),
                                  "peaks":"|".join("%.3f"%x for x in peaks),
                                  "valleys":"|".join("%.3f"%x for x in valleys)})
with open(OUT+"/line_scan.csv","w",newline="") as fh:
    w=csv.DictWriter(fh,fieldnames=list(line_rows[0].keys())); w.writeheader(); w.writerows(line_rows)

# ---------- night overlay / flips ----------
flip_rows=[]
for key,nl in sorted(night_labels.items()):
    if key in base:
        b=base[key]
        if b["label"]!=nl["label"]:
            flip_rows.append({"model":key[0],"v":key[1],"vp":key[2],"dt":key[3],
                              "base_label":b["label"],"base_k_n":"%d/%d"%(b["k"],b["n"]),
                              "night_label":nl["label"],"night_k_n":"%d/%d"%(nl["k"],nl["n"])})
with open(OUT+"/night_flips.csv","w",newline="") as fh:
    w=csv.DictWriter(fh,fieldnames=list(flip_rows[0].keys())); w.writeheader(); w.writerows(flip_rows)

# ---------- model differences on aligned base grid ----------
diff_rows=[]; counts=collections.Counter()
for key in sorted(k for k in base if k[0]=="lead"):
    lk=base[key]; vk=base.get(("vad",)+key[1:])
    if not vk: continue
    pair=(lk["label"],vk["label"]); counts[pair]+=1
    diff_rows.append({"model":"lead_vs_vad","v":key[1],"vp":key[2],"dt":key[3],
                      "lead_label":lk["label"],"lead_k_n":"%d/%d"%(lk["k"],lk["n"]),"lead_p":"%.4f"%lk["p"],
                      "vad_label":vk["label"],"vad_k_n":"%d/%d"%(vk["k"],vk["n"]),"vad_p":"%.4f"%vk["p"],
                      "prob_diff":"%+.4f"%(lk["p"]-vk["p"])})
with open(OUT+"/model_diff_base.csv","w",newline="") as fh:
    w=csv.DictWriter(fh,fieldnames=list(diff_rows[0].keys())); w.writeheader(); w.writerows(diff_rows)
hl_both=sum(1 for d in diff_rows if d["lead_label"]=="H" and d["vad_label"]=="H")
h_union=sum(1 for d in diff_rows if d["lead_label"]=="H" or d["vad_label"]=="H")
summary={"base_cells_per_model":168,"night_cells":len(night_labels),"night_flips":len(flip_rows),
         "model_overlap_base":{"counts":{"%s/%s"%k:v for k,v in counts.items()},"both_H":hl_both,
                               "union_H":h_union,"jaccard":(hl_both/float(h_union) if h_union else None)},
         "line_scan_rows":len(line_rows),"top_mutations":sorted(
             [{"model":r["model"],"axis":r["axis"],"fixed":r["fixed_other"],"max_diff":r["max_adjacent_diff"],
               "transitions":r["transitions"]} for r in line_rows],
             key=lambda x:-float(x["max_diff"]))[:15]}
json.dump(summary,open(OUT+"/a_summary.json","w"),indent=1)

# ---------- plotting helpers ----------
COL={"H":"#c0392b","L":"#2471a3","U":"#7f8c8d","N":"#bdc3c7"}
MK={"H":"o","L":"s","U":"o","N":"x"}
def legend_handles(n_extra=True):
    h=[Line2D([0],[0],marker="o",color=COL["H"],ls="none",ms=7,label="H (Wilson lower ≥ 0.20)"),
       Line2D([0],[0],marker="s",color=COL["L"],ls="none",ms=6,label="L (Wilson upper < 0.20)"),
       Line2D([0],[0],marker="o",mfc="white",mec=COL["U"],color=COL["U"],ls="none",ms=7,label="U (uncertain)"),
       Line2D([0],[0],marker="x",color="#444444",ls="none",ms=6,label="infeasible (v_p=1, dt<0)")]
    return h
def draw3d(ax,m,show_legend=True):
    pts=sorted(pts_model(m))
    for k in pts:
        b=base[k]; lab=b["label"]
        ax.scatter([k[1]],[k[2]],[k[3]],marker=MK[lab],c=COL[lab],
                   s=38 if lab=="H" else (30 if lab=="L" else 18),
                   facecolors=COL[lab] if lab!="U" else "none",edgecolors=COL[lab],
                   linewidths=0.8 if lab=="U" else 0.3,alpha=0.9,depthshade=False)
    for k in infeasible:
        if k[0]==m:
            ax.scatter([k[1]],[k[2]],[k[3]],marker="x",c="#444444",s=25,alpha=0.7)
    ax.set_xlabel("v_e (m/s)"); ax.set_ylabel("v_p (m/s)"); ax.set_zlabel("Δt (s)")
    ax.view_init(elev=20,azim=-55)
    ax.set_title("%s: V6-B base grid (168 feasible cells)"%m.upper())
    if show_legend: ax.legend(handles=legend_handles(),loc="upper left",fontsize=6,frameon=True)

# ---------- Figure 1: 3D domains ----------
fig=plt.figure(figsize=(12.5,5.6))
for j,m in enumerate(("lead","vad")):
    ax=fig.add_subplot(1,2,j+1,projection="3d"); draw3d(ax,m)
fig.suptitle("V7-A initial: historical V6-B base-grid 3D failure domains (joint failure = CARLA collision or TTC<1 s; 20% threshold; circular TTC)",fontsize=9)
fig.tight_layout(); fig.savefig(OUT+"/figures/fig1_3d_domains.png",dpi=220,bbox_inches="tight"); fig.savefig(OUT+"/figures/fig1_3d_domains.pdf",bbox_inches="tight"); plt.close(fig)

# ---------- Figure 2: three orthogonal fixed slices per model ----------
slice_defs=[("v_e=7.5",1,7.5,2,3,"v_p (m/s)","Δt (s)"),
            ("v_p=1.5",2,1.5,1,3,"v_e (m/s)","Δt (s)"),
            ("Δt=0.0",3,0.0,1,2,"v_e (m/s)","v_p (m/s)")]
fig,axes=plt.subplots(2,3,figsize=(14.5,9.0))
for i,m in enumerate(("lead","vad")):
    for j,(name,axfilter,val,xi,yi,xlabel,ylabel) in enumerate(slice_defs):
        ax=axes[i,j]
        ks=sorted([k for k in pts_model(m) if abs(k[axfilter]-val)<1e-9])
        # also potential infeasible points in slice
        infs=[k for k in infeasible if k[0]==m and abs(k[axfilter]-val)<1e-9]
        for k in infs:
            ax.scatter(k[xi],k[yi],marker="x",c="#444444",s=35,zorder=1)
        for k in ks:
            b=base[k]; lab=b["label"]; x,y=k[xi],k[yi]
            ax.scatter(x,y,marker=MK[lab],c=COL[lab],s=95 if lab=="H" else (80 if lab=="L" else 45),
                       facecolors=COL[lab] if lab!="U" else "none",edgecolors=COL[lab],
                       linewidths=1.1 if lab=="U" else 0.4,zorder=3)
            if lab in ("H","L"):
                ax.annotate("%d/%d"%(b["k"],b["n"]),(x,y),textcoords="offset points",xytext=(0,6),
                            ha="center",fontsize=5.5,color="#222222")
        ax.set_title("%s | slice %s"%(m.upper(),name))
        ax.set_xlabel(xlabel); ax.set_ylabel(ylabel); ax.grid(True,alpha=0.25)
        if j==0: ax.legend(handles=legend_handles(),loc="best",fontsize=6,frameon=True)
fig.suptitle("V7-A initial: fixed-coordinate slices of the historical base grid (labels k/n inside H/L markers; error/class from Wilson 95%, α=0.20)",fontsize=9.5)
fig.tight_layout(); fig.savefig(OUT+"/figures/fig2_slices.png",dpi=220,bbox_inches="tight"); fig.savefig(OUT+"/figures/fig2_slices.pdf",bbox_inches="tight"); plt.close(fig)

# ---------- Figure 3: night independent overlay on selected slices ----------
fig,axes=plt.subplots(2,2,figsize=(12.0,8.6))
overlay_slices=[("dt=+0.5",3,0.5,1,2,"v_e (m/s)","v_p (m/s)"),
                ("v_p=1.5",2,1.5,1,3,"v_e (m/s)","Δt (s)")]
for i,m in enumerate(("lead","vad")):
    for j,(name,af,val,xi,yi,xlabel,ylabel) in enumerate(overlay_slices):
        ax=axes[i,j]
        for k in sorted([k for k in pts_model(m) if abs(k[af]-val)<1e-9]):
            b=base[k]; lab=b["label"]
            ax.scatter(k[xi],k[yi],marker=MK[lab],c=COL[lab],s=42,
                       facecolors=COL[lab] if lab!="U" else "none",edgecolors=COL[lab],alpha=0.55,zorder=2)
        for k,nl in night_labels.items():
            if k[0]!=m or abs(k[af]-val)>1e-9: continue
            x,y=k[xi],k[yi]; lab=nl["label"]
            ax.scatter(x,y,marker=MK[lab],s=130,facecolors="none",edgecolors=COL[lab],linewidths=2.0,zorder=4)
            ax.annotate("N:%s\n%d/%d"%(lab,nl["k"],nl["n"]),(x,y),textcoords="offset points",xytext=(0,-18),
                        ha="center",fontsize=5.8,color=COL[lab])
            if k in base and base[k]["label"]!=lab:
                ax.scatter(x,y,marker="o",s=210,facecolors="none",edgecolors="#e67e22",linewidths=1.1,zorder=3)
        ax.set_title("%s | %s slice with V6-Night independent overlay (thick ring)"%(m.upper(),name))
        ax.set_xlabel(xlabel); ax.set_ylabel(ylabel); ax.grid(True,alpha=0.25)
        if j==0: ax.legend(handles=legend_handles(),loc="best",fontsize=6,frameon=True)
fig.suptitle("V7-A initial: V6-Night independent overlay; orange rings mark base→night H/L/U flips (E fixed/P1/P2 excluded)",fontsize=9.5)
fig.tight_layout(); fig.savefig(OUT+"/figures/fig3_night_overlay.png",dpi=220,bbox_inches="tight"); fig.savefig(OUT+"/figures/fig3_night_overlay.pdf",bbox_inches="tight"); plt.close(fig)

# ---------- Figure 4: profile + adjacent slices ----------
# curves: LEAD speed edge vp=1.5,dt=-1 ; VAD time edge v=7.5,vp=1.5
def profile(ax,m,axis,fix,title,xlabel,night_filter=None):
    AXIDX={"v":1,"vp":2,"dt":3}
    pts=[k for k in pts_model(m) if all(abs(k[AXIDX[a]]-v)<1e-9 for a,v in fix.items())]
    pts=sorted(pts,key=lambda k:k[axis])
    xs=[k[axis] for k in pts]; ps=[]; los=[]; his=[]
    for k in pts:
        lo,hi=wilson(base[k]["k"],base[k]["n"]); ps.append(base[k]["p"]); los.append(lo); his.append(hi)
    for x,p,lo,hi,k in zip(xs,ps,los,his,pts):
        lab=base[k]["label"]
        ax.errorbar([x],[p],yerr=[[p-lo],[hi-p]],fmt="none",ecolor="#666666",capsize=2.5,lw=0.9,zorder=1)
        ax.plot(x,p,marker=MK[lab],color=COL[lab],ms=7 if lab!="U" else 5,
                mfc=COL[lab] if lab!="U" else "white",zorder=3)
        ax.annotate("%d/%d"%(base[k]["k"],base[k]["n"]),(x,p),textcoords="offset points",xytext=(0,7),
                    ha="center",fontsize=5.6)
    # night overlay
    if night_filter:
        for k,nl in night_labels.items():
            if k[0]!=m or not night_filter(k): continue
            x=k[axis]; p=nl["p"]; lo,hi=wilson(nl["k"],nl["n"])
            ax.errorbar([x],[p],yerr=[[p-lo],[hi-p]],fmt="none",ecolor="#e67e22",capsize=2.5,lw=1.0,ls="--",zorder=1)
            ax.plot(x,p,marker=MK[nl["label"]],mfc="white",mec=COL[nl["label"]],color=COL[nl["label"]],
                    ms=7,mew=1.4,zorder=4)
            ax.annotate("N %d/%d"%(nl["k"],nl["n"]),(x,p),textcoords="offset points",xytext=(4,-10),
                        fontsize=5.3,color="#b9770e")
    ax.axhline(0.2,color="#e67e22",ls="--",lw=0.8,alpha=0.8)
    ax.set_ylim(-0.03,1.06); ax.set_xlabel(xlabel); ax.set_ylabel("failure probability (Wilson 95%)")
    ax.set_title(title); ax.grid(True,alpha=0.25)
fig,axes=plt.subplots(2,2,figsize=(12.5,8.0))
profile(axes[0,0],"lead",1,{"vp":1.5,"dt":-1.0},"LEAD | speed profile v_p=1.5, Δt=-1 (base + V6-Night C3L/L3)","v_e target (m/s)",
        lambda k:(abs(k[2]-1.5)<1e-9 and abs(k[3]+1.0)<1e-9))
profile(axes[1,0],"vad",1,{"vp":1.5,"dt":-1.0},"VAD | speed profile v_p=1.5, Δt=-1","v_e target (m/s)",None)
profile(axes[0,1],"lead",3,{"v":7.5,"vp":1.5},"LEAD | time profile v_e=7.5, v_p=1.5","Δt (s)",None)
profile(axes[1,1],"vad",3,{"v":7.5,"vp":1.5},"VAD | time profile v_e=7.5, v_p=1.5 (base + V6-Night C3V/X2 if any)","Δt (s)",
        lambda k:(abs(k[1]-7.5)<1e-9 and abs(k[2]-1.5)<1e-9))
axes[0,0].legend(handles=legend_handles(),loc="best",fontsize=6,frameon=True)
fig.suptitle("V7-A initial: most explanatory profiles with Wilson 95% intervals and V6-Night independent overlay (hollow orange)",fontsize=9.5)
fig.tight_layout(); fig.savefig(OUT+"/figures/fig4_profiles.png",dpi=220,bbox_inches="tight"); fig.savefig(OUT+"/figures/fig4_profiles.pdf",bbox_inches="tight"); plt.close(fig)

# ---------- Figure 5: H graph connectivity / bottleneck initial ----------
fig=plt.figure(figsize=(12.5,5.6))
for j,m in enumerate(("lead","vad")):
    ax=fig.add_subplot(1,2,j+1,projection="3d")
    H,comps=h_components(m)
    for a,b in edges_model(m):
        if a in H and b in H:
            ax.plot([a[1],b[1]],[a[2],b[2]],[a[3],b[3]],color="#c0392b",lw=0.8,alpha=0.5)
    draw3d(ax,m,show_legend=(j==0))
    # mark bottleneck/isolated candidates
    for key in [("lead",5.5,2.0,0.5),("lead",5.5,2.0,0.0),("vad",7.0,1.0,1.0),("vad",7.5,2.0,1.5)]:
        if key[0]==m:
            ax.scatter([key[1]],[key[2]],[key[3]],marker="*",s=180,c="#8e44ad",edgecolors="black",linewidths=0.5,depthshade=False)
    ax.set_title("%s: H-only graph (%d H nodes, %d components); purple stars = bottleneck/U candidates"%(m.upper(),len(H),len(comps)))
fig.suptitle("V7-A initial: conservative H-only graph connectivity; no 2D-blocked/3D-H-open endpoint pair exists on historical base grid at 20%",fontsize=9.2)
fig.tight_layout(); fig.savefig(OUT+"/figures/fig5_paths_initial.png",dpi=220,bbox_inches="tight"); fig.savefig(OUT+"/figures/fig5_paths_initial.pdf",bbox_inches="tight"); plt.close(fig)

# ---------- Figure 6: model difference maps on three slices ----------
fig,axes=plt.subplots(1,3,figsize=(14.5,4.8))
for j,(name,af,val,xi,yi,xlabel,ylabel) in enumerate(slice_defs):
    ax=axes[j]
    for k in sorted([x for x in base if x[0]=="lead" and abs(x[af]-val)<1e-9]):
        vk=base.get(("vad",)+k[1:])
        if not vk: continue
        lk=base[k]; x,y=k[xi],k[yi]
        if lk["label"]=="H" and vk["label"]=="H": c="#8e44ad"; mark="*"; sz=130
        elif lk["label"]=="H": c=COL["H"]; mark="o"; sz=65
        elif vk["label"]=="H": c=COL["L"]; mark="s"; sz=65
        elif lk["label"]=="L" or vk["label"]=="L": c="#27ae60"; mark="v"; sz=45
        else: c="#bdc3c7"; mark="."; sz=22
        ax.scatter(x,y,marker=mark,c=c,s=sz,zorder=3)
    ax.set_title("slice %s"%name); ax.set_xlabel(xlabel); ax.set_ylabel(ylabel); ax.grid(True,alpha=0.25)
legend=[Line2D([0],[0],marker="*",color="#8e44ad",ls="none",ms=10,label="both H"),
        Line2D([0],[0],marker="o",color=COL["H"],ls="none",ms=7,label="LEAD H only"),
        Line2D([0],[0],marker="s",color=COL["L"],ls="none",ms=7,label="VAD H only"),
        Line2D([0],[0],marker="v",color="#27ae60",ls="none",ms=7,label="L present (no H)"),
        Line2D([0],[0],marker=".",color="#bdc3c7",ls="none",ms=8,label="U/U or other")]
axes[0].legend(handles=legend,fontsize=6,loc="best",frameon=True)
fig.suptitle("V7-A initial: model difference on aligned base cells; both_H=%d, union_H=%d, Jaccard=%.3f"%(hl_both,h_union,hl_both/float(h_union) if h_union else 0),fontsize=9.3)
fig.tight_layout(); fig.savefig(OUT+"/figures/fig6_model_diff.png",dpi=220,bbox_inches="tight"); fig.savefig(OUT+"/figures/fig6_model_diff.pdf",bbox_inches="tight"); plt.close(fig)

# ---------- conclusion table (initial) ----------
concl=[
 {"property":"LEAD/VAD base failure domains","model":"LEAD/VAD","parameter_range":"base 168 feasible cells/model (v_e 5.5-8, v_p 1-3, dt -1-1.5)",
  "evidence":"confirmed on historical base grid","strength":"confirmed (historical base); night overlay separate",
  "counterexample":"night flips: lead (5.5,2,0.5) H->U; 6.0/6.5,2,0.5 U->L; vad 3 H->U points",
  "affected_by":"threshold/TTC criterion/geometry (see V6 P0)","missing":"new V7 20-repeat confirmation at B/C points"},
 {"property":"LEAD isolated H component (5.5,2,0.5)","model":"LEAD","parameter_range":"base 6-neighbour H graph",
  "evidence":"historical 3/5 H; V6-Night independent 6/40 U","strength":"not replicated / unstable candidate",
  "counterexample":"V6-Night 6/40 U; missing link through U (5.5,2,0)","affected_by":"repeat count and criterion",
  "missing":"B/C bridge and boundary repeats"},
 {"property":"VAD single connected H region","model":"VAD","parameter_range":"base H graph 79 cells",
  "evidence":"1 component at 20%, 6-neighbour","strength":"confirmed on historical base grid",
  "counterexample":"night H->U at (7.5,1.5,-0.5),(7.5,1.5,1.5),(7.5,2,0)",
  "affected_by":"refinement/extra points; threshold","missing":"B1/B3 and C bridge points"},
 {"property":"Non-monotonic time valley (B1 points)","model":"LEAD/VAD","parameter_range":"v=7.5,vp=1.5, dt=-0.75,-0.25,+1.75",
  "evidence":"to be produced by V7 B1 n=20/model","strength":"pending","counterexample":"",
  "affected_by":"repeat20 formal contrast","missing":"B1_* new 20-run batch"},
 {"property":"Speed local mutation (B2 points)","model":"LEAD/VAD","parameter_range":"vp=1.5,dt=-1, v=7.53125,7.5625",
  "evidence":"to be produced by V7 B2 n=20/model","strength":"pending","counterexample":"",
  "affected_by":"fine speed resolution/heading","missing":"B2_* new 20-run batch"},
 {"property":"Model overlap/difference","model":"LEAD vs VAD","parameter_range":"168 common base cells",
  "evidence":"both_H=%d, union_H=%d, Jaccard=%.3f; 8 H/L opposite pairs"%(hl_both,h_union,hl_both/float(h_union) if h_union else 0),
  "strength":"confirmed historical snapshot (small n per cell=5-30)","counterexample":"many base cells n=5 U",
  "affected_by":"sample n, criterion, geometry","missing":"C_DIFF two same-coordinate pairs at n=20 both models"}]
with open(OUT+"/conclusion_table_initial.csv","w",newline="") as fh:
    fields=["property","model","parameter_range","evidence","strength","counterexample","affected_by","missing"]
    w=csv.DictWriter(fh,fieldnames=fields); w.writeheader(); w.writerows(concl)
print("A initial written",OUT,"rows",len(base),"night",len(night_labels),"flips",len(flip_rows))
print(json.dumps(summary["model_overlap_base"],indent=1))
