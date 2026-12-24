#!/usr/bin/env python3
"""V8-A offline historical comparative analysis (no new simulation).
Uses V6-B all_cells_v6.csv common feasible base grid (168 points/model) with the
same-row k_collision / k_failure / n_valid to recompute C and F labels and components.
"""
import csv, json, math, os, collections, itertools
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from mpl_toolkits.mplot3d import Axes3D  # noqa

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
V6 = REPO + "/ghost_pedestrian_v6/results/all_cells_v6.csv"
V8 = REPO + "/ghost_pedestrian_v8"
RES = V8 + "/results"; FIG = RES + "/figures"
os.makedirs(FIG, exist_ok=True)
plt.rcParams.update({"font.size": 8.0, "axes.titlesize": 8.8, "axes.labelsize": 8.0,
                     "legend.fontsize": 6.3, "pdf.fonttype": 42, "ps.fonttype": 42, "figure.dpi": 150})
COL = {"H": "#c0392b", "L": "#2471a3", "U": "#7f8c8d"}
Z = 1.96; ALPHA = 0.20

def wilson(k, n, z=Z):
    p = k/float(n); d = 1.0 + z*z/n
    c = (p + z*z/(2*n))/d
    h = z*math.sqrt(p*(1-p)/n + z*z/(4*n*n))/d
    return max(0.0, c-h), min(1.0, c+h)

def label(k, n):
    lo, hi = wilson(k, n)
    return ("H" if lo >= ALPHA else ("L" if hi < ALPHA else "U")), lo, hi

def axial_edges(pts, step=0.5):
    pts = set(pts); es = set()
    for axis in range(3):
        oth = [i for i in range(3) if i != axis]
        groups = collections.defaultdict(list)
        for p in pts: groups[(p[oth[0]], p[oth[1]])].append(p)
        for g, ks in groups.items():
            ks.sort(key=lambda p: p[axis])
            for a, b in zip(ks, ks[1:]):
                if abs((b[axis]-a[axis]) - step) < 1e-6:
                    es.add((a, b) if a < b else (b, a))
    return es

def aux18_edges(pts):
    pts = sorted(pts); es = set()
    for i, a in enumerate(pts):
        for b in pts[i+1:]:
            d = [abs(b[j]-a[j]) for j in range(3)]
            nd = sum(1 for x in d if x > 1e-9)
            if nd in (1, 2) and all(x <= 0.5 + 1e-9 for x in d if x > 1e-9):
                es.add((a, b))
    return es

def comps(nodes, edges):
    nodes = set(nodes); adj = collections.defaultdict(list)
    for a, b in edges:
        if a in nodes and b in nodes:
            adj[a].append(b); adj[b].append(a)
    seen = set(); out = []
    for n in sorted(nodes):
        if n in seen: continue
        st = [n]; seen.add(n); c = {n}
        while st:
            q = st.pop()
            for y in adj[q]:
                if y not in seen: seen.add(y); c.add(y); st.append(y)
        out.append(c)
    return sorted(out, key=lambda c: (-len(c), sorted(c)[0]))

def reachable(start, goal, allowed, edges):
    if start not in allowed or goal not in allowed: return None
    adj = collections.defaultdict(list)
    for a, b in edges:
        if a in allowed and b in allowed:
            adj[a].append(b); adj[b].append(a)
    # BFS shortest
    q = collections.deque([[start]]); seen = {start}
    while q:
        path = q.popleft()
        if path[-1] == goal: return path
        for y in adj[path[-1]]:
            if y not in seen:
                seen.add(y); q.append(path + [y])
    return None

rows = list(csv.DictReader(open(V6)))
base = {}
for r in rows:
    if r["on_base_grid"] != "1" or r["feasible"] != "1": continue
    k = (r["model"], round(float(r["v"]), 2), round(float(r["vp"]), 2), round(float(r["dt"]), 2))
    base[k] = r
expected = {"lead": {"C": (32, [27, 4, 1]), "F": (66, [65, 1])},
            "vad": {"C": (38, [38]), "F": (79, [79])}}
out_summary = {"models": {}}
comp_rows = []; point_rows = []; map_rows = []
for m in ("lead", "vad"):
    pts = sorted({k[1:] for k in base if k[0] == m})
    assert len(pts) == 168
    edges = axial_edges(pts)
    labs = {}; counts = {}
    for crit, col in (("C", "k_collision"), ("F", "k_failure")):
        labs[crit] = {}; counts[crit] = collections.Counter()
        for p in pts:
            r = base[(m,)+p]
            k = int(r[col]); n = int(r["n_valid"])
            lab, lo, hi = label(k, n)
            labs[crit][p] = lab; counts[crit][lab] += 1
            point_rows.append({"model": m, "v": p[0], "vp": p[1], "dt": p[2], "criterion": crit,
                               "k": k, "n": n, "p": round(k/n, 6),
                               "wilson_lo": round(lo, 6), "wilson_hi": round(hi, 6), "label": lab,
                               "other_k": int(r["k_failure"] if crit == "C" else r["k_collision"])})
        H = {p for p in pts if labs[crit][p] == "H"}
        cs = comps(H, edges)
        size_list = [len(c) for c in cs]
        assert counts[crit]["H"] == expected[m][crit][0], (m, crit, counts[crit]["H"], expected[m][crit][0])
        assert size_list == expected[m][crit][1], (m, crit, size_list, expected[m][crit][1])
        # classify points
        comp_rows.append({"row_type": "component_summary", "dataset": "V6-B_base", "model": m, "criterion": crit,
                          "grid": "base_0.5", "neighborhood": "axial_6", "n_vertices": 168,
                          "n_H": counts[crit]["H"], "n_L": counts[crit]["L"], "n_U": counts[crit]["U"],
                          "n_components": len(cs), "component_sizes": "|".join(str(x) for x in size_list),
                          "old_component_id": "", "old_component_size": "", "new_component_id": "", "new_component_size": "",
                          "note": ""})
        out_summary["models"].setdefault(m, {})[crit] = {"counts": dict(counts[crit]), "components": size_list,
                                                          "component_nodes": [sorted([list(p) for p in c]) for c in cs]}
    # old C H comp -> F H comp mapping
    oldH = {p for p in pts if labs["C"][p] == "H"}; newH = {p for p in pts if labs["F"][p] == "H"}
    csC = comps(oldH, edges); csF = comps(newH, edges)
    Fcomp_id = {}
    for i, c in enumerate(csF):
        for p in c: Fcomp_id[p] = i+1
    for i, c in enumerate(csC):
        targets = collections.Counter(Fcomp_id[p] for p in c if p in Fcomp_id)
        tid, tcnt = targets.most_common(1)[0]
        assert len(targets) == 1, (m, i, targets)
        map_rows.append({"old_component_id": "C%d" % (i+1), "old_component_size": len(c),
                         "new_component_id": "F%d" % tid, "new_component_size": len(csF[tid-1]),
                         "model": m, "mapped_nodes": len(c), "all_old_nodes_retained_in_F_H": int(sum(1 for p in c if p in newH)),
                         "note": "old C H component fully contained in one F H component"})
    # new H source counts
    trans = collections.Counter((labs["C"][p], labs["F"][p]) for p in pts)
    newHpts = [p for p in pts if labs["F"][p] == "H" and labs["C"][p] != "H"]
    out_summary["models"][m]["transitions_C_to_F"] = {"%s->%s" % k: v for k, v in sorted(trans.items())}
    out_summary["models"][m]["new_H_count"] = len(newHpts)
    out_summary["models"][m]["new_H_U_to_H"] = trans[("U", "H")]; out_summary["models"][m]["new_H_L_to_H"] = trans[("L", "H")]
    out_summary["models"][m]["new_H_points"] = [list(p) for p in sorted(newHpts)]
    print(m, "C", dict(counts["C"]), "F", dict(counts["F"]), "trans", dict(trans), "newH", len(newHpts))

with open(RES + "/ab_historical_cf_points_v8.csv", "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=list(point_rows[0].keys())); w.writeheader(); w.writerows(point_rows)
with open(RES + "/historical_component_map_v8.csv", "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=list(map_rows[0].keys())); w.writeheader(); w.writerows(map_rows)

# A/B endpoint table
A = (6.0, 1.5, -1.0); B = (7.5, 1.5, -1.0)
ab_rows = []
for m in ("lead", "vad"):
    for v in (6.0, 6.5, 7.0, 7.5):
        p = (v, 1.5, -1.0); r = base[(m,)+p]
        kc = int(r["k_collision"]); kF = int(r["k_failure"]); n = int(r["n_valid"])
        lc = label(kc, n)[0]; lF = label(kF, n)[0]
        assert kF >= kc and kF == kc + (kF-kc)
        if lc == "H": assert lF == "H"
        ab_rows.append({"model": m, "v_e": v, "v_p": 1.5, "dt": -1.0, "n_valid": n,
                        "k_collision": kc, "k_ttc_only": kF-kc, "k_failure_F": kF,
                        "C_label": lc, "F_label": lF, "C_p": "%.4f" % (kc/n), "F_p": "%.4f" % (kF/n),
                        "C_wilson": "[%.3f,%.3f]" % wilson(kc, n), "F_wilson": "[%.3f,%.3f]" % wilson(kF, n),
                        "endpoint": "A" if v == 6.0 else ("B" if v == 7.5 else "")})
with open(RES + "/ab_endpoint_table_v8.csv", "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=list(ab_rows[0].keys())); w.writeheader(); w.writerows(ab_rows)

# verify F line path A-B and historical C 6-neighbor possible / 18-neighbor confirmed
ab_conn = {}
for m in ("lead", "vad"):
    pts = {p for p in base_coords} if False else sorted({k[1:] for k in base if k[0] == m})
    edges6 = axial_edges(pts); edges18 = aux18_edges(pts)
    Hc = {p for p in pts if label(int(base[(m,)+p]["k_collision"]), int(base[(m,)+p]["n_valid"]))[0] == "H"}
    Uc = {p for p in pts if label(int(base[(m,)+p]["k_collision"]), int(base[(m,)+p]["n_valid"]))[0] == "U"}
    Hf = {p for p in pts if label(int(base[(m,)+p]["k_failure"]), int(base[(m,)+p]["n_valid"]))[0] == "H"}
    line_path = reachable(A, B, Hf, edges6)
    c_poss6 = reachable(A, B, Hc | Uc, edges6)
    c_H18 = reachable(A, B, Hc, edges18)
    f_path_ab = " -> ".join("%.1f,%.1f,%.1f" % p for p in line_path) if line_path else ""
    ab_conn[m] = {"F_confirmed_axial_path_A_to_B": f_path_ab,
                  "F_confirmed_axial_reachable": bool(line_path),
                  "C_possible6_reachable": bool(c_poss6),
                  "C_possible6_path": " -> ".join("%.1f,%.1f,%.1f" % p for p in c_poss6) if c_poss6 else "",
                  "C_confirmed18_reachable": bool(c_H18),
                  "C_confirmed18_path": " -> ".join("%.1f,%.1f,%.1f" % p for p in c_H18) if c_H18 else ""}
    print(m, "A-B:", ab_conn[m])
out_summary["ab_connectivity"] = ab_conn
# write components rows = summaries + historical mapping rows combined schema (union)
all_comp_rows = list(comp_rows)
for mr in map_rows:
    all_comp_rows.append({"row_type": "old_to_new_mapping", "dataset": "V6-B_base", "model": mr["model"],
                          "criterion": "C_to_F", "grid": "base_0.5", "neighborhood": "axial_6",
                          "n_vertices": 168, "n_H": "", "n_L": "", "n_U": "", "n_components": "",
                          "component_sizes": "", "old_component_id": mr["old_component_id"],
                          "old_component_size": mr["old_component_size"], "new_component_id": mr["new_component_id"],
                          "new_component_size": mr["new_component_size"],
                          "note": mr["note"] + "; all old nodes retained: %d" % mr["all_old_nodes_retained_in_F_H"]})
with open(RES + "/components_ab_v8.csv", "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=list(all_comp_rows[0].keys())); w.writeheader(); w.writerows(all_comp_rows)

# ---------- Figure 1: two rows (models) x two cols (C,F) ----------
fig = plt.figure(figsize=(11.8, 8.2))
def draw(ax, m, crit):
    pts = sorted({k[1:] for k in base if k[0] == m})
    labs = {}; oldC = set()
    for p in pts:
        r = base[(m,)+p]
        k = int(r["k_collision"] if crit == "C" else r["k_failure"]); n = int(r["n_valid"])
        labs[p] = label(k, n)[0]
        if label(int(r["k_collision"]), n)[0] == "H": oldC.add(p)
    # infeasible cells
    for i in range(6):
        v = round(5.5 + 0.5*i, 2)
        for dt in (-1.0, -0.5):
            ax.scatter([v], [1.0], [dt], marker="x", c="#444444", s=18, alpha=0.55, depthshade=False)
    for p in pts:
        lab = labs[p]
        is_new = (crit == "F" and lab == "H" and p not in oldC)
        ax.scatter([p[0]], [p[1]], [p[2]], marker=("o" if lab == "H" else "s" if lab == "L" else "o"),
                   c=COL[lab], s=(48 if lab == "H" else 34 if lab == "L" else 13),
                   facecolors=COL[lab] if lab != "U" else "none", edgecolors=COL[lab],
                   linewidths=0.7 if lab == "U" else 0.25, alpha=0.85 if not is_new else 0.35, depthshade=False)
    if crit == "F":
        # old C H nodes ringed black
        for p in sorted(oldC):
            ax.scatter([p[0]], [p[1]], [p[2]], marker="o", s=72, facecolors="none", edgecolors="black", linewidths=0.55, depthshade=False)
        # new H points gold stars
        for p in sorted(pts):
            if labs[p] == "H" and p not in oldC:
                ax.scatter([p[0]], [p[1]], [p[2]], marker="*", s=95, c="#f1c40f", edgecolors="#7d6608", linewidths=0.35, depthshade=False)
    # endpoints A/B
    for p, nm in ((A, "A"), (B, "B")):
        ax.scatter([p[0]], [p[1]], [p[2]], marker="D", s=70, c="#1abc9c", edgecolors="black", linewidths=0.6, depthshade=False)
        ax.text(p[0], p[1], p[2]+0.10, nm, fontsize=7, fontweight="bold", color="#0e6655")
    if crit == "F":
        for a, b in [(A, (6.5,1.5,-1.0)), ((6.5,1.5,-1.0), (7.0,1.5,-1.0)), ((7.0,1.5,-1.0), B)]:
            ax.plot([a[0], b[0]], [a[1], b[1]], [a[2], b[2]], color="#0e6655", lw=2.0, alpha=0.95)
    # component labels in C panel
    if crit == "C":
        csC = comps({p for p in pts if labs[p] == "H"}, axial_edges(pts))
        for i, c in enumerate(csC):
            cx = sum(p[0] for p in c)/len(c); cy = sum(p[1] for p in c)/len(c); cz = sum(p[2] for p in c)/len(c)
            ax.text(cx, cy, cz+0.16, "C%d\nn=%d" % (i+1, len(c)), fontsize=6.2, color="#7b241c", ha="center")
    ax.set_xlabel("v_e (m/s)"); ax.set_ylabel("v_p (m/s)"); ax.set_zlabel("Δt (s)")
    ax.set_xlim(5.35, 8.15); ax.set_ylim(0.85, 3.15); ax.set_zlim(-1.15, 1.65)
    ax.view_init(elev=20, azim=-55)
    add = ""
    if crit == "F":
        newn = sum(1 for p in pts if labs[p] == "H" and p not in oldC)
        add = " | new H=%d (gold stars), old C-H ringed" % newn
    ax.set_title("%s | %s%s" % (m.upper(), "C: sensor pedestrian collision" if crit == "C" else "F: collision OR minTTC<1.0 s", add), fontsize=8.3)
for i, m in enumerate(("lead", "vad")):
    for j, crit in enumerate(("C", "F")):
        ax = fig.add_subplot(2, 2, 2*i+j+1, projection="3d"); draw(ax, m, crit)
handles = [Line2D([0],[0],marker="o",color=COL["H"],ls="none",ms=7,label="H (Wilson lower >= 0.20)"),
           Line2D([0],[0],marker="s",color=COL["L"],ls="none",ms=6,label="L (Wilson upper < 0.20)"),
           Line2D([0],[0],marker="o",mfc="white",mec=COL["U"],color=COL["U"],ls="none",ms=6,label="U (uncertain)"),
           Line2D([0],[0],marker="x",color="#444444",ls="none",ms=6,label="infeasible"),
           Line2D([0],[0],marker="*",c="#f1c40f",mec="#7d6608",ls="none",ms=10,label="new F-H point (C not H)"),
           Line2D([0],[0],marker="o",mfc="none",mec="black",ls="none",ms=7,label="old C-H point in F map (ringed)"),
           Line2D([0],[0],marker="D",c="#1abc9c",mec="black",ls="none",ms=6,label="A (6.0,1.5,-1) / B (7.5,1.5,-1)")]
fig.legend(handles=handles, loc="lower center", ncol=4, bbox_to_anchor=(0.5, -0.01), fontsize=6.3, frameon=True)
fig.suptitle("V8 Fig.1 | Historical V6-B common feasible grid (168/model): C (collision) vs F (collision or minTTC<1 s), 20% Wilson labels", fontsize=9.2)
fig.tight_layout(rect=[0, 0.06, 1, 1])
fig.savefig(FIG + "/fig01_criteria_components.png", dpi=220, bbox_inches="tight")
fig.savefig(FIG + "/fig01_criteria_components.pdf", bbox_inches="tight"); plt.close(fig)
json.dump(out_summary, open(RES + "/v8_a_summary.json", "w"), indent=1)
print("A offline written; component rows", len(all_comp_rows))
