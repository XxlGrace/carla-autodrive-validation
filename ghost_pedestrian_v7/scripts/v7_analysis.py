#!/usr/bin/env python3
"""V7 offline analysis: B1-B4 + C structure search, layered maps, graphs, paths,
formal Fisher tests, TTC sensitivity, structural evidence and conclusion tables.
Reads V6-B historical cells and V6night ledger read-only.
"""
import os, sys, csv, json, math, collections, heapq, itertools
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from mpl_toolkits.mplot3d import Axes3D  # noqa

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
V7 = REPO + "/ghost_pedestrian_v7"
V6 = REPO + "/ghost_pedestrian_v6"
NIGHT = REPO + "/ghost_pedestrian_v6night"
OUT = V7 + "/results"
FIG = OUT + "/figures"
LEDGER = os.environ.get("V7_LEDGER", OUT + "/run_ledger_v7.csv")
BASELINE_CSV = OUT + "/baseline_v7.csv"   # if follow-up ledger merged; else empty
ALPHA = 0.20
Z = 1.96
RNG = np.random.default_rng(20261220)
os.makedirs(FIG, exist_ok=True)
plt.rcParams.update({"font.size": 8.0, "axes.titlesize": 9.0, "axes.labelsize": 8.0,
                     "legend.fontsize": 6.5, "pdf.fonttype": 42, "ps.fonttype": 42,
                     "figure.dpi": 150})

COL = {"H": "#c0392b", "L": "#2471a3", "U": "#7f8c8d", "N": "#bdc3c7"}
COL2 = {"both_H": "#8e44ad", "LEAD_only_H": "#c0392b", "VAD_only_H": "#2471a3",
        "opposite_HL": "#e67e22", "L_present": "#27ae60", "UU_other": "#bdc3c7"}
MK = {"H": "o", "L": "s", "U": "o", "N": "x"}

# ---------------- statistics ----------------
def fnum(x, d=None):
    try:
        if x is None or x == "": return d
        return float(x)
    except Exception:
        return d

def wilson(k, n, z=Z):
    if n <= 0: return (float("nan"), float("nan"))
    p = k / float(n); d = 1.0 + z*z/n
    c = (p + z*z/(2*n))/d
    h = z*math.sqrt(p*(1-p)/n + z*z/(4*n*n))/d
    return (max(0.0, c-h), min(1.0, c+h))

def label_kn(k, n):
    if n <= 0: return "N"
    lo, hi = wilson(k, n)
    if lo >= ALPHA: return "H"
    if hi < ALPHA: return "L"
    return "U"

def fisher_greater(k1, n1, k2, n2):
    """One-sided P(X1 >= k1) under hypergeometric margins (group1 vs group2)."""
    if n1 <= 0 or n2 <= 0: return float("nan")
    K = k1 + k2; N = n1 + n2
    if k1 > K or k2 > K: return float("nan")
    denom = math.comb(N, n1)
    lo = max(0, n1 - (N - K)); hi = min(n1, K)
    p = 0.0
    for x in range(k1, hi + 1):
        p += math.comb(K, x) * math.comb(N - K, n1 - x)
    return min(1.0, p / denom)

def newcombe_diff_ci(k1, n1, k2, n2, z=Z):
    p1 = k1/n1 if n1 else float("nan"); p2 = k2/n2 if n2 else float("nan")
    l1, u1 = wilson(k1, n1, z); l2, u2 = wilson(k2, n2, z)
    d = p1 - p2
    lo = d - math.sqrt((p1-l1)**2 + (u2-p2)**2)
    hi = d + math.sqrt((u1-p1)**2 + (p2-l2)**2)
    return d, max(-1.0, lo), min(1.0, hi)

def holm(pvals, alpha=0.05):
    m = len(pvals); order = sorted(range(m), key=lambda i: pvals[i])
    adj = [1.0]*m; prev = 0.0
    for rank, i in enumerate(order):
        val = min(1.0, (m - rank) * pvals[i])
        val = max(prev, val)
        adj[i] = val; prev = val
    return adj, [bool(a < alpha) for a in adj]

# ---------------- load ----------------
def read_csv(path):
    with open(path, newline="") as fh:
        return list(csv.DictReader(fh))

def write_csv(path, rows, fields=None):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    if rows and fields is None:
        fields = list(rows[0].keys())
    with open(path, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=fields or [], extrasaction="ignore")
        w.writeheader(); w.writerows(rows)

def coord_key(model, v, vp, dt):
    return (model, round(float(v), 5), round(float(vp), 5), round(float(dt), 5))

def load_base():
    base = {}
    for r in read_csv(V6 + "/results/all_cells_v6.csv"):
        if r["on_base_grid"] != "1" or r["feasible"] != "1": continue
        k = coord_key(r["model"], r["v"], r["vp"], r["dt"])
        base[k] = {"v": k[1], "vp": k[2], "dt": k[3],
                   "k": int(r["k_failure"]), "n": int(r["n_valid"]),
                   "p": float(r["p_failure"]),
                   "label": {"high": "H", "low": "L", "uncertain": "U"}[r["fail_class20"]]}
    return base

def infeasible_coords():
    s = set()
    for m in ("lead", "vad"):
        for i in range(6):
            v = round(5.5 + 0.5*i, 5)
            for dt in (-1.0, -0.5):
                s.add((m, v, 1.0, round(dt, 5)))
    return s

def load_night():
    agg = collections.defaultdict(list)
    for r in read_csv(NIGHT + "/results/run_ledger.csv"):
        if r["count_valid"] != "1" or r["group"] == "E": continue
        k = coord_key(r["model"], r["v_target"], r["vp"], r["delta_t_target"])
        agg[k].append(int(r["off_failure"]))
    night = {}
    for k, rs in agg.items():
        kk = sum(rs); nn = len(rs)
        night[k] = {"k": kk, "n": nn, "p": kk/nn, "label": label_kn(kk, nn)}
    return night

def load_configs():
    sel = read_csv(V7 + "/configs/v7_candidate_selection.csv")
    meta = {r["task"]: r for r in sel}
    return sel, meta

def load_ledger(path):
    rows = read_csv(path) if os.path.exists(path) else []
    for r in rows:
        r["_valid"] = (r.get("count_valid") == "1")
        r["_failure"] = int(fnum(r.get("failure_circle"), 0) or 0)
        r["_failure_rect"] = int(fnum(r.get("failure_rect"), 0) or 0)
        r["_coll"] = int(fnum(r.get("collision_pedestrian"), 0) or 0)
        r["_near"] = int(fnum(r.get("near_miss_circle"), 0) or 0)
        r["_near_rect"] = int(fnum(r.get("near_miss_rect"), 0) or 0)
        r["_diff_rect"] = int(fnum(r.get("rect_vs_circle_diff_failure"), 0) or 0)
    return rows

def load_tasks_registry(sel):
    """unique dispatch tasks from config selection (exclude alias rows for dispatch stats)."""
    return {r["task"]: r for r in sel if not r.get("alias_of")}

def aggregate(ledger, registry, sel):
    # unique coordinates from valid runs
    coords = collections.defaultdict(lambda: {"valid": [], "attempts": []})
    for r in ledger:
        k = coord_key(r["model"], r["v_target"], r["vp"], r["delta_t_target"])
        coords[k]["attempts"].append(r)
        if r["_valid"]: coords[k]["valid"].append(r)
    coord_stats = {}
    for k, d in coords.items():
        vs = d["valid"]; n = len(vs); kf = sum(x["_failure"] for x in vs)
        kr = sum(x["_failure_rect"] for x in vs)
        kc = sum(x["_coll"] for x in vs); kn = sum(x["_near"] for x in vs)
        lo, hi = wilson(kf, n)
        coord_stats[k] = {
            "model": k[0], "v": k[1], "vp": k[2], "dt": k[3],
            "n_attempts": len(d["attempts"]), "n_valid": n,
            "n_invalid": len(d["attempts"]) - n,
            "k_failure": kf, "p_failure": (kf/n if n else float("nan")),
            "wilson_lo": lo, "wilson_hi": hi, "label": label_kn(kf, n),
            "k_collision": kc, "k_near_miss": kn,
            "k_rect_failure": kr, "p_rect_failure": (kr/n if n else float("nan")),
            "label_rect": label_kn(kr, n),
            "n_rect_diff_runs": sum(x["_diff_rect"] for x in vs),
            "n_near_threshold": sum(1 for x in vs if x.get("near_threshold") == "1"),
            "invalid_reasons": "|".join(sorted(set(x["invalid_reason"] for x in d["attempts"] if x["invalid_reason"]))),
            "valid_runs": vs,
        }
    # task-level stats (alias resolves to dispatch task)
    alias = {r["task"]: r.get("alias_of", "") for r in sel if r.get("alias_of")}
    task_stats = {}
    for tid, meta in registry.items():
        m = meta["model"]
        k = coord_key(m, meta["v"], meta["vp"], meta["dt"])
        cs = coord_stats.get(k)
        ts = dict(meta); ts["alias_of"] = ""; ts["coord_key"] = k
        if cs:
            for f in ("n_attempts","n_valid","n_invalid","k_failure","p_failure","wilson_lo","wilson_hi","label",
                      "k_collision","k_near_miss","k_rect_failure","p_rect_failure","label_rect",
                      "n_rect_diff_runs","n_near_threshold","invalid_reasons"):
                ts[f] = cs[f]
        else:
            for f in ("n_attempts","n_valid","n_invalid","k_failure","k_collision","k_near_miss",
                      "k_rect_failure","n_rect_diff_runs","n_near_threshold"):
                ts[f] = 0
            ts["p_failure"] = float("nan"); ts["wilson_lo"] = float("nan"); ts["wilson_hi"] = float("nan")
            ts["label"] = "N"; ts["p_rect_failure"] = float("nan"); ts["label_rect"] = "N"
            ts["invalid_reasons"] = ""
        task_stats[tid] = ts
    # alias task rows copy stats, marked reused
    for tid, src in alias.items():
        meta = next(r for r in sel if r["task"] == tid)
        ts = dict(task_stats.get(src, {}))
        ts.update({"task": tid, "group": meta["group"], "model": meta["model"],
                   "v": meta["v"], "vp": meta["vp"], "dt": meta["dt"],
                   "reason": meta["reason"], "endpoints": meta.get("endpoints", ""),
                   "alias_of": src, "reused_task": src, "coord_key": coord_key(meta["model"], meta["v"], meta["vp"], meta["dt"])})
        task_stats[tid] = ts
    return coord_stats, task_stats, alias

# ---------------- graph ----------------
def axial_edges(pts, max_gap=0.50001):
    pts = set(pts); es = set()
    for axis in (0, 1, 2):
        oth = [i for i in range(3) if i != axis]
        groups = collections.defaultdict(list)
        for p in pts: groups[(p[oth[0]], p[oth[1]])].append(p)
        for g, ks in groups.items():
            ks.sort(key=lambda p: p[axis])
            for a, b in zip(ks, ks[1:]):
                gap = round(b[axis] - a[axis], 6)
                if gap <= max_gap + 1e-9:
                    es.add((a, b) if a < b else (b, a))
    return es

def aux_edges(pts, include_body=False, max_gap=0.50001):
    pts = sorted(pts); es = set()
    for i, a in enumerate(pts):
        for b in pts[i+1:]:
            diffs = [abs(b[j]-a[j]) for j in range(3)]
            nd = sum(1 for d in diffs if d > 1e-9)
            if nd == 2 or (include_body and nd == 3):
                if all(d <= max_gap + 1e-9 for d in diffs if d > 1e-9):
                    es.add((a, b))
    return es

def comps(nodes, edges):
    nodes = set(nodes); adj = {n: [] for n in nodes}
    for a, b in edges:
        if a in adj and b in adj:
            adj[a].append(b); adj[b].append(a)
    seen = set(); out = []
    for n in sorted(nodes):
        if n in seen: continue
        stack = [n]; seen.add(n); comp = set([n])
        while stack:
            q = stack.pop()
            for y in adj[q]:
                if y not in seen:
                    seen.add(y); comp.add(y); stack.append(y)
        out.append(comp)
    return out, adj

def edge_types(edges, labels):
    c = collections.Counter()
    for a, b in edges:
        la, lb = labels.get(a, "N"), labels.get(b, "N")
        c["".join(sorted([la, lb]))] += 1
    return c

def articulation_and_bridges(nodesH, edgesH):
    nodesH = set(nodesH)
    es = [(a, b) for a, b in edgesH if a in nodesH and b in nodesH]
    base_n, _ = comps(nodesH, es)
    base_c = len(base_n)
    arts = []
    for x in sorted(nodesH):
        cc = len(comps(nodesH - {x}, es)[0])
        if cc > base_c: arts.append(x)
    bridges = []
    for e in es:
        cc = len(comps(nodesH, [x for x in es if x != e])[0])
        if cc > base_c: bridges.append(e)
    return arts, bridges

def graph_summary(model, labels, coords, aux_label="axial"):
    coords = set(coords)
    e_ax = axial_edges(coords)
    H = {p for p in coords if labels.get(p) == "H"}
    L = {p for p in coords if labels.get(p) == "L"}
    U = {p for p in coords if labels.get(p) == "U"}
    e_H = [(a, b) for a, b in e_ax if a in H and b in H]
    e_hu = [(a, b) for a, b in e_ax if {labels.get(a), labels.get(b)} == {"H", "U"}]
    e_hl = [(a, b) for a, b in e_ax if {labels.get(a), labels.get(b)} == {"H", "L"}]
    e_lu = [(a, b) for a, b in e_ax if {labels.get(a), labels.get(b)} == {"L", "U"}]
    e_u = [(a, b) for a, b in e_ax if a in U and b in U]
    compH, adjH = comps(H, e_H)
    compP, adjP = comps(H | U, [(a, b) for a, b in e_ax if a in (H | U) and b in (H | U)])
    arts, bridges = articulation_and_bridges(H, e_H)
    aux18 = aux_edges(coords, include_body=False)
    aux26 = aux_edges(coords, include_body=True)
    compH18, _ = comps(H, [e for e in aux18 if e[0] in H and e[1] in H])
    compH26, _ = comps(H, [e for e in aux26 if e[0] in H and e[1] in H])
    all_edge_types = edge_types(e_ax, labels)
    row = {
        "model": model, "graph": aux_label, "n_vertices": len(coords), "n_H": len(H), "n_L": len(L), "n_U": len(U),
        "n_axial_edges": len(e_ax), "HH_edges": len(e_H), "HL_edges": len(e_hl), "HU_edges": len(e_hu),
        "LU_edges": len(e_lu), "UU_edges": len(e_u),
        "H_components": len(compH),
        "H_component_sizes": "|".join(str(x) for x in sorted([len(c) for c in compH], reverse=True)),
        "possible_components": len(compP),
        "possible_component_sizes": "|".join(str(x) for x in sorted([len(c) for c in compP], reverse=True)),
        "H_articulation_points": len(arts), "H_bridges": len(bridges),
        "H_components_aux18": len(compH18), "H_components_aux26": len(compH26),
        "H_aux18_edges": sum(1 for e in aux18 if e[0] in H and e[1] in H),
        "H_aux26_edges": sum(1 for e in aux26 if e[0] in H and e[1] in H),
    }
    return row, {"edges_ax": e_ax, "H": H, "L": L, "U": U, "compH": compH, "compP": compP,
                 "adjH": adjH, "adjP": adjP, "arts": arts, "bridges": bridges, "labels": labels}

def shortest_path(start, goal, allowed, edges, labels=None, u_penalty=10.0):
    """Dijkstra; cost = (#edges + u_penalty * #U vertices entered), tie-break edge count."""
    labels = labels or {}
    adj = collections.defaultdict(list)
    for a, b in edges:
        if a in allowed and b in allowed:
            adj[a].append(b); adj[b].append(a)
    if start not in allowed or goal not in allowed: return None, None
    pq = [(0.0, 0, start, [start])]; best = {start: (0.0, 0)}
    while pq:
        cost, ec, x, path = heapq.heappop(pq)
        if x == goal: return cost, path
        if (cost, ec) > best.get(x, (1e18, 1e18)): continue
        for y in adj[x]:
            nc = cost + 1 + (u_penalty if labels.get(y) == "U" else 0)
            ne = ec + 1
            if (nc, ne) < best.get(y, (1e18, 1e18)):
                best[y] = (nc, ne)
                heapq.heappush(pq, (nc, ne, y, path + [y]))
    return None, None

def path_plane(path):
    """Return axis index if all path vertices share one coordinate value, else None."""
    for axis in (0, 1, 2):
        vals = {round(p[axis], 5) for p in path}
        if len(vals) == 1: return axis
    return None

def in_plane_path(start, goal, allowed, edges, axis, value, labels=None):
    plane = {p for p in allowed if abs(p[axis] - value) < 1e-6}
    es = [(a, b) for a, b in edges if a in plane and b in plane]
    return shortest_path(start, goal, plane, es, labels)

def off_plane_path(start, goal, allowed, edges, labels, shared_axes, u_penalty=10.0, max_paths=3000):
    """Shortest SIMPLE path not contained in any single shared-coordinate plane
    through start/goal (i.e. for every shared axis it visits a vertex off that plane)."""
    import networkx as nx
    G = nx.DiGraph()
    for a, b in edges:
        if a in allowed and b in allowed:
            G.add_edge(a, b, weight=1 + (u_penalty if labels.get(b) == "U" else 0))
            G.add_edge(b, a, weight=1 + (u_penalty if labels.get(a) == "U" else 0))
    if start not in G or goal not in G or not shared_axes:
        return None, None, None
    try:
        gen = nx.shortest_simple_paths(G, start, goal, weight="weight")
        for idx, path in enumerate(gen):
            if idx > max_paths: break
            in_plane = any(all(abs(p[ax] - start[ax]) < 1e-6 for p in path) for ax in shared_axes)
            if in_plane: continue
            nU = sum(1 for x in path if labels.get(x) == "U")
            return len(path) - 1 + u_penalty * nU, path, nU
    except Exception:
        return None, None, None
    return None, None, None

def load_rect_stats():
    return {}

def coord_tuple(row):
    return (round(float(row["v_target"]), 5), round(float(row["vp"]), 5), round(float(row["delta_t_target"]), 5))

def fmt_float(x, nd=5):
    if x is None: return ""
    try:
        if math.isnan(x): return ""
    except Exception:
        pass
    return ("%."+str(nd)+"f") % x

def main():
    base = load_base(); night = load_night(); sel, meta = load_configs(); registry = load_tasks_registry(sel)
    ledger = load_ledger(LEDGER)
    coord_stats, task_stats, alias = aggregate(ledger, registry, sel)
    infeas = infeasible_coords()
    print("ledger rows", len(ledger), "valid", sum(1 for r in ledger if r["_valid"]), "unique coords", len(coord_stats))

    # ---------- tasks_v7 table ----------
    task_rows = []
    for tid, ts in task_stats.items():
        ck = ts["coord_key"]
        b = base.get(ck); nl = night.get(ck)
        rest = {k: v for k, v in ts.items() if k not in ("coord_key", "valid_runs")}
        rest.update({
            "base_label": b["label"] if b else "", "base_k_n": ("%d/%d" % (b["k"], b["n"])) if b else "",
            "night_label": nl["label"] if nl else "", "night_k_n": ("%d/%d" % (nl["k"], nl["n"])) if nl else "",
            "coord_key": "%s|%.5f|%.5f|%.5f" % ck,
        })
        task_rows.append(rest)
    group_order = {"B1": 0, "B2": 1, "B3": 2, "B4": 3, "C_boundary": 4, "C_bridge": 5, "C_cross": 6, "C_diff": 7}
    task_rows.sort(key=lambda r: (group_order.get(r["group"], 9), r["model"], float(r["v"]), float(r["vp"]), float(r["dt"]), r["task"]))
    write_csv(OUT + "/tasks_v7.csv", task_rows)
    # unique coordinate table
    coord_rows = []
    for k, cs in sorted(coord_stats.items(), key=lambda kv: (kv[0][0], kv[0][1], kv[0][2], kv[0][3])):
        b = base.get(k); nl = night.get(k)
        coord_rows.append({
            "model": k[0], "v": k[1], "vp": k[2], "dt": k[3],
            "n_attempts": cs["n_attempts"], "n_valid": cs["n_valid"], "n_invalid": cs["n_invalid"],
            "k_failure": cs["k_failure"], "p_failure": fmt_float(cs["p_failure"], 6),
            "wilson_lo": fmt_float(cs["wilson_lo"], 6), "wilson_hi": fmt_float(cs["wilson_hi"], 6),
            "label": cs["label"], "k_collision": cs["k_collision"], "k_near_miss": cs["k_near_miss"],
            "k_rect_failure": cs["k_rect_failure"], "p_rect_failure": fmt_float(cs["p_rect_failure"], 6),
            "label_rect": cs["label_rect"], "n_rect_diff_runs": cs["n_rect_diff_runs"],
            "n_near_threshold": cs["n_near_threshold"], "invalid_reasons": cs["invalid_reasons"],
            "base_label": b["label"] if b else "", "base_k_n": ("%d/%d" % (b["k"], b["n"])) if b else "",
            "night_label": nl["label"] if nl else "", "night_k_n": ("%d/%d" % (nl["k"], nl["n"])) if nl else "",
            "overlaps_base": int(k in base), "overlaps_night": int(k in night),
        })
    write_csv(OUT + "/points_unique_v7.csv", coord_rows)

    # ---------- formal tests B1/B2 (first-batch 20/point only) ----------
    def get(tid):
        return task_stats.get(tid, {"k_failure": 0, "n_valid": 0, "p_failure": float("nan"),
                                     "v": "", "vp": "", "dt": "", "model": ""})
    tests_def = [
        ("T1_VAD_middle_gt_left", "vad", "B1_VAD_02", "B1_VAD_01"),
        ("T2_VAD_middle_gt_right", "vad", "B1_VAD_02", "B1_VAD_03"),
        ("T3_LEAD_lower_speed_gt_higher", "lead", "B2_LEAD_01", "B2_LEAD_02"),
    ]
    formal_rows = []; raw_ps = []
    for tid, model, a_id, b_id in tests_def:
        a = get(a_id); b = get(b_id)
        ka, na = a["k_failure"], a["n_valid"]; kb, nb = b["k_failure"], b["n_valid"]
        if na == 0 or nb == 0:
            raw_p = float("nan"); d, lo, hi = float("nan"), float("nan"), float("nan")
        else:
            raw_p = fisher_greater(ka, na, kb, nb)
            d, lo, hi = newcombe_diff_ci(ka, na, kb, nb)
        raw_ps.append(raw_p)
        formal_rows.append({
            "test_id": tid, "model": model,
            "a_task": a_id, "a_v": a["v"], "a_vp": a["vp"], "a_dt": a["dt"],
            "a_k": ka, "a_n": na, "a_p": fmt_float(ka/na if na else float("nan"), 6),
            "a_wilson_lo": fmt_float(wilson(ka, na)[0] if na else float("nan"), 6),
            "a_wilson_hi": fmt_float(wilson(ka, na)[1] if na else float("nan"), 6),
            "b_task": b_id, "b_v": b["v"], "b_vp": b["vp"], "b_dt": b["dt"],
            "b_k": kb, "b_n": nb, "b_p": fmt_float(kb/nb if nb else float("nan"), 6),
            "b_wilson_lo": fmt_float(wilson(kb, nb)[0] if nb else float("nan"), 6),
            "b_wilson_hi": fmt_float(wilson(kb, nb)[1] if nb else float("nan"), 6),
            "alternative": "a > b", "diff_p_a_minus_b": fmt_float(d, 6),
            "diff_ci95_lo": fmt_float(lo, 6), "diff_ci95_hi": fmt_float(hi, 6),
            "fisher_p_one_sided_raw": (("%.6g" % raw_p) if not math.isnan(raw_p) else ""),
            "direction_observed": int(ka/na > kb/nb) if na and nb else "",
            "only_first_batch_20": 1,
        })
    if all(not math.isnan(x) for x in raw_ps):
        adj, rej = holm(raw_ps, 0.05)
    else:
        adj = [float("nan")]*len(raw_ps); rej = [False]*len(raw_ps)
    for r, a, rj in zip(formal_rows, adj, rej):
        r["holm_adjusted_p"] = (("%.6g" % a) if not math.isnan(a) else "")
        r["reject_holm_0p05"] = int(rj)
    # family conclusions
    vad_left, vad_right = rej[0] and formal_rows[0]["direction_observed"] == 1, rej[1] and formal_rows[1]["direction_observed"] == 1
    lead_step = rej[2] and formal_rows[2]["direction_observed"] == 1
    formal_summary = {
        "VAD_middle_gt_left_reject": bool(vad_left), "VAD_middle_gt_right_reject": bool(vad_right),
        "VAD_nonmonotonic_3pts_established": bool(vad_left and vad_right),
        "LEAD_speed_drop_established": bool(lead_step),
        "note": "VAD non-monotonicity requires both one-sided tests (middle > both ends) after Holm; a single step is not non-monotonicity.",
    }
    for r in formal_rows:
        if r["model"] == "vad":
            r["family_note"] = "VAD middle dt=-0.25 > end (support both sides only if both T1 and T2 reject)" if r["task" if False else "test_id"] else ""
    write_csv(OUT + "/formal_tests_v7.csv", formal_rows)
    json.dump(formal_summary, open(OUT + "/formal_tests_v7_summary.json", "w"), indent=1)
    print("formal", formal_summary)

    # ---------- base and unified graph structure ----------
    models = ("lead", "vad")
    base_coords = {m: {k[1:] for k in base if k[0] == m} for m in models}
    base_labels = {m: {k[1:]: base[k]["label"] for k in base if k[0] == m} for m in models}
    v7_coords = {m: {k[1:] for k in coord_stats if k[0] == m and coord_stats[k]["n_valid"] > 0} for m in models}
    v7_labels = {m: {k[1:]: coord_stats[k]["label"] for k in coord_stats if k[0] == m and coord_stats[k]["n_valid"] > 0} for m in models}
    v7_labels_rect = {m: {k[1:]: coord_stats[k]["label_rect"] for k in coord_stats if k[0] == m and coord_stats[k]["n_valid"] > 0} for m in models}
    uni_coords = {m: base_coords[m] | v7_coords[m] for m in models}
    uni_labels = {m: dict(base_labels[m]) for m in models}
    for m in models: uni_labels[m].update(v7_labels[m])
    uni_src = {m: {p: ("V7" if p in v7_coords[m] else "V6B") for p in uni_coords[m]} for m in models}
    # night-overlay sensitivity labels/coords
    night_coords = {m: {k[1:] for k in night if k[0] == m} for m in models}
    night_labels = {m: {k[1:]: night[k]["label"] for k in night if k[0] == m} for m in models}
    uni_night_coords = {m: uni_coords[m] | night_coords[m] for m in models}
    uni_night_labels = {m: dict(uni_labels[m]) for m in models}
    for m in models:
        for p, lab in night_labels[m].items():
            if p not in v7_coords[m]:
                uni_night_labels[m][p] = lab
    uni_rect_coords = {m: set(uni_coords[m]) for m in models}
    uni_rect_labels = {m: dict(uni_labels[m]) for m in models}
    for m in models: uni_rect_labels[m].update(v7_labels_rect[m])

    struct_rows = []; graphs = {}
    for tag, coords_d, labels_d, rows_out in (
            ("V6B_base", base_coords, base_labels, struct_rows),
            ("V7_unified", uni_coords, uni_labels, struct_rows),
            ("V7_unified_plus_night", uni_night_coords, uni_night_labels, struct_rows),
            ("V7_unified_rect_ttc", uni_rect_coords, uni_rect_labels, struct_rows)):
        for m in models:
            row, g = graph_summary(m, labels_d[m], coords_d[m], aux_label=tag)
            row["graph"] = tag
            rows_out.append(row)
            graphs[(tag, m)] = g
    write_csv(OUT + "/structure_v7.csv", struct_rows)
    # edges table unified
    edge_rows = []
    for m in models:
        g = graphs[("V7_unified", m)]
        for a, b in sorted(g["edges_ax"]):
            la = uni_labels[m].get(a, "N"); lb = uni_labels[m].get(b, "N")
            src = "+".join(sorted({uni_src[m].get(a, "?"), uni_src[m].get(b, "?")}))
            edge_rows.append({"model": m,
                              "a_v": a[0], "a_vp": a[1], "a_dt": a[2], "a_label": la, "a_source": uni_src[m].get(a, ""),
                              "b_v": b[0], "b_vp": b[1], "b_dt": b[2], "b_label": lb, "b_source": uni_src[m].get(b, ""),
                              "edge_pair": "".join(sorted([la, lb])), "source_pair": src})
    write_csv(OUT + "/graph_edges_unified_v7.csv", edge_rows)

    # flips
    flip_rows = []
    for k, cs in sorted(coord_stats.items()):
        b = base.get(k); nl = night.get(k)
        if b and cs["label"] != b["label"]:
            flip_rows.append({"layer_a": "V6B_base", "layer_b": "V7", "model": k[0], "v": k[1], "vp": k[2], "dt": k[3],
                              "label_a": b["label"], "k_n_a": "%d/%d" % (b["k"], b["n"]),
                              "label_b": cs["label"], "k_n_b": "%d/%d" % (cs["k_failure"], cs["n_valid"])})
        if nl and cs["label"] != nl["label"]:
            flip_rows.append({"layer_a": "V6night", "layer_b": "V7", "model": k[0], "v": k[1], "vp": k[2], "dt": k[3],
                              "label_a": nl["label"], "k_n_a": "%d/%d" % (nl["k"], nl["n"]),
                              "label_b": cs["label"], "k_n_b": "%d/%d" % (cs["k_failure"], cs["n_valid"])})
    for k, nl in sorted(night.items()):
        b = base.get(k)
        if b and nl["label"] != b["label"]:
            flip_rows.append({"layer_a": "V6B_base", "layer_b": "V6night", "model": k[0], "v": k[1], "vp": k[2], "dt": k[3],
                              "label_a": b["label"], "k_n_a": "%d/%d" % (b["k"], b["n"]),
                              "label_b": nl["label"], "k_n_b": "%d/%d" % (nl["k"], nl["n"])})
    flip_rows.sort(key=lambda r: (r["model"], r["layer_a"], r["layer_b"], r["v"], r["vp"], r["dt"]))
    write_csv(OUT + "/flips_v7.csv", flip_rows)

    # structural evidence per candidate/task
    ev_rows = []
    for tid, ts in sorted(task_stats.items(), key=lambda kv: (group_order.get(kv[1]["group"], 9), kv[1]["model"], kv[1]["task"])):
        ck = ts["coord_key"]; b = base.get(ck); nl = night.get(ck)
        lab = ts["label"]; base_lab = b["label"] if b else ""; night_lab = nl["label"] if nl else ""
        changes = []
        if base_lab and lab != base_lab: changes.append("base:%s->V7:%s" % (base_lab, lab))
        if night_lab and lab != night_lab: changes.append("night:%s->V7:%s" % (night_lab, lab))
        notes = []
        if ts["alias_of"]: notes.append("reuses %s (same coordinate); not a separate denominator" % ts["alias_of"])
        if ts["n_valid"] > 20 and ts["group"].startswith("C"): notes.append("includes adaptive follow-up repeats to n=%d" % ts["n_valid"])
        if lab == "U": notes.append("U: cannot classify at alpha=0.20 with n=%d" % ts["n_valid"])
        if ts["label_rect"] and ts["label_rect"] != lab: notes.append("rect-TTC label %s differs" % ts["label_rect"])
        if ts["n_rect_diff_runs"]: notes.append("%d run(s) circle/rect failure differ" % ts["n_rect_diff_runs"])
        ev_rows.append({
            "task": tid, "group": ts["group"], "model": ts["model"],
            "v": ts["v"], "vp": ts["vp"], "dt": ts["dt"],
            "role": ts["group"], "endpoints": ts.get("endpoints", ""),
            "slice": "fixed coordinates: v=%s, vp=%s, dt=%s" % (ts["v"], ts["vp"], ts["dt"]),
            "trigger_reason": ts["reason"], "affected_conclusion": ts.get("endpoints", ""),
            "base_label": base_lab, "base_k_n": ("%d/%d" % (b["k"], b["n"])) if b else "",
            "night_label": night_lab, "night_k_n": ("%d/%d" % (nl["k"], nl["n"])) if nl else "",
            "v7_label": lab, "v7_k_n": "%d/%d" % (ts["k_failure"], ts["n_valid"]),
            "v7_p": fmt_float(ts["p_failure"], 5), "v7_wilson_lo": fmt_float(ts["wilson_lo"], 5),
            "v7_wilson_hi": fmt_float(ts["wilson_hi"], 5),
            "v7_collisions": ts["k_collision"], "v7_near_misses": ts["k_near_miss"],
            "rect_label": ts["label_rect"], "rect_k_n": "%d/%d" % (ts["k_rect_failure"], ts["n_valid"]),
            "rect_changes_label": int(bool(ts["label_rect"] and ts["label_rect"] != lab)),
            "label_change_vs_base": int(bool(base_lab and base_lab != lab)),
            "label_change_vs_night": int(bool(night_lab and night_lab != lab)),
            "changes": ";".join(changes), "notes": "; ".join(notes),
        })
    write_csv(OUT + "/structural_evidence_v7.csv", ev_rows)

    # model comparison on aligned coords (base+V7)
    shared = sorted(set(uni_coords["lead"]) & set(uni_coords["vad"]))
    diff_rows = []; pair_counts = collections.Counter()
    hl_opp = []
    for p in shared:
        ll = uni_labels["lead"].get(p, "N"); vl = uni_labels["vad"].get(p, "N")
        ls = "V7" if p in v7_coords["lead"] else "V6B"
        vs = "V7" if p in v7_coords["vad"] else "V6B"
        def details(m, lab):
            ck = (m,) + p
            if ck in coord_stats:
                cs = coord_stats[ck]
                return cs["k_failure"], cs["n_valid"], cs["p_failure"]
            bk = base.get(ck)
            if bk: return bk["k"], bk["n"], bk["p"]
            return "", "", float("nan")
        lk, ln, lp = details("lead", ll); vk, vn, vp = details("vad", vl)
        pair = "%s/%s" % (ll, vl); pair_counts[pair] += 1
        if {ll, vl} == {"H", "L"}: hl_opp.append({"v": p[0], "vp": p[1], "dt": p[2], "lead_label": ll, "vad_label": vl,
                                                  "lead_p": fmt_float(lp, 5), "vad_p": fmt_float(vp, 5)})
        diff_rows.append({
            "v": p[0], "vp": p[1], "dt": p[2],
            "lead_label": ll, "lead_k": lk, "lead_n": ln, "lead_p": fmt_float(lp, 5), "lead_source": ls,
            "vad_label": vl, "vad_k": vk, "vad_n": vn, "vad_p": fmt_float(vp, 5), "vad_source": vs,
            "pair": pair, "prob_diff_lead_minus_vad": fmt_float(lp - vp, 5) if ln and vn else "",
            "both_H": int(ll == "H" and vl == "H"),
            "lead_H_only": int(ll == "H" and vl != "H"), "vad_H_only": int(vl == "H" and ll != "H"),
            "opposite_HL": int({ll, vl} == {"H", "L"}),
        })
    both_H = sum(1 for r in diff_rows if r["both_H"])
    union_H = sum(1 for r in diff_rows if r["lead_label"] == "H" or r["vad_label"] == "H")
    diff_summary = {"aligned_coords": len(shared), "pair_counts": dict(sorted(pair_counts.items())),
                    "both_H": both_H, "union_H": union_H,
                    "jaccard": (both_H/union_H if union_H else None),
                    "opposite_HL_pairs": hl_opp}
    write_csv(OUT + "/model_diff_v7.csv", diff_rows)
    json.dump(diff_summary, open(OUT + "/model_diff_v7_summary.json", "w"), indent=1)

    # TTC rect sensitivity
    sens_rows = []
    for k, cs in sorted(coord_stats.items()):
        fdiff = cs["n_rect_diff_runs"] > 0
        ldiff = cs["label_rect"] != cs["label"]
        if fdiff or ldiff or cs["n_near_threshold"] or (cs["k_near_miss"] > 0):
            sens_rows.append({"model": k[0], "v": k[1], "vp": k[2], "dt": k[3],
                              "n_valid": cs["n_valid"], "circle_k": cs["k_failure"], "circle_label": cs["label"],
                              "circle_p": fmt_float(cs["p_failure"], 5),
                              "rect_k": cs["k_rect_failure"], "rect_label": cs["label_rect"],
                              "rect_p": fmt_float(cs["p_rect_failure"], 5),
                              "n_runs_circle_rect_differ": cs["n_rect_diff_runs"],
                              "label_changes_circle_vs_rect": int(ldiff),
                              "n_near_threshold_0p9_1p1": cs["n_near_threshold"],
                              "n_circle_near_miss": cs["k_near_miss"],
                              "n_circle_collision": cs["k_collision"],
                              "affected_runs": "|".join(x["run_id"] for x in cs["valid_runs"] if x["_diff_rect"])})
    write_csv(OUT + "/ttc_sensitivity_v7.csv", sens_rows)

    # path / bottleneck analysis
    path_rows = []; path_draw = {}
    for m in models:
        g = graphs[("V7_unified", m)]
        labels = uni_labels[m]; edges = g["edges_ax"]
        compsH = g["compH"]; allH = g["H"]
        # candidate endpoints
        endpoints = None; reason = ""
        if len(compsH) > 1:
            comps_sorted = sorted(compsH, key=len)
            Sset = comps_sorted[0]
            # nearest H node outside smallest comp (Euclidean)
            best = None
            for s in sorted(Sset):
                for t in sorted(allH - Sset):
                    d = math.dist(s, t)
                    key = (d, s, t)
                    if best is None or key < best[0]: best = (key, s, t)
            _, S, T = best
            endpoints = (S, T); reason = "H graph has %d components; nearest pair across smallest component" % len(compsH)
        else:
            # choose unresolved U among C_bridge points with most H neighbours
            best = None
            for tid, ts in task_stats.items():
                if ts["model"] != m or ts["group"] not in ("C_bridge", "C_boundary", "C_cross"): continue
                p = (ts["coord_key"][1], ts["coord_key"][2], ts["coord_key"][3])
                if p not in uni_coords[m] or labels.get(p) != "U": continue
                hn = [q for q in allH if (q, p) in edges or (p, q) in edges]
                # prefer bridge points
                score = (1 if ts["group"] == "C_bridge" else 0, len(hn), tid)
                if best is None or score > best[0]: best = (score, p, hn, tid)
            if best:
                _, pU, hn, tid = best
                if len(hn) >= 2:
                    hn = sorted(hn)
                    # pick two H neighbors with different axes relative to U
                    S = hn[0]; T = hn[-1]
                    for a, b in itertools.combinations(hn, 2):
                        ax_a = [i for i in range(3) if abs(a[i]-pU[i]) > 1e-9]
                        ax_b = [i for i in range(3) if abs(b[i]-pU[i]) > 1e-9]
                        if ax_a != ax_b:
                            S, T = a, b; break
                    endpoints = (S, T); reason = "key U %s (%s, %d H neighbours); test possible route via U" % (pU, tid, len(hn))
                else:
                    S = pU; T = sorted(allH)[0]
                    endpoints = (S, T); reason = "key U %s (%s) vs nearest/extreme H node" % (pU, tid)
            else:
                # no multi-comp, no U candidate: choose H endpoints along most L-blocked plane? just farthest H pair in 3D
                Hl = sorted(allH)
                if Hl:
                    S = Hl[0]; T = max(Hl, key=lambda t: math.dist(S, t))
                    endpoints = (S, T); reason = "H graph single component; no unresolved C bridge; show possible-route envelope for farthest H pair"
        if endpoints:
            S, T = endpoints
            allowed = g["H"] | g["U"]
            pathH = shortest_path(S, T, g["H"], edges, labels)[1] if (S in g["H"] and T in g["H"]) else None
            costP, pathP = shortest_path(S, T, allowed, edges, labels)
            if pathP is None:
                # if S is U, try possible shortest from S to T
                pathP = None
            shared_axes = [i for i in range(3) if abs(S[i]-T[i]) < 1e-9]
            plane_routes = []
            for axis in shared_axes:
                c, pp = in_plane_path(S, T, allowed, edges, axis, S[axis], labels)
                if pp: plane_routes.append((axis, S[axis], pp))
            # off-plane alternatives
            off_cost, offP, off_nU = off_plane_path(S, T, allowed, edges, labels, shared_axes)
            offH_cost, offH, offH_nU = off_plane_path(S, T, g["H"], edges, labels, shared_axes) if (S in g["H"] and T in g["H"]) else (None, None, None)
            # identify key U bottleneck task
            u_point = None; u_task = ""; u_kn = ""; u_label = ""
            if pathP:
                for x in pathP:
                    if labels.get(x) == "U":
                        for tid, ts in task_stats.items():
                            if ts["model"] == m and (round(float(ts["v"]),5), round(float(ts["vp"]),5), round(float(ts["dt"]),5)) == x and not ts["alias_of"]:
                                u_point = x; u_task = tid; u_kn = "%d/%d" % (ts["k_failure"], ts["n_valid"]); u_label = ts["label"]; break
                    if u_point: break
            if u_point is None:
                for tid, ts in task_stats.items():
                    if ts["model"] == m and ts["group"] == "C_bridge" and ts["label"] == "U":
                        x = (round(float(ts["v"]),5), round(float(ts["vp"]),5), round(float(ts["dt"]),5))
                        nbrH = [q for q in g["H"] if (q, x) in edges or (x, q) in edges]
                        if len(nbrH) >= 2:
                            u_point = x; u_task = tid; u_kn = "%d/%d" % (ts["k_failure"], ts["n_valid"]); u_label = ts["label"]; break
            path_rows.append({
                "model": m, "endpoint_s": "%s|%s|%s" % S, "endpoint_t": "%s|%s|%s" % T,
                "s_label": labels.get(S, "?"), "t_label": labels.get(T, "?"),
                "reason": reason,
                "conservative_H_path_exists": int(pathH is not None),
                "conservative_H_path_len": len(pathH) if pathH else "",
                "conservative_H_path": "->".join("%.5g,%.5g,%.5g" % x for x in pathH) if pathH else "",
                "possible_path_exists": int(pathP is not None),
                "possible_path_len": len(pathP) if pathP else "",
                "possible_path_n_U": sum(1 for x in pathP if labels.get(x) == "U") if pathP else "",
                "possible_path": "->".join("%.5g,%.5g,%.5g" % x for x in pathP) if pathP else "",
                "in_plane_possible_route_axes": "|".join(str(a) for a, _, _ in plane_routes),
                "in_plane_possible_route_exists": int(bool(plane_routes)),
                "in_plane_conservative_H_path_exists": int(any(shortest_path(S, T, g["H"], [(a,b) for a,b in edges if abs(a[ax]-val)<1e-6 and abs(b[ax]-val)<1e-6], labels)[1] is not None for ax in shared_axes for val in [S[ax]]) if (S in g["H"] and T in g["H"]) else 0),
                "off_plane_possible_path_exists": int(offP is not None),
                "off_plane_possible_path_len": len(offP) if offP else "",
                "off_plane_possible_path_n_U": off_nU if offP else "",
                "off_plane_possible_path": "->".join("%.5g,%.5g,%.5g" % x for x in offP) if offP else "",
                "off_plane_conservative_H_path_exists": int(offH is not None),
                "off_plane_conservative_H_path": "->".join("%.5g,%.5g,%.5g" % x for x in offH) if offH else "",
                "path_stays_in_one_plane_axis": (str(path_plane(pathP)) if pathP else ""),
                "key_U_task": u_task, "key_U_point": ("%s|%s|%s" % u_point) if u_point else "",
                "key_U_k_n": u_kn, "key_U_label": u_label,
            })
            path_draw[m] = {"S": S, "T": T, "pathH": pathH, "pathP": pathP,
                            "plane_routes": plane_routes, "reason": reason,
                            "offP": offP, "offH": offH, "u_point": u_point, "u_task": u_task, "u_kn": u_kn}
    write_csv(OUT + "/path_analysis_v7.csv", path_rows)

    # follow-up decisions (initial, evidence-driven)
    fu_rows = []
    for m in models:
        g = graphs[("V7_unified", m)]
        compsH = g["compH"]
        for tid, ts in sorted(task_stats.items()):
            if ts["model"] != m or ts["alias_of"]: continue
            p = (ts["coord_key"][1], ts["coord_key"][2], ts["coord_key"][3])
            if p not in uni_coords[m]: continue
            lab = uni_labels[m].get(p)
            if ts["group"] == "C_bridge" and lab == "U":
                # decisive if removing/classifying it changes H-component count when H (connects >=2 H components in possible graph?) or it is an isolated comp link
                Hset = g["H"]
                # potential: if point were H, would it merge H components?
                nbrH = {q for q in Hset if (q, p) in g["edges_ax"] or (p, q) in g["edges_ax"]}
                comp_id = {}
                for ci, comp in enumerate(compsH):
                    for q in comp: comp_id[q] = ci
                merge_ids = {comp_id[q] for q in nbrH if q in comp_id}
                decisive = len(merge_ids) >= 2
                fu_rows.append({
                    "trigger": "key U bridge point (20 valid, still U)",
                    "model": m, "task": tid, "v": ts["v"], "vp": ts["vp"], "dt": ts["dt"],
                    "current_k_n": "%d/%d" % (ts["k_failure"], ts["n_valid"]), "current_label": lab,
                    "changes_connectivity_if_H": int(len(merge_ids) >= 2),
                    "H_component_ids_touched": "|".join(str(x) for x in sorted(merge_ids)),
                    "decision": "topup_to_40" if decisive else "stop_keep_U",
                    "rule": "key U deciding route/connectivity -> add 20 fresh repeats (new seeds); stop if stable or 40 still U",
                })
            elif ts["group"] in ("C_bridge", "C_boundary") and lab == "L":
                fu_rows.append({
                    "trigger": "route/edge candidate measured L",
                    "model": m, "task": tid, "v": ts["v"], "vp": ts["vp"], "dt": ts["dt"],
                    "current_k_n": "%d/%d" % (ts["k_failure"], ts["n_valid"]), "current_label": lab,
                    "changes_connectivity_if_H": 0, "H_component_ids_touched": "",
                    "decision": "stop_route_keep_L", "rule": "direct route containing L stops; look for feasible detour in other dimensions",
                })
    write_csv(OUT + "/followup_decisions_v7.csv", fu_rows)

    # save intermediate payload for figures
    import pickle
    with open(OUT + "/.v7_analysis_payload.pkl", "wb") as fh:
        pickle.dump({
            "base": base, "night": night, "coord_stats": coord_stats, "task_stats": task_stats,
            "uni_coords": uni_coords, "uni_labels": uni_labels, "uni_src": uni_src,
            "graphs": graphs, "path_draw": path_draw, "task_rows": task_rows,
            "struct_rows": struct_rows, "diff_rows": diff_rows, "diff_summary": diff_summary,
            "sens_rows": sens_rows, "path_rows": path_rows, "formal_rows": formal_rows,
            "formal_summary": formal_summary, "flip_rows": flip_rows, "infeas": infeas,
            "meta": meta, "sel": sel, "registry": registry,
        }, fh)
    print("tables written to", OUT)

if __name__ == "__main__":
    main()
