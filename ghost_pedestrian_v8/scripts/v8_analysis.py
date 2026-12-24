#!/usr/bin/env python3
"""V8 offline analysis:
- A historical C/F decomposition (read or recompute summary)
- B1/C1 multi-resolution line tables (0.5/0.25/0.125)
- D1/D2 local 3D block graphs, plane/line/3D path checks, critical nodes, 2D detour check
- points_v8.csv, components_v8.csv, paths_v8.csv, followup_v8.csv, detour_check_v8.csv
- payload pkl for figures
"""
import os, sys, csv, json, math, collections, pickle, itertools
import networkx as nx
HERE = os.path.dirname(os.path.abspath(__file__))
REPO = "/home/lab2439/Work/XXL/repo/carla-autodrive-validation"
V8 = REPO + "/ghost_pedestrian_v8"
RES = V8 + "/results"
LEDGER = os.environ.get("V8_LEDGER", RES + "/run_ledger_v8.csv")
ALPHA = 0.20; Z = 1.96
os.makedirs(RES, exist_ok=True)

V13 = [round(6.0 + 0.125*i, 5) for i in range(13)]
V7 = [round(6.0 + 0.25*i, 5) for i in range(7)]
B1 = [(v, 1.5, -1.0) for v in V13]
C1 = [(v, 2.0, 0.5) for v in V13]
D1_all = [(v, vp, dt) for v in V7 for vp in (1.5, 1.75, 2.0) for dt in (-1.0, -0.75, -0.5)]
D2_all = [(v, vp, dt) for v in V7 for vp in (1.75, 2.0, 2.25) for dt in (0.25, 0.5, 0.75)]
D1_shared = [(v, 1.5, -1.0) for v in V7]
D2_shared = [(v, 2.0, 0.5) for v in V7]
D1_fine = [(v, 1.5, -1.0) for v in V13]
D2_fine = [(v, 2.0, 0.5) for v in V13]

def read_csv(p):
    if not os.path.exists(p): return []
    with open(p, newline="") as fh: return list(csv.DictReader(fh))

def write_csv(p, rows):
    if not rows:
        open(p, "w").close(); return
    with open(p, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()), extrasaction="ignore")
        w.writeheader(); w.writerows(rows)

def fnum(x, d=None):
    try:
        if x is None or x == "": return d
        return float(x)
    except Exception: return d

def wilson(k, n, z=Z):
    if n <= 0: return (float("nan"), float("nan"))
    p = k/float(n); d = 1.0 + z*z/n
    c = (p + z*z/(2*n))/d
    h = z*math.sqrt(p*(1-p)/n + z*z/(4*n*n))/d
    return max(0.0, c-h), min(1.0, c+h)

def label_kn(k, n):
    if n <= 0: return "N"
    lo, hi = wilson(k, n)
    if lo >= ALPHA: return "H"
    if hi < ALPHA: return "L"
    return "U"

def fmt(x, nd=5):
    if x is None: return ""
    try:
        if math.isnan(x): return ""
    except Exception: pass
    return ("%."+str(nd)+"f") % x

def pkey(model, v, vp, dt):
    return (model, round(float(v), 5), round(float(vp), 5), round(float(dt), 5))

def p3(v, vp, dt):
    return (round(float(v), 5), round(float(vp), 5), round(float(dt), 5))

def axial_edges(pts, max_gap=0.25001):
    pts = set(pts); es = set()
    for axis in range(3):
        oth = [i for i in range(3) if i != axis]
        groups = collections.defaultdict(list)
        for p in pts: groups[(p[oth[0]], p[oth[1]])].append(p)
        for g, ks in groups.items():
            ks.sort(key=lambda p: p[axis])
            for a, b in zip(ks, ks[1:]):
                gap = round(b[axis] - a[axis], 6)
                if gap <= max_gap + 1e-9 and gap > 1e-9:
                    es.add((a, b) if a < b else (b, a))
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

def bfs_path(start, goal, allowed, edges):
    if start not in allowed or goal not in allowed: return None
    if start == goal: return [start]
    adj = collections.defaultdict(list)
    for a, b in edges:
        if a in allowed and b in allowed:
            adj[a].append(b); adj[b].append(a)
    q = collections.deque([[start]]); seen = {start}
    while q:
        path = q.popleft()
        x = path[-1]
        for y in adj[x]:
            if y not in seen:
                seen.add(y); np_ = path + [y]
                if y == goal: return np_
                q.append(np_)
    return None

def path_str(path):
    return " -> ".join("%.3f,%.3f,%+.3f" % p for p in path) if path else ""

def main():
    ledger = read_csv(LEDGER)
    if not ledger:
        raise SystemExit("no ledger %s" % LEDGER)
    points_meta = {(r["model"], round(float(r["v_target"]),5), round(float(r["vp"]),5), round(float(r["delta_t_target"]),5)): r for r in read_csv(V8 + "/configs/v8_points.csv")} if False else {}
    meta_by_coord = {(round(float(r["v_target"]),5), round(float(r["vp"]),5), round(float(r["delta_t_target"]),5)): r for r in read_csv(V8 + "/configs/v8_points.csv")}
    # add any extra coords from ledger not in v8_points (conditional/keyU)
    for r in ledger:
        c = p3(r["v_target"], r["vp"], r["delta_t_target"])
        if c not in meta_by_coord:
            meta_by_coord[c] = {"v_target": "%.5f" % c[0], "vp": "%.5f" % c[1], "delta_t_target": "%+.5f" % c[2],
                                "coord_code": "%+.5f_%+.5f_%+.5f" % c, "group": r.get("group", "extra"),
                                "groups": r.get("groups", r.get("group", "extra")), "role": r.get("reason", ""),
                                "in_B1": 0, "in_C1": 0, "in_D1": 0, "in_D2": 0, "is_D1_new": 0, "is_D2_new": 0,
                                "endpoints_line": ""}
    # validity
    for r in ledger:
        r["_valid"] = (r.get("count_valid") == "1")
        r["_C"] = int(fnum(r.get("C_collision"), fnum(r.get("collision_pedestrian"), 0)) or 0)
        r["_F"] = int(fnum(r.get("F_joint"), fnum(r.get("failure_circle"), 0)) or 0)
        r["_T"] = int(fnum(r.get("T_only_ttc"), fnum(r.get("near_miss_circle"), 0)) or 0)
        r["_phase"] = r.get("phase") or ("main" if (r.get("kind") == "v8") else "other")
    valid = [r for r in ledger if r["_valid"]]
    # group by coordinate; first-batch = phases main/retry/cond_route; keyU appended separate
    by_coord = collections.defaultdict(lambda: {"first": [], "appended": [], "attempts": []})
    for r in ledger:
        c = p3(r["v_target"], r["vp"], r["delta_t_target"])
        key = (r["model"],) + c
        d = by_coord[key]
        d["attempts"].append(r)
        if not r["_valid"]: continue
        if r["_phase"] == "keyU_followup":
            d["appended"].append(r)
        else:
            d["first"].append(r)
    # Build point stats
    points = []
    coord_stats = {}  # key -> dict labels C/F etc first-batch
    for key, d in sorted(by_coord.items()):
        m = key[0]; c = key[1:]; meta = meta_by_coord.get(c, {})
        f = d["first"]; a = d["appended"]
        n = len(f); kC = sum(x["_C"] for x in f); kF = sum(x["_F"] for x in f); tOnly = sum(x["_T"] for x in f)
        # self-check
        assert kF == kC + tOnly, (key, kF, kC, tOnly)
        assert kF >= kC
        loC, hiC = wilson(kC, n); loF, hiF = wilson(kF, n)
        labC = label_kn(kC, n); labF = label_kn(kF, n)
        na = len(a); kaC = sum(x["_C"] for x in a); kaF = sum(x["_F"] for x in a); ta = kaC
        labAC = label_kn(kaC, na); labAF = label_kn(kaF, na)
        comb = f + a; nc = len(comb); kcC = kC + kaC; kcF = kF + kaF
        row = {
            "model": m, "v": "%.5f" % c[0], "vp": "%.5f" % c[1], "dt": "%+.5f" % c[2],
            "coord_code": meta.get("coord_code", ""), "group": meta.get("group", ""), "groups": meta.get("groups", ""),
            "is_main": int(bool(int(meta.get("in_B1",0) or 0) or int(meta.get("in_C1",0) or 0) or int(meta.get("is_D1_new",0) or 0) or int(meta.get("is_D2_new",0) or 0))),
            "in_B1": meta.get("in_B1", ""), "in_C1": meta.get("in_C1", ""), "in_D1": meta.get("in_D1", ""), "in_D2": meta.get("in_D2", ""),
            "is_D1_new": meta.get("is_D1_new", ""), "is_D2_new": meta.get("is_D2_new", ""),
            "n_attempts_first": len(d["attempts"]) - len(a), "n_first": n, "k_C": kC, "k_F": kF, "k_ttc_only": tOnly,
            "p_C": fmt(kC/n if n else float("nan"), 6), "p_F": fmt(kF/n if n else float("nan"), 6),
            "wilson_lo_C": fmt(loC, 5), "wilson_hi_C": fmt(hiC, 5), "label_C": labC,
            "wilson_lo_F": fmt(loF, 5), "wilson_hi_F": fmt(hiF, 5), "label_F": labF,
            "appended_n": na, "appended_k_C": kaC, "appended_k_F": kaF, "appended_k_ttc_only": sum(x["_T"] for x in a),
            "appended_label_C": labAC if na else "", "appended_label_F": labAF if na else "",
            "combined_n": nc, "combined_k_C": kcC, "combined_k_F": kcF,
            "combined_label_C": label_kn(kcC, nc) if nc else "N", "combined_label_F": label_kn(kcF, nc) if nc else "N",
            "invalid_or_extra_attempts": sum(1 for x in d["attempts"] if not x["_valid"]),
        }
        if labC == "H": assert labF == "H", (key, labC, labF)
        points.append(row)
        coord_stats[key] = {"model": m, "v": c[0], "vp": c[1], "dt": c[2], "n": n, "k_C": kC, "k_F": kF, "k_T": tOnly,
                            "p_C": kC/n if n else float("nan"), "p_F": kF/n if n else float("nan"),
                            "lo_C": loC, "hi_C": hiC, "lo_F": loF, "hi_F": hiF, "label_C": labC, "label_F": labF,
                            "meta": meta, "appended": row}
    write_csv(RES + "/points_v8.csv", points)
    # helper lookup by model/criterion/coord; missing -> 'M'
    labels = {("C","lead"): {}, ("C","vad"): {}, ("F","lead"): {}, ("F","vad"): {}, ("F;all","lead"): {}}
    for key, st in coord_stats.items():
        m = key[0]; c = key[1:]
        labels[("C", m)][c] = st["label_C"]
        labels[("F", m)][c] = st["label_F"]
    print("points", len(points), "valid ledger rows", len(valid), "total rows", len(ledger))

    # ---------- A historical summary (expected already generated) ----------
    a_summary = json.load(open(RES + "/v8_a_summary.json")) if os.path.exists(RES + "/v8_a_summary.json") else {}
    ab_points = read_csv(RES + "/ab_historical_cf_points_v8.csv")
    hist_comp_rows = []
    # build components_v8 rows starting with A rows
    ab_comp = read_csv(RES + "/components_ab_v8.csv")
    comp_rows = list(ab_comp)

    # ---------- mainline resolution table ----------
    res_defs = [("0.500", [0,4,8,12]), ("0.250", [0,2,4,6,8,10,12]), ("0.125", list(range(13)))]
    line_rows = []
    for path_name, line_coords in (("B1", B1), ("C1", C1)):
        for m in ("lead", "vad"):
            for crit in ("C", "F"):
                for res_name, idxs in res_defs:
                    ks = []; ns = []; labs = []; vs = []; lo_vals = []; ps = []
                    for i in idxs:
                        c = line_coords[i]; st = coord_stats.get((m,)+c)
                        vs.append(c[0])
                        if st is None or st["n"] == 0:
                            ks.append(0); ns.append(0); labs.append("N"); lo_vals.append(float("nan")); ps.append(float("nan"))
                        else:
                            k = st["k_C"] if crit == "C" else st["k_F"]
                            ks.append(k); ns.append(st["n"]); labs.append(st["label_C"] if crit == "C" else st["label_F"])
                            lo = st["lo_C"] if crit == "C" else st["lo_F"]
                            lo_vals.append(lo); ps.append(k/st["n"])
                    # metrics
                    valid_ps = [(p, v) for p, v in zip(ps, vs) if not math.isnan(p)]
                    if valid_ps:
                        mn = min(p for p, v in valid_ps)
                        mn_pos = "|".join("%.3f" % v for p, v in valid_ps if abs(p-mn) < 1e-12)
                    else:
                        mn = float("nan"); mn_pos = ""
                    valid_lows = [(lo, v) for lo, v in zip(lo_vals, vs) if not math.isnan(lo)]
                    if valid_lows:
                        lw = min(lo for lo, v in valid_lows)
                        lw_pos = "|".join("%.3f" % v for lo, v in valid_lows if abs(lo-lw) < 1e-12)
                    else:
                        lw = float("nan"); lw_pos = ""
                    first_L = next(("%.3f" % v for v, l in zip(vs, labs) if l == "L"), "")
                    first_U = next(("%.3f" % v for v, l in zip(vs, labs) if l == "U"), "")
                    first_LU = next(("%.3f" % v for v, l in zip(vs, labs) if l in ("L","U")), "")
                    counts = collections.Counter(labs)
                    # confirmed path along 1D chain: all vertices H and all measured
                    confirmed = all(l == "H" for l in labs) and all(n > 0 for n in ns)
                    possible = all(l in ("H","U") for l in labs) and all(n > 0 for n in ns)
                    if confirmed:
                        concl = "confirmed connected along line at this resolution (all H)"
                    elif possible:
                        concl = "not confirmed: contains U, possible graph connected" if "U" in labs and counts["L"] == 0 else "not confirmed"
                    else:
                        concl = "blocked at this resolution (contains L)" if counts["L"] > 0 else "insufficient data"
                    # H component sizes along 1D chain
                    comp_sizes = []; cur = 0
                    for l in labs:
                        if l == "H": cur += 1
                        elif cur: comp_sizes.append(cur); cur = 0
                    if cur: comp_sizes.append(cur)
                    line_rows.append({
                        "path": path_name, "model": m, "criterion": crit, "resolution_mps": res_name,
                        "n_points": len(idxs), "v_e_sequence": "|".join("%.3f" % v for v in vs),
                        "labels_sequence": "".join(labs), "n_H": counts.get("H",0), "n_L": counts.get("L",0), "n_U": counts.get("U",0),
                        "H_component_sizes": "|".join(str(x) for x in comp_sizes) if comp_sizes else "0",
                        "min_rate": fmt(mn, 5), "min_rate_at_v": mn_pos,
                        "lowest_wilson_lower": fmt(lw, 5), "lowest_wilson_lower_at_v": lw_pos,
                        "first_L_at_v": first_L, "first_U_at_v": first_U, "first_L_or_U_at_v": first_LU,
                        "confirmed_connected": int(confirmed), "possible_connected": int(possible), "conclusion": concl,
                        "notes": "first-batch 20 per point used for all resolutions; subsets of the same 13 B1/C1 runs" if path_name == "B1" else "first-batch 20 per point used for all resolutions; subsets of the same 13 B1/C1 runs",
                    })
                    # add line component row to components_v8
                    comp_rows.append({"row_type": "component_summary", "dataset": "V8_mainline_%s" % path_name, "model": m,
                                      "criterion": crit, "grid": "1D_%s" % res_name, "neighborhood": "axial_6 (line)",
                                      "n_vertices": len(idxs), "n_H": counts.get("H",0), "n_L": counts.get("L",0), "n_U": counts.get("U",0),
                                      "n_components": len(comp_sizes), "component_sizes": "|".join(str(x) for x in comp_sizes) if comp_sizes else "0",
                                      "old_component_id": "", "old_component_size": "", "new_component_id": "", "new_component_size": "",
                                      "note": "resolution %s m/s; v_e %s..%s" % (res_name, vs[0], vs[-1])})
    write_csv(RES + "/mainline_resolution_v8.csv", line_rows)

    # ---------- D blocks ----------
    # grid labels per model/criterion; missing -> 'M' (feasible-unmeasured, possible-only)
    def build_block(block_name, coarse_pts, fine_line_pts, line_vp, line_dt):
        coarse = set(coarse_pts)
        refined = coarse | set(fine_line_pts)
        # scope vertex sets (refined where fine points belong)
        scopes = {
            "line_coarse7": set([(v, line_vp, line_dt) for v in V7]),
            "line_refined": set(fine_line_pts),
            "plane_vp": {p for p in refined if abs(p[1]-line_vp) < 1e-9},
            "plane_dt": {p for p in refined if abs(p[2]-line_dt) < 1e-9},
            "block3d_coarse": coarse,
            "block3d_refined": refined,
        }
        return {"name": block_name, "coarse": coarse, "refined": refined, "scopes": scopes,
                "line_vp": line_vp, "line_dt": line_dt,
                "S": (6.0, line_vp, line_dt), "T": (7.5, line_vp, line_dt)}

    blocks = {
        "D1": build_block("D1", D1_all, D1_fine, 1.5, -1.0),
        "D2": build_block("D2", D2_all, D2_fine, 2.0, 0.5),
    }
    path_rows = []; detour_rows = []
    block_stats = {}
    for bname, blk in blocks.items():
        for m in ("lead", "vad"):
            for crit in ("C", "F"):
                labmap = labels[(crit, m)]
                for scope_name, vset in blk["scopes"].items():
                    vlist = sorted(vset)
                    lab = {p: labmap.get(p, "M") for p in vlist}
                    # self-check missing
                    n_H = sum(1 for p in vlist if lab[p]=="H"); n_L = sum(1 for p in vlist if lab[p]=="L")
                    n_U = sum(1 for p in vlist if lab[p]=="U"); n_M = sum(1 for p in vlist if lab[p]=="M")
                    edges = axial_edges(vset, max_gap=0.25001)
                    allowedH = {p for p in vlist if lab[p]=="H"}
                    allowedP = {p for p in vlist if lab[p] in ("H","U","M")}
                    S, T = blk["S"], blk["T"]
                    ep_lab_S = lab.get(S, "M"); ep_lab_T = lab.get(T, "M")
                    if ep_lab_S == "L" or ep_lab_T == "L":
                        qual = "endpoint_L_not_eligible"
                    elif ep_lab_S == "U" or ep_lab_T == "U" or ep_lab_S == "M" or ep_lab_T == "M":
                        qual = "endpoint_U_or_unmeasured_qualification_undetermined"
                    else:
                        qual = "endpoint_H_eligible"
                    pH = bfs_path(S, T, allowedH, edges)
                    pP = bfs_path(S, T, allowedP, edges)
                    if qual.startswith("endpoint_L"):
                        concl = "endpoint L: not in current high-failure set (not evidence of separation)"
                    elif qual.startswith("endpoint_U"):
                        concl = "endpoint U/unmeasured: qualification undetermined"
                    elif pH is not None:
                        concl = "confirmed connected (H-only axial path at this scope/grid)"
                    elif pP is not None:
                        concl = "undetermined: H graph blocked, possible graph connected through U/unmeasured"
                    else:
                        concl = "blocked at this scope/grid: no possible path (endpoints H eligible)"
                    # critical nodes & second disjoint path & failure composition on block3d_refined / block3d_coarse
                    crit_nodes = ""; path2 = ""; comp_str = ""
                    if scope_name in ("block3d_refined", "block3d_coarse") and pH is not None:
                        internal = pH[1:-1]
                        crits = []
                        for x in internal:
                            H2 = allowedH - {x}
                            if bfs_path(S, T, H2, edges) is None:
                                crits.append(x)
                        crit_nodes = "|".join("%.3f,%.3f,%+.3f" % x for x in crits)
                        # second path internally disjoint from pH
                        H3 = allowedH - set(internal)
                        p2 = bfs_path(S, T, H3, edges)
                        path2 = path_str(p2) if p2 else ""
                        # failure composition along H path
                        cseq = [labmap.get(x, "M") for x in pH]
                        fseq = [labmap.get(x, "M") for x in pH]
                        # C labels are labmap for crit; if crit F, get C label from coord stats
                        c_labs_along = []
                        for x in pH:
                            st = coord_stats.get((m,)+x)
                            if st: c_labs_along.append(st["label_C"])
                            else: c_labs_along.append("M")
                        comp_str = "C_labels:" + "".join(c_labs_along) + "|F_labels:" + "".join(fseq)
                    # failure composition also for F path even when possible path used
                    path_use = pH if pH is not None else pP
                    c_labels_path = ""; f_labels_path = ""; exp_coll = 0; exp_ttc = 0
                    if path_use:
                        cl = []; fl = []
                        for x in path_use:
                            st = coord_stats.get((m,)+x)
                            if st:
                                cl.append(st["label_C"]); fl.append(st["label_F"])
                                exp_coll += st["k_C"]; exp_ttc += st["k_T"]
                            else:
                                cl.append("M"); fl.append("M")
                        c_labels_path = "".join(cl); f_labels_path = "".join(fl)
                    row = {
                        "block": bname, "model": m, "criterion": crit, "scope": scope_name,
                        "grid_step": "v_e 0.125 on refined main line, else 0.25; axial 6-neighbour",
                        "endpoint_s": "%.3f,%.3f,%+.3f" % S, "endpoint_t": "%.3f,%.3f,%+.3f" % T,
                        "endpoint_label_s": ep_lab_S, "endpoint_label_t": ep_lab_T, "endpoint_qualification": qual,
                        "n_vertices": len(vlist), "n_H": n_H, "n_L": n_L, "n_U": n_U, "n_unmeasured": n_M,
                        "n_edges_axial": len(edges),
                        "confirmed_connected": int(pH is not None), "confirmed_path_len_edges": (len(pH)-1) if pH else "",
                        "confirmed_path": path_str(pH), "possible_connected": int(pP is not None),
                        "possible_path_len_edges": (len(pP)-1) if pP else "", "possible_path": path_str(pP),
                        "conclusion": concl,
                        "critical_internal_nodes_path": crit_nodes,
                        "second_internally_disjoint_H_path": path2,
                        "path_C_labels": c_labels_path, "path_F_labels": f_labels_path,
                        "path_F_H_nodes": f_labels_path.count("H"), "path_C_H_nodes": c_labels_path.count("H"),
                        "path_C_U_nodes": c_labels_path.count("U"), "path_C_L_nodes": c_labels_path.count("L"),
                        "path_collision_k_sum": exp_coll if path_use else "", "path_ttc_only_k_sum": exp_ttc if path_use else "",
                        "path_has_fine_inserted_points": int(any(abs(x[0]*8 - round(x[0]*8)) > 1e-6 for x in path_use)) if path_use else 0,
                        "notes": "possible graph allows H, U and feasible-unmeasured (M) vertices; L excluded",
                    }
                    path_rows.append(row)
                    # component summary for block scopes
                    if scope_name in ("block3d_coarse", "block3d_refined"):
                        csH = comps(allowedH, edges)
                        csP = comps(allowedP, edges)
                        comp_rows.append({"row_type": "component_summary", "dataset": "V8_%s_%s" % (bname, scope_name),
                                          "model": m, "criterion": crit, "grid": "block_%s" % ("0.25_refined" if scope_name=="block3d_refined" else "0.25"),
                                          "neighborhood": "axial_6", "n_vertices": len(vlist),
                                          "n_H": n_H, "n_L": n_L, "n_U": n_U + n_M, "n_components": len(csH),
                                          "component_sizes": "|".join(str(len(c)) for c in csH) if csH else "0",
                                          "old_component_id": "", "old_component_size": "", "new_component_id": "", "new_component_size": "",
                                          "note": "possible graph components=%d sizes=%s; unmeasured M=%d" % (len(csP), "|".join(str(len(c)) for c in csP) if csP else "0", n_M)})
                    block_stats[(bname, m, crit, scope_name)] = {"row": row, "lab": lab, "vlist": vlist, "edges": edges, "pH": pH, "pP": pP}
                # 2D detour check using refined grid, both planes containing endpoints
                rvp = block_stats[(bname, m, crit, "plane_vp")]["row"]
                rdt = block_stats[(bname, m, crit, "plane_dt")]["row"]
                r3d = block_stats[(bname, m, crit, "block3d_refined")]["row"]
                cond = (r3d["endpoint_qualification"].startswith("endpoint_H") and r3d["confirmed_connected"] == 1 and
                        (rvp["possible_connected"] == 0 or rdt["possible_connected"] == 0))
                blocked_planes = []
                if r3d["confirmed_connected"] == 1:
                    if rvp["possible_connected"] == 0: blocked_planes.append("plane_vp_not_possible")
                    if rdt["possible_connected"] == 0: blocked_planes.append("plane_dt_not_possible")
                if r3d["confirmed_connected"] == 1 and not blocked_planes:
                    dnote = "same-plane possible path exists in both endpoint planes; no need to leave plane"
                elif cond:
                    dnote = "3D H path exists while at least one endpoint plane possible graph is blocked"
                elif r3d["confirmed_connected"] == 0:
                    dnote = "no 3D confirmed H path; detour observation not applicable"
                else:
                    dnote = "endpoint not H-eligible or insufficient"
                detour_rows.append({"block": bname, "model": m, "criterion": crit,
                                    "endpoint_qualification_3d": r3d["endpoint_qualification"],
                                    "block3d_refined_H_path": r3d["confirmed_connected"],
                                    "block3d_refined_possible_path": r3d["possible_connected"],
                                    "plane_vp_possible_path": rvp["possible_connected"],
                                    "plane_dt_possible_path": rdt["possible_connected"],
                                    "plane_vp_H_path": rvp["confirmed_connected"],
                                    "plane_dt_H_path": rdt["confirmed_connected"],
                                    "blocked_endpoint_planes": "|".join(blocked_planes),
                                    "requires_leaving_plane_observation": int(cond),
                                    "note": dnote})
    write_csv(RES + "/paths_v8.csv", path_rows)
    write_csv(RES + "/detour_check_v8.csv", detour_rows)
    write_csv(RES + "/components_v8.csv", comp_rows)

    # ---------- follow-up decision evaluation (B2 / C2 / key U) ----------
    fu_rows = []
    def line_all_H(path_coords, m, crit="F"):
        labs = []
        for c in path_coords:
            st = coord_stats.get((m,)+c)
            labs.append(st["label_F"] if (st and crit=="F") else (st["label_C"] if st else "M"))
        return all(l == "H" for l in labs), "".join(labs)
    # B2: only if B1 has breakpoint/key U for the model AND candidate curve's 7 D1 coarse points all H for that model;
    # skip if B1 all H and D1 has an H alternative path.
    b2_curve_coarse = [(6.0,1.5,-1.0),(6.25,1.5,-0.75),(6.5,1.5,-0.5),(6.75,1.5,-0.5),(7.0,1.5,-0.5),(7.25,1.5,-0.75),(7.5,1.5,-1.0)]
    b1_labs = {m: line_all_H(B1, m, "F") for m in ("lead","vad")}
    b2_labs = {m: line_all_H(b2_curve_coarse, m, "F") for m in ("lead","vad")}
    d1_alt = {m: block_stats[("D1", m, "F", "block3d_refined")]["row"]["confirmed_connected"] == 1 for m in ("lead","vad")}
    b2_per = {}
    for m in ("lead","vad"):
        b1_break = not b1_labs[m][0]
        skip_alt = b1_labs[m][0] and d1_alt[m]
        b2_per[m] = bool(b1_break and b2_labs[m][0] and not skip_alt)
    b2_trigger = any(b2_per.values())
    b2_exists = any(r.get("group") == "B2" and r.get("_valid") for r in ledger)
    b2_reason = ("B1_VAD has break(s) but its B2 candidate curve coarse D1 labels are %s (not all H); B1_LEAD is all H (%s) and D1_LEAD has an H alternative path (block3d_refined connected=%d), so B2 is skipped per rule" % (
        b2_labs["vad"][1], b1_labs["lead"][1], d1_alt["lead"]))
    fu_rows.append({"decision_id":"B2","task_type":"conditional_route","rule":"trigger only if B1 has breakpoint/key U AND candidate curve 7 D1 coarse points all H; skip if B1 all H and D1 has clear alternative",
                    "model":"both","evidence":"B1_F_labels_lead=%s; B1_F_labels_vad=%s; B2_curve_D1_coarse_F_lead=%s; B2_curve_D1_coarse_F_vad=%s; D1_H_path_lead=%d; D1_H_path_vad=%d" % (
                        b1_labs["lead"][1], b1_labs["vad"][1], b2_labs["lead"][1], b2_labs["vad"][1], d1_alt["lead"], d1_alt["vad"]),
                    "triggered": int(b2_trigger or b2_exists), "coords": "(6.125,-0.875),(6.375,-0.625),(6.625,-0.500),(6.875,-0.500),(7.125,-0.625),(7.375,-0.875) @ vp=1.5",
                    "n_new_runs": 0, "seed_range": "", "status": "DONE" if b2_exists else "SKIPPED",
                    "result_summary": "", "reason": b2_reason})
    # C2: C1 (VAD clue line) all H; D2 side parallel coarse 7 points all H (VAD clue). Each triggered side runs both models (240 runs/side).
    c1_labs = {m: line_all_H(C1, m, "F") for m in ("lead","vad")}
    c2_sides = {}
    for side_name, side_dt, seed_range in (("C2_dt+0.25",0.25,"188240-188479"), ("C2_dt+0.75",0.75,"188480-188719")):
        side_coarse = [(v, 2.0, side_dt) for v in V7]
        per = {m: line_all_H(side_coarse, m, "F") for m in ("lead","vad")}
        trig = bool(c1_labs["vad"][0] and per["vad"][0] and "L" not in per["vad"][1])
        cond_rows = [r for r in ledger if r.get("group") == side_name and r.get("_valid")]
        done = len(cond_rows) >= 6*2*20
        # result summary over 6 fine coords per model
        ps = [p for p in points if p.get("group") == side_name]
        res_parts = []
        for mm in ("lead","vad"):
            sub = sorted([p for p in ps if p["model"] == mm], key=lambda p: float(p["v"]))
            if sub:
                res_parts.append("%s F=%s C=%s n=%d" % (mm, "".join(p["label_F"] for p in sub), "".join(p["label_C"] for p in sub), len(sub)))
        c2_sides[side_name] = {"per": per, "trigger": trig, "done": done, "result": "; ".join(res_parts)}
        fu_rows.append({"decision_id":side_name, "task_type":"conditional_route","rule":"C2 side: trigger if C1 (VAD clue) all H AND that side's 7 coarse D2 points all H; skip side if it has L; run both models 240 runs/side",
                        "model":"both","evidence":"C1_F_lead=%s; C1_F_vad=%s; side_F_lead=%s; side_F_vad=%s" % (
                            c1_labs["lead"][1], c1_labs["vad"][1], per["lead"][1], per["vad"][1]),
                        "triggered": int(trig or bool(cond_rows)), "coords": "v_e=6.125,6.375,6.625,6.875,7.125,7.375; vp=2.0, dt=%+.2f (both models)" % side_dt,
                        "n_new_runs": 240 if trig else 0, "seed_range": seed_range if trig else "",
                        "status": "DONE" if done else ("PENDING" if trig else "SKIPPED"),
                        "result_summary": "; ".join(res_parts), "reason": "C1 clue (VAD) all H and side VAD coarse 7/7 H; triggered; both models run for cross-model comparison" if trig else "condition not met / side has L"})
    # key U candidate selection (max 8 model-coord combos; only U that decide endpoint/line/block reachability)
    keyu_candidates = []
    for path_name, line_coords in (("B1", B1), ("C1", C1)):
        for m in ("lead", "vad"):
            labs = []; us = []
            for c in line_coords:
                st = coord_stats.get((m,)+c)
                l = st["label_F"] if st else "M"; labs.append(l)
                if l == "U": us.append(c)
            if "L" not in labs and 0 < len(us) <= 2:
                for c in us:
                    keyu_candidates.append({"block":"line_%s" % path_name,"model":m,"coord":c,"why":"line has no L and %d U point(s); endpoint/line qualification affected" % len(us)})
    for bname in ("D1","D2"):
        for m in ("lead","vad"):
            picked = []
            rF = block_stats[(bname, m, "F", "block3d_refined")]["row"]
            S = blocks[bname]["S"]; T = blocks[bname]["T"]
            if rF["endpoint_label_s"] == "U": picked.append({"block":bname,"model":m,"coord":S,"why":"endpoint U affects endpoint qualification"})
            if rF["endpoint_label_t"] == "U": picked.append({"block":bname,"model":m,"coord":T,"why":"endpoint U affects endpoint qualification"})
            if rF["confirmed_connected"] == 0 and rF["possible_connected"] == 1:
                pP = block_stats[(bname, m, "F", "block3d_refined")]["pP"]
                if pP:
                    edges = block_stats[(bname, m, "F", "block3d_refined")]["edges"]
                    Hset = {p for p,l in block_stats[(bname, m, "F", "block3d_refined")]["lab"].items() if l == "H"}
                    u_on = [p for p in pP if p not in Hset]
                    u_on.sort(key=lambda p: -sum(1 for q in Hset if (p,q) in edges or (q,p) in edges))
                    for p in u_on:
                        if len(picked) < 2: picked.append({"block":bname,"model":m,"coord":p,"why":"on possible H/U path where confirmed graph blocked; classifying changes reachability"})
            # dedup picked by coord
            seenp=set(); pk=[]
            for c in picked:
                if c["coord"] in seenp: continue
                seenp.add(c["coord"]); pk.append(c)
            keyu_candidates.extend(pk[:2])
    seen=set(); ded=[]
    for c in keyu_candidates:
        k=(c["model"], c["coord"])
        if k in seen: continue
        seen.add(k); ded.append(c)
    ded = ded[:8]
    ku_rows_valid = [r for r in ledger if r.get("phase") == "keyU_followup" and r.get("_valid")]
    ku_done = len(ku_rows_valid) >= 40*len(ded)
    ku_parts = []
    for c in ded:
        key=(c["model"],)+c["coord"]
        pr = next((p for p in points if (p["model"], round(float(p["v"]),5), round(float(p["vp"]),5), round(float(p["dt"]),5)) == key), None)
        if pr and int(pr["appended_n"] or 0) > 0:
            ku_parts.append("%s:%.3f,%.3f,%+.3f 20=%s app=%s/%s %s/%s comb=%s/%s %s" % (
                c["model"], c["coord"][0], c["coord"][1], c["coord"][2],
                pr["label_F"], pr["appended_k_F"], pr["appended_n"], pr["appended_label_C"], pr["appended_label_F"],
                pr["combined_k_F"], pr["combined_n"], pr["combined_label_F"]))
    fu_rows.append({"decision_id":"keyU","task_type":"key_U_followup","rule":"only U deciding endpoint qualification / no-L line 1-2 U / possible-path bottleneck; max 2 per block per model, max 8 combos; 40 fresh repeats to n=60",
                    "model":"vad","evidence":"candidate model-coordinate combos=%d" % len(ded),
                    "triggered": int(bool(ded) or bool(ku_rows_valid)),
                    "coords":"|".join("%s:%s:%.3f,%.3f,%+.3f" % (c["block"], c["model"], *c["coord"]) for c in ded),
                    "n_new_runs": 40*len(ded), "seed_range":"190000-190%03d" % (40*len(ded)-1) if ded else "",
                    "status":"DONE" if ku_done else ("PENDING" if ded else "SKIPPED"),
                    "result_summary": "; ".join(ku_parts), "reason":"; ".join(c["why"] for c in ded)[:400] if ded else "no qualifying key U"})
    write_csv(RES + "/followup_v8.csv", fu_rows)
    # conditional C2 detail table & keyU appended table
    cond_rows_out = []
    for p in sorted([p for p in points if str(p.get("group","")).startswith("C2_")], key=lambda p:(p["group"], p["model"], float(p["v"]))):
        cond_rows_out.append({"decision_id": p["group"], "model": p["model"], "v": p["v"], "vp": p["vp"], "dt": p["dt"],
                              "n": p["n_first"], "k_C": p["k_C"], "k_F": p["k_F"], "k_ttc_only": p["k_ttc_only"],
                              "label_C": p["label_C"], "label_F": p["label_F"], "p_F": p["p_F"],
                              "wilson_lo_F": p["wilson_lo_F"], "wilson_hi_F": p["wilson_hi_F"]})
    write_csv(RES + "/conditional_routes_v8.csv", cond_rows_out)
    ku_out = []
    for p in points:
        if int(p.get("appended_n") or 0) > 0 and p["is_main"] == 1:
            ku_out.append({k: p[k] for k in ("model","v","vp","dt","group","n_first","k_C","k_F","label_C","label_F",
                                             "wilson_lo_F","wilson_hi_F","appended_n","appended_k_C","appended_k_F",
                                             "appended_label_C","appended_label_F","combined_n","combined_k_C",
                                             "combined_k_F","combined_label_C","combined_label_F")})
    write_csv(RES + "/keyu_appended_v8.csv", ku_out)

    # summary json
    summary = {"ledger_rows": len(ledger), "valid": len(valid), "points": len(points),
               "main_points": sum(1 for p in points if p["is_main"]), "followup_decisions": fu_rows,
               "mainline_rows": line_rows, "paths_rows": len(path_rows), "detour_rows": detour_rows}
    json.dump(summary, open(RES + "/v8_summary.json", "w"), indent=1)
    # payload for figures
    with open(RES + "/.v8_analysis_payload.pkl", "wb") as fh:
        pickle.dump({"points": points, "coord_stats": coord_stats, "line_rows": line_rows,
                     "blocks": blocks, "block_stats": block_stats, "path_rows": path_rows,
                     "detour_rows": detour_rows, "fu_rows": fu_rows, "a_summary": a_summary}, fh)
    print("written V8 tables; paths", len(path_rows), "detour", len(detour_rows), "followup", [(r['decision_id'],r['triggered']) for r in fu_rows])

if __name__ == "__main__":
    main()
