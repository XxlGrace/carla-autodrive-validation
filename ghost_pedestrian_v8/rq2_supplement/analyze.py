"""Reproduce the exploratory V8 RQ2 analyses using only the Python standard library."""
import argparse
import csv
import math
from collections import Counter, deque
from itertools import combinations, product
from pathlib import Path
from statistics import NormalDist

HERE = Path(__file__).resolve().parent
MODELS = ('lead', 'vad')
ALPHA = 0.2
Z = NormalDist().inv_cdf(0.975)


def check(ok, message):
    if not ok:
        raise ValueError(message)


def read(path):
    with path.open(encoding='utf-8-sig', newline='') as stream:
        yield from csv.DictReader(stream)


def write(path, rows):
    with path.open('w', encoding='utf-8', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def wilson(k, n):
    p = k / n
    center = p + Z**2 / (2*n)
    radius = Z * math.sqrt(p*(1-p)/n + Z**2/(4*n*n))
    denom = 1 + Z**2/n
    lo, hi = max(0., (center-radius)/denom), min(1., (center+radius)/denom)
    return lo, hi, 'H' if lo >= ALPHA else 'L' if hi < ALPHA else 'U'


def points(path, ledger):
    data = {m: {} for m in MODELS}
    for row in read(path):
        m = row['model']
        a = tuple(float(row[x]) for x in ('v', 'vp', 'dt'))
        n, k = int(row['n_first']), int(row['k_F'])
        check(a not in data[m] and n == 20 and 0 <= k <= n, (m, a, n, k))
        lo, hi, state = wilson(k, n)
        check(state == row['label_F'] and
              abs(lo-float(row['wilson_lo_F'])) < 1e-5 and
              abs(hi-float(row['wilson_hi_F'])) < 1e-5, ('Wilson mismatch', m, a))
        data[m][a] = dict(k=k, n=n, lo=round(lo, 6), hi=round(hi, 6),
                          state=state, main=int(row['is_main']))
    if ledger:
        totals, failures = Counter(), Counter()
        valid = 0
        for r in read(ledger):
            if r['count_valid'] != '1':
                continue
            valid += 1
            t = float(r['minimum_ttc_s'])
            check(not math.isnan(t) and (t < 1) == bool(int(r['F_joint'])), 'TTC mismatch')
            if r['phase'] == 'keyU_followup':
                continue
            key = (r['model'], tuple(float(r[x]) for x in ('v_target','vp','delta_t_target')))
            totals[key] += 1
            failures[key] += int(t < 1)
        check(valid == 6080 and sum(totals.values()) == 6000, 'Unexpected V8 sample size')
        for m in MODELS:
            for a, d in data[m].items():
                check((totals[m,a], failures[m,a]) == (d['n'], d['k']), ('ledger', m, a))
        print('Ledger verified: 6080 valid, 6000 first-batch runs, 80 follow-ups excluded.')
    return data


def graph(nodes):
    # Build adjacency BEFORE filtering by state. Never jump across a U or L.
    g = {a: [] for a in sorted(nodes)}
    for a, b in combinations(g, 2):
        axes = [i for i in range(3) if a[i] != b[i]]
        if len(axes) != 1:
            continue
        i = axes[0]
        delta = b[i] - a[i]
        if delta == .25:
            mid = tuple((x+y)/2 for x, y in zip(a,b))
            if mid in g:
                continue
        elif i != 0 or delta != .125:
            continue
        g[a].append(b)
        g[b].append(a)
    return g


def path(g, d, start, end, states='H'):
    if d[start]['state'] not in states:
        return []
    queue = deque([[start]])
    seen = {start}
    while queue:
        seq = queue.popleft()
        if seq[-1] == end:
            return seq
        for b in g[seq[-1]]:
            if b not in seen and d[b]['state'] in states:
                seen.add(b)
                queue.append(seq+[b])
    return []


def fmt(a):
    return '({:.3f},{:.2f},{:+.2f})'.format(*a)


def blocks(data, out):
    summary, pairs, nodes = [], [], []
    all_main = set()
    for name, vp, dt, y, z in [('D1',1.5,-1.,1.5,-1.), ('D2',1.75,.25,2.,.5)]:
        base = {(6+i/4,vp+j/4,dt+k/4) for i,j,k in product(range(7),range(3),range(3))}
        refined = base | {(6+i/8,y,z) for i in range(1,13,2)}
        all_main.update(refined)
        g = graph(refined)
        sets = []
        for m in MODELS:
            d = data[m]
            high = {a for a in base if d[a]['state']=='H'}
            sets.append(high)
            check(all(d[a]['main'] for a in refined), 'Missing primary node')
            for a in sorted(refined):
                nodes.append(dict(block=name, model=m, v=a[0], vp=a[1], dt=a[2],
                                  base63=int(a in base), **d[a]))
        shared, union = sets[0] & sets[1], sets[0] | sets[1]
        joint = Counter()
        for a,b in combinations(sorted(shared), 2):
            rec = dict(block=name, start=fmt(a), end=fmt(b))
            status = []
            for m in MODELS:
                route = path(g,data[m],a,b)
                possible = path(g,data[m],a,b,'HU')
                state = 'confirmed' if route else 'unresolved' if possible else 'blocked'
                status.append(state)
                rec[m+'_status'] = state
                rec[m+'_H_edges'] = len(route)-1 if route else ''
                rec[m+'_HU_edges'] = len(possible)-1 if possible else ''
                rec[m+'_witness'] = ' -> '.join(map(fmt,route or possible))
                rec[m+'_U_on_witness'] = '|'.join(fmt(t) for t in possible
                                                  if not route and data[m][t]['state']=='U')
            joint[tuple(status)] += 1
            pairs.append(rec)
        both = joint['confirmed','confirmed']
        diff = joint['confirmed','unresolved']
        count = sum(joint.values())
        row = dict(block=name, base_points=len(base), path_points=len(g),
                   lead_H=len(sets[0]), vad_H=len(sets[1]), common_H=len(shared),
                   union_H=len(union), J=round(len(shared)/len(union),8),
                   pairs=count, both_confirmed=both, lead_confirmed_vad_unresolved=diff,
                   other=count-both-diff)
        expected = (61,9,7,63,21,9,12) if name=='D1' else (14,61,13,62,78,78,0)
        check((len(sets[0]),len(sets[1]),len(shared),len(union),count,both,diff)==expected,
              ('V8 regression',row))
        summary.append(row)
        if name == 'D1':
            # Fixed shared endpoints. Counterfactual graph check only, no new measurements.
            pivot = (6.75,1.5,-.5)
            check(data['vad'][pivot]['state']=='U' and pivot not in shared, 'D1 pivot')
            sensitivity = []
            for state in ('U','H','L'):
                alt = dict(data['vad'])
                alt[pivot] = dict(alt[pivot], state=state)
                h = sum(bool(path(g,alt,a,b)) for a,b in combinations(shared,2))
                hu = sum(bool(path(g,alt,a,b,'HU')) for a,b in combinations(shared,2))
                sensitivity.append(dict(node=fmt(pivot),scenario='observed' if state=='U' else 'hypothetical',
                                        state=state,confirmed=h,unresolved=hu-h,blocked=count-hu))
            check([(r['confirmed'],r['unresolved'],r['blocked']) for r in sensitivity]
                  == [(9,12,0),(21,0,0),(9,0,12)], 'D1 bottleneck regression')
            write(out/'d1_pivot.csv',sensitivity)
    extra = {(6+i/8,2.,z) for i in range(1,13,2) for z in (.25,.75)}
    for m in MODELS:
        check(set(data[m]) == all_main | extra and
              all(not data[m][a]['main'] for a in extra), 'Unexpected coordinate set')
    write(out/'blocks.csv',summary)
    write(out/'pairs.csv',pairs)
    write(out/'nodes.csv',nodes)


def c2(data, out):
    d = data['vad']
    layers = [[(6+i/8,2.,z) for i in range(13)] for z in (.25,.50,.75)]
    line, middle, _ = layers
    rows, routes = [], []
    for layer in layers:
        for stride in (4,2,1):
            seq = layer[::stride]
            labels = ''.join(d[a]['state'] for a in seq)
            rows.append(dict(dt=seq[0][2],step=stride/8,nodes=len(seq),states=labels,
                             k_of_20='|'.join(str(d[a]['k']) for a in seq)))
    check([r['states'] for r in rows]==['H'*4,'H'*7,'H'*7+'U'+'H'*5]+
          ['H'*4,'H'*7,'H'*13]*2, 'C2 regression')
    g = graph(line+middle)
    a, u, b = line[6:9]
    local = path(graph(line[6:9]+middle[6:9]),d,a,b)
    check(local == [a,*middle[6:9],b] and b not in g[a] and d[u]['k']==6,
          'Unexpected local path')
    full = line[:6]+local+line[9:]
    for name,seq in [('direct',line),('local_bypass',local),('full_bypass',full)]:
        check(all(y in g[x] for x,y in zip(seq,seq[1:])), 'Nonaxial or skipped edge')
        if name!='direct':
            check(all(d[t]['state']=='H' for t in seq), 'Non-H on bypass')
        for i,t in enumerate(seq):
            routes.append(dict(route=name,index=i,v=t[0],vp=t[1],dt=t[2],**d[t]))
    write(out/'c2_lines.csv',rows)
    write(out/'c2_routes.csv',routes)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--points', type=Path, default=HERE.parent/'results/points_v8.csv')
    parser.add_argument('--ledger', type=Path, help='Optional run_ledger_v8.csv check')
    parser.add_argument('--out', type=Path, default=HERE/'results')
    args = parser.parse_args()
    data = points(args.points,args.ledger)
    args.out.mkdir(parents=True,exist_ok=True)
    blocks(data,args.out)
    c2(data,args.out)
    print('V8 RQ2 regression checks passed. Output:',args.out)
