"""Minimal STEP (AP214) parser: per-product geometry + assembly transforms.
Usage: python -I step_parse.py <file.stp> <out.json>
"""
import re, sys, json, math
from collections import defaultdict

src, out = sys.argv[1], sys.argv[2]
text = open(src, encoding='latin-1').read()
data = text[text.index('DATA;') + 5: text.rindex('ENDSEC;')]
ents = {}
for m in re.finditer(r'#(\d+)\s*=\s*(.*?);\s*(?=#\d+\s*=|$)', data, re.S):
    ents[int(m.group(1))] = m.group(2).replace('\n', '').replace('\r', '')

def etype(s):
    s = s.strip()
    if s.startswith('('):
        return 'COMPLEX'
    return s[:s.index('(')]

def refs(s):
    s = re.sub(r"'[^']*'", "''", s)
    return [int(x) for x in re.findall(r'#(\d+)', s)]

types = {k: etype(v) for k, v in ents.items()}
by_type = defaultdict(list)
for k, t in types.items():
    by_type[t].append(k)

def args(i):
    s = ents[i]
    return s[s.index('(') + 1: s.rindex(')')]

def nums(s):
    return [float(x) for x in re.findall(r'[-+]?(?:\d+\.?\d*|\.\d+)(?:[Ee][-+]?\d+)?', s)]

def point(i):
    a = args(i)
    return nums(a[a.index('(') :])[:3]

def direction(i):
    return point(i)

def axis(i):  # AXIS2_PLACEMENT_3D -> (origin, z, x)
    r = refs(args(i))
    o = point(r[0])
    z = direction(r[1]) if len(r) > 1 else [0, 0, 1]
    x = direction(r[2]) if len(r) > 2 else [1, 0, 0]
    return o, z, x

def norm(v):
    l = math.sqrt(sum(c * c for c in v)) or 1
    return [c / l for c in v]

def cross(a, b):
    return [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]

def frame(i):
    o, z, x = axis(i)
    z = norm(z); x = norm(x); y = cross(z, x)
    x = cross(y, z)
    # matrix columns x,y,z
    return [[x[0], y[0], z[0], o[0]], [x[1], y[1], z[1], o[1]], [x[2], y[2], z[2], o[2]], [0, 0, 0, 1]]

def inv(T):
    R = [[T[j][i] for j in range(3)] for i in range(3)]
    t = [T[i][3] for i in range(3)]
    nt = [-sum(R[i][k] * t[k] for k in range(3)) for i in range(3)]
    return [R[0] + [nt[0]], R[1] + [nt[1]], R[2] + [nt[2]], [0, 0, 0, 1]]

def mul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]

def apply(T, p):
    return [sum(T[i][k] * p[k] for k in range(3)) + T[i][3] for i in range(3)]

def applyv(T, v):
    return [sum(T[i][k] * v[k] for k in range(3)) for i in range(3)]

# product -> product_definition
prod_name = {}
for i in by_type['PRODUCT']:
    prod_name[i] = re.findall(r"'([^']*)'", args(i))[0]
pdf_prod = {}
for i in by_type['PRODUCT_DEFINITION_FORMATION'] + by_type['PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE']:
    pdf_prod[i] = [r for r in refs(args(i)) if r in prod_name][0]
pd_name = {}
for i in by_type['PRODUCT_DEFINITION']:
    f = [r for r in refs(args(i)) if r in pdf_prod][0]
    pd_name[i] = prod_name[pdf_prod[f]]
pds_pd = {}
for i in by_type['PRODUCT_DEFINITION_SHAPE']:
    r = [x for x in refs(args(i)) if x in pd_name]
    if r:
        pds_pd[i] = r[0]
# shape rep per product definition
pd_rep = {}
for i in by_type['SHAPE_DEFINITION_REPRESENTATION']:
    r = refs(args(i))
    if r[0] in pds_pd:
        pd_rep[pds_pd[r[0]]] = r[1]
# rep relationships (shape_rep <-> brep rep)
rel = defaultdict(set)
for i in by_type['SHAPE_REPRESENTATION_RELATIONSHIP']:
    r = refs(args(i)); rel[r[0]].add(r[1]); rel[r[1]].add(r[0])

# assembly: NAUO (parent pd, child pd), CDSR -> transform
nauo = {}
for i in by_type['NEXT_ASSEMBLY_USAGE_OCCURRENCE']:
    r = [x for x in refs(args(i)) if x in pd_name]
    nauo[i] = (r[0], r[1])
pds_nauo = {}
for i in by_type['PRODUCT_DEFINITION_SHAPE']:
    r = refs(args(i))
    if r and r[0] in nauo:
        pds_nauo[i] = r[0]
occ_T = []  # (parent_pd, child_pd, T child->parent)
for i in by_type['CONTEXT_DEPENDENT_SHAPE_REPRESENTATION']:
    r = refs(args(i))
    rr, pdsid = r[0], r[1]
    if pdsid not in pds_nauo:
        continue
    # rr is complex REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION -> ITEM_DEFINED_TRANSFORMATION
    s = ents[rr]
    idt = [x for x in refs(s) if types.get(x) == 'ITEM_DEFINED_TRANSFORMATION'][0]
    a1, a2 = [x for x in refs(args(idt)) if types.get(x) == 'AXIS2_PLACEMENT_3D'][:2]
    T = mul(frame(a2), inv(frame(a1)))
    p, c = nauo[pds_nauo[pdsid]]
    occ_T.append((p, c, T))

children = defaultdict(list)
parents = set(); kids = set()
for p, c, T in occ_T:
    children[p].append((c, T)); parents.add(p); kids.add(c)
roots = [p for p in parents if p not in kids]

def reach(start):
    seen = set(); st = [start]
    while st:
        x = st.pop()
        if x in seen or x not in ents:
            continue
        seen.add(x); st.extend(refs(ents[x]))
    return seen

def geom_for_pd(pd):
    rep = pd_rep.get(pd)
    if rep is None:
        return None
    reps = {rep} | rel.get(rep, set())
    seen = set()
    for r in reps:
        if types.get(r, '').endswith('BREP_SHAPE_REPRESENTATION') or types.get(r) in ('MANIFOLD_SURFACE_SHAPE_REPRESENTATION', 'COMPLEX'):
            seen |= reach(r)
    if not seen:
        return None
    verts = [point(refs(args(v))[0]) for v in seen if types[v] == 'VERTEX_POINT']
    circles = []
    for c in seen:
        if types[c] == 'CIRCLE':
            a = args(c); rr = refs(a); rad = nums(a.split(',')[-1])[0]
            o, z, x = axis(rr[0])
            circles.append({'c': o, 'n': z, 'r': rad})
    edges = []
    for e in seen:
        if types[e] == 'EDGE_CURVE':
            r = refs(args(e))
            v1, v2, cv = r[0], r[1], r[2]
            p1 = point(refs(args(v1))[0]); p2 = point(refs(args(v2))[0])
            ct = types.get(cv)
            ed = {'a': p1, 'b': p2, 't': ct}
            if ct == 'CIRCLE':
                a = args(cv); rad = nums(a.split(',')[-1])[0]
                o, z, x = axis(refs(a)[0]); ed['c'] = o; ed['r'] = rad
            edges.append(ed)
    return {'verts': verts, 'circles': circles, 'edges': edges}

result = {}
def walk(pd, T, path):
    g = geom_for_pd(pd)
    name = pd_name[pd]
    if g and g['verts']:
        vs = [apply(T, v) for v in g['verts']]
        cs = [{'c': apply(T, c['c']), 'n': applyv(T, c['n']), 'r': c['r']} for c in g['circles']]
        key = '/'.join(path + [name])
        while key in result:
            key += '+'
        es = []
        for e in g['edges']:
            d = {'a': apply(T, e['a']), 'b': apply(T, e['b']), 't': e['t']}
            if 'c' in e: d['c'] = apply(T, e['c']); d['r'] = e['r']
            es.append(d)
        result[key] = {'verts': vs, 'circles': cs, 'edges': es}
    for c, Tc in children.get(pd, []):
        walk(c, mul(T, Tc), path + [name])

I = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
for r in roots:
    walk(r, I, [])
json.dump(result, open(out, 'w'))
for k, v in result.items():
    xs = [p[0] for p in v['verts']]; ys = [p[1] for p in v['verts']]; zs = [p[2] for p in v['verts']]
    print(f"{k}: nverts={len(xs)} ncirc={len(v['circles'])} "
          f"X[{min(xs):.2f},{max(xs):.2f}] Y[{min(ys):.2f},{max(ys):.2f}] Z[{min(zs):.2f},{max(zs):.2f}]")
