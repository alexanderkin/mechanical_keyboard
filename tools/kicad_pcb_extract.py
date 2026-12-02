"""从 KiCad .kicad_pcb 提取板框、安装孔、USB 座、轴位 (支持 KiCad 4 的 module 和新版的 footprint)

用法: python -P tools/kicad_pcb_extract.py <file.kicad_pcb> [out.json]
"""
import json, math, re, sys

src = sys.argv[1]
s = open(src, encoding='utf-8', errors='replace').read()

def blocks(text, head):
    """返回所有以 (head 开头的完整 s 表达式"""
    out, i = [], 0
    pat = '(' + head
    while True:
        i = text.find(pat, i)
        if i < 0:
            return out
        if text[i + len(pat)] not in ' \n\t\r':
            i += 1; continue
        depth, j, instr = 0, i, False
        while j < len(text):
            c = text[j]
            if c == '"' and text[j - 1] != '\\':
                instr = not instr
            elif not instr:
                if c == '(':
                    depth += 1
                elif c == ')':
                    depth -= 1
                    if depth == 0:
                        break
            j += 1
        out.append(text[i:j + 1]); i = j + 1

def at(b):
    m = re.search(r'\(at ([-\d.]+) ([-\d.]+)(?: ([-\d.]+))?\)', b)
    return (float(m.group(1)), float(m.group(2)), float(m.group(3) or 0)) if m else None

res = {'edge': [], 'footprints': []}
for kind in ('gr_line', 'gr_arc', 'gr_rect', 'gr_circle'):
    for b in blocks(s, kind):
        if 'Edge.Cuts' not in b:
            continue
        nums = {k: tuple(map(float, re.search(rf'\({k} ([-\d.]+) ([-\d.]+)\)', b).groups()))
                for k in ('start', 'end', 'center', 'mid') if re.search(rf'\({k} ([-\d.]+) ([-\d.]+)\)', b)}
        res['edge'].append({'type': kind, **nums})

for head in ('module', 'footprint'):
    for b in blocks(s, head):
        name = re.match(r'\((?:module|footprint) "?([^"\s]+)"?', b).group(1)
        pos = at(b)
        ref = re.search(r'\(fp_text reference "?([^"\s)]*)"?|\(property "Reference" "([^"]*)"', b)
        ref = (ref.group(1) or ref.group(2)) if ref else ''
        layer = re.search(r'\(layer "?([^"\s)]+)"?\)', b).group(1)
        pads = []
        for p in blocks(b, 'pad'):
            pm = re.match(r'\(pad "?([^"\s]*)"? (\S+) (\S+)', p)
            pa = at(p); sz = re.search(r'\(size ([-\d.]+) ([-\d.]+)\)', p); dr = re.search(r'\(drill ([^)]*)\)', p)
            pads.append({'num': pm.group(1), 'type': pm.group(2), 'shape': pm.group(3),
                         'at': pa, 'size': tuple(map(float, sz.groups())) if sz else None,
                         'drill': dr.group(1).strip() if dr else None})
        # 封装里画在 Edge.Cuts 上的线 (有的板子把板框做成封装), 换算到板级坐标
        fx, fy, frot = pos if pos else (0, 0, 0)
        ca, sa = math.cos(math.radians(-frot)), math.sin(math.radians(-frot))
        tf = lambda x, y: (fx + x * ca - y * sa, fy + x * sa + y * ca)
        for kind in ('fp_line', 'fp_arc', 'fp_circle', 'fp_rect'):
            for e in blocks(b, kind):
                if 'Edge.Cuts' not in e:
                    continue
                pts = {k: tf(*map(float, re.search(rf'\({k} ([-\d.]+) ([-\d.]+)\)', e).groups()))
                       for k in ('start', 'end', 'center', 'mid') if re.search(rf'\({k} ([-\d.]+) ([-\d.]+)\)', e)}
                res['edge'].append({'type': kind, 'fp': name, **pts})
        for pd in pads:
            if pd['at']:
                pd['abs'] = tf(pd['at'][0], pd['at'][1])
        res['footprints'].append({'name': name, 'ref': ref, 'layer': layer, 'at': pos, 'pads': pads})

xs = [v for e in res['edge'] for k in ('start', 'end') if k in e for v in (e[k][0],)]
ys = [v for e in res['edge'] for k in ('start', 'end') if k in e for v in (e[k][1],)]
if xs:
    print(f'板框: X {min(xs):.3f}~{max(xs):.3f} ({max(xs)-min(xs):.3f})  Y {min(ys):.3f}~{max(ys):.3f} ({max(ys)-min(ys):.3f})  共 {len(res["edge"])} 段')
if len(sys.argv) > 2:
    json.dump(res, open(sys.argv[2], 'w'), indent=0)
