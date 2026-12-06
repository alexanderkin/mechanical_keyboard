"""In-Place Octilinear 45-Degree PCB Trace Beautifier, Loop Pruner & Critical-Net Polisher (v5).

Transforms existing DRC-clean routing into clean, rigorous engineering-grade 45-degree
octilinear routing WITHOUT breaking connectivity or electrical DRC:
  1. Exact pad geometry including KiCad `smd custom` polygon primitives & drills.
  2. T-junction splitting & hard per-net connected-component connectivity verification.
  3. Redundant loop & double-stacked overlapping same-net track elimination (removes
     parallel duplicate tracks, overlapping blobs like double-routed 3V3, and useless loops).
  4. Connectivity-verified pruning of all dangling stubs, dangling vias, 0-deg hairpins,
     and collinear redundant vertices.
  5. Multi-pass octilinear (H/V/45-deg) staircase-to-diagonal shortcutting, Z-jog
     diagonalization, redundant via-pair elimination, cascading 45-deg chamfering,
     acute bend & acute T-junction cleanup.
  6. Critical-net electrical upgrades:
     - Clean 45-deg octilinear bridge on USB_HS_D- + tight GND return stitching vias.
     - Strictly IN-LINE (collinear 0/180-deg, NEVER 90-deg!) parallel twin vias on
       high-current power trunks (VBUS / 5V_SYS / 5V_LED) + safe power neck widening.

Usage:
    python tools/beautify_pcb.py [--dry-run] [--input PATH] [--output PATH]
"""
import argparse
import fnmatch
import json
import math
import re
import time
import uuid
from collections import defaultdict, Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PCB_PATH = ROOT / "hardware" / "kb60_revA" / "kb60_revA.kicad_pcb"
PRO_PATH = ROOT / "hardware" / "kb60_revA" / "kb60_revA.kicad_pro"

L_BCU = 0
L_IN1 = 1
LAYER_NAMES = ("B.Cu", "In1.Cu")

EDGE_CLR = 0.355          # KiCad min_copper_edge_clearance = 0.35 mm
HOLE_CLR = 0.204          # KiCad min_hole_clearance = 0.20 mm
HOLE2HOLE = 0.258         # KiCad min_hole_to_hole = 0.25 mm
KEEPOUT_MARGIN = 0.010    # Extra clearance around standoff keepout polygons
TRACK_MARGIN = 0.0005     # Small positive margin
EPS_CLR = 0.001           # Float tolerance for exact-grid clearance comparisons
VIA_SIZE = 0.50
VIA_DRILL = 0.30
VIA_R = VIA_SIZE / 2.0         # 0.25 mm
VIA_DRILL_R = VIA_DRILL / 2.0  # 0.15 mm

PROTECTED_NETS = {
    "/USB_HS_D+", "/USB_HS_D-",
}

CELL = 1.5


def uid():
    return str(uuid.uuid4())


# =============================================================================
# 2D Exact Geometry Helpers
# =============================================================================

def pt_seg_dist2(px, py, x1, y1, x2, y2):
    dx, dy = x2 - x1, y2 - y1
    l2 = dx * dx + dy * dy
    if l2 < 1e-12:
        ex, ey = px - x1, py - y1
        return ex * ex + ey * ey
    t = ((px - x1) * dx + (py - y1) * dy) / l2
    if t < 0.0:
        t = 0.0
    elif t > 1.0:
        t = 1.0
    ex = px - (x1 + t * dx)
    ey = py - (y1 + t * dy)
    return ex * ex + ey * ey


def pt_seg_dist(px, py, x1, y1, x2, y2):
    return math.sqrt(pt_seg_dist2(px, py, x1, y1, x2, y2))


def _ccw(ax, ay, bx, by, cx, cy):
    return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)


def segs_intersect(x1, y1, x2, y2, x3, y3, x4, y4):
    if (max(x1, x2) < min(x3, x4) - 1e-9 or max(x3, x4) < min(x1, x2) - 1e-9 or
            max(y1, y2) < min(y3, y4) - 1e-9 or max(y3, y4) < min(y1, y2) - 1e-9):
        return False
    d1 = _ccw(x1, y1, x2, y2, x3, y3)
    d2 = _ccw(x1, y1, x2, y2, x4, y4)
    d3 = _ccw(x3, y3, x4, y4, x1, y1)
    d4 = _ccw(x3, y3, x4, y4, x2, y2)
    if ((d1 > 0 and d2 < 0) or (d1 < 0 and d2 > 0)) and ((d3 > 0 and d4 < 0) or (d3 < 0 and d4 > 0)):
        return True
    if abs(d1) < 1e-9 and pt_seg_dist2(x3, y3, x1, y1, x2, y2) < 1e-12:
        return True
    if abs(d2) < 1e-9 and pt_seg_dist2(x4, y4, x1, y1, x2, y2) < 1e-12:
        return True
    if abs(d3) < 1e-9 and pt_seg_dist2(x1, y1, x3, y3, x4, y4) < 1e-12:
        return True
    if abs(d4) < 1e-9 and pt_seg_dist2(x2, y2, x3, y3, x4, y4) < 1e-12:
        return True
    return False


def seg_seg_dist(x1, y1, x2, y2, x3, y3, x4, y4):
    if segs_intersect(x1, y1, x2, y2, x3, y3, x4, y4):
        return 0.0
    d2 = min(
        pt_seg_dist2(x1, y1, x3, y3, x4, y4),
        pt_seg_dist2(x2, y2, x3, y3, x4, y4),
        pt_seg_dist2(x3, y3, x1, y1, x2, y2),
        pt_seg_dist2(x4, y4, x1, y1, x2, y2),
    )
    return math.sqrt(d2)


def seg_aabb_dist(x1, y1, x2, y2, hx, hy):
    if -hx <= x1 <= hx and -hy <= y1 <= hy:
        return 0.0
    if -hx <= x2 <= hx and -hy <= y2 <= hy:
        return 0.0
    dx, dy = x2 - x1, y2 - y1
    t0, t1 = 0.0, 1.0
    for p, q in ((-dx, x1 + hx), (dx, hx - x1), (-dy, y1 + hy), (dy, hy - y1)):
        if abs(p) < 1e-12:
            if q < 0:
                break
        else:
            r = q / p
            if p < 0:
                if r > t1:
                    break
                if r > t0:
                    t0 = r
            else:
                if r < t0:
                    break
                if r < t1:
                    t1 = r
    else:
        return 0.0
    return min(
        seg_seg_dist(x1, y1, x2, y2, -hx, -hy, hx, -hy),
        seg_seg_dist(x1, y1, x2, y2, hx, -hy, hx, hy),
        seg_seg_dist(x1, y1, x2, y2, hx, hy, -hx, hy),
        seg_seg_dist(x1, y1, x2, y2, -hx, hy, -hx, -hy),
    )


def pt_in_poly(px, py, poly):
    inside = False
    n = len(poly)
    j = n - 1
    for i in range(n):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if ((yi > py) != (yj > py)) and (px < (xj - xi) * (py - yi) / (yj - yi + 1e-18) + xi):
            inside = not inside
        j = i
    return inside


def seg_poly_dist(x1, y1, x2, y2, poly):
    if pt_in_poly(x1, y1, poly) or pt_in_poly(x2, y2, poly) or pt_in_poly((x1 + x2) * 0.5, (y1 + y2) * 0.5, poly):
        return 0.0
    d = 1e9
    n = len(poly)
    for i in range(n):
        ax, ay = poly[i]
        bx, by = poly[(i + 1) % n]
        dd = seg_seg_dist(x1, y1, x2, y2, ax, ay, bx, by)
        if dd < d:
            d = dd
            if d == 0.0:
                return 0.0
    return d


def seg_pad_dist(x1, y1, x2, y2, pad):
    cx, cy = pad["x"], pad["y"]
    if pad["custom_polys"]:
        dmin = 1e9
        for poly, stroke_r in pad["custom_polys"]:
            d = max(0.0, seg_poly_dist(x1, y1, x2, y2, poly) - stroke_r)
            if d < dmin:
                dmin = d
                if dmin == 0.0:
                    return 0.0
        return dmin
    if pad["shape"] == "circle":
        return max(0.0, pt_seg_dist(cx, cy, x1, y1, x2, y2) - pad["hx"])
    ca, sa = pad["ca"], pad["sa"]
    dx1, dy1 = x1 - cx, y1 - cy
    dx2, dy2 = x2 - cx, y2 - cy
    lx1, ly1 = dx1 * ca - dy1 * sa, dx1 * sa + dy1 * ca
    lx2, ly2 = dx2 * ca - dy2 * sa, dx2 * sa + dy2 * ca
    hx, hy = pad["hx"], pad["hy"]
    if pad["shape"] == "oval":
        if abs(hx - hy) < 1e-6:
            return max(0.0, pt_seg_dist(0.0, 0.0, lx1, ly1, lx2, ly2) - hx)
        if hx > hy:
            s = hx - hy
            return max(0.0, seg_seg_dist(lx1, ly1, lx2, ly2, -s, 0.0, s, 0.0) - hy)
        else:
            s = hy - hx
            return max(0.0, seg_seg_dist(lx1, ly1, lx2, ly2, 0.0, -s, 0.0, s) - hx)
    return seg_aabb_dist(lx1, ly1, lx2, ly2, hx, hy)


def seg_drill_dist(x1, y1, x2, y2, pad):
    cx, cy = pad["x"], pad["y"]
    dhx, dhy = pad["dhx"], pad["dhy"]
    if abs(dhx - dhy) < 1e-6:
        return max(0.0, pt_seg_dist(cx, cy, x1, y1, x2, y2) - dhx)
    ca, sa = pad["ca"], pad["sa"]
    dx1, dy1 = x1 - cx, y1 - cy
    dx2, dy2 = x2 - cx, y2 - cy
    lx1, ly1 = dx1 * ca - dy1 * sa, dx1 * sa + dy1 * ca
    lx2, ly2 = dx2 * ca - dy2 * sa, dx2 * sa + dy2 * ca
    if dhx > dhy:
        s = dhx - dhy
        return max(0.0, seg_seg_dist(lx1, ly1, lx2, ly2, -s, 0.0, s, 0.0) - dhy)
    else:
        s = dhy - dhx
        return max(0.0, seg_seg_dist(lx1, ly1, lx2, ly2, 0.0, -s, 0.0, s) - dhx)


def arc_to_segments(sx, sy, mx, my, ex, ey, max_step=0.2):
    ax, ay, bx, by, cx, cy = sx, sy, mx, my, ex, ey
    d = 2.0 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by))
    if abs(d) < 1e-9:
        return [(sx, sy, ex, ey)]
    ux = ((ax * ax + ay * ay) * (by - cy) + (bx * bx + by * by) * (cy - ay) + (cx * cx + cy * cy) * (ay - by)) / d
    uy = ((ax * ax + ay * ay) * (cx - bx) + (bx * bx + by * by) * (ax - cx) + (cx * cx + cy * cy) * (bx - ax)) / d
    r = math.hypot(ax - ux, ay - uy)
    a1 = math.atan2(ay - uy, ax - ux)
    a2 = math.atan2(by - uy, bx - ux)
    a3 = math.atan2(cy - uy, cx - ux)

    def norm_ccw(ang, ref):
        while ang < ref:
            ang += 2.0 * math.pi
        return ang

    ccw_m = norm_ccw(a2, a1)
    ccw_e = norm_ccw(a3, a1)
    span = (ccw_e - a1) if ccw_m < ccw_e else -(2.0 * math.pi - (ccw_e - a1))
    steps = max(4, int(math.ceil(abs(span) * r / max_step)))
    pts = [(ux + r * math.cos(a1 + span * k / steps), uy + r * math.sin(a1 + span * k / steps)) for k in range(steps + 1)]
    return [(pts[k][0], pts[k][1], pts[k + 1][0], pts[k + 1][1]) for k in range(steps)]


# =============================================================================
# KiCad S-Expression Parser
# =============================================================================

def iter_top_blocks(text):
    i = text.find("(kicad_pcb")
    i = text.find("(", i + 1)
    n = len(text)
    while i < n:
        while i < n and text[i] != "(":
            i += 1
        if i >= n:
            break
        start = i
        depth = 0
        in_str = False
        esc = False
        while i < n:
            c = text[i]
            if in_str:
                if esc:
                    esc = False
                elif c == "\\":
                    esc = True
                elif c == '"':
                    in_str = False
            else:
                if c == '"':
                    in_str = True
                elif c == "(":
                    depth += 1
                elif c == ")":
                    depth -= 1
                    if depth == 0:
                        i += 1
                        break
            i += 1
        m = re.match(r'\(([a-zA-Z0-9_]+)', text[start:start + 40])
        yield (m.group(1) if m else ""), start, i


def iter_sub_blocks(blk, target_tag):
    i = 1
    n = len(blk)
    tlen = len(target_tag)
    while i < n:
        while i < n and blk[i] != "(":
            i += 1
        if i >= n:
            break
        start = i
        depth = 0
        in_str = False
        esc = False
        while i < n:
            c = blk[i]
            if in_str:
                if esc:
                    esc = False
                elif c == "\\":
                    esc = True
                elif c == '"':
                    in_str = False
            else:
                if c == '"':
                    in_str = True
                elif c == "(":
                    depth += 1
                elif c == ")":
                    depth -= 1
                    if depth == 0:
                        i += 1
                        break
            i += 1
        if blk[start:start + tlen + 1] == f"({target_tag}" and start + tlen + 1 < i and blk[start + tlen + 1] in " \t\r\n":
            yield blk[start:i]


def load_netclass_clearances(pro_path):
    pro = json.loads(pro_path.read_text(encoding="utf-8"))
    ns = pro.get("net_settings", {})
    cls_clr = {}
    for c in ns.get("classes", []):
        cls_clr[c["name"]] = float(c.get("clearance", 0.15))
    patterns = [(p["pattern"], cls_clr.get(p["netclass"], 0.15)) for p in ns.get("netclass_patterns", [])]
    default_clr = cls_clr.get("Default", 0.15)

    def get_clr(net_name):
        if not net_name:
            return default_clr
        for pat, clr in patterns:
            if fnmatch.fnmatchcase(net_name, pat):
                return clr
        return default_clr

    return get_clr


def parse_pcb(pcb_path):
    text = pcb_path.read_text(encoding="utf-8")
    pieces = []
    last = 0
    pads = []
    edge_segs = []
    keepouts = []
    net_segs = defaultdict(list)
    net_vias = defaultdict(list)

    for tag, s, e in iter_top_blocks(text):
        blk = text[s:e]
        if tag == "segment":
            pieces.append(text[last:s])
            ms = re.search(r'\(start\s+([-\d.]+)\s+([-\d.]+)\)', blk)
            me = re.search(r'\(end\s+([-\d.]+)\s+([-\d.]+)\)', blk)
            mw = re.search(r'\(width\s+([-\d.]+)\)', blk)
            ml = re.search(r'\(layer\s+"([^"]+)"\)', blk)
            mn = re.search(r'\(net\s+"([^"]*)"\)', blk)
            if ms and me and mw and ml and mn:
                lyr_name = ml.group(1)
                if lyr_name in LAYER_NAMES:
                    lyr = L_BCU if lyr_name == "B.Cu" else L_IN1
                    net_segs[mn.group(1)].append((
                        lyr, float(ms[1]), float(ms[2]), float(me[1]), float(me[2]), float(mw[1])
                    ))
                else:
                    pieces.append(blk)
            last = e
            continue
        elif tag == "via":
            pieces.append(text[last:s])
            ma = re.search(r'\(at\s+([-\d.]+)\s+([-\d.]+)\)', blk)
            mn = re.search(r'\(net\s+"([^"]*)"\)', blk)
            if ma and mn:
                net_vias[mn.group(1)].append((float(ma[1]), float(ma[2])))
            last = e
            continue

        pieces.append(text[last:e])
        last = e

        if tag == "footprint":
            mref = re.search(r'\(property\s+"Reference"\s+"([^"]+)"', blk)
            ref = mref.group(1) if mref else "?"
            mat = re.search(r'\(at\s+([-\d.]+)\s+([-\d.]+)(?:\s+([-\d.]+))?\)', blk)
            fx, fy = float(mat[1]), float(mat[2])
            fang = float(mat[3]) if mat[3] else 0.0
            rad = math.radians(fang)
            ca_f, sa_f = math.cos(rad), math.sin(rad)

            for pblk in iter_sub_blocks(blk, "pad"):
                mp = re.match(r'\(pad\s+"([^"]*)"\s+(\S+)\s+(\S+)', pblk)
                pnum, ptype, pshape = mp[1], mp[2], mp[3]
                pat = re.search(r'\(at\s+([-\d.]+)\s+([-\d.]+)(?:\s+([-\d.]+))?\)', pblk)
                psz = re.search(r'\(size\s+([-\d.]+)\s+([-\d.]+)\)', pblk)
                ply = re.search(r'\(layers\s+([^)]+)\)', pblk)
                pnet = re.search(r'\(net\s+"([^"]*)"\)', pblk)
                pdr = re.search(r'\(drill\s+(oval\s+)?([-\d.]+)(?:\s+([-\d.]+))?\)', pblk)

                lx, ly = float(pat[1]), float(pat[2])
                pang = float(pat[3]) if pat[3] else 0.0
                bx = fx + lx * ca_f + ly * sa_f
                by = fy - lx * sa_f + ly * ca_f
                hx, hy = float(psz[1]) * 0.5, float(psz[2]) * 0.5
                prad = math.radians(pang)
                ca_p, sa_p = math.cos(prad), math.sin(prad)

                custom_polys = []
                rmax = math.hypot(hx, hy)
                if pshape == "custom" and "(primitives" in pblk:
                    for prm in iter_sub_blocks(pblk, "primitives"):
                        for gpoly in iter_sub_blocks(prm, "gr_poly"):
                            mw_p = re.search(r'\(width\s+([-\d.]+)\)', gpoly)
                            sw_r = float(mw_p[1]) * 0.5 if mw_p else 0.0
                            pts_b = []
                            for mxy in re.finditer(r'\(xy\s+([-\d.]+)\s+([-\d.]+)\)', gpoly):
                                plx, ply_c = float(mxy[1]), float(mxy[2])
                                pbx = bx + plx * ca_p + ply_c * sa_p
                                pby = by - plx * sa_p + ply_c * ca_p
                                pts_b.append((pbx, pby))
                                rmax = max(rmax, math.hypot(pbx - bx, pby - by) + sw_r)
                            if len(pts_b) >= 3:
                                custom_polys.append((pts_b, sw_r))

                lyrs_str = ply[1] if ply else ""
                has_bcu = ('"B.Cu"' in lyrs_str) or ('"*.Cu"' in lyrs_str)
                has_in1 = ('"In1.Cu"' in lyrs_str) or ('"*.Cu"' in lyrs_str)
                if ptype == "np_thru_hole":
                    has_bcu = False
                    has_in1 = False

                dhx = dhy = 0.0
                if pdr:
                    dhx = float(pdr[2]) * 0.5
                    dhy = float(pdr[3]) * 0.5 if pdr[3] else dhx
                    rmax = max(rmax, math.hypot(dhx, dhy))

                pads.append({
                    "ref": ref, "pnum": pnum, "ptype": ptype, "shape": pshape,
                    "x": bx, "y": by, "hx": hx, "hy": hy, "ca": ca_p, "sa": sa_p,
                    "custom_polys": custom_polys,
                    "has_bcu": has_bcu, "has_in1": has_in1,
                    "has_drill": dhx > 0.0, "dhx": dhx, "dhy": dhy,
                    "rmax": rmax, "net": pnet[1] if pnet else "",
                })

        elif tag == "gr_line" and '"Edge.Cuts"' in blk:
            ms = re.search(r'\(start\s+([-\d.]+)\s+([-\d.]+)\)', blk)
            me = re.search(r'\(end\s+([-\d.]+)\s+([-\d.]+)\)', blk)
            if ms and me:
                edge_segs.append((float(ms[1]), float(ms[2]), float(me[1]), float(me[2])))
        elif tag == "gr_arc" and '"Edge.Cuts"' in blk:
            ms = re.search(r'\(start\s+([-\d.]+)\s+([-\d.]+)\)', blk)
            mm = re.search(r'\(mid\s+([-\d.]+)\s+([-\d.]+)\)', blk)
            me = re.search(r'\(end\s+([-\d.]+)\s+([-\d.]+)\)', blk)
            if ms and mm and me:
                edge_segs.extend(arc_to_segments(float(ms[1]), float(ms[2]), float(mm[1]), float(mm[2]), float(me[1]), float(me[2])))
        elif tag == "zone" and "(keepout" in blk and "(tracks not_allowed)" in blk:
            ml = re.search(r'\(layer\s+"([^"]+)"\)', blk)
            pts = [(float(m[1]), float(m[2])) for m in re.finditer(r'\(xy\s+([-\d.]+)\s+([-\d.]+)\)', blk)]
            if ml and pts and ml[1] in LAYER_NAMES:
                lyr = L_BCU if ml[1] == "B.Cu" else L_IN1
                xs = [p[0] for p in pts]
                ys = [p[1] for p in pts]
                keepouts.append((lyr, pts, (min(xs), min(ys), max(xs), max(ys))))

    pieces.append(text[last:])
    return "".join(pieces), pads, edge_segs, keepouts, net_segs, net_vias


def emit_pcb(base_text, net_segs, net_vias):
    lines = []
    for net in sorted(net_segs.keys()):
        for lyr, x1, y1, x2, y2, w in net_segs[net]:
            if math.hypot(x2 - x1, y2 - y1) < 1e-4:
                continue
            lines.append(
                f'\t(segment\n'
                f'\t\t(start {x1:.4f} {y1:.4f})\n'
                f'\t\t(end {x2:.4f} {y2:.4f})\n'
                f'\t\t(width {w:.3f})\n'
                f'\t\t(layer "{LAYER_NAMES[lyr]}")\n'
                f'\t\t(net "{net}")\n'
                f'\t\t(uuid "{uid()}")\n'
                f'\t)\n'
            )
    for net in sorted(net_vias.keys()):
        for vx, vy in net_vias[net]:
            lines.append(
                f'\t(via\n'
                f'\t\t(at {vx:.4f} {vy:.4f})\n'
                f'\t\t(size {VIA_SIZE:.2f})\n'
                f'\t\t(drill {VIA_DRILL:.2f})\n'
                f'\t\t(layers "F.Cu" "B.Cu")\n'
                f'\t\t(net "{net}")\n'
                f'\t\t(uuid "{uid()}")\n'
                f'\t)\n'
            )
    idx = base_text.rfind(")")
    return base_text[:idx] + "".join(lines) + base_text[idx:]


# =============================================================================
# Spatial Collision Index
# =============================================================================

class CollisionIndex:
    def __init__(self, pads, edge_segs, keepouts, net_segs, net_vias, get_clr):
        self.pads = pads
        self.edge_segs = edge_segs
        self.keepouts = keepouts
        self.get_clr = get_clr
        self.net_clr = {}

        self.pad_grid = defaultdict(list)
        for p in pads:
            pad_r = p["rmax"] + 0.65
            for cx, cy in self._bbox_cells(p["x"] - pad_r, p["y"] - pad_r, p["x"] + pad_r, p["y"] + pad_r):
                self.pad_grid[(cx, cy)].append(p)
            if p["net"]:
                self.net_clr[p["net"]] = get_clr(p["net"])

        self.edge_grid = defaultdict(list)
        for es in edge_segs:
            x1, y1, x2, y2 = es
            m = EDGE_CLR + 0.5
            for cx, cy in self._bbox_cells(min(x1, x2) - m, min(y1, y2) - m, max(x1, x2) + m, max(y1, y2) + m):
                self.edge_grid[(cx, cy)].append(es)

        self.segs = {}
        self.seg_cells = {}
        self.seg_grid = [defaultdict(set), defaultdict(set)]
        self.next_seg_id = 1

        self.vias = {}
        self.via_cells = {}
        self.via_grid = defaultdict(set)
        self.next_via_id = 1

        self.net_seg_ids = defaultdict(set)
        self.net_via_ids = defaultdict(set)

        for net, slist in net_segs.items():
            self.net_clr[net] = get_clr(net)
            for s in slist:
                self.add_seg(net, *s)
        for net, vlist in net_vias.items():
            self.net_clr[net] = get_clr(net)
            for vx, vy in vlist:
                self.add_via(net, vx, vy)

    def _bbox_cells(self, x0, y0, x1, y1):
        ix0 = int(math.floor(x0 / CELL))
        iy0 = int(math.floor(y0 / CELL))
        ix1 = int(math.floor(x1 / CELL))
        iy1 = int(math.floor(y1 / CELL))
        for ix in range(ix0, ix1 + 1):
            for iy in range(iy0, iy1 + 1):
                yield (ix, iy)

    def add_seg(self, net, lyr, x1, y1, x2, y2, w):
        sid = self.next_seg_id
        self.next_seg_id += 1
        self.segs[sid] = (net, lyr, x1, y1, x2, y2, w)
        pad = w * 0.5 + 0.5
        cells = list(self._bbox_cells(min(x1, x2) - pad, min(y1, y2) - pad, max(x1, x2) + pad, max(y1, y2) + pad))
        self.seg_cells[sid] = cells
        g = self.seg_grid[lyr]
        for c in cells:
            g[c].add(sid)
        self.net_seg_ids[net].add(sid)
        return sid

    def remove_seg(self, sid):
        net, lyr, *_ = self.segs.pop(sid)
        cells = self.seg_cells.pop(sid)
        g = self.seg_grid[lyr]
        for c in cells:
            g[c].discard(sid)
        self.net_seg_ids[net].discard(sid)

    def add_via(self, net, x, y):
        vid = self.next_via_id
        self.next_via_id += 1
        self.vias[vid] = (net, x, y)
        r = VIA_R + 0.5
        cells = list(self._bbox_cells(x - r, y - r, x + r, y + r))
        self.via_cells[vid] = cells
        for c in cells:
            self.via_grid[c].add(vid)
        self.net_via_ids[net].add(vid)
        return vid

    def remove_via(self, vid):
        net, _, _ = self.vias.pop(vid)
        cells = self.via_cells.pop(vid)
        for c in cells:
            self.via_grid[c].discard(vid)
        self.net_via_ids[net].discard(vid)

    def clr_of(self, net):
        c = self.net_clr.get(net)
        if c is None:
            c = self.get_clr(net)
            self.net_clr[net] = c
        return c

    def via_is_clear(self, net, vx, vy, ignore_sids=(), ignore_vids=()):
        c_net = self.clr_of(net)

        for k_lyr, poly, (kx0, ky0, kx1, ky1) in self.keepouts:
            m = VIA_R + KEEPOUT_MARGIN
            if vx + m < kx0 or vx - m > kx1 or vy + m < ky0 or vy - m > ky1:
                continue
            if seg_poly_dist(vx, vy, vx, vy, poly) < m:
                return False

        em = VIA_R + EDGE_CLR
        for c in self._bbox_cells(vx - em, vy - em, vx + em, vy + em):
            for es in self.edge_grid.get(c, ()):
                if pt_seg_dist(vx, vy, es[0], es[1], es[2], es[3]) < em:
                    return False

        pm = VIA_R + 0.45
        checked_pads = set()
        for c in self._bbox_cells(vx - pm, vy - pm, vx + pm, vy + pm):
            for p in self.pad_grid.get(c, ()):
                pid = id(p)
                if pid in checked_pads:
                    continue
                checked_pads.add(pid)
                same_net = (p["net"] == net and net != "")
                if p["has_drill"]:
                    if seg_drill_dist(vx, vy, vx, vy, p) < VIA_DRILL_R + HOLE2HOLE:
                        return False
                    if not same_net and seg_drill_dist(vx, vy, vx, vy, p) < VIA_R + HOLE_CLR:
                        return False
                if not same_net and (p["has_bcu"] or p["has_in1"]):
                    req_c = VIA_R + max(c_net, self.clr_of(p["net"])) + TRACK_MARGIN
                    if seg_pad_dist(vx, vy, vx, vy, p) < req_c:
                        return False

        vm = VIA_R + VIA_R + 0.35
        for c in self._bbox_cells(vx - vm, vy - vm, vx + vm, vy + vm):
            for vid in self.via_grid.get(c, ()):
                if vid in ignore_vids:
                    continue
                vnet, ox, oy = self.vias[vid]
                d = math.hypot(vx - ox, vy - oy)
                if d < VIA_DRILL + HOLE2HOLE:
                    return False
                if vnet != net:
                    req_v = max(2.0 * VIA_R + max(c_net, self.clr_of(vnet)) + TRACK_MARGIN,
                                VIA_R + VIA_DRILL_R + HOLE_CLR)
                    if d < req_v:
                        return False

        sm = VIA_R + 0.55
        for lyr in (L_BCU, L_IN1):
            g = self.seg_grid[lyr]
            for c in self._bbox_cells(vx - sm, vy - sm, vx + sm, vy + sm):
                for sid in g.get(c, ()):
                    if sid in ignore_sids:
                        continue
                    snet, slyr, sx1, sy1, sx2, sy2, sw = self.segs[sid]
                    if snet == net:
                        continue
                    req_s = sw * 0.5 + max(VIA_R + max(c_net, self.clr_of(snet)) + TRACK_MARGIN, VIA_DRILL_R + HOLE_CLR)
                    if pt_seg_dist2(vx, vy, sx1, sy1, sx2, sy2) < req_s * req_s:
                        return False

        return True

    def seg_is_clear(self, net, lyr, x1, y1, x2, y2, w, ignore_sids=(), ignore_vids=(), check_self=False):
        hw = w * 0.5
        c_net = self.clr_of(net)
        bx0, by0 = min(x1, x2), min(y1, y2)
        bx1, by1 = max(x1, x2), max(y1, y2)

        for k_lyr, poly, (kx0, ky0, kx1, ky1) in self.keepouts:
            if k_lyr != lyr:
                continue
            m = hw + KEEPOUT_MARGIN
            if bx1 + m < kx0 or bx0 - m > kx1 or by1 + m < ky0 or by0 - m > ky1:
                continue
            if seg_poly_dist(x1, y1, x2, y2, poly) < m:
                return False

        em = hw + EDGE_CLR
        checked_edges = set()
        for c in self._bbox_cells(bx0 - em, by0 - em, bx1 + em, by1 + em):
            for es in self.edge_grid.get(c, ()):
                if es in checked_edges:
                    continue
                checked_edges.add(es)
                if seg_seg_dist(x1, y1, x2, y2, es[0], es[1], es[2], es[3]) < em:
                    return False

        pm = hw + 0.35
        checked_pads = set()
        for c in self._bbox_cells(bx0 - pm, by0 - pm, bx1 + pm, by1 + pm):
            for p in self.pad_grid.get(c, ()):
                pid = id(p)
                if pid in checked_pads:
                    continue
                checked_pads.add(pid)
                same_net = (p["net"] == net and net != "")
                if p["has_drill"] and not same_net:
                    if seg_drill_dist(x1, y1, x2, y2, p) < hw + HOLE_CLR:
                        return False
                if not same_net and ((lyr == L_BCU and p["has_bcu"]) or (lyr == L_IN1 and p["has_in1"])):
                    req_c = hw + max(c_net, self.clr_of(p["net"])) + TRACK_MARGIN
                    if seg_pad_dist(x1, y1, x2, y2, p) < req_c:
                        return False

        vm = hw + VIA_R + 0.35
        checked_vias = set()
        for c in self._bbox_cells(bx0 - vm, by0 - vm, bx1 + vm, by1 + vm):
            for vid in self.via_grid.get(c, ()):
                if vid in checked_vias or vid in ignore_vids:
                    continue
                checked_vias.add(vid)
                vnet, vx, vy = self.vias[vid]
                if vnet == net:
                    continue
                req_v = hw + max(VIA_R + max(c_net, self.clr_of(vnet)) + TRACK_MARGIN, VIA_DRILL_R + HOLE_CLR)
                if pt_seg_dist2(vx, vy, x1, y1, x2, y2) < req_v * req_v:
                    return False

        sm = hw + 0.55
        g = self.seg_grid[lyr]
        checked_segs = set()
        for c in self._bbox_cells(bx0 - sm, by0 - sm, bx1 + sm, by1 + sm):
            for sid in g.get(c, ()):
                if sid in checked_segs or sid in ignore_sids:
                    continue
                checked_segs.add(sid)
                snet, slyr, sx1, sy1, sx2, sy2, sw = self.segs[sid]
                if snet == net:
                    if check_self:
                        if not (
                            (abs(x1 - sx1) < 1e-3 and abs(y1 - sy1) < 1e-3) or
                            (abs(x1 - sx2) < 1e-3 and abs(y1 - sy2) < 1e-3) or
                            (abs(x2 - sx1) < 1e-3 and abs(y2 - sy1) < 1e-3) or
                            (abs(x2 - sx2) < 1e-3 and abs(y2 - sy2) < 1e-3)
                        ):
                            if segs_intersect(x1, y1, x2, y2, sx1, sy1, sx2, sy2):
                                return False
                    continue
                req_s = hw + sw * 0.5 + max(c_net, self.clr_of(snet)) + TRACK_MARGIN - EPS_CLR
                if (max(x1, x2) + req_s < min(sx1, sx2) or min(x1, x2) - req_s > max(sx1, sx2) or
                        max(y1, y2) + req_s < min(sy1, sy2) or min(y1, y2) - req_s > max(sy1, sy2)):
                    continue
                if seg_seg_dist(x1, y1, x2, y2, sx1, sy1, sx2, sy2) < req_s:
                    return False

        return True

    def export_routing(self):
        net_segs = defaultdict(list)
        for net, sids in self.net_seg_ids.items():
            for sid in sids:
                _, lyr, x1, y1, x2, y2, w = self.segs[sid]
                net_segs[net].append((lyr, x1, y1, x2, y2, w))
        net_vias = defaultdict(list)
        for net, vids in self.net_via_ids.items():
            for vid in vids:
                _, vx, vy = self.vias[vid]
                net_vias[net].append((vx, vy))
        return net_segs, net_vias


# =============================================================================
# Net Topology Helpers & Connectivity Protection
# =============================================================================

def pt_key(x, y):
    return (round(x, 3), round(y, 3))


def interior_angle(ax, ay, bx, by, cx, cy):
    v1x, v1y = ax - bx, ay - by
    v2x, v2y = cx - bx, cy - by
    l1, l2 = math.hypot(v1x, v1y), math.hypot(v2x, v2y)
    if l1 < 1e-9 or l2 < 1e-9:
        return 180.0
    dot = max(-1.0, min(1.0, (v1x * v2x + v1y * v2y) / (l1 * l2)))
    return math.degrees(math.acos(dot))


def build_pad_lookup(pads):
    by_net = defaultdict(list)
    for p in pads:
        if p["net"]:
            by_net[p["net"]].append(p)
    return by_net


def pt_hits_same_net_pad(x, y, lyr, net_pads, tol=0.05):
    for p in net_pads:
        if (lyr == L_BCU and p["has_bcu"]) or (lyr == L_IN1 and p["has_in1"]):
            if seg_pad_dist(x, y, x, y, p) <= tol:
                return True
    return False


def pt_hits_same_net_via(x, y, net_vias_coords, tol=VIA_R + 0.02):
    t2 = tol * tol
    for vx, vy in net_vias_coords:
        if (x - vx) ** 2 + (y - vy) ** 2 <= t2:
            return True
    return False


def split_t_junctions(idx, net):
    splits = 0
    for lyr in (L_BCU, L_IN1):
        pts = set()
        for sid in idx.net_seg_ids[net]:
            _, slyr, x1, y1, x2, y2, _ = idx.segs[sid]
            if slyr == lyr:
                pts.add((x1, y1))
                pts.add((x2, y2))
        for vid in idx.net_via_ids[net]:
            _, vx, vy = idx.vias[vid]
            pts.add((vx, vy))

        for sid in list(idx.net_seg_ids[net]):
            if sid not in idx.segs:
                continue
            _, slyr, x1, y1, x2, y2, w = idx.segs[sid]
            if slyr != lyr:
                continue
            dx, dy = x2 - x1, y2 - y1
            l2 = dx * dx + dy * dy
            if l2 < 1e-6:
                continue
            cut_ts = []
            for px, py in pts:
                if (abs(px - x1) < 0.002 and abs(py - y1) < 0.002) or (abs(px - x2) < 0.002 and abs(py - y2) < 0.002):
                    continue
                t = ((px - x1) * dx + (py - y1) * dy) / l2
                if 0.001 < t < 0.999:
                    projx, projy = x1 + t * dx, y1 + t * dy
                    if math.hypot(px - projx, py - projy) <= 0.025:
                        cut_ts.append((t, px, py))
            if cut_ts:
                cut_ts.sort(key=lambda item: item[0])
                idx.remove_seg(sid)
                prev = (x1, y1)
                for _, cx, cy in cut_ts:
                    if math.hypot(cx - prev[0], cy - prev[1]) > 1e-3:
                        idx.add_seg(net, lyr, prev[0], prev[1], cx, cy, w)
                        prev = (cx, cy)
                        splits += 1
                if math.hypot(x2 - prev[0], y2 - prev[1]) > 1e-3:
                    idx.add_seg(net, lyr, prev[0], prev[1], x2, y2, w)
    return splits


def net_pad_connectivity(idx, net, net_pads, strict_graph=False):
    if len(net_pads) <= 1:
        return ()
    sids = list(idx.net_seg_ids[net])
    vids = list(idx.net_via_ids[net])
    np_ = len(net_pads)
    ns = len(sids)
    nv = len(vids)
    total = np_ + ns + nv
    parent = list(range(total))

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    def union(a, b):
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[ra] = rb

    seg_data = [idx.segs[s] for s in sids]
    via_data = [idx.vias[v] for v in vids]

    ep_map = defaultdict(list)
    for si, (_, lyr, x1, y1, x2, y2, w) in enumerate(seg_data):
        ep_map[(lyr, pt_key(x1, y1))].append(si)
        ep_map[(lyr, pt_key(x2, y2))].append(si)
    for group in ep_map.values():
        g0 = np_ + group[0]
        for si in group[1:]:
            union(g0, np_ + si)

    if not strict_graph:
        for lyr in (L_BCU, L_IN1):
            l_segs = [(si, seg_data[si]) for si in range(ns) if seg_data[si][1] == lyr]
            cell_map = defaultdict(list)
            for si, (_, _, x1, y1, x2, y2, w) in l_segs:
                hw = w * 0.5 + 0.05
                for cx in range(int(math.floor((min(x1, x2) - hw) / 2.0)), int(math.floor((max(x1, x2) + hw) / 2.0)) + 1):
                    for cy in range(int(math.floor((min(y1, y2) - hw) / 2.0)), int(math.floor((max(y1, y2) + hw) / 2.0)) + 1):
                        cell_map[(cx, cy)].append(si)
            for bucket in cell_map.values():
                nb = len(bucket)
                for a in range(nb):
                    sa = bucket[a]
                    _, _, x1, y1, x2, y2, w1 = seg_data[sa]
                    for b in range(a + 1, nb):
                        sb = bucket[b]
                        if find(np_ + sa) == find(np_ + sb):
                            continue
                        _, _, x3, y3, x4, y4, w2 = seg_data[sb]
                        r = (w1 + w2) * 0.5 + 0.005
                        if seg_seg_dist(x1, y1, x2, y2, x3, y3, x4, y4) <= r:
                            union(np_ + sa, np_ + sb)

    for vi, (_, vx, vy) in enumerate(via_data):
        vnode = np_ + ns + vi
        for si, (_, lyr, x1, y1, x2, y2, w) in enumerate(seg_data):
            r = 0.03 if strict_graph else (VIA_R + w * 0.5 + 0.005)
            if pt_seg_dist2(vx, vy, x1, y1, x2, y2) <= r * r:
                union(vnode, np_ + si)
        for pi, p in enumerate(net_pads):
            if p["has_bcu"] or p["has_in1"]:
                if seg_pad_dist(vx, vy, vx, vy, p) <= VIA_R + 0.005:
                    union(vnode, pi)

    for pi, p in enumerate(net_pads):
        for si, (_, lyr, x1, y1, x2, y2, w) in enumerate(seg_data):
            if (lyr == L_BCU and p["has_bcu"]) or (lyr == L_IN1 and p["has_in1"]):
                tol_p = 0.01 if strict_graph else max(0.0, w * 0.5 - 0.01)
                if seg_pad_dist(x1, y1, x2, y2, p) <= tol_p:
                    union(pi, np_ + si)

    clusters = defaultdict(list)
    for pi in range(np_):
        clusters[find(pi)].append(pi)
    return tuple(sorted(tuple(sorted(v)) for v in clusters.values()))


def build_net_graph(idx, net):
    adj = defaultdict(list)
    for sid in list(idx.net_seg_ids[net]):
        _, lyr, x1, y1, x2, y2, w = idx.segs[sid]
        p1, p2 = pt_key(x1, y1), pt_key(x2, y2)
        if p1 == p2:
            idx.remove_seg(sid)
            continue
        adj[(lyr, p1)].append((sid, p2, w))
        adj[(lyr, p2)].append((sid, p1, w))
    return adj


def clean_hygiene(idx, net, net_pads, expected_conn=None, strict_conn=None):
    removed_stubs = 0
    removed_hairpins = 0
    merged_collinear = 0
    removed_vias = 0

    via_coords = [(idx.vias[v][1], idx.vias[v][2]) for v in idx.net_via_ids[net]]

    seen = set()
    for sid in list(idx.net_seg_ids[net]):
        _, lyr, x1, y1, x2, y2, w = idx.segs[sid]
        p1, p2 = pt_key(x1, y1), pt_key(x2, y2)
        key = (lyr, min(p1, p2), max(p1, p2))
        if p1 == p2 or key in seen:
            idx.remove_seg(sid)
            removed_hairpins += 1
        else:
            seen.add(key)

    for _ in range(15):
        changed = False
        adj = build_net_graph(idx, net)

        # Prune degree-1 dangling stubs safely (verified via connectivity!)
        for (lyr, p), edges in list(adj.items()):
            if len(edges) == 1:
                sid, other_p, w = edges[0]
                if sid not in idx.segs:
                    continue
                if pt_hits_same_net_pad(p[0], p[1], lyr, net_pads, tol=w * 0.5 + 0.05):
                    continue
                if pt_hits_same_net_via(p[0], p[1], via_coords, tol=VIA_R + 0.02):
                    continue
                saved = idx.segs[sid]
                idx.remove_seg(sid)
                if expected_conn is not None and net != "GND":
                    ok_c = (net_pad_connectivity(idx, net, net_pads, strict_graph=False) == expected_conn)
                    if ok_c and strict_conn is not None:
                        ok_c = (net_pad_connectivity(idx, net, net_pads, strict_graph=True) == strict_conn)
                    if not ok_c:
                        idx.add_seg(*saved)
                        continue
                removed_stubs += 1
                changed = True

        if changed:
            continue

        # Collapse 0-deg hairpins & collinear degree-2 vertices
        for (lyr, p), edges in list(adj.items()):
            if len(edges) != 2:
                continue
            if pt_hits_same_net_via(p[0], p[1], via_coords, tol=VIA_R + 0.02):
                continue
            if pt_hits_same_net_pad(p[0], p[1], lyr, net_pads, tol=0.05):
                continue
            (s1, q1, w1), (s2, q2, w2) = edges
            if s1 not in idx.segs or s2 not in idx.segs:
                continue
            ang = interior_angle(q1[0], q1[1], p[0], p[1], q2[0], q2[1])
            if ang < 5.0:
                wmax = max(w1, w2)
                if q1 == q2:
                    idx.remove_seg(s1)
                    idx.remove_seg(s2)
                    removed_hairpins += 1
                    changed = True
                elif idx.seg_is_clear(net, lyr, q1[0], q1[1], q2[0], q2[1], wmax, ignore_sids=(s1, s2)):
                    idx.remove_seg(s1)
                    idx.remove_seg(s2)
                    idx.add_seg(net, lyr, q1[0], q1[1], q2[0], q2[1], wmax)
                    removed_hairpins += 1
                    changed = True
            elif ang > 179.4 and abs(w1 - w2) < 1e-4:
                idx.remove_seg(s1)
                idx.remove_seg(s2)
                idx.add_seg(net, lyr, q1[0], q1[1], q2[0], q2[1], w1)
                merged_collinear += 1
                changed = True

        if not changed:
            break

    # Remove genuinely dangling vias (connectivity-verified!)
    if net != "GND":
        for vid in list(idx.net_via_ids[net]):
            _, vx, vy = idx.vias[vid]
            has_b = pt_hits_same_net_pad(vx, vy, L_BCU, net_pads, tol=VIA_R + 0.02)
            has_i = pt_hits_same_net_pad(vx, vy, L_IN1, net_pads, tol=VIA_R + 0.02)
            for sid in idx.net_seg_ids[net]:
                _, slyr, x1, y1, x2, y2, w = idx.segs[sid]
                r = VIA_R + w * 0.5 + 0.02
                if pt_seg_dist2(vx, vy, x1, y1, x2, y2) <= r * r:
                    if slyr == L_BCU:
                        has_b = True
                    else:
                        has_i = True
                if has_b and has_i:
                    break
            if not (has_b and has_i):
                idx.remove_via(vid)
                ok_c = True
                if expected_conn is not None:
                    ok_c = (net_pad_connectivity(idx, net, net_pads, strict_graph=False) == expected_conn)
                    if ok_c and strict_conn is not None:
                        ok_c = (net_pad_connectivity(idx, net, net_pads, strict_graph=True) == strict_conn)
                if not ok_c:
                    idx.add_via(net, vx, vy)
                else:
                    removed_vias += 1

    return removed_stubs, removed_hairpins, merged_collinear, removed_vias


# =============================================================================
# Redundant Loop & Double-Stacked Track Pruner (100% Connectivity-Verified!)
# =============================================================================

def prune_redundant_loops(idx, net, net_pads, expected_conn):
    """Eliminate double-stacked overlapping same-net tracks and redundant routing loops.

    Converts messy multi-path/double-tracked nets (like 3V3, LED_CS, COL, ROW) into
    clean loop-free trees, prioritizing removal of overlapping/double-wide tracks first!
    """
    if net == "GND" or expected_conn is None or len(net_pads) <= 1:
        return 0, 0

    removed_chains = 0
    removed_segs = 0

    strict_base = net_pad_connectivity(idx, net, net_pads, strict_graph=True)
    for _ in range(5):
        split_t_junctions(idx, net)
        chains, adj = extract_polylines(idx, net, net_pads)
        if not chains:
            break

        # Score each chain: does it overlap another same-net segment? how wide/long/crooked is it?
        all_sids = list(idx.net_seg_ids[net])
        candidates = []
        for lyr, w, pts, sids in chains:
            # Skip chains that end at a degree-1 pad/endpoint (they are leaves, not loop chords)
            if len(adj[(lyr, pts[0])]) < 2 or len(adj[(lyr, pts[-1])]) < 2:
                # Exception: if a chain is ONLY 1 segment bridging two pads directly that are already connected, still check if overlapping
                pass
            sid_set = set(sids)
            chain_len = sum(math.hypot(pts[k + 1][0] - pts[k][0], pts[k + 1][1] - pts[k][1])
                            for k in range(len(pts) - 1))

            # Check if any segment in this chain overlaps / double-stacks with a non-chain same-net segment
            overlaps = 0
            for sid in sids:
                _, _, x1, y1, x2, y2, sw1 = idx.segs[sid]
                l1 = math.hypot(x2 - x1, y2 - y1)
                if l1 < 0.03:
                    continue
                for osid in all_sids:
                    if osid in sid_set:
                        continue
                    _, olyr, x3, y3, x4, y4, sw2 = idx.segs[osid]
                    if olyr != lyr:
                        continue
                    # Ignore segments sharing an endpoint with the chain ends
                    if ((abs(x1 - x3) < 1e-3 and abs(y1 - y3) < 1e-3) or
                            (abs(x1 - x4) < 1e-3 and abs(y1 - y4) < 1e-3) or
                            (abs(x2 - x3) < 1e-3 and abs(y2 - y3) < 1e-3) or
                            (abs(x2 - x4) < 1e-3 and abs(y2 - y4) < 1e-3)):
                        continue
                    r = (sw1 + sw2) * 0.65
                    if (max(x1, x2) + r < min(x3, x4) or min(x1, x2) - r > max(x3, x4) or
                            max(y1, y2) + r < min(y3, y4) or min(y1, y2) - r > max(y3, y4)):
                        continue
                    if seg_seg_dist(x1, y1, x2, y2, x3, y3, x4, y4) < r:
                        overlaps += 1
                        break

            # Priority: (1) overlapping double-stacked chains FIRST, (2) narrower tracks before wider,
            # (3) more segments / crooked chains before straight chains, (4) longer redundant detours!
            bad_bends = count_bad_bends(pts)
            prio = (1 if overlaps > 0 else 0, -w, bad_bends, len(sids), chain_len)
            candidates.append((prio, lyr, w, pts, sids, overlaps))

        candidates.sort(key=lambda item: item[0], reverse=True)
        did_any = False

        for prio, lyr, w, pts, sids, overlaps in candidates:
            # Verify all sids still exist
            if any(s not in idx.segs for s in sids):
                continue
            # Quick check: skip removing a chain if it contains an endpoint strictly touching a pad that has no other track
            saved = [idx.segs[s] for s in sids]
            for s in sids:
                idx.remove_seg(s)
            if (net_pad_connectivity(idx, net, net_pads, strict_graph=True) == strict_base and
                    net_pad_connectivity(idx, net, net_pads, strict_graph=False) == expected_conn):
                removed_chains += 1
                removed_segs += len(sids)
                did_any = True
                clean_hygiene(idx, net, net_pads, expected_conn, strict_base)
            else:
                for seg_tuple in saved:
                    idx.add_seg(*seg_tuple)

        if not did_any:
            break

    return removed_chains, removed_segs


def extract_polylines(idx, net, net_pads):
    adj = build_net_graph(idx, net)
    via_coords = [(idx.vias[v][1], idx.vias[v][2]) for v in idx.net_via_ids[net]]

    def is_anchor(lyr, p):
        edges = adj[(lyr, p)]
        if len(edges) != 2:
            return True
        if pt_hits_same_net_via(p[0], p[1], via_coords, tol=0.05):
            return True
        if pt_hits_same_net_pad(p[0], p[1], lyr, net_pads, tol=0.02):
            return True
        if abs(edges[0][2] - edges[1][2]) > 1e-4:
            return True
        return False

    visited_sids = set()
    chains = []
    for (lyr, p), edges in adj.items():
        if not is_anchor(lyr, p):
            continue
        for sid, nxt, w in edges:
            if sid in visited_sids:
                continue
            pts = [p, nxt]
            sids = [sid]
            visited_sids.add(sid)
            cur = nxt
            prev_sid = sid
            while not is_anchor(lyr, cur):
                e2 = adj[(lyr, cur)]
                nsid, np2, nw = e2[0] if e2[0][0] != prev_sid else e2[1]
                if nsid in visited_sids:
                    break
                visited_sids.add(nsid)
                pts.append(np2)
                sids.append(nsid)
                prev_sid = nsid
                cur = np2
            chains.append((lyr, w, pts, sids))
    return chains, adj


def octilinear_candidates(p1, p2):
    x1, y1 = p1
    x2, y2 = p2
    dx, dy = x2 - x1, y2 - y1
    adx, ady = abs(dx), abs(dy)
    cands = []

    if adx < 0.005 or ady < 0.005 or abs(adx - ady) < 0.005:
        cands.append([p1, p2])
        return cands

    sx = 1.0 if dx > 0 else -1.0
    sy = 1.0 if dy > 0 else -1.0
    d = min(adx, ady)

    m1 = (round(x1 + sx * d, 4), round(y1 + sy * d, 4))
    m2 = (round(x2 - sx * d, 4), round(y2 - sy * d, 4))
    cands.append([p1, m1, p2])
    cands.append([p1, m2, p2])

    straight = abs(adx - ady)
    if straight >= 0.3:
        for frac in (0.5, 0.25, 0.75):
            s_part = straight * frac
            if adx > ady:
                ma = (round(x1 + sx * s_part, 4), y1)
                mb = (round(x1 + sx * (s_part + d), 4), y2)
            else:
                ma = (x1, round(y1 + sy * s_part, 4))
                mb = (x2, round(y1 + sy * (s_part + d), 4))
            cands.append([p1, ma, mb, p2])

    return cands


def path_bends_ok(prev_pt, cand_pts, next_pt):
    if prev_pt is not None and len(cand_pts) >= 2:
        if interior_angle(prev_pt[0], prev_pt[1], cand_pts[0][0], cand_pts[0][1], cand_pts[1][0], cand_pts[1][1]) < 88.0:
            return False
    if next_pt is not None and len(cand_pts) >= 2:
        if interior_angle(cand_pts[-2][0], cand_pts[-2][1], cand_pts[-1][0], cand_pts[-1][1], next_pt[0], next_pt[1]) < 88.0:
            return False
    return True


def count_bad_bends(pts):
    bad = 0
    for k in range(1, len(pts) - 1):
        if interior_angle(pts[k - 1][0], pts[k - 1][1], pts[k][0], pts[k][1], pts[k + 1][0], pts[k + 1][1]) < 130.0:
            bad += 1
    return bad


def shortcut_polyline(idx, net, lyr, w, pts, sids, adj, net_pads=None, expected_conn=None):
    if len(pts) < 3:
        return 0
    via_coords = [(idx.vias[v][1], idx.vias[v][2]) for v in idx.net_via_ids[net]]
    start_prev = None
    end_next = None
    if len(adj[(lyr, pts[0])]) == 2:
        for esid, ep, _ in adj[(lyr, pts[0])]:
            if esid != sids[0]:
                start_prev = ep
    if len(adj[(lyr, pts[-1])]) == 2:
        for esid, ep, _ in adj[(lyr, pts[-1])]:
            if esid != sids[-1]:
                end_next = ep

    pts = list(pts)
    sids = list(sids)
    replaced_segs = 0
    i = 0
    while i < len(pts) - 2:
        max_j = min(len(pts) - 1, i + 65)
        improved = False
        prev_pt = pts[i - 1] if i > 0 else start_prev

        for j in range(max_j, i + 1, -1):
            old_n = j - i
            sub_pts = pts[i:j + 1]
            old_len = sum(math.hypot(sub_pts[k + 1][0] - sub_pts[k][0], sub_pts[k + 1][1] - sub_pts[k][1])
                          for k in range(old_n))
            old_bad = count_bad_bends(sub_pts)
            next_pt = pts[j + 1] if j < len(pts) - 1 else end_next
            cands = octilinear_candidates(pts[i], pts[j])
            ignore = set(sids[i:j])
            # Check if any skipped segment touches a via/pad (if so, verify connectivity!)
            near_vp = expected_conn is not None and net_pads is not None and any(
                any(pt_seg_dist2(vx, vy, sub_pts[k][0], sub_pts[k][1], sub_pts[k + 1][0], sub_pts[k + 1][1]) <= (VIA_R + w * 0.5 + 0.05) ** 2
                    for vx, vy in via_coords) or
                any(seg_pad_dist(sub_pts[k][0], sub_pts[k][1], sub_pts[k + 1][0], sub_pts[k + 1][1], pd) <= w * 0.5 + 0.08
                    for pd in net_pads if (lyr == L_BCU and pd["has_bcu"]) or (lyr == L_IN1 and pd["has_in1"]))
                for k in range(old_n)
            )

            for cand in cands:
                cn = len(cand) - 1
                if cn > old_n or (cn == old_n and old_bad == 0):
                    continue
                cand_len = sum(math.hypot(cand[k + 1][0] - cand[k][0], cand[k + 1][1] - cand[k][1]) for k in range(cn))
                if cand_len > old_len + 0.05:
                    continue
                if not path_bends_ok(prev_pt, cand, next_pt):
                    continue
                ok = True
                for k in range(cn):
                    ax, ay = cand[k]
                    bx, by = cand[k + 1]
                    if math.hypot(bx - ax, by - ay) < 1e-4:
                        ok = False
                        break
                    if not idx.seg_is_clear(net, lyr, ax, ay, bx, by, w, ignore_sids=ignore, check_self=True):
                        ok = False
                        break
                if ok:
                    saved = [idx.segs[sid] for sid in sids[i:j]]
                    for sid in sids[i:j]:
                        idx.remove_seg(sid)
                    added_sids = [idx.add_seg(net, lyr, cand[k][0], cand[k][1], cand[k + 1][0], cand[k + 1][1], w)
                                  for k in range(cn)]
                    if near_vp and net_pad_connectivity(idx, net, net_pads) != expected_conn:
                        for sid in added_sids:
                            idx.remove_seg(sid)
                        for seg_t in saved:
                            idx.add_seg(*seg_t)
                        continue
                    pts = pts[:i + 1] + cand[1:-1] + pts[j:]
                    sids = sids[:i] + added_sids + sids[j:]
                    replaced_segs += (old_n - cn)
                    improved = True
                    i += cn
                    break
            if improved:
                break
        if not improved:
            i += 1
    return replaced_segs


def diagonalize_z_jogs(idx, net, net_pads):
    chains, adj = extract_polylines(idx, net, net_pads)
    fixed = 0

    for lyr, w, pts, sids in chains:
        if len(pts) < 4:
            continue
        pts = list(pts)
        sids = list(sids)
        i = 0
        while i <= len(pts) - 4:
            a, b, c, d = pts[i], pts[i + 1], pts[i + 2], pts[i + 3]
            ang1 = interior_angle(a[0], a[1], b[0], b[1], c[0], c[1])
            ang2 = interior_angle(b[0], b[1], c[0], c[1], d[0], d[1])
            if not (87.0 <= ang1 <= 93.0 and 87.0 <= ang2 <= 93.0):
                i += 1
                continue

            v1x, v1y = b[0] - a[0], b[1] - a[1]
            v2x, v2y = c[0] - b[0], c[1] - b[1]
            v3x, v3y = d[0] - c[0], d[1] - c[1]
            l1, l2, l3 = math.hypot(v1x, v1y), math.hypot(v2x, v2y), math.hypot(v3x, v3y)
            if l1 < 1e-4 or l2 < 1e-4 or l3 < 1e-4 or l2 > 1.5:
                i += 1
                continue
            if (v1x * v3x + v1y * v3y) / (l1 * l3) < 0.99:
                i += 1
                continue

            u1x, u1y = v1x / l1, v1y / l1
            cands = []
            if l1 >= l2 + 0.02:
                cands.append([a, (round(b[0] - u1x * l2, 4), round(b[1] - u1y * l2, 4)), c, d])
            elif abs(l1 - l2) <= 0.02:
                cands.append([a, c, d])
            if l3 >= l2 + 0.02:
                cands.append([a, b, (round(c[0] + u1x * l2, 4), round(c[1] + u1y * l2, 4)), d])
            elif abs(l3 - l2) <= 0.02:
                cands.append([a, b, d])
            half = l2 * 0.5
            if l1 >= half + 0.02 and l3 >= half + 0.02:
                cands.append([
                    a,
                    (round(b[0] - u1x * half, 4), round(b[1] - u1y * half, 4)),
                    (round(c[0] + u1x * half, 4), round(c[1] + u1y * half, 4)),
                    d,
                ])

            ignore = {sids[i], sids[i + 1], sids[i + 2]}
            did = False
            for cand in cands:
                clean_c = [cand[0]]
                for p in cand[1:]:
                    if math.hypot(p[0] - clean_c[-1][0], p[1] - clean_c[-1][1]) > 1e-3:
                        clean_c.append(p)
                if len(clean_c) < 2:
                    continue
                if all(idx.seg_is_clear(net, lyr, clean_c[k][0], clean_c[k][1], clean_c[k + 1][0], clean_c[k + 1][1],
                                        w, ignore_sids=ignore, check_self=True)
                       for k in range(len(clean_c) - 1)):
                    for sid in (sids[i], sids[i + 1], sids[i + 2]):
                        idx.remove_seg(sid)
                    added = [idx.add_seg(net, lyr, clean_c[k][0], clean_c[k][1], clean_c[k + 1][0], clean_c[k + 1][1], w)
                             for k in range(len(clean_c) - 1)]
                    pts = pts[:i + 1] + clean_c[1:-1] + pts[i + 3:]
                    sids = sids[:i] + added + sids[i + 3:]
                    fixed += 1
                    did = True
                    i += len(added) - 1
                    break
            if not did:
                i += 1
    return fixed


def eliminate_redundant_vias(idx, net, net_pads):
    if net == "GND":
        return 0
    eliminated = 0

    for _ in range(12):
        adj = build_net_graph(idx, net)
        via_map = {pt_key(idx.vias[v][1], idx.vias[v][2]): v for v in idx.net_via_ids[net]}
        did_one = False

        for vp1, vid1 in list(via_map.items()):
            if vid1 not in idx.vias:
                continue
            for hop_lyr, main_lyr in ((L_IN1, L_BCU), (L_BCU, L_IN1)):
                if pt_hits_same_net_pad(vp1[0], vp1[1], hop_lyr, net_pads, tol=VIA_R + 0.02):
                    continue
                e_hop = adj.get((hop_lyr, vp1), [])
                e_main = adj.get((main_lyr, vp1), [])
                if len(e_hop) != 1 or len(e_main) == 0:
                    continue

                cur = vp1
                sid, nxt, w = e_hop[0]
                hop_sids = [sid]
                hop_len = math.hypot(nxt[0] - cur[0], nxt[1] - cur[1])
                hop_w = w
                ok_walk = True
                prev_sid = sid
                cur = nxt

                while cur not in via_map:
                    if pt_hits_same_net_pad(cur[0], cur[1], hop_lyr, net_pads, tol=w * 0.5 + 0.05):
                        ok_walk = False
                        break
                    ec = adj.get((hop_lyr, cur), [])
                    if len(ec) != 2 or len(hop_sids) > 18 or hop_len > 30.0:
                        ok_walk = False
                        break
                    nsid, np2, nw = ec[0] if ec[0][0] != prev_sid else ec[1]
                    hop_w = max(hop_w, nw)
                    hop_sids.append(nsid)
                    hop_len += math.hypot(np2[0] - cur[0], np2[1] - cur[1])
                    prev_sid = nsid
                    cur = np2

                if not ok_walk or cur == vp1:
                    continue
                vp2 = cur
                vid2 = via_map[vp2]
                if vid2 not in idx.vias:
                    continue
                if pt_hits_same_net_pad(vp2[0], vp2[1], hop_lyr, net_pads, tol=VIA_R + 0.02):
                    continue
                if len(adj.get((hop_lyr, vp2), [])) != 1 or len(adj.get((main_lyr, vp2), [])) == 0:
                    continue

                cands = octilinear_candidates(vp1, vp2)
                ignore_v = {vid1, vid2}
                m1_prev = adj[(main_lyr, vp1)][0][1] if len(adj[(main_lyr, vp1)]) == 1 else None
                m2_next = adj[(main_lyr, vp2)][0][1] if len(adj[(main_lyr, vp2)]) == 1 else None

                for cand in cands:
                    cn = len(cand) - 1
                    clen = sum(math.hypot(cand[k + 1][0] - cand[k][0], cand[k + 1][1] - cand[k][1]) for k in range(cn))
                    if clen > hop_len + 2.5:
                        continue
                    if not path_bends_ok(m1_prev, cand, m2_next):
                        continue
                    ok = True
                    for k in range(cn):
                        ax, ay = cand[k]
                        bx, by = cand[k + 1]
                        if math.hypot(bx - ax, by - ay) < 1e-4:
                            ok = False
                            break
                        if not idx.seg_is_clear(net, main_lyr, ax, ay, bx, by, hop_w, ignore_vids=ignore_v, check_self=True):
                            ok = False
                            break
                    if ok:
                        for hs in hop_sids:
                            idx.remove_seg(hs)
                        idx.remove_via(vid1)
                        idx.remove_via(vid2)
                        for k in range(cn):
                            idx.add_seg(net, main_lyr, cand[k][0], cand[k][1], cand[k + 1][0], cand[k + 1][1], hop_w)
                        eliminated += 2
                        did_one = True
                        break
                if did_one:
                    break
            if did_one:
                break
        if not did_one:
            break

    return eliminated


def chamfer_90_corners(idx, net, net_pads, expected_conn=None):
    adj = build_net_graph(idx, net)
    via_coords = [(idx.vias[v][1], idx.vias[v][2]) for v in idx.net_via_ids[net]]
    chamfered = 0

    for (lyr, b), edges in list(adj.items()):
        if len(edges) != 2:
            continue
        if pt_hits_same_net_via(b[0], b[1], via_coords, tol=0.05):
            continue
        if pt_hits_same_net_pad(b[0], b[1], lyr, net_pads, tol=0.02):
            continue
        (s1, a, w1), (s2, c, w2) = edges
        if s1 not in idx.segs or s2 not in idx.segs:
            continue
        ang = interior_angle(a[0], a[1], b[0], b[1], c[0], c[1])
        if not (87.0 <= ang <= 93.0):
            continue

        dx1, dy1 = a[0] - b[0], a[1] - b[1]
        dx2, dy2 = c[0] - b[0], c[1] - b[1]
        l1, l2 = math.hypot(dx1, dy1), math.hypot(dx2, dy2)
        if l1 < 0.04 or l2 < 0.04:
            continue
        ux1, uy1 = dx1 / l1, dy1 / l1
        ux2, uy2 = dx2 / l2, dy2 / l2
        w_diag = max(w1, w2)
        max_c = min(l1 * 0.495, l2 * 0.495, 1.50)
        near_vp = expected_conn is not None and (
            pt_hits_same_net_via(b[0], b[1], via_coords, tol=VIA_R + 0.05) or
            pt_hits_same_net_pad(b[0], b[1], lyr, net_pads, tol=0.10)
        )

        for target_c in (1.50, 1.00, 0.70, 0.50, 0.35, 0.25, 0.18, 0.12, 0.08, 0.05, 0.03):
            ch = min(target_c, max_c)
            if ch < 0.025:
                continue
            b1 = (round(b[0] + ux1 * ch, 4), round(b[1] + uy1 * ch, 4))
            b2 = (round(b[0] + ux2 * ch, 4), round(b[1] + uy2 * ch, 4))
            if idx.seg_is_clear(net, lyr, b1[0], b1[1], b2[0], b2[1], w_diag, ignore_sids=(s1, s2), check_self=True):
                saved = [idx.segs[s1], idx.segs[s2]]
                idx.remove_seg(s1)
                idx.remove_seg(s2)
                added = []
                if math.hypot(a[0] - b1[0], a[1] - b1[1]) > 1e-4:
                    added.append(idx.add_seg(net, lyr, a[0], a[1], b1[0], b1[1], w1))
                added.append(idx.add_seg(net, lyr, b1[0], b1[1], b2[0], b2[1], w_diag))
                if math.hypot(c[0] - b2[0], c[1] - b2[1]) > 1e-4:
                    added.append(idx.add_seg(net, lyr, b2[0], b2[1], c[0], c[1], w2))
                if near_vp and net_pad_connectivity(idx, net, net_pads) != expected_conn:
                    for sid in added:
                        idx.remove_seg(sid)
                    for seg_t in saved:
                        idx.add_seg(*seg_t)
                    continue
                chamfered += 1
                break

    return chamfered


def fix_acute_bends(idx, net, net_pads, expected_conn=None):
    adj = build_net_graph(idx, net)
    via_coords = [(idx.vias[v][1], idx.vias[v][2]) for v in idx.net_via_ids[net]]
    fixed = 0

    for (lyr, b), edges in list(adj.items()):
        if len(edges) != 2:
            continue
        if pt_hits_same_net_via(b[0], b[1], via_coords, tol=0.02):
            continue
        (s1, a, w1), (s2, c, w2) = edges
        if s1 not in idx.segs or s2 not in idx.segs:
            continue
        ang = interior_angle(a[0], a[1], b[0], b[1], c[0], c[1])
        if ang >= 88.0:
            continue
        if pt_hits_same_net_pad(b[0], b[1], lyr, net_pads, tol=0.02):
            a_on = pt_hits_same_net_pad(a[0], a[1], lyr, net_pads, tol=0.05)
            c_on = pt_hits_same_net_pad(c[0], c[1], lyr, net_pads, tol=0.05)
            if not (a_on or c_on):
                continue

        w = max(w1, w2)
        cands = octilinear_candidates(a, c)
        if min(math.hypot(a[0] - b[0], a[1] - b[1]), math.hypot(c[0] - b[0], c[1] - b[1])) < 0.25:
            cands = [[a, c]] + cands
        else:
            cands = cands + [[a, c]]
        for cand in cands:
            ok = True
            for k in range(len(cand) - 1):
                if math.hypot(cand[k + 1][0] - cand[k][0], cand[k + 1][1] - cand[k][1]) < 1e-4:
                    ok = False
                    break
                if not idx.seg_is_clear(net, lyr, cand[k][0], cand[k][1], cand[k + 1][0], cand[k + 1][1], w, ignore_sids=(s1, s2)):
                    ok = False
                    break
            if ok:
                saved = [idx.segs[s1], idx.segs[s2]]
                idx.remove_seg(s1)
                idx.remove_seg(s2)
                added = [idx.add_seg(net, lyr, cand[k][0], cand[k][1], cand[k + 1][0], cand[k + 1][1], w)
                         for k in range(len(cand) - 1)]
                if expected_conn is not None and net_pad_connectivity(idx, net, net_pads) != expected_conn:
                    for sid in added:
                        idx.remove_seg(sid)
                    for seg_t in saved:
                        idx.add_seg(*seg_t)
                    continue
                fixed += 1
                break

    return fixed


def fix_acute_t_junctions(idx, net, net_pads, expected_conn=None):
    adj = build_net_graph(idx, net)
    via_coords = [(idx.vias[v][1], idx.vias[v][2]) for v in idx.net_via_ids[net]]
    fixed = 0

    for (lyr, p), edges in list(adj.items()):
        if len(edges) < 3:
            continue
        if pt_hits_same_net_via(p[0], p[1], via_coords, tol=0.05):
            continue
        if pt_hits_same_net_pad(p[0], p[1], lyr, net_pads, tol=0.02):
            continue
        if any(e[0] not in idx.segs for e in edges):
            continue

        trunk_pair = None
        for i in range(len(edges)):
            for j in range(i + 1, len(edges)):
                if interior_angle(edges[i][1][0], edges[i][1][1], p[0], p[1], edges[j][1][0], edges[j][1][1]) > 175.0:
                    trunk_pair = (i, j)
                    break
            if trunk_pair is not None:
                break
        if trunk_pair is None:
            continue
        ti, tj = trunk_pair
        t_sid1, t_p1, t_w1 = edges[ti]
        t_sid2, t_p2, t_w2 = edges[tj]

        for k, (b_sid, b_pt, b_w) in enumerate(edges):
            if k in trunk_pair or b_sid not in idx.segs:
                continue
            a1 = interior_angle(t_p1[0], t_p1[1], p[0], p[1], b_pt[0], b_pt[1])
            a2 = interior_angle(t_p2[0], t_p2[1], p[0], p[1], b_pt[0], b_pt[1])
            if min(a1, a2) >= 88.0:
                continue

            if a1 < a2:
                acute_sid, acute_pt, acute_w = t_sid1, t_p1, t_w1
            else:
                acute_sid, acute_pt, acute_w = t_sid2, t_p2, t_w2

            tdx, tdy = acute_pt[0] - p[0], acute_pt[1] - p[1]
            tlen = math.hypot(tdx, tdy)
            bdx, bdy = b_pt[0] - p[0], b_pt[1] - p[1]
            blen = math.hypot(bdx, bdy)
            if tlen < 0.08 or blen < 0.08:
                continue
            tux, tuy = tdx / tlen, tdy / tlen
            bux, buy = bdx / blen, bdy / blen
            cos_a = bux * tux + buy * tuy
            if cos_a <= 0.1:
                continue

            did_branch = False
            for d_try in (0.50, 0.35, 0.25, 0.18, 0.12, 0.08, blen):
                d = min(d_try, blen)
                proj = d * cos_a
                if proj < 0.04 or proj > tlen - 0.03:
                    continue
                qx, qy = round(p[0] + bux * d, 4), round(p[1] + buy * d, 4)
                fx, fy = round(p[0] + tux * proj, 4), round(p[1] + tuy * proj, 4)
                if math.hypot(qx - fx, qy - fy) < 0.02:
                    continue
                if idx.seg_is_clear(net, lyr, fx, fy, qx, qy, b_w, ignore_sids=(b_sid, acute_sid), check_self=True):
                    saved = [idx.segs[b_sid], idx.segs[acute_sid]]
                    idx.remove_seg(b_sid)
                    idx.remove_seg(acute_sid)
                    added = [
                        idx.add_seg(net, lyr, p[0], p[1], fx, fy, acute_w),
                        idx.add_seg(net, lyr, fx, fy, acute_pt[0], acute_pt[1], acute_w),
                        idx.add_seg(net, lyr, fx, fy, qx, qy, b_w),
                    ]
                    if math.hypot(b_pt[0] - qx, b_pt[1] - qy) > 1e-3:
                        added.append(idx.add_seg(net, lyr, qx, qy, b_pt[0], b_pt[1], b_w))
                    if expected_conn is not None and net_pad_connectivity(idx, net, net_pads) != expected_conn:
                        for sid in added:
                            idx.remove_seg(sid)
                        for seg_t in saved:
                            idx.add_seg(*seg_t)
                        continue
                    fixed += 1
                    did_branch = True
                    break
            if did_branch:
                break

    return fixed


# =============================================================================
# Critical-Net Electrical Upgrades (USB Return Vias, 45-deg Bridge, In-Line Power Vias)
# =============================================================================

def upgrade_usb_and_power(idx):
    report = {}

    # 1. Replace arbitrary 32.5-deg USB_HS_D- In1.Cu bridge with clean 45-deg + H
    usb_bridge_fixed = 0
    for sid in list(idx.net_seg_ids.get("/USB_HS_D-", ())):
        _, lyr, x1, y1, x2, y2, w = idx.segs[sid]
        if lyr == L_IN1:
            for cand in octilinear_candidates((x1, y1), (x2, y2)):
                ok = all(idx.seg_is_clear("/USB_HS_D-", L_IN1, cand[k][0], cand[k][1], cand[k + 1][0], cand[k + 1][1],
                                          w, ignore_sids=(sid,))
                         for k in range(len(cand) - 1))
                if ok:
                    idx.remove_seg(sid)
                    for k in range(len(cand) - 1):
                        idx.add_seg("/USB_HS_D-", L_IN1, cand[k][0], cand[k][1], cand[k + 1][0], cand[k + 1][1], w)
                    usb_bridge_fixed += 1
                    break
    report["usb_bridge_45deg"] = usb_bridge_fixed

    # 2. Place tight GND return stitching vias next to all 4 USB transition vias
    usb_gnd_vias = 0
    for unet in ("/USB_D-", "/USB_HS_D-"):
        for vid in idx.net_via_ids.get(unet, ()):
            _, vx, vy = idx.vias[vid]
            gnd_near = min(
                (math.hypot(vx - idx.vias[gv][1], vy - idx.vias[gv][2]) for gv in idx.net_via_ids.get("GND", ())),
                default=999.0
            )
            if gnd_near <= 1.05:
                continue
            placed = False
            for r in (0.72, 0.80, 0.90, 1.00, 1.10, 1.20):
                for deg in range(0, 360, 15):
                    gx = round(vx + r * math.cos(math.radians(deg)), 3)
                    gy = round(vy + r * math.sin(math.radians(deg)), 3)
                    if idx.via_is_clear("GND", gx, gy):
                        idx.add_via("GND", gx, gy)
                        usb_gnd_vias += 1
                        placed = True
                        break
                if placed:
                    break
    report["usb_gnd_return_vias"] = usb_gnd_vias

    # 3. Add strictly IN-LINE (180-deg collinear, NEVER 90-deg stub!) companion vias on VBUS / 5V_SYS / 5V_LED
    #    Only places a companion via directly along an incoming straight trace segment (no extra bends or stubs!)
    pwr_twin_vias = 0
    for pnet, w_tie in (("VBUS", 0.50), ("5V_SYS", 0.50), ("/5V_LED", 0.50)):
        adj_p = build_net_graph(idx, pnet)
        existing = [(idx.vias[v][1], idx.vias[v][2]) for v in idx.net_via_ids.get(pnet, ())]
        for vx, vy in list(existing):
            if any(0.05 < math.hypot(vx - ox, vy - oy) <= 1.5 for ox, oy in existing):
                continue
            vp = pt_key(vx, vy)
            # Only consider directions strictly collinear (0 deg or 180 deg) with an existing straight leg at vp!
            cand_dirs = []
            for lyr in (L_BCU, L_IN1):
                for sid, ep, w in adj_p.get((lyr, vp), ()):
                    dx, dy = ep[0] - vx, ep[1] - vy
                    L = math.hypot(dx, dy)
                    if L >= 0.80:
                        ux, uy = dx / L, dy / L
                        # In-line ON the segment (0 deg) or straight extension opposite (180 deg)
                        cand_dirs.append((ux, uy, lyr, sid, True))   # inside existing seg on `lyr`!
                        cand_dirs.append((-ux, -uy, lyr, sid, False))
            placed = False
            for ux, uy, src_lyr, src_sid, on_seg in cand_dirs:
                # Ensure this direction is also collinear (>=130 deg or <=5 deg) with edges on the OTHER layer!
                other_lyr = L_IN1 if src_lyr == L_BCU else L_BCU
                other_edges = adj_p.get((other_lyr, vp), ())
                tx = round(vx + ux * 0.65, 3)
                ty = round(vy + uy * 0.65, 3)
                if any(5.0 < interior_angle(tx, ty, vx, vy, ep[0], ep[1]) < 130.0 for _, ep, _ in other_edges):
                    continue
                if any(5.0 < interior_angle(tx, ty, vx, vy, ep[0], ep[1]) < 130.0 for _, ep, _ in adj_p.get((src_lyr, vp), ())):
                    continue
                if not idx.via_is_clear(pnet, tx, ty):
                    continue
                # Check tie segment on other_lyr (and src_lyr if extending opposite)
                ok_other = idx.seg_is_clear(pnet, other_lyr, vx, vy, tx, ty, w_tie, check_self=True)
                ok_src = True if on_seg else idx.seg_is_clear(pnet, src_lyr, vx, vy, tx, ty, w_tie, check_self=True)
                if ok_other and ok_src:
                    idx.add_via(pnet, tx, ty)
                    if not on_seg:
                        idx.add_seg(pnet, src_lyr, vx, vy, tx, ty, w_tie)
                    idx.add_seg(pnet, other_lyr, vx, vy, tx, ty, w_tie)
                    existing.append((tx, ty))
                    pwr_twin_vias += 1
                    placed = True
                    break
    report["pwr_inline_twin_vias"] = pwr_twin_vias

    # 4. Safely widen narrow power/LED_SW segments where clearance allows
    widened = 0
    targets = {"VBUS": 0.50, "5V_SYS": 0.50, "/5V_LED": 0.50, "3V3": 0.35}
    for i in range(1, 12):
        targets[f"/LED_SW{i}"] = 0.40
    for pnet, w_tgt in targets.items():
        for sid in list(idx.net_seg_ids.get(pnet, ())):
            _, lyr, x1, y1, x2, y2, w = idx.segs[sid]
            if w >= w_tgt - 0.01:
                continue
            for w_try in (w_tgt, 0.35, 0.25):
                if w_try <= w + 0.01:
                    continue
                if idx.seg_is_clear(pnet, lyr, x1, y1, x2, y2, w_try, ignore_sids=(sid,)):
                    idx.remove_seg(sid)
                    idx.add_seg(pnet, lyr, x1, y1, x2, y2, w_try)
                    widened += 1
                    break
    report["power_segs_widened"] = widened

    return report


# =============================================================================
# Forensic Metrics Reporter
# =============================================================================

def compute_metrics(net_segs, net_vias, pad_lookup=None):
    total_segs = 0
    short_segs = 0
    bends = Counter()
    overlaps = 0

    for net, slist in net_segs.items():
        vlist = net_vias.get(net, ())
        plist = pad_lookup[net] if pad_lookup else ()
        adj = defaultdict(list)
        for lyr, x1, y1, x2, y2, w in slist:
            L = math.hypot(x2 - x1, y2 - y1)
            if L < 1e-6:
                continue
            total_segs += 1
            if L < 0.3:
                short_segs += 1
            p1, p2 = pt_key(x1, y1), pt_key(x2, y2)
            adj[(lyr, p1)].append((x2 - x1, y2 - y1, L))
            adj[(lyr, p2)].append((x1 - x2, y1 - y2, L))

        # Count parallel double-stacked same-net overlaps
        for lyr in (0, 1):
            ls = [(x1, y1, x2, y2, w) for ly, x1, y1, x2, y2, w in slist if ly == lyr and math.hypot(x2 - x1, y2 - y1) >= 0.08]
            for a in range(len(ls)):
                x1, y1, x2, y2, w1 = ls[a]
                la = math.hypot(x2 - x1, y2 - y1)
                for b in range(a + 1, len(ls)):
                    x3, y3, x4, y4, w2 = ls[b]
                    r = (w1 + w2) * 0.60
                    if max(x1, x2) + r < min(x3, x4) or min(x1, x2) - r > max(x3, x4) or max(y1, y2) + r < min(y3, y4) or min(y1, y2) - r > max(y3, y4):
                        continue
                    if ((abs(x1 - x3) < 1e-3 and abs(y1 - y3) < 1e-3) or (abs(x1 - x4) < 1e-3 and abs(y1 - y4) < 1e-3) or
                            (abs(x2 - x3) < 1e-3 and abs(y2 - y3) < 1e-3) or (abs(x2 - x4) < 1e-3 and abs(y2 - y4) < 1e-3)):
                        continue
                    lb = math.hypot(x4 - x3, y4 - y3)
                    if abs(((x2 - x1) * (x4 - x3) + (y2 - y1) * (y4 - y3)) / (la * lb)) > 0.96:
                        if seg_seg_dist(x1, y1, x2, y2, x3, y3, x4, y4) < r:
                            overlaps += 1

        for (lyr, p), edges in adj.items():
            in_via = any((p[0] - vx) ** 2 + (p[1] - vy) ** 2 <= (VIA_R + 0.01) ** 2 for vx, vy in vlist)
            in_pad = pt_hits_same_net_pad(p[0], p[1], lyr, plist, tol=0.02) if plist else False
            if len(edges) == 2:
                (dx1, dy1, l1), (dx2, dy2, l2) = edges
                dot = max(-1.0, min(1.0, (dx1 * dx2 + dy1 * dy2) / (l1 * l2)))
                ang = math.degrees(math.acos(dot))
                if ang > 178.0:
                    bends["180"] += 1
                elif 133.0 <= ang <= 137.0:
                    bends["135"] += 1
                elif 88.0 <= ang <= 92.0:
                    bends["90"] += 1
                    if not in_via and not in_pad:
                        bends["90_vis"] += 1
                elif ang < 88.0:
                    bends["acute"] += 1
                    if not in_via and not in_pad:
                        bends["acute_vis"] += 1
                    if ang < 5.0:
                        bends["hairpin"] += 1
            elif len(edges) >= 3:
                min_a = 180.0
                for a in range(len(edges)):
                    for b in range(a + 1, len(edges)):
                        _, _, l1 = edges[a]
                        _, _, l2 = edges[b]
                        dot = max(-1.0, min(1.0, (edges[a][0] * edges[b][0] + edges[a][1] * edges[b][1]) / (l1 * l2)))
                        min_a = min(min_a, math.degrees(math.acos(dot)))
                if min_a < 88.0:
                    bends["j_acute"] += 1
                    if not in_via and not in_pad:
                        bends["j_acute_vis"] += 1

    total_vias = sum(len(v) for v in net_vias.values())
    sig_vias = sum(len(v) for k, v in net_vias.items() if k != "GND")
    return {
        "segs": total_segs, "short_<0.3mm": short_segs,
        "vias_total": total_vias, "vias_sig": sig_vias,
        "90deg": bends["90"], "90_vis": bends["90_vis"],
        "135deg": bends["135"], "acute": bends["acute"], "acute_vis": bends["acute_vis"],
        "hairpin": bends["hairpin"], "j_acute_vis": bends["j_acute_vis"],
        "same_net_overlaps": overlaps,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--input", type=Path, default=PCB_PATH)
    ap.add_argument("--output", type=Path, default=PCB_PATH)
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--no-critical", action="store_true")
    args = ap.parse_args()

    t0 = time.time()
    print(f"[Beautify v5] Loading {args.input.name}...", flush=True)
    get_clr = load_netclass_clearances(PRO_PATH)
    base_text, pads, edge_segs, keepouts, net_segs, net_vias = parse_pcb(args.input)
    pad_lookup = build_pad_lookup(pads)

    m0 = compute_metrics(net_segs, net_vias, pad_lookup)
    print(f"[Before]      {m0}", flush=True)

    idx = CollisionIndex(pads, edge_segs, keepouts, net_segs, net_vias, get_clr)
    nets = sorted(idx.net_seg_ids.keys(), key=lambda n: len(idx.net_seg_ids[n]), reverse=True)
    base_conn = {net: net_pad_connectivity(idx, net, pad_lookup[net]) for net in nets if net != "GND"}

    # Stage 0: T-junction split + hygiene
    sp_tot = st = hp = mc = dv = 0
    for net in nets:
        if net in PROTECTED_NETS:
            continue
        sp_tot += split_t_junctions(idx, net)
        a, b, c, d = clean_hygiene(idx, net, pad_lookup[net], base_conn.get(net))
        st += a; hp += b; mc += c; dv += d
    print(f"[Stage 0]     T-splits={sp_tot}, stubs=-{st}, hairpins=-{hp}, collinear=-{mc}, dangling_vias=-{dv} ({time.time()-t0:.1f}s)", flush=True)

    # Stage 1: Alternating Octilinear Shortcutting, Z-Jog Diagonalization & Redundant Via Elimination
    for rnd in range(1, 5):
        sc_tot = 0
        for net in nets:
            if net in PROTECTED_NETS:
                continue
            chains, adj = extract_polylines(idx, net, pad_lookup[net])
            for lyr, w, pts, sids in chains:
                sc_tot += shortcut_polyline(idx, net, lyr, w, pts, sids, adj, pad_lookup[net], base_conn.get(net))
            clean_hygiene(idx, net, pad_lookup[net], base_conn.get(net))

        zj_tot = 0
        for net in nets:
            if net in PROTECTED_NETS:
                continue
            zj_tot += diagonalize_z_jogs(idx, net, pad_lookup[net])
            clean_hygiene(idx, net, pad_lookup[net], base_conn.get(net))

        via_elim = 0
        for net in nets:
            if net in PROTECTED_NETS:
                continue
            ve = eliminate_redundant_vias(idx, net, pad_lookup[net])
            via_elim += ve
            if ve:
                clean_hygiene(idx, net, pad_lookup[net], base_conn.get(net))

        ns, nv = idx.export_routing()
        mr = compute_metrics(ns, nv, pad_lookup)
        print(f"[Round {rnd}]     shortcut=-{sc_tot}, zjogs={zj_tot}, via_elim=-{via_elim} | segs={mr['segs']}, vias={mr['vias_sig']}, 90={mr['90deg']} ({time.time()-t0:.1f}s)", flush=True)
        if sc_tot == 0 and zj_tot == 0 and via_elim == 0:
            break

    # Stage 2: Redundant Loop & Double-Stacked Track Elimination (converts messy loops to clean trees!)
    lp_ch = lp_sg = 0
    for net in nets:
        if net in PROTECTED_NETS or net == "GND":
            continue
        c, s = prune_redundant_loops(idx, net, pad_lookup[net], base_conn.get(net))
        lp_ch += c; lp_sg += s
    print(f"[LoopPrune]   removed {lp_ch} redundant loop chains (-{lp_sg} segs) ({time.time()-t0:.1f}s)", flush=True)

    # Re-run shortcut + via elimination on the newly loop-free clean trees!
    for rnd in range(1, 4):
        sc_tot = via_elim = 0
        for net in nets:
            if net in PROTECTED_NETS:
                continue
            chains, adj = extract_polylines(idx, net, pad_lookup[net])
            for lyr, w, pts, sids in chains:
                sc_tot += shortcut_polyline(idx, net, lyr, w, pts, sids, adj, pad_lookup[net], base_conn.get(net))
            ve = eliminate_redundant_vias(idx, net, pad_lookup[net])
            via_elim += ve
            clean_hygiene(idx, net, pad_lookup[net], base_conn.get(net))
        print(f"[PostLoop {rnd}]  shortcut=-{sc_tot}, via_elim=-{via_elim} ({time.time()-t0:.1f}s)", flush=True)
        if sc_tot == 0 and via_elim == 0:
            break

    # Stage 3: Cascading 90-deg -> 45-deg Chamfering + Z-jog + Acute + T-Junction Polish
    for cpass in range(1, 7):
        ch_tot = 0
        for net in nets:
            if net in PROTECTED_NETS:
                continue
            ch_tot += chamfer_90_corners(idx, net, pad_lookup[net], base_conn.get(net))
            ch_tot += diagonalize_z_jogs(idx, net, pad_lookup[net])
            ch_tot += fix_acute_bends(idx, net, pad_lookup[net], base_conn.get(net))
            ch_tot += fix_acute_t_junctions(idx, net, pad_lookup[net], base_conn.get(net))
            clean_hygiene(idx, net, pad_lookup[net], base_conn.get(net))
        print(f"[Chamfer {cpass}]   fixed={ch_tot} ({time.time()-t0:.1f}s)", flush=True)
        if ch_tot == 0:
            break

    # Stage 4: Critical-net electrical upgrades (USB return vias + 45-deg bridge + strictly IN-LINE twin vias)
    if not args.no_critical:
        crit_rep = upgrade_usb_and_power(idx)
        print(f"[Critical]    {crit_rep} ({time.time()-t0:.1f}s)", flush=True)
        for pnet in ("VBUS", "5V_SYS", "/5V_LED", "3V3"):
            if pnet in idx.net_seg_ids:
                split_t_junctions(idx, pnet)
                clean_hygiene(idx, pnet, pad_lookup[pnet], base_conn.get(pnet))

    # Stage 5: Final polish pass
    for fpass in range(1, 4):
        f_tot = 0
        for net in nets:
            if net in PROTECTED_NETS:
                continue
            f_tot += chamfer_90_corners(idx, net, pad_lookup[net], base_conn.get(net))
            f_tot += fix_acute_bends(idx, net, pad_lookup[net], base_conn.get(net))
            f_tot += fix_acute_t_junctions(idx, net, pad_lookup[net], base_conn.get(net))
            clean_hygiene(idx, net, pad_lookup[net], base_conn.get(net))
        if f_tot == 0:
            break

    # Verify 100% pad connectivity preserved on every net
    broken = []
    for net in nets:
        if net != "GND":
            c_now = net_pad_connectivity(idx, net, pad_lookup[net])
            if c_now != base_conn[net]:
                broken.append((net, len(base_conn[net]), len(c_now)))
    print(f"[Verify]      Connectivity check: {len(broken)} broken nets {broken[:5]}", flush=True)

    net_segs_out, net_vias_out = idx.export_routing()
    m1 = compute_metrics(net_segs_out, net_vias_out, pad_lookup)
    print(f"[After]       {m1} (elapsed {time.time()-t0:.1f}s)", flush=True)

    if not args.dry_run:
        out_text = emit_pcb(base_text, net_segs_out, net_vias_out)
        args.output.write_text(out_text, encoding="utf-8")
        print(f"[Beautify v5] Wrote optimized PCB to {args.output}", flush=True)


if __name__ == "__main__":
    main()
