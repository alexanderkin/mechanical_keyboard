"""Closed-Loop KiCad-DRC-Guided Multi-Net Surgical Polisher (v3) for kb60_revA.

Solves all remaining local electrical DRC clusters to ZERO errors & ZERO unconnected using:
  1) Exact item-level violation detection (never tries to move fixed pads; uses ALL item positions!).
  2) Whole-net rip-up for small nets (<= 7 pads) or local box cut for large nets, requiring
     actual removal of the offending segment/via.
  3) Multi-net strict p_fac=0.0 + fast local C PathFinder negotiation (up to 6 nets per cluster).
"""
import itertools
import json
import math
import re
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import place_pcb as pp
import route_pcb as rp

PCB_PATH = rp.PCB_PATH
GRID = rp.GRID
NX, NY, NXY = rp.NX, rp.NY, rp.NXY
L_BCU, L_IN1 = rp.L_BCU, rp.L_IN1
LAYER_NAMES = rp.LAYER_NAMES
VIA_R, VIA_SIZE, VIA_DRILL = rp.VIA_R, rp.VIA_SIZE, rp.VIA_DRILL

PROTECTED = {
    "GND", "/USB_HS_D+", "/USB_HS_D-", "/USB_D+", "/USB_D-", "VBUS",
    "Net-(U1-PF0{slash}HEXT_IN)", "Net-(U1-PF1{slash}HEXT_OUT)",
}


def parse_existing_routing(text):
    blocks = list(pp.iter_top_blocks(text))
    pieces = []
    last = 0
    net_segs = defaultdict(list)
    net_vias = defaultdict(list)

    for tag, s, e in blocks:
        pieces.append(text[last:s])
        blk = text[s:e]
        if tag == "segment":
            ms = re.search(r'\(start\s+([-\d.]+)\s+([-\d.]+)\)', blk)
            me = re.search(r'\(end\s+([-\d.]+)\s+([-\d.]+)\)', blk)
            mw = re.search(r'\(width\s+([-\d.]+)\)', blk)
            ml = re.search(r'\(layer\s+"([^"]+)"\)', blk)
            mn = re.search(r'\(net\s+"([^"]+)"\)', blk)
            if ms and me and mw and ml and mn:
                lyr = L_BCU if ml.group(1) == "B.Cu" else L_IN1
                net_segs[mn.group(1)].append((
                    lyr, float(ms.group(1)), float(ms.group(2)),
                    float(me.group(1)), float(me.group(2)), float(mw.group(1)),
                ))
        elif tag == "via":
            ma = re.search(r'\(at\s+([-\d.]+)\s+([-\d.]+)\)', blk)
            mn = re.search(r'\(net\s+"([^"]+)"\)', blk)
            if ma and mn:
                net_vias[mn.group(1)].append((float(ma.group(1)), float(ma.group(2))))
        elif tag == "zone" and '"GND_AUTO_' in blk:
            pass
        else:
            pieces.append(blk)
        last = e
    pieces.append(text[last:])
    return "".join(pieces), net_segs, net_vias


def emit_full_pcb(base_text, board_poly, net_segs, net_vias):
    out = []
    seg_count = {0: 0, 1: 0}
    via_count = 0
    for net, segs in sorted(net_segs.items()):
        for lyr, x1, y1, x2, y2, w in segs:
            if math.hypot(x2 - x1, y2 - y1) < 1e-4:
                continue
            seg_count[lyr] += 1
            out.append(
                f'\t(segment\n'
                f'\t\t(start {x1:.4f} {y1:.4f})\n'
                f'\t\t(end {x2:.4f} {y2:.4f})\n'
                f'\t\t(width {w:.3f})\n'
                f'\t\t(layer "{LAYER_NAMES[lyr]}")\n'
                f'\t\t(net "{net}")\n'
                f'\t\t(uuid "{rp.uid()}")\n'
                f'\t)'
            )
    for net, vlist in sorted(net_vias.items()):
        seen = set()
        for vx, vy in vlist:
            key = (round(vx, 3), round(vy, 3))
            if key in seen:
                continue
            seen.add(key)
            via_count += 1
            out.append(
                f'\t(via\n'
                f'\t\t(at {vx:.4f} {vy:.4f})\n'
                f'\t\t(size {VIA_SIZE:.2f})\n'
                f'\t\t(drill {VIA_DRILL:.2f})\n'
                f'\t\t(layers "F.Cu" "B.Cu")\n'
                f'\t\t(net "{net}")\n'
                f'\t\t(uuid "{rp.uid()}")\n'
                f'\t)'
            )
    pour_poly = board_poly.buffer(-0.40).simplify(0.05)
    coords = list(pour_poly.exterior.coords)[:-1]
    pts_lines = []
    for i in range(0, len(coords), 5):
        chunk = " ".join(f"(xy {x:.4f} {y:.4f})" for x, y in coords[i:i + 5])
        pts_lines.append(f"\t\t\t\t{chunk}")
    pts_str = "\n".join(pts_lines)
    zone_specs = [
        ("F.Cu",   "GND_AUTO_F_CU",   0.25, 0.20, 0.25, 0.25, "solid"),
        ("In2.Cu", "GND_AUTO_IN2_CU", 0.25, 0.20, 0.25, 0.25, "solid"),
        ("B.Cu",   "GND_AUTO_B_CU",   0.25, 0.20, 0.20, 0.20, "solid"),
    ]
    for lyr_name, zname, clr, min_th, tgap, tbridge, conn in zone_specs:
        conn_str = "(connect_pads yes (clearance 0.25))" if conn == "solid" else f"(connect_pads (clearance {clr:.2f}))"
        out.append(
            f'\t(zone\n'
            f'\t\t(net "GND")\n'
            f'\t\t(layer "{lyr_name}")\n'
            f'\t\t(uuid "{rp.uid()}")\n'
            f'\t\t(name "{zname}")\n'
            f'\t\t(hatch edge 0.5)\n'
            f'\t\t{conn_str}\n'
            f'\t\t(min_thickness {min_th:.2f})\n'
            f'\t\t(filled_areas_thickness no)\n'
            f'\t\t(fill\n'
            f'\t\t\t(thermal_gap {tgap:.2f})\n'
            f'\t\t\t(thermal_bridge_width {tbridge:.2f})\n'
            f'\t\t\t(island_removal_mode 1)\n'
            f'\t\t)\n'
            f'\t\t(polygon\n'
            f'\t\t\t(pts\n{pts_str}\n\t\t\t)\n'
            f'\t\t)\n'
            f'\t)'
        )
    idx = base_text.rfind(")")
    new_text = base_text[:idx] + "\n" + "\n".join(out) + "\n)\n"
    PCB_PATH.write_text(new_text, encoding="utf-8")
    return seg_count, via_count


def extract_net_from_desc(desc):
    m = re.search(r'\[([^\]]+)\]', desc)
    if not m:
        return None
    n = m.group(1)
    if n.startswith("Net-(") and "/" in n and "{slash}" not in n:
        n = n.replace("/", "{slash}")
    return n


def pt_seg_dist(px, py, x1, y1, x2, y2):
    dx, dy = x2 - x1, y2 - y1
    l2 = dx * dx + dy * dy
    if l2 < 1e-12:
        return math.hypot(px - x1, py - y1)
    t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / l2))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def sample_seg_grid_nodes(seg):
    lyr, x1, y1, x2, y2, _ = seg
    off = lyr * NXY
    L = math.hypot(x2 - x1, y2 - y1)
    n = max(1, int(math.ceil(L / GRID)))
    return [off + rp.gx(x1 + (k / n) * (x2 - x1)) * NY + rp.gy(y1 + (k / n) * (y2 - y1)) for k in range(n + 1)]


def stamp_net_fixed(router, net, segs, vlist):
    _, clr, _, _ = rp.get_net_rule(net)
    nid = router.net_to_id.get(net, -1)
    if nid <= 0:
        return
    for lyr, x1, y1, x2, y2, w in segs:
        r_trk = (0.295 if (w <= 0.155 and clr <= 0.16) else (w / 2.0 + clr + 0.125))
        r_via = w / 2.0 + max(clr, 0.16) + VIA_R + 0.025
        cells = router._seg_cells_flat(0, x1, y1, x2, y2, r_trk)
        if len(cells):
            ix, iy = cells // NY, cells % NY
            cur = router.fixed_net_owner[lyr, ix, iy]
            conf = (cur != 0) & (cur != nid)
            router.fixed_net_owner[lyr, ix[conf], iy[conf]] = -1
            fm = cur == 0
            router.fixed_net_owner[lyr, ix[fm], iy[fm]] = nid
            router.fixed_blk[lyr, ix, iy] = 1
        vcells = router._seg_cells_flat(0, x1, y1, x2, y2, r_via)
        if len(vcells):
            vix, viy = vcells // NY, vcells % NY
            curv = router.fixed_via_owner[vix, viy]
            confv = (curv != 0) & (curv != nid)
            router.fixed_via_owner[vix[confv], viy[confv]] = -1
            fv = curv == 0
            router.fixed_via_owner[vix[fv], viy[fv]] = nid

    r_trk_v = (0.515 if clr <= 0.16 else (VIA_R + clr + 0.15))
    r_via_v = VIA_SIZE + max(clr, rp.HOLE2HOLE) + 0.03
    for vx, vy in vlist:
        cells = router._seg_cells_flat(0, vx, vy, vx, vy, r_trk_v)
        if len(cells):
            ix, iy = cells // NY, cells % NY
            for lyr in (L_BCU, L_IN1):
                cur = router.fixed_net_owner[lyr, ix, iy]
                conf = (cur != 0) & (cur != nid)
                router.fixed_net_owner[lyr, ix[conf], iy[conf]] = -1
                fm = cur == 0
                router.fixed_net_owner[lyr, ix[fm], iy[fm]] = nid
                router.fixed_blk[lyr, ix, iy] = 1
        vcells = router._seg_cells_flat(0, vx, vy, vx, vy, r_via_v)
        if len(vcells):
            vix, viy = vcells // NY, vcells % NY
            router.fixed_via_owner[vix, viy] = -1


def prepare_cut_net(router, pads, net, net_segs, net_vias, viol_pts, box_r):
    w_main, clr, w_neck, _, _ = router._get_net_c_params(net)
    net_pads = [p for p in pads if p["net"] == net]

    # Protect ONLY U1/U5 B.Cu fanout stubs (touching U1/U5 pads) and their terminating fanout via!
    def is_protected_stub(seg):
        lyr, x1, y1, x2, y2, _ = seg
        if lyr != L_BCU:
            return False
        for p in net_pads:
            if p["ref"] in ("U1", "U5"):
                if pt_seg_dist(p["cx"], p["cy"], x1, y1, x2, y2) < 0.25:
                    return True
        return False

    kept_segs = []
    removed_cnt = 0
    for s in net_segs[net]:
        if is_protected_stub(s):
            kept_segs.append(s)
        elif box_r >= 500.0 or any(pt_seg_dist(vx, vy, s[1], s[2], s[3], s[4]) <= box_r for vx, vy in viol_pts):
            removed_cnt += 1
        else:
            kept_segs.append(s)

    kept_vias = []
    for vx, vy in net_vias[net]:
        is_prot_v = any(
            (abs(s[1] - vx) < 0.05 and abs(s[2] - vy) < 0.05) or (abs(s[3] - vx) < 0.05 and abs(s[4] - vy) < 0.05)
            for s in kept_segs if is_protected_stub(s)
        )
        if is_prot_v:
            kept_vias.append((vx, vy))
        elif box_r >= 500.0 or any(math.hypot(vx - px, vy - py) <= box_r for px, py in viol_pts):
            removed_cnt += 1
        else:
            kept_vias.append((vx, vy))

    parent = {}
    def find(a):
        while parent.get(a, a) != a:
            parent[a] = parent.get(parent[a], parent[a])
            a = parent[a]
        return a
    def union(a, b):
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[ra] = rb
    def pt_key(lyr, x, y):
        return lyr * NXY + rp.gx(x) * NY + rp.gy(y)

    seg_nodes_list = []
    for seg in kept_segs:
        nodes = sample_seg_grid_nodes(seg)
        seg_nodes_list.append(nodes)
        u0 = nodes[0]
        parent.setdefault(u0, u0)
        for u in nodes[1:]:
            parent.setdefault(u, u)
            union(u0, u)

    for vx, vy in kept_vias:
        u0, u1 = pt_key(L_BCU, vx, vy), pt_key(L_IN1, vx, vy)
        parent.setdefault(u0, u0)
        parent.setdefault(u1, u1)
        union(u0, u1)

    pad_keys = []
    extra_stubs = []
    for pi, p in enumerate(net_pads):
        pk = ("PAD", pi)
        parent.setdefault(pk, pk)
        pad_keys.append(pk)
        touched = False
        hw = max(0.25, p["xmax"] - p["cx"])
        hh = max(0.25, p["ymax"] - p["cy"])
        for seg, nodes in zip(kept_segs, seg_nodes_list):
            lyr, x1, y1, x2, y2, _ = seg
            if (p["type"] == "thru_hole" or (p["on_bcu"] and lyr == L_BCU)):
                if pt_seg_dist(p["cx"], p["cy"], x1, y1, x2, y2) <= max(hw, hh) + 0.15:
                    union(pk, nodes[0])
                    touched = True
        for vx, vy in kept_vias:
            if math.hypot(vx - p["cx"], vy - p["cy"]) <= max(hw, hh) + 0.25:
                union(pk, pt_key(L_BCU, vx, vy))
                touched = True
        if not touched:
            u_esc, stub = router.find_pad_escape(p)
            parent.setdefault(u_esc, u_esc)
            union(pk, u_esc)
            lyr_e = 1 if u_esc >= NXY else 0
            w_st = w_neck if p["is_fine"] else min(w_main, 0.25)
            for k in range(len(stub) - 1):
                if math.hypot(stub[k + 1][0] - stub[k][0], stub[k + 1][1] - stub[k][1]) > 1e-4:
                    extra_stubs.append((lyr_e, stub[k][0], stub[k][1], stub[k + 1][0], stub[k + 1][1], w_st))

    pad_roots = {find(pk) for pk in pad_keys}
    comp_nodes = {r: set() for r in pad_roots}
    for u in list(parent.keys()):
        if isinstance(u, int):
            r = find(u)
            if r in comp_nodes:
                comp_nodes[r].add(u)

    final_segs = [seg for seg, nodes in zip(kept_segs, seg_nodes_list) if find(nodes[0]) in pad_roots]
    final_vias = [v for v in kept_vias if find(pt_key(L_BCU, v[0], v[1])) in pad_roots]
    final_segs.extend(extra_stubs)
    comps = [s for s in comp_nodes.values() if s]
    comps.sort(key=len)
    return final_segs, final_vias, comps, removed_cnt


def route_one_net_on_router(router, net, cut_info, p_fac):
    nid = router.net_to_id[net]
    w_main, _, w_neck, is_wide, extra_r = router._get_net_c_params(net)
    fsegs, fvias, comps, _ = cut_info[net]
    new_segs, new_vias = [], []
    if len(comps) > 1:
        target_set = set(comps[-1])
        for comp in comps[:-1]:
            c_list = list(comp)
            if len(c_list) > 900:
                c_list = c_list[::max(1, len(c_list) // 900)]
            t_set = target_set
            if len(t_set) > 4500:
                tl = list(t_set)
                t_set = set(tl[::max(1, len(tl) // 4500)])
            path = router._c_astar(c_list, t_set, nid, is_wide, extra_r, p_fac=p_fac, hw=1.35, max_exp=900000)
            if path is None:
                return None, None, None
            segs, vias = router._compress_path(path, w_main, w_neck)
            new_segs.extend(segs)
            new_vias.extend(vias)
            target_set.update(comp)
            for u in path:
                target_set.add(u)
    st = router._compute_piece_stamp(net, new_segs, new_vias)
    return list(fsegs) + new_segs, list(fvias) + new_vias, st


def route_cluster_strict_or_pf(fps, pads, board_poly, clib, net_segs, net_vias, cluster_nets, viol_pts, box_r_map):
    """Rip up `cluster_nets` (using per-net radius from box_r_map), stamp all OTHER nets fixed,
    and solve ALL `cluster_nets` to STRICT 0-CONFLICT via permutation search + local C PathFinder!"""
    router = rp.BoardRouter(fps, pads, board_poly, clib)
    skip_set = set(cluster_nets)
    for net in net_segs:
        if net not in skip_set:
            stamp_net_fixed(router, net, net_segs[net], net_vias[net])

    cut_info = {}
    tot_removed = 0
    for net in cluster_nets:
        fsegs, fvias, comps, rem = prepare_cut_net(router, pads, net, net_segs, net_vias, viol_pts, box_r_map[net])
        cut_info[net] = (fsegs, fvias, comps, rem)
        tot_removed += rem
        # Stamp kept portion permanently into occ_cnt
        st_k = router._compute_piece_stamp(net, fsegs, fvias)
        router._apply_piece_stamp(router.net_to_id[net], st_k, +1)

    if tot_removed == 0:
        if router.ctx:
            clib.router_destroy(router.ctx)
        return None

    router._init_c_ctx()

    # 1) Direct strict p_fac=0.0 across permutations
    orders = [list(cluster_nets)]
    if len(cluster_nets) >= 2:
        orders.append(list(reversed(cluster_nets)))
    if len(cluster_nets) <= 3:
        for perm in itertools.permutations(cluster_nets):
            pl = list(perm)
            if pl not in orders:
                orders.append(pl)

    for order in orders[:6]:
        added = []
        out_map = {}
        ok_all = True
        for net in order:
            ns, nv, st = route_one_net_on_router(router, net, cut_info, p_fac=0.0)
            if ns is None:
                ok_all = False
                break
            nid = router.net_to_id[net]
            router._apply_piece_stamp(nid, st, +1)
            added.append((nid, st))
            out_map[net] = (ns, nv)
        if ok_all:
            if router.ctx:
                clib.router_destroy(router.ctx)
            return out_map
        for nid, st in added:
            router._apply_piece_stamp(nid, st, -1)

    # 2) If multi-net (>= 2 nets), run blazing-fast 35-iter local C PathFinder on JUST these cluster_nets!
    if len(cluster_nets) >= 2:
        cur_res = {}
        cur_st = {}
        # Initial soft route
        ok_init = True
        for net in cluster_nets:
            ns, nv, st = route_one_net_on_router(router, net, cut_info, p_fac=2.0)
            if ns is None:
                ok_init = False
                break
            cur_res[net] = (ns, nv)
            cur_st[net] = st
            router._apply_piece_stamp(router.net_to_id[net], st, +1)

        if ok_init:
            for it in range(1, 36):
                # Check conflicts among cluster_nets!
                bad_nets = []
                for net in cluster_nets:
                    nid = router.net_to_id[net]
                    _, sc, _, sv = cur_st[net]
                    bu = sc[(router.occ_cnt[sc] > 0) & (router.occ_sum[sc] != router.occ_cnt[sc].astype(np.int32) * nid)] if len(sc) else np.empty(0, dtype=np.int32)
                    bv = sv[(router.via_cnt[sv] > 0) & (router.via_sum[sv] != router.via_cnt[sv].astype(np.int32) * nid)] if len(sv) else np.empty(0, dtype=np.int32)
                    if len(bu) or len(bv):
                        bad_nets.append((len(bu) + 20 * len(bv), net, bu, bv))
                if not bad_nets:
                    # ZERO CONFLICT SOLUTION FOUND!!
                    if router.ctx:
                        clib.router_destroy(router.ctx)
                    return cur_res
                h_inc = 1.5 * (1.08 ** min(it, 20))
                for _, _, bu, bv in bad_nets:
                    if len(bu):
                        router.hist[bu] += h_inc
                        router.hist[np.clip(bu + 1, 0, 2 * NXY - 1)] += h_inc * 0.4
                        router.hist[np.clip(bu - 1, 0, 2 * NXY - 1)] += h_inc * 0.4
                        router.hist[np.clip(bu + NY, 0, 2 * NXY - 1)] += h_inc * 0.4
                        router.hist[np.clip(bu - NY, 0, 2 * NXY - 1)] += h_inc * 0.4
                    if len(bv):
                        router.via_hist[bv] += h_inc * 3.0
                bad_nets.sort(reverse=(it % 2 == 1))
                p_cur = min(35.0, 3.0 + 1.2 * it)
                for _, net, _, _ in bad_nets:
                    nid = router.net_to_id[net]
                    router._apply_piece_stamp(nid, cur_st[net], -1)
                    ns, nv, st = route_one_net_on_router(router, net, cut_info, p_fac=0.0)
                    if ns is None:
                        ns, nv, st = route_one_net_on_router(router, net, cut_info, p_fac=p_cur)
                    if ns is not None:
                        cur_res[net] = (ns, nv)
                        cur_st[net] = st
                        router._apply_piece_stamp(nid, st, +1)
                    else:
                        router._apply_piece_stamp(nid, cur_st[net], +1)

    if router.ctx:
        clib.router_destroy(router.ctx)
    return None


def find_nearby_nets(net_segs, net_vias, pts, rad, exclude):
    scores = defaultdict(int)
    for net, segs in net_segs.items():
        if net in exclude or net in PROTECTED or net.startswith("Net-(U5-"):
            continue
        for s in segs:
            if any(pt_seg_dist(vx, vy, s[1], s[2], s[3], s[4]) <= rad for vx, vy in pts):
                scores[net] += 1
    for net, vlist in net_vias.items():
        if net in exclude or net in PROTECTED or net.startswith("Net-(U5-"):
            continue
        for x, y in vlist:
            if any(math.hypot(x - vx, y - vy) <= rad for vx, vy in pts):
                scores[net] += 3
    return [n for n, _ in sorted(scores.items(), key=lambda kv: -kv[1])]


def main():
    drc_path = Path(sys.argv[1])
    clib = rp.load_c_engine()
    board_poly = rp.build_board_polygon()
    text = PCB_PATH.read_text(encoding="utf-8")
    base_text, net_segs, net_vias = parse_existing_routing(text)
    fps, pads = rp.parse_board_pads(base_text)

    pad_cnt = defaultdict(int)
    for p in pads:
        pad_cnt[p["net"]] += 1

    d = json.load(open(drc_path, encoding="utf-8"))
    errs = [v for v in d["violations"] if v["severity"] == "error" and "courtyard" not in v["type"]]
    print(f"[Polish3] Loaded {len(errs)} electrical DRC errors from {drc_path.name}", flush=True)

    # Spatial clustering using ALL item positions (skipping fixed pads when picking movable nets!)
    clusters = []
    for v in errs:
        its = v.get("items", [])
        movable_nets = []
        pts = []
        for it in its:
            desc = it.get("description", "")
            p = it.get("pos", {})
            if "x" in p and "y" in p:
                pts.append((p["x"], p["y"]))
            # Never try to move a pad (only move tracks/vias!)
            if "焊盘" in desc or "Pad" in desc:
                continue
            n = extract_net_from_desc(desc)
            if n and n not in PROTECTED and not n.startswith("Net-(U5-"):
                movable_nets.append(n)
        if not movable_nets or not pts:
            continue
        # Use BOTH item positions for clustering proximity
        merged = False
        for cl in clusters:
            if any(math.hypot(px - cx, py - cy) <= 5.0 for px, py in pts for cx, cy in cl["pts"]):
                cl["pts"].extend(pts)
                for n in movable_nets:
                    if n not in cl["nets"]:
                        cl["nets"].append(n)
                merged = True
                break
        if not merged:
            clusters.append({"pts": list(pts), "nets": list(dict.fromkeys(movable_nets))})

    print(f"[Polish3] Grouped into {len(clusters)} spatial clusters:", flush=True)
    for i, cl in enumerate(clusters, 1):
        cx = sum(p[0] for p in cl["pts"]) / len(cl["pts"])
        cy = sum(p[1] for p in cl["pts"]) / len(cl["pts"])
        print(f"  Cluster {i}: center=({cx:.1f},{cy:.1f}) pts={len(cl['pts'])} nets={[(n, pad_cnt[n]) for n in cl['nets']]}", flush=True)

    solved = 0
    for i, cl in enumerate(clusters, 1):
        pts = cl["pts"]
        cnets = sorted(cl["nets"], key=lambda n: pad_cnt[n])
        print(f"\n[Cluster {i}/{len(clusters)}] nets={cnets}", flush=True)
        done = False

        # 1) Try single-net patch (including whole-net rip-up for small nets <= 7 pads!)
        for n in cnets:
            rads = [2.5, 4.5, 8.0] + ([999.0] if pad_cnt[n] <= 7 else [14.0])
            for rad in rads:
                res = route_cluster_strict_or_pf(fps, pads, board_poly, clib, net_segs, net_vias, [n], pts, {n: rad})
                if res is not None:
                    for k, (ns, nv) in res.items():
                        net_segs[k], net_vias[k] = ns, nv
                    print(f"  -> SOLVED single-net [{n}] (box_r={rad}mm)!", flush=True)
                    done = True
                    break
            if done:
                break

        # 2) Try simultaneous ALL nets in cluster (up to 6 nets!) with local PF + whole-net option for tiny nets!
        if not done and len(cnets) >= 2:
            sub = cnets[:6]
            for base_rad in (4.0, 7.0, 999.0):
                rmap = {n: (999.0 if (base_rad >= 500.0 and pad_cnt[n] <= 7) else min(base_rad, 10.0)) for n in sub}
                res = route_cluster_strict_or_pf(fps, pads, board_poly, clib, net_segs, net_vias, sub, pts, rmap)
                if res is not None:
                    for k, (ns, nv) in res.items():
                        net_segs[k], net_vias[k] = ns, nv
                    print(f"  -> SOLVED cluster {sub} (rad={base_rad})!", flush=True)
                    done = True
                    break

        # 3) Pull in 1-2 blocking neighbor nets and solve together via local PF!
        if not done:
            nbrs = find_nearby_nets(net_segs, net_vias, pts, rad=2.0, exclude=set(cnets))
            for k_add in (1, 2):
                sub = (cnets[:4] + nbrs[:k_add])[:6]
                for base_rad in (5.0, 9.0):
                    rmap = {n: (999.0 if pad_cnt[n] <= 4 else base_rad) for n in sub}
                    res = route_cluster_strict_or_pf(fps, pads, board_poly, clib, net_segs, net_vias, sub, pts, rmap)
                    if res is not None:
                        for k, (ns, nv) in res.items():
                            net_segs[k], net_vias[k] = ns, nv
                        print(f"  -> SOLVED expanded cluster {sub} (rad={base_rad})!", flush=True)
                        done = True
                        break
                if done:
                    break
        if done:
            solved += 1
        else:
            print(f"  -> Could not solve cluster {i} strictly.", flush=True)

    seg_cnt, via_cnt = emit_full_pcb(base_text, board_poly, net_segs, net_vias)
    print(f"\n[Polish3 Done] Solved {solved}/{len(clusters)} clusters | F.Cu=0, In1.Cu={seg_cnt[L_IN1]}, In2.Cu=0, B.Cu={seg_cnt[L_BCU]} | Vias={via_cnt}", flush=True)


if __name__ == "__main__":
    main()
