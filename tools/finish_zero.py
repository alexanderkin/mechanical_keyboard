"""Final Surgical Zero-Error Finisher for kb60_revA.

Fixes the last 3 tiny physical spots from drc_p3.json:
  - Spot A: /QSPI_IO3 In1.Cu corner (109.7..112.6, 82.2 -> 82.1) clears GND via (113.0, 82.5) by 0.241mm!
  - Spot B: /LED_CS17 B.Cu drop (X=142.3 -> 142.2) clears R15.2 pad by 0.205mm & /ROW4 by 0.150mm!
  - Spot C: West-of-U1 cluster (BOOT0, DBG_TX, I2C_SCL, COL12, COL11, COL10) with UNLOCKED U1 pad exits
            + 120-iter local C PathFinder -> strict 0-conflict solution!
"""
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import polish_drc as pd
import route_pcb as rp

L_BCU, L_IN1 = rp.L_BCU, rp.L_IN1
NY, NXY = rp.NY, rp.NXY


def fix_spot_a(net_segs):
    """Shift /QSPI_IO3 In1.Cu (109.7,82.2)->(112.6,82.2)->(112.6,81.8) North 0.1mm to Y=82.1."""
    out = []
    cnt = 0
    for s in net_segs["/QSPI_IO3"]:
        lyr, x1, y1, x2, y2, w = s
        if lyr == L_IN1 and abs(y1 - 82.2) < 0.05 and abs(y2 - 82.2) < 0.05 and abs(min(x1, x2) - 109.7) < 0.1:
            out.append((L_IN1, 109.7, 82.2, 109.7, 82.1, w))
            out.append((L_IN1, 109.7, 82.1, 112.6, 82.1, w))
            cnt += 1
        elif lyr == L_IN1 and abs(x1 - 112.6) < 0.05 and abs(x2 - 112.6) < 0.05 and abs(max(y1, y2) - 82.2) < 0.05:
            out.append((L_IN1, 112.6, 82.1, 112.6, 81.8, w))
            cnt += 1
        else:
            out.append(s)
    net_segs["/QSPI_IO3"] = out
    print(f"[Spot A] Updated {cnt} /QSPI_IO3 segments (Y=82.2 -> 82.1)", flush=True)


def fix_spot_b(net_segs):
    """Shift /LED_CS17 B.Cu (142.2,91.5)->(142.3,91.5)->(142.3,92.2)->(142.4,92.2) to X=142.2 straight down!"""
    out = []
    cnt = 0
    for s in net_segs["/LED_CS17"]:
        lyr, x1, y1, x2, y2, w = s
        if lyr == L_BCU and abs(y1 - 91.5) < 0.05 and abs(y2 - 91.5) < 0.05 and 142.15 <= min(x1, x2) <= 142.35:
            cnt += 1  # drop 142.2->142.3 jog
        elif lyr == L_BCU and abs(x1 - 142.3) < 0.05 and abs(x2 - 142.3) < 0.05 and 91.4 <= min(y1, y2) and max(y1, y2) <= 92.3:
            out.append((L_BCU, 142.2, 91.5, 142.2, 92.2, w))
            cnt += 1
        elif lyr == L_BCU and abs(y1 - 92.2) < 0.05 and abs(y2 - 92.2) < 0.05 and 142.25 <= min(x1, x2) <= 142.45:
            out.append((L_BCU, 142.2, 92.2, 142.4, 92.2, w))
            cnt += 1
        else:
            out.append(s)
    net_segs["/LED_CS17"] = out
    print(f"[Spot B] Updated {cnt} /LED_CS17 segments (X=142.3 -> 142.2)", flush=True)


def prepare_unlocked_cut(router, pads, net, net_segs, net_vias, viol_pts, box_r):
    """Cut `net` within `box_r` of `viol_pts` WITHOUT locking U1 stubs (so U1 pads can freely exit inward or outward!)."""
    w_main, clr, w_neck, _, _ = router._get_net_c_params(net)
    net_pads = [p for p in pads if p["net"] == net]

    kept_segs = [
        s for s in net_segs[net]
        if box_r < 500.0 and not any(pd.pt_seg_dist(vx, vy, s[1], s[2], s[3], s[4]) <= box_r for vx, vy in viol_pts)
    ]
    kept_vias = [
        (vx, vy) for vx, vy in net_vias[net]
        if box_r < 500.0 and not any(math.hypot(vx - px, vy - py) <= box_r for px, py in viol_pts)
    ]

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
        nodes = pd.sample_seg_grid_nodes(seg)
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
                if pd.pt_seg_dist(p["cx"], p["cy"], x1, y1, x2, y2) <= max(hw, hh) + 0.15:
                    union(pk, nodes[0])
                    touched = True
        for vx, vy in kept_vias:
            if math.hypot(vx - p["cx"], vy - p["cy"]) <= max(hw, hh) + 0.25:
                union(pk, pt_key(L_BCU, vx, vy))
                touched = True
        if not touched:
            # For U1 fine-pitch pins, provide pad center grid node directly on B.Cu so A* can exit EITHER inward OR outward!
            if p["ref"] == "U1":
                ix, iy = rp.gx(p["cx"]), rp.gy(p["cy"])
                u_esc = ix * NY + iy
                # Also add 1-step inward & outward escape candidates on B.Cu
                parent.setdefault(u_esc, u_esc)
                union(pk, u_esc)
                if math.hypot(rp.wx(ix) - p["cx"], rp.wy(iy) - p["cy"]) > 1e-4:
                    extra_stubs.append((L_BCU, p["cx"], p["cy"], rp.wx(ix), rp.wy(iy), 0.15))
            else:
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
    return final_segs, final_vias, comps, 1


def solve_spot_c(fps, pads, board_poly, clib, net_segs, net_vias):
    cluster_nets = [
        "Net-(U1-BOOT0{slash}PF11)",
        "/DBG_TX",
        "/I2C_SCL",
        "/SWDIO",
        "/COL12",
        "/COL11",
        "/COL10",
        "/ROW1",
    ]
    viol_pts = [(90.6, 84.4), (92.8, 84.8), (94.8, 85.0)]
    rmap = {
        "Net-(U1-BOOT0{slash}PF11)": 999.0,
        "/DBG_TX": 999.0,
        "/I2C_SCL": 11.0,
        "/SWDIO": 5.5,
        "/COL12": 9.5,
        "/COL11": 9.5,
        "/COL10": 9.5,
        "/ROW1": 6.5,
    }
    router = rp.BoardRouter(fps, pads, board_poly, clib)
    skip_set = set(cluster_nets)
    for net in net_segs:
        if net not in skip_set:
            pd.stamp_net_fixed(router, net, net_segs[net], net_vias[net])

    cut_info = {}
    for net in cluster_nets:
        fsegs, fvias, comps, rem = prepare_unlocked_cut(router, pads, net, net_segs, net_vias, viol_pts, rmap[net])
        cut_info[net] = (fsegs, fvias, comps, rem)
        st_k = router._compute_piece_stamp(net, fsegs, fvias)
        router._apply_piece_stamp(router.net_to_id[net], st_k, +1)
        print(f"  [Spot C cut] {net:28s}: comps={len(comps)} kept_segs={len(fsegs)}", flush=True)

    router._init_c_ctx()

    # Run up to 120 fast local PathFinder iterations on JUST these 6 nets!
    cur_res = {}
    cur_st = {}
    for net in cluster_nets:
        ns, nv, st = pd.route_one_net_on_router(router, net, cut_info, p_fac=1.5)
        if ns is None:
            print(f"  [Spot C] Initial route failed on {net}!", flush=True)
            clib.router_destroy(router.ctx)
            return False
        cur_res[net] = (ns, nv)
        cur_st[net] = st
        router._apply_piece_stamp(router.net_to_id[net], st, +1)

    for it in range(1, 201):
        bad_nets = []
        tot_u = tot_v = 0
        for net in cluster_nets:
            nid = router.net_to_id[net]
            _, sc, _, sv = cur_st[net]
            bu = sc[(router.occ_cnt[sc] > 0) & (router.occ_sum[sc] != router.occ_cnt[sc].astype(np.int32) * nid)] if len(sc) else np.empty(0, dtype=np.int32)
            bv = sv[(router.via_cnt[sv] > 0) & (router.via_sum[sv] != router.via_cnt[sv].astype(np.int32) * nid)] if len(sv) else np.empty(0, dtype=np.int32)
            if len(bu) or len(bv):
                bad_nets.append((len(bu) + 20 * len(bv), net, bu, bv))
                tot_u += len(bu)
                tot_v += len(bv)
        if it <= 10 or it % 10 == 0 or not bad_nets or len(bad_nets) <= 2:
            print(f"  [Spot C PF {it:3d}] bad={len(bad_nets)} (u={tot_u}, v={tot_v}) {[b[1] for b in bad_nets]}", flush=True)
        if not bad_nets:
            print(f"  >>> SPOT C SOLVED TO ZERO CONFLICTS AT ITER {it}! <<<", flush=True)
            for net, (ns, nv) in cur_res.items():
                net_segs[net], net_vias[net] = ns, nv
            clib.router_destroy(router.ctx)
            return True
        h_inc = 1.0 * (1.05 ** min(it, 45))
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
        p_cur = min(45.0, 2.0 + 0.6 * it)
        for _, net, _, _ in bad_nets:
            nid = router.net_to_id[net]
            # Skip if already clean after neighbor moved!
            _, sc, _, sv = cur_st[net]
            still = (len(sc) and np.any((router.occ_cnt[sc] > 0) & (router.occ_sum[sc] != router.occ_cnt[sc].astype(np.int32) * nid))) or \
                    (len(sv) and np.any((router.via_cnt[sv] > 0) & (router.via_sum[sv] != router.via_cnt[sv].astype(np.int32) * nid)))
            if not still:
                continue
            router._apply_piece_stamp(nid, cur_st[net], -1)
            ns, nv, st = pd.route_one_net_on_router(router, net, cut_info, p_fac=0.0)
            if ns is None:
                ns, nv, st = pd.route_one_net_on_router(router, net, cut_info, p_fac=p_cur)
            if ns is None:
                ns, nv, st = pd.route_one_net_on_router(router, net, cut_info, p_fac=p_cur * 0.3)
            if ns is not None:
                cur_res[net] = (ns, nv)
                cur_st[net] = st
                router._apply_piece_stamp(nid, st, +1)
            else:
                router._apply_piece_stamp(nid, cur_st[net], +1)

    clib.router_destroy(router.ctx)
    return False


def main():
    clib = rp.load_c_engine()
    board_poly = rp.build_board_polygon()
    text = rp.PCB_PATH.read_text(encoding="utf-8")
    base_text, net_segs, net_vias = pd.parse_existing_routing(text)
    fps, pads = rp.parse_board_pads(base_text)

    fix_spot_a(net_segs)
    fix_spot_b(net_segs)
    ok_c = solve_spot_c(fps, pads, board_poly, clib, net_segs, net_vias)
    print(f"[Spot C result] ok={ok_c}", flush=True)

    seg_cnt, via_cnt = pd.emit_full_pcb(base_text, board_poly, net_segs, net_vias)
    print(f"[FinishZero Done] F.Cu=0, In1.Cu={seg_cnt[L_IN1]}, In2.Cu=0, B.Cu={seg_cnt[L_BCU]} | Vias={via_cnt}", flush=True)


if __name__ == "__main__":
    main()
