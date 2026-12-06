"""Targeted Stage-1 Fixer: Eliminate ALL Collinear Overlaps & Parallel Double-Stacked Tracks.

Fixes Category 1 issues on kb60_revA.kicad_pcb without disturbing unrelated routing:
  1. [C4] Merges collinear overlapping same-net segments into clean single tracks.
  2. [C1] Collapses parallel double-stacked / U-turn foldback tracks (like LED_CS4 16.5mm/8.3mm,
     COL9 9.9mm, 3V3 double-wide blobs, 5V_SYS U-turn) by bridging directly onto the main
     trunk at 45-deg / 90-deg T and pruning the redundant parallel branch (100% connectivity
     and clearance verified!).

Usage:
    python tools/fix_duplicate_tracks.py [--input PATH] [--output PATH]
"""
import argparse
import math
import sys
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import beautify_pcb as bp


def parallel_overlap_info(x1, y1, x2, y2, x3, y3, x4, y4):
    dx, dy = x2 - x1, y2 - y1
    L = math.hypot(dx, dy)
    if L < 1e-6:
        return 0.0, 999.0, 0.0, 0.0
    ux, uy = dx / L, dy / L
    t3 = (x3 - x1) * ux + (y3 - y1) * uy
    t4 = (x4 - x1) * ux + (y4 - y1) * uy
    lo = max(0.0, min(t3, t4))
    hi = min(L, max(t3, t4))
    ov = max(0.0, hi - lo)
    p3 = abs((x3 - x1) * (-uy) + (y3 - y1) * ux)
    p4 = abs((x4 - x1) * (-uy) + (y4 - y1) * ux)
    return ov, min(p3, p4), lo, hi


def find_collinear_overlaps(idx, net):
    res = []
    for lyr in (bp.L_BCU, bp.L_IN1):
        ls = [sid for sid in idx.net_seg_ids[net] if idx.segs[sid][1] == lyr]
        for a in range(len(ls)):
            sa = ls[a]
            _, _, x1, y1, x2, y2, w1 = idx.segs[sa]
            la = math.hypot(x2 - x1, y2 - y1)
            if la < 0.04:
                continue
            for b in range(a + 1, len(ls)):
                sb = ls[b]
                _, _, x3, y3, x4, y4, w2 = idx.segs[sb]
                lb = math.hypot(x4 - x3, y4 - y3)
                if lb < 0.04:
                    continue
                if (max(x1, x2) + 0.1 < min(x3, x4) or min(x1, x2) - 0.1 > max(x3, x4) or
                        max(y1, y2) + 0.1 < min(y3, y4) or min(y1, y2) - 0.1 > max(y3, y4)):
                    continue
                dot = ((x2 - x1) * (x4 - x3) + (y2 - y1) * (y4 - y3)) / (la * lb)
                if abs(dot) > 0.985:
                    ov, perp, _, _ = parallel_overlap_info(x1, y1, x2, y2, x3, y3, x4, y4)
                    if ov >= 0.05 and perp < 0.03:
                        res.append((ov, lyr, sa, sb))
    res.sort(key=lambda x: x[0], reverse=True)
    return res


def find_parallel_stacks(idx, net):
    res = []
    for lyr in (bp.L_BCU, bp.L_IN1):
        ls = [sid for sid in idx.net_seg_ids[net] if idx.segs[sid][1] == lyr]
        for a in range(len(ls)):
            sa = ls[a]
            _, _, x1, y1, x2, y2, w1 = idx.segs[sa]
            la = math.hypot(x2 - x1, y2 - y1)
            if la < 0.04:
                continue
            for b in range(a + 1, len(ls)):
                sb = ls[b]
                _, _, x3, y3, x4, y4, w2 = idx.segs[sb]
                lb = math.hypot(x4 - x3, y4 - y3)
                if lb < 0.04:
                    continue
                rmax = w1 + w2 + 0.15
                if (max(x1, x2) + rmax < min(x3, x4) or min(x1, x2) - rmax > max(x3, x4) or
                        max(y1, y2) + rmax < min(y3, y4) or min(y1, y2) - rmax > max(y3, y4)):
                    continue
                dot = ((x2 - x1) * (x4 - x3) + (y2 - y1) * (y4 - y3)) / (la * lb)
                if abs(dot) > 0.985:
                    ov, perp, lo, hi = parallel_overlap_info(x1, y1, x2, y2, x3, y3, x4, y4)
                    if ov >= 0.08 and 0.03 <= perp < (w1 + w2) * 0.85:
                        # Put longer/wider segment first as trunk
                        if (w1, la) >= (w2, lb):
                            res.append((ov, perp, lyr, sa, sb))
                        else:
                            res.append((ov, perp, lyr, sb, sa))
    res.sort(key=lambda x: x[0], reverse=True)
    return res


def fix_collinear_overlaps(idx, net, net_pads, expected_conn, strict_conn):
    fixed = 0
    for _ in range(10):
        pairs = find_collinear_overlaps(idx, net)
        if not pairs:
            break
        did = False
        for ov, lyr, sa, sb in pairs:
            if sa not in idx.segs or sb not in idx.segs:
                continue
            _, _, x1, y1, x2, y2, w1 = idx.segs[sa]
            _, _, x3, y3, x4, y4, w2 = idx.segs[sb]
            la = math.hypot(x2 - x1, y2 - y1)
            lb = math.hypot(x4 - x3, y4 - y3)
            short_sid = sb if lb <= la else sa
            saved = idx.segs[short_sid]
            idx.remove_seg(short_sid)
            if (bp.net_pad_connectivity(idx, net, net_pads, strict_graph=True) == strict_conn and
                    bp.net_pad_connectivity(idx, net, net_pads, strict_graph=False) == expected_conn):
                fixed += 1
                did = True
                break
            short_sid = idx.add_seg(*saved)
            if lb <= la:
                sb = short_sid
            else:
                sa = short_sid

            if la < lb:
                sa, sb = sb, sa
                x1, y1, x2, y2, w1, x3, y3, x4, y4, w2 = x3, y3, x4, y4, w2, x1, y1, x2, y2, w1
                la = lb
            ux, uy = (x2 - x1) / la, (y2 - y1) / la
            pts_t = [
                (0.0, (x1, y1)),
                (la, (x2, y2)),
                ((x3 - x1) * ux + (y3 - y1) * uy, (x3, y3)),
                ((x4 - x1) * ux + (y4 - y1) * uy, (x4, y4)),
            ]
            pts_t.sort(key=lambda item: item[0])
            wmax = max(w1, w2)
            new_segs = []
            prev_t, prev_p = pts_t[0]
            for t_val, p_val in pts_t[1:]:
                if t_val - prev_t > 1e-3:
                    new_segs.append((prev_p[0], prev_p[1], p_val[0], p_val[1]))
                    prev_t, prev_p = t_val, p_val
            if all(idx.seg_is_clear(net, lyr, a, b, c, d, wmax, ignore_sids=(sa, sb)) for a, b, c, d in new_segs):
                saved_a, saved_b = idx.segs[sa], idx.segs[sb]
                idx.remove_seg(sa)
                idx.remove_seg(sb)
                added = [idx.add_seg(net, lyr, a, b, c, d, wmax) for a, b, c, d in new_segs]
                if (bp.net_pad_connectivity(idx, net, net_pads, strict_graph=True) == strict_conn and
                        bp.net_pad_connectivity(idx, net, net_pads, strict_graph=False) == expected_conn):
                    fixed += 1
                    did = True
                    break
                for sid in added:
                    idx.remove_seg(sid)
                idx.add_seg(*saved_a)
                idx.add_seg(*saved_b)
        if not did:
            break
    return fixed


def collapse_parallel_stacks(idx, net, net_pads, expected_conn, strict_conn):
    """Eliminate parallel double-stacked / U-turn segments by bridging ends cleanly onto the main trunk."""
    fixed = 0
    for _ in range(40):
        pairs = find_parallel_stacks(idx, net)
        if not pairs:
            break
        did = False
        for ov, perp, lyr, s_trunk, s_dup in pairs:
            if s_trunk not in idx.segs or s_dup not in idx.segs:
                continue
            _, _, tx1, ty1, tx2, ty2, wt = idx.segs[s_trunk]
            _, _, dx1, dy1, dx2, dy2, wd = idx.segs[s_dup]
            lt = math.hypot(tx2 - tx1, ty2 - ty1)
            ld = math.hypot(dx2 - dx1, dy2 - dy1)
            if lt < 1e-5 or ld < 1e-5:
                continue
            ux, uy = (tx2 - tx1) / lt, (ty2 - ty1) / lt

            # Option 0: Maybe s_dup is already directly removable without any bridge!
            saved_dup = idx.segs[s_dup]
            idx.remove_seg(s_dup)
            if (bp.net_pad_connectivity(idx, net, net_pads, strict_graph=True) == strict_conn and
                    bp.net_pad_connectivity(idx, net, net_pads, strict_graph=False) == expected_conn):
                bp.clean_hygiene(idx, net, net_pads, expected_conn, strict_conn)
                fixed += 1
                did = True
                break
            s_dup = idx.add_seg(*saved_dup)

            # Project endpoints D1=(dx1,dy1) and D2=(dx2,dy2) onto trunk line
            def project_pt(px, py):
                t = (px - tx1) * ux + (py - ty1) * uy
                tc = max(0.0, min(lt, t))
                return round(tx1 + tc * ux, 4), round(ty1 + tc * uy, 4), t, tc

            p1x, p1y, t1, tc1 = project_pt(dx1, dy1)
            p2x, p2y, t2, tc2 = project_pt(dx2, dy2)

            # Build candidate bridge sets to replace s_dup:
            # Prefer 45-deg tap (shifted by `perp` along trunk so entry is 135-deg or 45-deg? Wait:
            # perpendicular 90-deg T onto trunk has ZERO acute angles! Let's try perpendicular T first,
            # AND 45-deg dogleg when connecting an end outside trunk!)
            w_br = min(wt, wd)

            def end_bridges(ex, ey, px, py, tc):
                """Generate candidate 1-seg bridges from (ex, ey) onto trunk."""
                cands = []
                # 1. Exact perpendicular tap onto trunk (90-deg T-junction: ZERO acute angle!)
                if math.hypot(ex - px, ey - py) > 1e-3:
                    cands.append([(ex, ey, px, py)])
                # 2. 45-deg tap shifted along trunk by perp in either direction (if inside trunk)
                d_perp = math.hypot(ex - px, ey - py)
                for sign in (+1.0, -1.0):
                    ts = tc + sign * d_perp
                    if 0.0 <= ts <= lt:
                        qx = round(tx1 + ts * ux, 4)
                        qy = round(ty1 + ts * uy, 4)
                        if math.hypot(ex - qx, ey - qy) > 1e-3:
                            cands.append([(ex, ey, qx, qy)])
                return cands

            b1_cands = end_bridges(dx1, dy1, p1x, p1y, tc1)
            b2_cands = end_bridges(dx2, dy2, p2x, p2y, tc2)

            # Try: (A) single bridge at end 1 only (if end 2 is a U-turn that becomes redundant!)
            #      (B) single bridge at end 2 only
            #      (C) bridges at BOTH ends (splits trunk cleanly and removes s_dup!)
            bridge_plans = []
            for b1 in b1_cands:
                bridge_plans.append(b1)
            for b2 in b2_cands:
                bridge_plans.append(b2)
            for b1 in b1_cands[:2]:
                for b2 in b2_cands[:2]:
                    bridge_plans.append(b1 + b2)

            for plan in bridge_plans:
                # Verify every bridge segment is strictly clear of other nets
                ok = True
                for bx1, by1, bx2, by2 in plan:
                    if not idx.seg_is_clear(net, lyr, bx1, by1, bx2, by2, w_br, ignore_sids=(s_dup,)):
                        ok = False
                        break
                if not ok:
                    continue

                # Tentatively remove s_dup, add bridge(s), split trunk at bridge foot(s), check strict connectivity!
                idx.remove_seg(s_dup)
                added = [idx.add_seg(net, lyr, bx1, by1, bx2, by2, w_br) for bx1, by1, bx2, by2 in plan]
                # Split trunk at bridge endpoint(s) before strict_graph check!
                saved_trunk = idx.segs[s_trunk]
                t_cuts = []
                for bx1, by1, bx2, by2 in plan:
                    t_c = (bx2 - tx1) * ux + (by2 - ty1) * uy
                    if 0.002 < t_c < lt - 0.002:
                        t_cuts.append((t_c, bx2, by2))
                trunk_parts = []
                if t_cuts:
                    t_cuts.sort(key=lambda item: item[0])
                    idx.remove_seg(s_trunk)
                    prev = (tx1, ty1)
                    for _, cx, cy in t_cuts:
                        if math.hypot(cx - prev[0], cy - prev[1]) > 1e-3:
                            trunk_parts.append(idx.add_seg(net, lyr, prev[0], prev[1], cx, cy, wt))
                            prev = (cx, cy)
                    if math.hypot(tx2 - prev[0], ty2 - prev[1]) > 1e-3:
                        trunk_parts.append(idx.add_seg(net, lyr, prev[0], prev[1], tx2, ty2, wt))

                if (bp.net_pad_connectivity(idx, net, net_pads, strict_graph=True) == strict_conn and
                        bp.net_pad_connectivity(idx, net, net_pads, strict_graph=False) == expected_conn):
                    bp.split_t_junctions(idx, net)
                    bp.clean_hygiene(idx, net, net_pads, expected_conn, strict_conn)
                    bp.prune_redundant_loops(idx, net, net_pads, expected_conn)
                    fixed += 1
                    did = True
                    break
                else:
                    for sid in added:
                        idx.remove_seg(sid)
                    if trunk_parts:
                        for sid in trunk_parts:
                            idx.remove_seg(sid)
                        s_trunk = idx.add_seg(*saved_trunk)
                    s_dup = idx.add_seg(*saved_dup)

            if did:
                break
        if not did:
            break
    return fixed


def remove_duplicate_same_net_vias(idx, net, net_pads, expected_conn, strict_conn):
    """Remove duplicate same-net vias placed < 0.35 mm apart (e.g. LED_CS4 at 168.2, 71.6/71.7)."""
    if net == "GND":
        return 0
    removed = 0
    vids = list(idx.net_via_ids[net])
    for i in range(len(vids)):
        vi = vids[i]
        if vi not in idx.vias:
            continue
        _, x1, y1 = idx.vias[vi]
        for j in range(i + 1, len(vids)):
            vj = vids[j]
            if vj not in idx.vias:
                continue
            _, x2, y2 = idx.vias[vj]
            if math.hypot(x1 - x2, y1 - y2) < 0.35:
                idx.remove_via(vj)
                if (bp.net_pad_connectivity(idx, net, net_pads, strict_graph=True) == strict_conn and
                        bp.net_pad_connectivity(idx, net, net_pads, strict_graph=False) == expected_conn):
                    removed += 1
                else:
                    idx.add_via(net, x2, y2)
    return removed


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--input", type=Path, default=bp.PCB_PATH)
    ap.add_argument("--output", type=Path, default=bp.PCB_PATH)
    args = ap.parse_args()

    get_clr = bp.load_netclass_clearances(bp.PRO_PATH)
    base_text, pads, edge_segs, keepouts, net_segs, net_vias = bp.parse_pcb(args.input)
    pad_lookup = bp.build_pad_lookup(pads)
    idx = bp.CollisionIndex(pads, edge_segs, keepouts, net_segs, net_vias, get_clr)

    nets = sorted(idx.net_seg_ids.keys())
    base_conn = {n: bp.net_pad_connectivity(idx, n, pad_lookup[n], strict_graph=False) for n in nets if n != "GND"}
    strict_conn = {n: bp.net_pad_connectivity(idx, n, pad_lookup[n], strict_graph=True) for n in nets if n != "GND"}

    c4_before = sum(len(find_collinear_overlaps(idx, n)) for n in nets if n != "GND")
    c1_before = sum(len(find_parallel_stacks(idx, n)) for n in nets if n != "GND")
    print(f"[Before] Collinear overlaps (C4) = {c4_before}, Parallel double-stacks (C1) = {c1_before}", flush=True)

    tot_c4 = tot_c1 = tot_dv = 0
    touched = set()
    for net in nets:
        if net == "GND" or net in bp.PROTECTED_NETS:
            continue
        f4 = fix_collinear_overlaps(idx, net, pad_lookup[net], base_conn[net], strict_conn[net])
        f1 = collapse_parallel_stacks(idx, net, pad_lookup[net], base_conn[net], strict_conn[net])
        fdv = remove_duplicate_same_net_vias(idx, net, pad_lookup[net], base_conn[net], strict_conn[net])
        if f4 or f1 or fdv:
            touched.add(net)
            bp.split_t_junctions(idx, net)
            bp.clean_hygiene(idx, net, pad_lookup[net], base_conn[net], strict_conn[net])
            f4 += fix_collinear_overlaps(idx, net, pad_lookup[net], base_conn[net], strict_conn[net])
            bp.clean_hygiene(idx, net, pad_lookup[net], base_conn[net], strict_conn[net])
        tot_c4 += f4
        tot_c1 += f1
        tot_dv += fdv

    # Verify 0 broken nets
    broken = [n for n in nets if n != "GND" and bp.net_pad_connectivity(idx, n, pad_lookup[n]) != base_conn[n]]
    c4_after = sum(len(find_collinear_overlaps(idx, n)) for n in nets if n != "GND")
    c1_after = sum(len(find_parallel_stacks(idx, n)) for n in nets if n != "GND")
    print(f"[Fixed]  C4_merged={tot_c4}, C1_collapsed={tot_c1}, dup_vias_removed={tot_dv}, touched_nets={len(touched)}", flush=True)
    print(f"[After]  Collinear overlaps (C4) = {c4_after}, Parallel double-stacks (C1) = {c1_after}", flush=True)
    print(f"[Verify] Broken nets = {len(broken)} {broken}", flush=True)

    if c1_after > 0:
        print("\nRemaining C1 pairs:")
        for n in nets:
            if n == "GND":
                continue
            for ov, perp, lyr, sa, sb in find_parallel_stacks(idx, n):
                s1, s2 = idx.segs[sa], idx.segs[sb]
                print(f"  {n} {bp.LAYER_NAMES[lyr]} ov={ov:.2f} perp={perp:.2f} ({s1[2]:.2f},{s1[3]:.2f})->({s1[4]:.2f},{s1[5]:.2f}) vs ({s2[2]:.2f},{s2[3]:.2f})->({s2[4]:.2f},{s2[5]:.2f})")

    net_segs_out, net_vias_out = idx.export_routing()
    args.output.write_text(bp.emit_pcb(base_text, net_segs_out, net_vias_out), encoding="utf-8")
    print(f"Saved {args.output}", flush=True)


if __name__ == "__main__":
    main()
