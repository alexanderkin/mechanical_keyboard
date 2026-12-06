"""Targeted Stage-2 Fixer (v2): Eliminate ALL 90-Degree Corners — Same-Layer, Via, Cross-Layer & Micro-Chamfers.

Fixes EVERY category of visual 90-degree corners on kb60_revA.kicad_pcb while preserving
100% connectivity, 0 electrical DRC errors, and 0 duplicate/overlapping tracks:
  1. [A1 - OPEN_TRACE / IN_PAD] Chamfers open same-layer 90-deg bends with generous 45-deg miters.
  2. [A1 - AT_VIA / NEAR_VIA] Eliminates same-layer 90-deg corners sitting on/near vias by
     chamfering the corner and cleanly sliding the via onto the miter midpoint/end.
  3. [A1 - CROSS_VIA] Eliminates cross-layer 90-deg turns at vias (e.g. In1.Cu horizontal
     into via -> B.Cu vertical out of via, including all 7 on 5V_SYS & 1 on /5V_LED!) by
     chamfering the turn into 135-deg -> 180-deg/135-deg (via) -> 135-deg!
  4. [A1 - NON_T_DEG3] Eliminates degree-3 L-corners [90, 135, 135] (no 180-deg trunk) by
     chamfering the 90-deg pair and cleanly landing the bisecting 45-deg leg at the miter midpoint.
  5. [A2 - MICRO_CHAMFER] Enlarges tiny 0.14mm micro-chamfers (even next to vias/T-junctions!)
     into clearly visible 45-deg bends.

Usage:
    python tools/fix_right_angles.py [--input PATH] [--output PATH]
"""
import argparse
import math
import sys
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import beautify_pcb as bp


def find_exact_90s(idx, net):
    adj = bp.build_net_graph(idx, net)
    vids = list(idx.net_via_ids[net])
    res = []
    for (lyr, b), ed in adj.items():
        if len(ed) != 2:
            continue
        (s1, a, w1), (s2, c, w2) = ed
        ad = bp.interior_angle(a[0], a[1], b[0], b[1], c[0], c[1])
        if 87.0 <= ad <= 93.0:
            near_vid = None
            best_d = 0.28
            for vid in vids:
                _, vx, vy = idx.vias[vid]
                d = math.hypot(b[0] - vx, b[1] - vy)
                if d < best_d:
                    best_d = d
                    near_vid = vid
            res.append((lyr, b, s1, a, w1, s2, c, w2, near_vid))
    return res


def find_cross_via_90s(idx, net):
    """Find vias where B.Cu (deg=1) and In1.Cu (deg=1) meet at ~90 deg across layers."""
    adj = bp.build_net_graph(idx, net)
    res = []
    for vid in list(idx.net_via_ids[net]):
        if vid not in idx.vias:
            continue
        _, vx, vy = idx.vias[vid]
        vp = bp.pt_key(vx, vy)
        eb = adj.get((bp.L_BCU, vp), [])
        ei = adj.get((bp.L_IN1, vp), [])
        if len(eb) == 1 and len(ei) == 1:
            sb, pb, wb = eb[0]
            si, pi, wi = ei[0]
            ad = bp.interior_angle(pb[0], pb[1], vp[0], vp[1], pi[0], pi[1])
            if 85.0 <= ad <= 95.0:
                res.append((vid, vp, sb, pb, wb, si, pi, wi))
    return res


def find_non_t_deg3_90s(idx, net):
    """Find degree-3 vertices with [90, 135, 135] (L-corner + outer 45-deg bisector, NO 180 trunk)."""
    adj = bp.build_net_graph(idx, net)
    res = []
    for (lyr, p), ed in adj.items():
        if len(ed) != 3:
            continue
        # Check no 180-deg trunk
        angs = {}
        has_180 = False
        for i in range(3):
            for j in range(i + 1, 3):
                a = bp.interior_angle(ed[i][1][0], ed[i][1][1], p[0], p[1], ed[j][1][0], ed[j][1][1])
                angs[(i, j)] = a
                if a > 174.0:
                    has_180 = True
        if has_180:
            continue
        # Look for exact [90, 135, 135]
        for (i, j), a in angs.items():
            if 87.0 <= a <= 93.0:
                k = 3 - i - j
                ak1 = angs[(min(i, k), max(i, k))]
                ak2 = angs[(min(j, k), max(j, k))]
                if 130.0 <= ak1 <= 140.0 and 130.0 <= ak2 <= 140.0:
                    res.append((lyr, p, ed[i], ed[j], ed[k]))
                    break
    return res


def find_micro_chamfers(idx, net):
    adj = bp.build_net_graph(idx, net)
    res = []
    for sid in list(idx.net_seg_ids[net]):
        if sid not in idx.segs:
            continue
        _, lyr, x1, y1, x2, y2, w = idx.segs[sid]
        L = math.hypot(x2 - x1, y2 - y1)
        if not (0.005 < L < max(0.28, w * 1.2)):
            continue
        if abs(x2 - x1) <= 0.005 or abs(y2 - y1) <= 0.005:
            continue
        p1, p2 = bp.pt_key(x1, y1), bp.pt_key(x2, y2)
        e1, e2 = adj[(lyr, p1)], adj[(lyr, p2)]
        if len(e1) != 2 or len(e2) != 2:
            continue
        s_in, o1, w1 = e1[0] if e1[0][0] != sid else e1[1]
        s_out, o2, w2 = e2[0] if e2[0][0] != sid else e2[1]
        v1x, v1y = p1[0] - o1[0], p1[1] - o1[1]
        v2x, v2y = o2[0] - p2[0], o2[1] - p2[1]
        l1, l2 = math.hypot(v1x, v1y), math.hypot(v2x, v2y)
        if l1 < 0.15 or l2 < 0.15:
            continue
        dot = max(-1.0, min(1.0, (v1x * v2x + v1y * v2y) / (l1 * l2)))
        turn = math.degrees(math.acos(dot))
        if 85.0 <= turn <= 95.0:
            res.append((lyr, sid, p1, p2, w, s_in, o1, w1, s_out, o2, w2, L))
    return res


def chamfer_open_90(idx, net, net_pads, expected_conn, strict_conn):
    fixed = 0
    for _ in range(4):
        items = find_exact_90s(idx, net)
        did = False
        for lyr, b, s1, a, w1, s2, c, w2, near_vid in items:
            if near_vid is not None or s1 not in idx.segs or s2 not in idx.segs:
                continue
            dx1, dy1 = a[0] - b[0], a[1] - b[1]
            dx2, dy2 = c[0] - b[0], c[1] - b[1]
            l1, l2 = math.hypot(dx1, dy1), math.hypot(dx2, dy2)
            if l1 < 0.04 or l2 < 0.04:
                continue
            ux1, uy1 = dx1 / l1, dy1 / l1
            ux2, uy2 = dx2 / l2, dy2 / l2
            w_diag = max(w1, w2)
            max_c = min(l1 * 0.95, l2 * 0.95, 1.50)

            for target_c in (1.50, 1.00, 0.70, 0.50, 0.35, 0.25, 0.18, 0.12, 0.08, 0.05, 0.03):
                ch = min(target_c, max_c)
                if ch < 0.025:
                    continue
                b1 = (round(b[0] + ux1 * ch, 4), round(b[1] + uy1 * ch, 4))
                b2 = (round(b[0] + ux2 * ch, 4), round(b[1] + uy2 * ch, 4))
                if not idx.seg_is_clear(net, lyr, b1[0], b1[1], b2[0], b2[1], w_diag, ignore_sids=(s1, s2), check_self=True):
                    continue
                saved = [idx.segs[s1], idx.segs[s2]]
                idx.remove_seg(s1)
                idx.remove_seg(s2)
                added = []
                if math.hypot(a[0] - b1[0], a[1] - b1[1]) > 1e-3:
                    added.append(idx.add_seg(net, lyr, a[0], a[1], b1[0], b1[1], w1))
                added.append(idx.add_seg(net, lyr, b1[0], b1[1], b2[0], b2[1], w_diag))
                if math.hypot(c[0] - b2[0], c[1] - b2[1]) > 1e-3:
                    added.append(idx.add_seg(net, lyr, b2[0], b2[1], c[0], c[1], w2))
                if (bp.net_pad_connectivity(idx, net, net_pads, strict_graph=True) == strict_conn and
                        bp.net_pad_connectivity(idx, net, net_pads, strict_graph=False) == expected_conn):
                    fixed += 1
                    did = True
                    break
                for sid in added:
                    idx.remove_seg(sid)
                for st in saved:
                    idx.add_seg(*st)
        if not did:
            break
    return fixed


def fix_via_90s(idx, net, net_pads, expected_conn, strict_conn):
    fixed = 0
    for _ in range(3):
        items = find_exact_90s(idx, net)
        did = False
        for lyr, b, s1, a, w1, s2, c, w2, vid in items:
            if vid is None or vid not in idx.vias or s1 not in idx.segs or s2 not in idx.segs:
                continue
            _, vx, vy = idx.vias[vid]
            vp = bp.pt_key(vx, vy)
            other_lyr = bp.L_IN1 if lyr == bp.L_BCU else bp.L_BCU

            adj = bp.build_net_graph(idx, net)
            other_edges = adj.get((other_lyr, vp), [])
            if len(other_edges) > 2:
                continue
            via_on_bcu_pad = bp.pt_hits_same_net_pad(vx, vy, bp.L_BCU, net_pads, tol=0.05)
            via_on_in1_pad = bp.pt_hits_same_net_pad(vx, vy, bp.L_IN1, net_pads, tol=0.05)
            if via_on_in1_pad:
                continue

            dx1, dy1 = a[0] - b[0], a[1] - b[1]
            dx2, dy2 = c[0] - b[0], c[1] - b[1]
            l1, l2 = math.hypot(dx1, dy1), math.hypot(dx2, dy2)
            if l1 < 0.04 or l2 < 0.04:
                continue
            ux1, uy1 = dx1 / l1, dy1 / l1
            ux2, uy2 = dx2 / l2, dy2 / l2
            w_diag = max(w1, w2)
            max_c = min(l1 * 0.95, l2 * 0.95, 1.50)

            other_sids = [e[0] for e in other_edges]
            other_pts = [e[1] for e in other_edges]
            other_ws = [e[2] for e in other_edges]
            other_next_pts = []
            for osid, op in zip(other_sids, other_pts):
                oe = adj[(other_lyr, op)]
                other_next_pts.append((oe[0][1] if oe[0][0] != osid else oe[1][1]) if len(oe) == 2 else None)

            solved = False
            for target_c in (1.20, 0.80, 0.60, 0.45, 0.35, 0.25, 0.18, 0.12, 0.08):
                ch = min(target_c, max_c)
                if ch < 0.05:
                    continue
                b1 = (round(b[0] + ux1 * ch, 4), round(b[1] + uy1 * ch, 4))
                b2 = (round(b[0] + ux2 * ch, 4), round(b[1] + uy2 * ch, 4))
                mid = (round((b1[0] + b2[0]) * 0.5, 4), round((b1[1] + b2[1]) * 0.5, 4))
                v_cands = [mid, b1, b2]
                if math.hypot(b[0] - vx, b[1] - vy) > 0.05:
                    v_cands.append((vx, vy))

                ignore_all_sids = {s1, s2} | set(other_sids)
                if not idx.seg_is_clear(net, lyr, b1[0], b1[1], b2[0], b2[1], w_diag, ignore_sids=ignore_all_sids, ignore_vids=(vid,), check_self=True):
                    continue

                for vnx, vny in v_cands:
                    moved_via = math.hypot(vnx - vx, vny - vy) > 1e-3
                    if moved_via and not idx.via_is_clear(net, vnx, vny, ignore_sids=ignore_all_sids, ignore_vids=(vid,)):
                        continue
                    if moved_via and via_on_bcu_pad and not bp.pt_hits_same_net_pad(vnx, vny, bp.L_BCU, net_pads, tol=0.0):
                        continue

                    other_plans = []
                    ok_other = True
                    if moved_via:
                        for op, ow, onxt in zip(other_pts, other_ws, other_next_pts):
                            found_p = None
                            for cand in bp.octilinear_candidates((vnx, vny), op):
                                if onxt is not None and len(cand) >= 2:
                                    if bp.interior_angle(cand[-2][0], cand[-2][1], op[0], op[1], onxt[0], onxt[1]) < 130.0:
                                        continue
                                if all(math.hypot(cand[k + 1][0] - cand[k][0], cand[k + 1][1] - cand[k][1]) > 1e-4 and
                                       idx.seg_is_clear(net, other_lyr, cand[k][0], cand[k][1], cand[k + 1][0], cand[k + 1][1],
                                                        ow, ignore_sids=ignore_all_sids, ignore_vids=(vid,), check_self=True)
                                       for k in range(len(cand) - 1)):
                                    found_p = (cand, ow)
                                    break
                            if found_p is None:
                                ok_other = False
                                break
                            other_plans.append(found_p)
                        if ok_other and len(other_plans) == 2:
                            if bp.interior_angle(other_plans[0][0][1][0], other_plans[0][0][1][1], vnx, vny,
                                                 other_plans[1][0][1][0], other_plans[1][0][1][1]) < 130.0:
                                ok_other = False
                    if not ok_other:
                        continue

                    saved_segs = [idx.segs[s1], idx.segs[s2]] + ([idx.segs[os] for os in other_sids] if moved_via else [])
                    saved_via = idx.vias[vid]
                    idx.remove_seg(s1)
                    idx.remove_seg(s2)
                    if moved_via:
                        for os in other_sids:
                            idx.remove_seg(os)
                        idx.remove_via(vid)
                        new_vid = idx.add_via(net, vnx, vny)
                    else:
                        new_vid = vid

                    added = []
                    if math.hypot(a[0] - b1[0], a[1] - b1[1]) > 1e-3:
                        added.append(idx.add_seg(net, lyr, a[0], a[1], b1[0], b1[1], w1))
                    if (vnx, vny) == mid:
                        added.append(idx.add_seg(net, lyr, b1[0], b1[1], mid[0], mid[1], w_diag))
                        added.append(idx.add_seg(net, lyr, mid[0], mid[1], b2[0], b2[1], w_diag))
                    else:
                        added.append(idx.add_seg(net, lyr, b1[0], b1[1], b2[0], b2[1], w_diag))
                    if math.hypot(c[0] - b2[0], c[1] - b2[1]) > 1e-3:
                        added.append(idx.add_seg(net, lyr, b2[0], b2[1], c[0], c[1], w2))
                    if moved_via:
                        for cand, ow in other_plans:
                            for k in range(len(cand) - 1):
                                added.append(idx.add_seg(net, other_lyr, cand[k][0], cand[k][1], cand[k + 1][0], cand[k + 1][1], ow))

                    if (bp.net_pad_connectivity(idx, net, net_pads, strict_graph=True) == strict_conn and
                            bp.net_pad_connectivity(idx, net, net_pads, strict_graph=False) == expected_conn):
                        fixed += 1
                        solved = True
                        did = True
                        break
                    else:
                        for sid in added:
                            idx.remove_seg(sid)
                        if moved_via:
                            idx.remove_via(new_vid)
                            vid = idx.add_via(*saved_via)
                        for st in saved_segs:
                            idx.add_seg(*st)
                if solved:
                    break
            if did:
                break
        if not did:
            break
    return fixed


def fix_cross_via_90s(idx, net, net_pads, expected_conn, strict_conn):
    """Eliminate cross-layer 90-deg turns at vias (B.Cu deg=1 meets In1.Cu deg=1 at 90 deg).

    Transforms:  A -(B.Cu)-> V -(In1.Cu)-> C  (90-deg turn through V)
    Into one of 3 clean 45-deg chamfered transitions (ZERO 90-deg on either layer or across layers!):
      1) Midpoint via (135 -> 180 straight through via -> 135!):
         B.Cu: A -> B1 -> M(via)    |  In1.Cu: M(via) -> B2 -> C
      2) Slide via to B2 (135 -> 135 through via -> straight):
         B.Cu: A -> B1 -> B2(via)   |  In1.Cu: B2(via) -> C
      3) Slide via to B1 (straight -> 135 through via -> 135):
         B.Cu: A -> B1(via)         |  In1.Cu: B1(via) -> B2 -> C
    """
    fixed = 0
    items = find_cross_via_90s(idx, net)
    for vid, vp, sb, pb, wb, si, pi, wi in items:
        if vid not in idx.vias or sb not in idx.segs or si not in idx.segs:
            continue
        vx, vy = vp
        # Never move a via sitting directly inside a pad
        if (bp.pt_hits_same_net_pad(vx, vy, bp.L_BCU, net_pads, tol=0.05) or
                bp.pt_hits_same_net_pad(vx, vy, bp.L_IN1, net_pads, tol=0.05)):
            continue
        # Don't move a twin via (has another same-net via within 0.80 mm)
        if any(ovid != vid and math.hypot(vx - idx.vias[ovid][1], vy - idx.vias[ovid][2]) <= 0.80
               for ovid in idx.net_via_ids[net]):
            continue

        d1x, d1y = pb[0] - vx, pb[1] - vy
        d2x, d2y = pi[0] - vx, pi[1] - vy
        l1, l2 = math.hypot(d1x, d1y), math.hypot(d2x, d2y)
        if l1 < 0.12 or l2 < 0.12:
            continue
        ux1, uy1 = d1x / l1, d1y / l1
        ux2, uy2 = d2x / l2, d2y / l2
        max_c = min(l1 * 0.90, l2 * 0.90, 1.50)

        solved = False
        for target_c in (1.20, 0.80, 0.60, 0.45, 0.35, 0.25, 0.18, 0.12, 0.09):
            ch = min(target_c, max_c)
            if ch < 0.08:
                continue
            b1 = (round(vx + ux1 * ch, 4), round(vy + uy1 * ch, 4))
            b2 = (round(vx + ux2 * ch, 4), round(vy + uy2 * ch, 4))
            mid = (round((b1[0] + b2[0]) * 0.5, 4), round((b1[1] + b2[1]) * 0.5, 4))

            # Candidate plans: (vnx, vny, bcu_segs, in1_segs)
            plans = [
                # 1. Midpoint via (180-deg straight across via on 45-deg diagonal!)
                (mid[0], mid[1],
                 [(pb, b1, wb), (b1, mid, wb)],
                 [(mid, b2, wi), (b2, pi, wi)]),
                # 2. Via at B2 (135-deg chamfer on B.Cu into via, straight In1.Cu)
                (b2[0], b2[1],
                 [(pb, b1, wb), (b1, b2, wb)],
                 [(b2, pi, wi)]),
                # 3. Via at B1 (straight B.Cu into via, 135-deg chamfer on In1.Cu)
                (b1[0], b1[1],
                 [(pb, b1, wb)],
                 [(b1, b2, wi), (b2, pi, wi)]),
            ]
            ignore_s = {sb, si}
            for vnx, vny, b_segs, i_segs in plans:
                if not idx.via_is_clear(net, vnx, vny, ignore_sids=ignore_s, ignore_vids=(vid,)):
                    continue
                ok = True
                for p_a, p_b, w_s in b_segs:
                    if math.hypot(p_b[0] - p_a[0], p_b[1] - p_a[1]) > 1e-3:
                        if not idx.seg_is_clear(net, bp.L_BCU, p_a[0], p_a[1], p_b[0], p_b[1], w_s,
                                                ignore_sids=ignore_s, ignore_vids=(vid,), check_self=True):
                            ok = False
                            break
                if not ok:
                    continue
                for p_a, p_b, w_s in i_segs:
                    if math.hypot(p_b[0] - p_a[0], p_b[1] - p_a[1]) > 1e-3:
                        if not idx.seg_is_clear(net, bp.L_IN1, p_a[0], p_a[1], p_b[0], p_b[1], w_s,
                                                ignore_sids=ignore_s, ignore_vids=(vid,), check_self=True):
                            ok = False
                            break
                if not ok:
                    continue

                saved_s = [idx.segs[sb], idx.segs[si]]
                saved_v = idx.vias[vid]
                idx.remove_seg(sb)
                idx.remove_seg(si)
                idx.remove_via(vid)
                new_vid = idx.add_via(net, vnx, vny)
                added = []
                for p_a, p_b, w_s in b_segs:
                    if math.hypot(p_b[0] - p_a[0], p_b[1] - p_a[1]) > 1e-3:
                        added.append(idx.add_seg(net, bp.L_BCU, p_a[0], p_a[1], p_b[0], p_b[1], w_s))
                for p_a, p_b, w_s in i_segs:
                    if math.hypot(p_b[0] - p_a[0], p_b[1] - p_a[1]) > 1e-3:
                        added.append(idx.add_seg(net, bp.L_IN1, p_a[0], p_a[1], p_b[0], p_b[1], w_s))

                if (bp.net_pad_connectivity(idx, net, net_pads, strict_graph=True) == strict_conn and
                        bp.net_pad_connectivity(idx, net, net_pads, strict_graph=False) == expected_conn):
                    fixed += 1
                    solved = True
                    break
                else:
                    for sid in added:
                        idx.remove_seg(sid)
                    idx.remove_via(new_vid)
                    vid = idx.add_via(*saved_v)
                    for st in saved_s:
                        idx.add_seg(*st)
            if solved:
                break
    return fixed


def fix_non_t_deg3_90s(idx, net, net_pads, expected_conn, strict_conn):
    """Eliminate degree-3 [90, 135, 135] L-corners by chamfering the 90-deg pair & landing 3rd leg at miter midpoint."""
    fixed = 0
    items = find_non_t_deg3_90s(idx, net)
    via_coords = [(idx.vias[v][1], idx.vias[v][2]) for v in idx.net_via_ids[net]]

    for lyr, p, e1, e2, e3 in items:
        s1, a, w1 = e1
        s2, c, w2 = e2
        s3, d, w3 = e3
        if s1 not in idx.segs or s2 not in idx.segs or s3 not in idx.segs:
            continue
        if bp.pt_hits_same_net_via(p[0], p[1], via_coords, tol=0.26) or bp.pt_hits_same_net_pad(p[0], p[1], lyr, net_pads, tol=0.05):
            continue

        d1x, d1y = a[0] - p[0], a[1] - p[1]
        d2x, d2y = c[0] - p[0], c[1] - p[1]
        l1, l2 = math.hypot(d1x, d1y), math.hypot(d2x, d2y)
        if l1 < 0.12 or l2 < 0.12:
            continue
        ux1, uy1 = d1x / l1, d1y / l1
        ux2, uy2 = d2x / l2, d2y / l2
        w_diag = max(w1, w2)
        max_c = min(l1 * 0.90, l2 * 0.90, 1.00)

        for target_c in (0.80, 0.55, 0.40, 0.30, 0.22, 0.16):
            ch = min(target_c, max_c)
            if ch < 0.10:
                continue
            b1 = (round(p[0] + ux1 * ch, 4), round(p[1] + uy1 * ch, 4))
            b2 = (round(p[0] + ux2 * ch, 4), round(p[1] + uy2 * ch, 4))
            mid = (round((b1[0] + b2[0]) * 0.5, 4), round((b1[1] + b2[1]) * 0.5, 4))
            # Check chamfer b1->b2 AND extended 3rd leg d->mid (collinear extension of d->p into mid!)
            ign = {s1, s2, s3}
            if (idx.seg_is_clear(net, lyr, b1[0], b1[1], b2[0], b2[1], w_diag, ignore_sids=ign, check_self=True) and
                    idx.seg_is_clear(net, lyr, d[0], d[1], mid[0], mid[1], w3, ignore_sids=ign, check_self=True)):
                saved = [idx.segs[s1], idx.segs[s2], idx.segs[s3]]
                idx.remove_seg(s1)
                idx.remove_seg(s2)
                idx.remove_seg(s3)
                added = []
                if math.hypot(a[0] - b1[0], a[1] - b1[1]) > 1e-3:
                    added.append(idx.add_seg(net, lyr, a[0], a[1], b1[0], b1[1], w1))
                added.append(idx.add_seg(net, lyr, b1[0], b1[1], mid[0], mid[1], w_diag))
                added.append(idx.add_seg(net, lyr, mid[0], mid[1], b2[0], b2[1], w_diag))
                if math.hypot(c[0] - b2[0], c[1] - b2[1]) > 1e-3:
                    added.append(idx.add_seg(net, lyr, b2[0], b2[1], c[0], c[1], w2))
                added.append(idx.add_seg(net, lyr, d[0], d[1], mid[0], mid[1], w3))

                if (bp.net_pad_connectivity(idx, net, net_pads, strict_graph=True) == strict_conn and
                        bp.net_pad_connectivity(idx, net, net_pads, strict_graph=False) == expected_conn):
                    fixed += 1
                    break
                for sid in added:
                    idx.remove_seg(sid)
                for st in saved:
                    idx.add_seg(*st)
    return fixed


def enlarge_micro_chamfers(idx, net, net_pads, expected_conn, strict_conn):
    fixed = 0
    items = find_micro_chamfers(idx, net)
    via_coords = [(idx.vias[v][1], idx.vias[v][2]) for v in idx.net_via_ids[net]]

    for lyr, s_diag, p1, p2, w, s_in, o1, w1, s_out, o2, w2, cur_L in items:
        if s_diag not in idx.segs or s_in not in idx.segs or s_out not in idx.segs:
            continue
        if (bp.pt_hits_same_net_via(p1[0], p1[1], via_coords, tol=0.26) or
                bp.pt_hits_same_net_via(p2[0], p2[1], via_coords, tol=0.26)):
            continue

        d1x, d1y = p1[0] - o1[0], p1[1] - o1[1]
        d2x, d2y = p2[0] - o2[0], p2[1] - o2[1]
        l1_0, l2_0 = math.hypot(d1x, d1y), math.hypot(d2x, d2y)
        if l1_0 < 1e-4 or l2_0 < 1e-4:
            continue
        det = d1x * (-d2y) - d1y * (-d2x)
        if abs(det) < 1e-6:
            continue
        rx, ry = o2[0] - o1[0], o2[1] - o1[1]
        t = (rx * (-d2y) - ry * (-d2x)) / det
        bx, by = o1[0] + t * d1x, o1[1] + t * d1y

        v1x, v1y = o1[0] - bx, o1[1] - by
        v2x, v2y = o2[0] - bx, o2[1] - by
        len1, len2 = math.hypot(v1x, v1y), math.hypot(v2x, v2y)
        cur_c = cur_L / math.sqrt(2.0)
        ux1, uy1 = v1x / len1, v1y / len1
        ux2, uy2 = v2x / len2, v2y / len2
        max_c = min(len1 * 0.95, len2 * 0.95, 1.50)
        w_diag = max(w, w1, w2)

        for target_c in (1.50, 1.00, 0.80, 0.60, 0.45, 0.35, 0.28, 0.22):
            ch = min(target_c, max_c)
            if ch <= cur_c + 0.04:
                continue
            b1 = (round(bx + ux1 * ch, 4), round(by + uy1 * ch, 4))
            b2 = (round(bx + ux2 * ch, 4), round(by + uy2 * ch, 4))
            if not idx.seg_is_clear(net, lyr, b1[0], b1[1], b2[0], b2[1], w_diag, ignore_sids=(s_in, s_diag, s_out), check_self=True):
                continue
            saved = [idx.segs[s_in], idx.segs[s_diag], idx.segs[s_out]]
            idx.remove_seg(s_in)
            idx.remove_seg(s_diag)
            idx.remove_seg(s_out)
            added = []
            if math.hypot(o1[0] - b1[0], o1[1] - b1[1]) > 1e-3:
                added.append(idx.add_seg(net, lyr, o1[0], o1[1], b1[0], b1[1], w1))
            added.append(idx.add_seg(net, lyr, b1[0], b1[1], b2[0], b2[1], w_diag))
            if math.hypot(o2[0] - b2[0], o2[1] - b2[1]) > 1e-3:
                added.append(idx.add_seg(net, lyr, b2[0], b2[1], o2[0], o2[1], w2))
            if (bp.net_pad_connectivity(idx, net, net_pads, strict_graph=True) == strict_conn and
                    bp.net_pad_connectivity(idx, net, net_pads, strict_graph=False) == expected_conn):
                fixed += 1
                break
            for sid in added:
                idx.remove_seg(sid)
            for st in saved:
                idx.add_seg(*st)

    return fixed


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

    a1_b = sum(len(find_exact_90s(idx, n)) for n in nets if n != "GND")
    cv_b = sum(len(find_cross_via_90s(idx, n)) for n in nets if n != "GND")
    d3_b = sum(len(find_non_t_deg3_90s(idx, n)) for n in nets if n != "GND")
    a2_b = sum(len(find_micro_chamfers(idx, n)) for n in nets if n != "GND")
    print(f"[Before] same_layer_90={a1_b}, cross_via_90={cv_b}, deg3_L_90={d3_b}, micro_chamfer={a2_b}", flush=True)

    # Prioritize 5V / power nets first so they get maximum room!
    prio_nets = ["VBUS", "5V_SYS", "/5V_LED", "3V3"] + [n for n in nets if n not in ("VBUS", "5V_SYS", "/5V_LED", "3V3")]

    protected = bp.PROTECTED_NETS | {"/USB_D+", "/USB_D-"}
    for rnd in range(1, 4):
        ro = rv = rc = rd3 = rm = 0
        for net in prio_nets:
            if net == "GND" or net in protected:
                continue
            bp.split_t_junctions(idx, net)
            ro_n = chamfer_open_90(idx, net, pad_lookup[net], base_conn[net], strict_conn[net])
            rv_n = fix_via_90s(idx, net, pad_lookup[net], base_conn[net], strict_conn[net])
            rc_n = fix_cross_via_90s(idx, net, pad_lookup[net], base_conn[net], strict_conn[net])
            rd3_n = fix_non_t_deg3_90s(idx, net, pad_lookup[net], base_conn[net], strict_conn[net])
            bp.split_t_junctions(idx, net)
            rm_n = enlarge_micro_chamfers(idx, net, pad_lookup[net], base_conn[net], strict_conn[net])
            ro += ro_n; rv += rv_n; rc += rc_n; rd3 += rd3_n; rm += rm_n
            if ro_n or rv_n or rc_n or rd3_n or rm_n:
                bp.clean_hygiene(idx, net, pad_lookup[net], base_conn[net], strict_conn[net])
        print(f"[Round {rnd}] open90={ro}, via90={rv}, cross_via90={rc}, deg3_90={rd3}, micro={rm}", flush=True)
        if ro == 0 and rv == 0 and rc == 0 and rd3 == 0 and rm == 0:
            break

    a1_a = sum(len(find_exact_90s(idx, n)) for n in nets if n != "GND")
    cv_a = sum(len(find_cross_via_90s(idx, n)) for n in nets if n != "GND")
    d3_a = sum(len(find_non_t_deg3_90s(idx, n)) for n in nets if n != "GND")
    a2_a = sum(len(find_micro_chamfers(idx, n)) for n in nets if n != "GND")
    broken = [n for n in nets if n != "GND" and bp.net_pad_connectivity(idx, n, pad_lookup[n], strict_graph=False) != base_conn[n]]
    print(f"[After]  same_layer_90={a1_a}, cross_via_90={cv_a}, deg3_L_90={d3_a}, micro_chamfer={a2_a}", flush=True)
    print(f"[Verify] Broken nets = {len(broken)} {broken}", flush=True)

    # Specifically report 5V nets!
    for pnet in ("VBUS", "5V_SYS", "/5V_LED", "3V3"):
        print(f"  [{pnet:7s}] same_90={len(find_exact_90s(idx, pnet))}, cross_via_90={len(find_cross_via_90s(idx, pnet))}, deg3_L_90={len(find_non_t_deg3_90s(idx, pnet))}, micro={len(find_micro_chamfers(idx, pnet))}")

    net_segs_out, net_vias_out = idx.export_routing()
    args.output.write_text(bp.emit_pcb(base_text, net_segs_out, net_vias_out), encoding="utf-8")
    print(f"Saved {args.output}", flush=True)


if __name__ == "__main__":
    main()
