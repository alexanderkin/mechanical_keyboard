"""Comprehensive 90-Degree Eliminator (Stage 2 Complete) for kb60_revA.

Eliminates ALL remaining 90-degree geometry across EVERY category without creating
acute (<90 deg) angles, duplicate tracks, or DRC violations:
  1. Fixes off-center copper-overlap 90-deg contacts (e.g., 3V3 B.Cu 77.4,76.6) and
     ugly pad-adjacent corners (5V_SYS B.Cu 23.5,37.1, 3V3 B.Cu 117.3,77.3).
  2. Converts ALL 90-deg T-junctions, micro-knot 90-deg T-junctions, deg=3 [90,135,135]
     L-corners (including near vias), deg=3 [45,90,135] acute+90 corners, and deg=3
     via-stub micro-chamfers into smooth obtuse 120-deg/120-deg/120-deg Fermat-Torricelli
     Y-junctions (ALL angles strictly >= 103 deg: ZERO 90-deg, ZERO acute!).
  3. Fixes remaining deg=2 90-deg jogs, 90-deg V-dips on vias, and tiny micro-chamfers.
  4. Eliminates remaining cross-via 90-deg turns (sliding via or bending one layer in-place
     without moving the via).

Usage:
    python tools/eliminate_all_90s.py [--input PATH] [--output PATH]
"""
import argparse
import math
import sys
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import beautify_pcb as bp
import fix_right_angles as fr


# =============================================================================
# Geometry & Regression-Guard Helpers
# =============================================================================

def fermat_point(a, b, c):
    """Return exact Fermat-Torricelli point Q of triangle (a, b, c) if all 3 triangle
    angles < 116 deg (guarantees 120/120/120 deg at Q!). Returns None otherwise."""
    ang_a = bp.interior_angle(b[0], b[1], a[0], a[1], c[0], c[1])
    ang_b = bp.interior_angle(a[0], a[1], b[0], b[1], c[0], c[1])
    ang_c = bp.interior_angle(a[0], a[1], c[0], c[1], b[0], b[1])
    if max(ang_a, ang_b, ang_c) >= 116.0:
        return None
    qx = (a[0] + b[0] + c[0]) / 3.0
    qy = (a[1] + b[1] + c[1]) / 3.0
    for _ in range(40):
        wx = wy = wsum = 0.0
        for px, py in (a, b, c):
            d = math.hypot(qx - px, qy - py)
            if d < 1e-7:
                return None
            w = 1.0 / d
            wx += px * w
            wy += py * w
            wsum += w
        nx, ny = wx / wsum, wy / wsum
        if math.hypot(nx - qx, ny - qy) < 1e-7:
            qx, qy = nx, ny
            break
        qx, qy = nx, ny
    q = (round(qx, 4), round(qy, 4))
    if any(math.hypot(q[0] - p[0], q[1] - p[1]) < 0.025 for p in (a, b, c)):
        return None
    a1 = bp.interior_angle(a[0], a[1], q[0], q[1], b[0], b[1])
    a2 = bp.interior_angle(b[0], b[1], q[0], q[1], c[0], c[1])
    a3 = bp.interior_angle(c[0], c[1], q[0], q[1], a[0], a[1])
    if min(a1, a2, a3) < 103.0:
        return None
    return q


def count_net_bad_angles(idx, net):
    """Return (acute_count, right_count) of pairwise same-layer vertex angles on `net`."""
    adj = bp.build_net_graph(idx, net)
    acute = 0
    right = 0
    for (lyr, p), ed in adj.items():
        if len(ed) < 2:
            continue
        for i in range(len(ed)):
            for j in range(i + 1, len(ed)):
                a = bp.interior_angle(ed[i][1][0], ed[i][1][1], p[0], p[1], ed[j][1][0], ed[j][1][1])
                if a < 82.0:
                    acute += 1
                elif 82.0 <= a <= 98.0:
                    right += 1
    return acute, right


def vertex_min_angle_ok(adj, lyr, pt, new_from, ignore_sids, min_ang=102.0):
    """Check that a new segment arriving at `pt` from `new_from` forms >= `min_ang`
    with EVERY remaining non-ignored edge at `(lyr, pt)`."""
    for sid, nb, _ in adj.get((lyr, pt), []):
        if sid in ignore_sids:
            continue
        if math.hypot(nb[0] - pt[0], nb[1] - pt[1]) < 1e-5:
            continue
        ang = bp.interior_angle(new_from[0], new_from[1], pt[0], pt[1], nb[0], nb[1])
        if ang < min_ang:
            return False
    return True


def find_90_t_junctions(idx, net):
    """Find all vertices (deg >= 3) where a ~180 deg trunk meets a ~90 deg branch."""
    adj = bp.build_net_graph(idx, net)
    res = []
    for (lyr, p), ed in adj.items():
        if len(ed) < 3:
            continue
        found_t = False
        for i in range(len(ed)):
            for j in range(i + 1, len(ed)):
                if bp.interior_angle(ed[i][1][0], ed[i][1][1], p[0], p[1], ed[j][1][0], ed[j][1][1]) > 172.0:
                    for k in range(len(ed)):
                        if k in (i, j):
                            continue
                        a1 = bp.interior_angle(ed[i][1][0], ed[i][1][1], p[0], p[1], ed[k][1][0], ed[k][1][1])
                        a2 = bp.interior_angle(ed[j][1][0], ed[j][1][1], p[0], p[1], ed[k][1][0], ed[k][1][1])
                        if 82.0 <= a1 <= 98.0 and 82.0 <= a2 <= 98.0:
                            res.append((lyr, p, ed[i], ed[j], ed[k]))
                            found_t = True
                            break
                if found_t:
                    break
            if found_t:
                break
    return res


def find_all_3way_90_seeds(idx, net):
    """Find all vertices on `net` that participate in ANY same-layer 90-deg angle
    (direct deg>=3 90-deg pair OR 1-2 short-hop visual 90-deg around a deg>=3 junction)."""
    adj = bp.build_net_graph(idx, net)
    by_lyr = defaultdict(dict)
    for (lyr, p), ed in adj.items():
        by_lyr[lyr][p] = ed

    seeds = []
    for lyr, g in by_lyr.items():
        # 1. Direct deg>=3 vertices with any pair in 82..98 deg
        for p, ed in g.items():
            if len(ed) >= 3:
                has_90 = False
                for i in range(len(ed)):
                    for j in range(i + 1, len(ed)):
                        a = bp.interior_angle(ed[i][1][0], ed[i][1][1], p[0], p[1], ed[j][1][0], ed[j][1][1])
                        if 82.0 <= a <= 98.0:
                            has_90 = True
                            break
                    if has_90:
                        break
                if has_90:
                    seeds.append((lyr, p))
        # 2. Micro-hop visual 90-deg clusters near deg>=3 vertices
        for p, ed in g.items():
            if len(ed) < 3:
                continue
            if any(l == lyr and math.hypot(sp[0] - p[0], sp[1] - p[1]) < 0.35 for l, sp in seeds):
                continue
            # Check macro edges reachable within <= 0.22 mm micro-hops
            reached = {p: (0.0, [])}
            frontier = [(p, 0.0, [])]
            for _ in range(2):
                nf = []
                for cur, dsum, used in frontier:
                    for sid, q, w in g.get(cur, []):
                        if sid in used:
                            continue
                        L = math.hypot(q[0] - cur[0], q[1] - cur[1])
                        if L <= max(0.22, w * 0.6):
                            if q not in reached or dsum + L < reached[q][0]:
                                reached[q] = (dsum + L, used + [sid])
                                nf.append((q, dsum + L, used + [sid]))
                frontier = nf
            m_edges = []
            for rp, (dsum, used) in reached.items():
                for sid, q, w in g.get(rp, []):
                    if sid in used:
                        continue
                    L = math.hypot(q[0] - rp[0], q[1] - rp[1])
                    if L >= 0.25:
                        m_edges.append((sid, (q[0] - rp[0]) / L, (q[1] - rp[1]) / L))
            found = False
            for i in range(len(m_edges)):
                for j in range(i + 1, len(m_edges)):
                    if m_edges[i][0] == m_edges[j][0]:
                        continue
                    dot = max(-1.0, min(1.0, m_edges[i][1] * m_edges[j][1] + m_edges[i][2] * m_edges[j][2]))
                    if 82.0 <= math.degrees(math.acos(dot)) <= 98.0:
                        found = True
                        break
                if found:
                    break
            if found:
                seeds.append((lyr, p))
    return seeds


# =============================================================================
# Solver 1: Unified 3-Way Fermat-Torricelli 120-deg Y-Junction Eliminator
# =============================================================================

def convert_90_t_to_120_y(idx, net, net_pads, expected_conn, strict_conn):
    """Fast symmetric 120-deg Y converter for clean 90-deg T-junctions."""
    fixed = 0
    via_coords = [(idx.vias[v][1], idx.vias[v][2]) for v in idx.net_via_ids[net]]

    for _ in range(5):
        items = find_90_t_junctions(idx, net)
        if not items:
            break
        did = False
        for lyr, p, ei, ej, ek in items:
            si, pa, wi = ei
            sj, pb, wj = ej
            sk, pc, wk = ek
            if si not in idx.segs or sj not in idx.segs or sk not in idx.segs:
                continue
            on_via = bp.pt_hits_same_net_via(p[0], p[1], via_coords, tol=0.05)

            dax, day = pa[0] - p[0], pa[1] - p[1]
            dbx, dby = pb[0] - p[0], pb[1] - p[1]
            dcx, dcy = pc[0] - p[0], pc[1] - p[1]
            la, lb, lc = math.hypot(dax, day), math.hypot(dbx, dby), math.hypot(dcx, dcy)
            if la < 0.08 or lb < 0.08 or lc < 0.08:
                continue
            uax, uay = dax / la, day / la
            ubx, uby = dbx / lb, dby / lb
            ucx, ucy = dcx / lc, dcy / lc
            ign = {si, sj, sk}

            if on_via:
                vid_at_p = None
                for vid in idx.net_via_ids[net]:
                    _, vx, vy = idx.vias[vid]
                    if math.hypot(vx - p[0], vy - p[1]) <= 0.05:
                        vid_at_p = vid
                        break
                if vid_at_p is None:
                    continue
                other_lyr = bp.L_IN1 if lyr == bp.L_BCU else bp.L_BCU
                adj_cur = bp.build_net_graph(idx, net)
                other_ed = adj_cur.get((other_lyr, p), [])
                if len(other_ed) > 1 or bp.pt_hits_same_net_pad(p[0], p[1], bp.L_BCU, net_pads, tol=0.05):
                    continue
            else:
                vid_at_p = None
                other_ed = []
                other_lyr = bp.L_IN1 if lyr == bp.L_BCU else bp.L_BCU

            solved = False
            for h_try in (0.45, 0.35, 0.28, 0.22, 0.16, 0.12, 0.09):
                h = min(h_try, lc * 0.90)
                if h < 0.06:
                    continue
                for ratio in (1.732, 1.45, 1.25, 2.10):
                    da = min(h * ratio, la * 0.92)
                    db = min(h * ratio, lb * 0.92)
                    px_n = round(p[0] + ucx * h, 4)
                    py_n = round(p[1] + ucy * h, 4)
                    a1 = (round(p[0] + uax * da, 4), round(p[1] + uay * da, 4))
                    b1 = (round(p[0] + ubx * db, 4), round(p[1] + uby * db, 4))
                    ang_ab = bp.interior_angle(a1[0], a1[1], px_n, py_n, b1[0], b1[1])
                    ang_ac = bp.interior_angle(a1[0], a1[1], px_n, py_n, pc[0], pc[1])
                    ang_bc = bp.interior_angle(b1[0], b1[1], px_n, py_n, pc[0], pc[1])
                    if min(ang_ab, ang_ac, ang_bc) < 102.0:
                        continue
                    if math.hypot(pa[0] - a1[0], pa[1] - a1[1]) > 1e-3:
                        if bp.interior_angle(pa[0], pa[1], a1[0], a1[1], px_n, py_n) < 120.0:
                            continue
                    if math.hypot(pb[0] - b1[0], pb[1] - b1[1]) > 1e-3:
                        if bp.interior_angle(pb[0], pb[1], b1[0], b1[1], px_n, py_n) < 120.0:
                            continue

                    ign_all = set(ign)
                    if vid_at_p is not None and other_ed:
                        ign_all.add(other_ed[0][0])

                    if vid_at_p is not None:
                        if not idx.via_is_clear(net, px_n, py_n, ignore_sids=ign_all, ignore_vids=(vid_at_p,)):
                            continue

                    if not (idx.seg_is_clear(net, lyr, a1[0], a1[1], px_n, py_n, max(wi, wk), ignore_sids=ign_all, ignore_vids=((vid_at_p,) if vid_at_p else ()), check_self=True) and
                            idx.seg_is_clear(net, lyr, b1[0], b1[1], px_n, py_n, max(wj, wk), ignore_sids=ign_all, ignore_vids=((vid_at_p,) if vid_at_p else ()), check_self=True)):
                        continue

                    other_cand = None
                    if vid_at_p is not None and other_ed:
                        osid, op, ow = other_ed[0]
                        if idx.seg_is_clear(net, other_lyr, px_n, py_n, op[0], op[1], ow, ignore_sids=ign_all, ignore_vids=(vid_at_p,), check_self=True):
                            other_cand = (osid, op, ow)
                        else:
                            continue

                    saved_segs = [idx.segs[si], idx.segs[sj], idx.segs[sk]]
                    if other_cand:
                        saved_segs.append(idx.segs[other_cand[0]])
                    saved_via = idx.vias[vid_at_p] if vid_at_p is not None else None

                    idx.remove_seg(si)
                    idx.remove_seg(sj)
                    idx.remove_seg(sk)
                    if other_cand:
                        idx.remove_seg(other_cand[0])
                    if vid_at_p is not None:
                        idx.remove_via(vid_at_p)
                        new_vid = idx.add_via(net, px_n, py_n)
                    else:
                        new_vid = None

                    added = []
                    if math.hypot(pa[0] - a1[0], pa[1] - a1[1]) > 1e-3:
                        added.append(idx.add_seg(net, lyr, pa[0], pa[1], a1[0], a1[1], wi))
                    added.append(idx.add_seg(net, lyr, a1[0], a1[1], px_n, py_n, max(wi, wk)))
                    if math.hypot(pb[0] - b1[0], pb[1] - b1[1]) > 1e-3:
                        added.append(idx.add_seg(net, lyr, pb[0], pb[1], b1[0], b1[1], wj))
                    added.append(idx.add_seg(net, lyr, b1[0], b1[1], px_n, py_n, max(wj, wk)))
                    if math.hypot(pc[0] - px_n, pc[1] - py_n) > 1e-3:
                        added.append(idx.add_seg(net, lyr, px_n, py_n, pc[0], pc[1], wk))
                    if other_cand:
                        added.append(idx.add_seg(net, other_lyr, px_n, py_n, other_cand[1][0], other_cand[1][1], other_cand[2]))

                    if (bp.net_pad_connectivity(idx, net, net_pads, strict_graph=True) == strict_conn and
                            bp.net_pad_connectivity(idx, net, net_pads, strict_graph=False) == expected_conn):
                        fixed += 1
                        solved = True
                        did = True
                        break
                    else:
                        for sid in added:
                            idx.remove_seg(sid)
                        if new_vid is not None:
                            idx.remove_via(new_vid)
                            vid_at_p = idx.add_via(*saved_via)
                        for st in saved_segs:
                            idx.add_seg(*st)
                if solved:
                    break
            if did:
                break
        if not did:
            break
    return fixed


def _extract_knot_and_rays(idx, net, lyr, seed, max_micro_len, via_coords, net_pads):
    """Flood-fill micro-segments (L <= max_micro_len) around `seed` to collapse a tiny
    junction knot into its internal edges, internal vias, and outgoing boundary rays."""
    adj = bp.build_net_graph(idx, net)
    g = {p: ed for (l, p), ed in adj.items() if l == lyr}
    if seed not in g:
        return None

    knot_nodes = {seed}
    internal_sids = set()
    queue = [seed]
    while queue:
        u = queue.pop(0)
        for sid, v, w in g.get(u, []):
            if sid in internal_sids:
                continue
            L = math.hypot(v[0] - u[0], v[1] - u[1])
            if L <= max_micro_len and len(knot_nodes) < 12:
                # Don't swallow a pad center if we'd merge two distinct pads
                internal_sids.add(sid)
                if v not in knot_nodes:
                    knot_nodes.add(v)
                    queue.append(v)

    # Also add any edge whose BOTH endpoints are in knot_nodes
    for u in knot_nodes:
        for sid, v, w in g.get(u, []):
            if v in knot_nodes:
                internal_sids.add(sid)

    # Boundary rays: edges with u in knot_nodes and v NOT in knot_nodes
    rays = []
    for u in knot_nodes:
        for sid, v, w in g.get(u, []):
            if sid not in internal_sids:
                rays.append((sid, u, v, w))

    # Vias sitting on any knot node
    knot_vias = []
    for vx, vy in via_coords:
        if any(math.hypot(vx - u[0], vy - u[1]) <= 0.04 for u in knot_nodes):
            knot_vias.append((round(vx, 4), round(vy, 4)))

    # Pads sitting on any knot node
    knot_pads = []
    for u in knot_nodes:
        if bp.pt_hits_same_net_pad(u[0], u[1], lyr, net_pads, tol=0.02):
            knot_pads.append(u)

    return knot_nodes, internal_sids, rays, knot_vias, knot_pads, adj


def _try_commit_3way_y(idx, net, lyr, net_pads, expected_conn, strict_conn,
                       rm_sids_ref, anchors, q, w_y, adj, base_acute, base_right, allow_equal_right=False):
    """Try replacing `rm_sids_ref` (a mutable set) with a 3-way Y at `q` connecting `anchors`.
    Each anchor is (outer_pt, pullback_pt, seg_width, is_fixed_point).
    Updates `rm_sids_ref` in place if rolled back so subsequent tries use valid segment IDs.
    """
    ign = set(rm_sids_ref)
    # Check angles at Q
    pts = [a[1] for a in anchors]
    if any(math.hypot(q[0] - p[0], q[1] - p[1]) < 0.025 for p in pts):
        return False
    a01 = bp.interior_angle(pts[0][0], pts[0][1], q[0], q[1], pts[1][0], pts[1][1])
    a12 = bp.interior_angle(pts[1][0], pts[1][1], q[0], q[1], pts[2][0], pts[2][1])
    a20 = bp.interior_angle(pts[2][0], pts[2][1], q[0], q[1], pts[0][0], pts[0][1])
    if min(a01, a12, a20) < 102.0:
        return False

    # Check elbow angles and endpoint incident angles
    for outer_pt, pb_pt, sw, is_fixed in anchors:
        if not is_fixed and outer_pt is not None:
            rem_len = math.hypot(outer_pt[0] - pb_pt[0], outer_pt[1] - pb_pt[1])
            if rem_len > 1e-3:
                if bp.interior_angle(outer_pt[0], outer_pt[1], pb_pt[0], pb_pt[1], q[0], q[1]) < 110.0:
                    return False
            else:
                if not vertex_min_angle_ok(adj, lyr, outer_pt, q, ign, min_ang=102.0):
                    return False
        else:
            if not vertex_min_angle_ok(adj, lyr, pb_pt, q, ign, min_ang=102.0):
                return False

    # Check clearance of all new segments
    new_segs = []
    for outer_pt, pb_pt, sw, is_fixed in anchors:
        if not is_fixed and outer_pt is not None and math.hypot(outer_pt[0] - pb_pt[0], outer_pt[1] - pb_pt[1]) > 1e-3:
            new_segs.append((outer_pt, pb_pt, sw))
        new_segs.append((pb_pt, q, max(sw, w_y)))

    for p1, p2, sw in new_segs:
        if not idx.seg_is_clear(net, lyr, p1[0], p1[1], p2[0], p2[1], sw, ignore_sids=ign, check_self=True):
            return False

    # Tentatively apply
    saved = [idx.segs[s] for s in rm_sids_ref]
    for s in list(rm_sids_ref):
        idx.remove_seg(s)
    added = [idx.add_seg(net, lyr, p1[0], p1[1], p2[0], p2[1], sw) for p1, p2, sw in new_segs]

    ok = (bp.net_pad_connectivity(idx, net, net_pads, strict_graph=True) == strict_conn and
          bp.net_pad_connectivity(idx, net, net_pads, strict_graph=False) == expected_conn)
    if ok:
        new_acute, new_right = count_net_bad_angles(idx, net)
        if new_acute > base_acute or (new_right > base_right if allow_equal_right else new_right >= base_right):
            ok = False

    if ok:
        return True

    for sid in added:
        idx.remove_seg(sid)
    rm_sids_ref.clear()
    for st in saved:
        rm_sids_ref.add(idx.add_seg(*st))
    return False


def eliminate_3way_90_clusters(idx, net, net_pads, expected_conn, strict_conn):
    """Unified solver for ALL 3-way 90-deg clusters:
      - micro-knot 90_T (0.01-0.18 mm legs)
      - deg=3 [90, 135, 135] L-corners (including near vias, e.g. /COL10 B.Cu 197.9,75.7)
      - deg=3 [45, 90, 135] acute+90 corners (e.g. /LED_SW10, 5V_SYS 23.6,18.8, 3V3 111.1,76.8)
      - deg=3 via-stub + micro-chamfer (e.g. /LED_SW4 In1.Cu 147.6,22.4, /COL3 In1.Cu 99.5,74.3)
    """
    fixed = 0
    via_coords = [(idx.vias[v][1], idx.vias[v][2]) for v in idx.net_via_ids[net]]

    for _ in range(12):
        seeds = find_all_3way_90_seeds(idx, net)
        if not seeds:
            break
        did = False
        for lyr, seed in seeds:
            base_acute, base_right = count_net_bad_angles(idx, net)
            solved = False

            # Try collapsing micro-knots FIRST (largest threshold down to 0.0) so we produce
            # generous, crisp 0.4-1.0mm 120-deg Y-junctions instead of microscopic mini-Ys!
            for micro_thr in (0.18, 0.14, 0.09, 0.04, 0.0):
                ext = _extract_knot_and_rays(idx, net, lyr, seed, micro_thr, via_coords, net_pads)
                if ext is None:
                    continue
                knot_nodes, internal_sids, rays, knot_vias, knot_pads, adj = ext
                if len(knot_pads) > 0:
                    # Don't erase copper directly inside a pad unless single-vertex
                    if micro_thr > 0.0:
                        continue

                # Case A: 2 boundary rays + 1 fixed via inside the knot!
                # First try direct smooth pass-through A1 -> V -> B1 if angle >= 115 deg!
                if len(rays) == 2 and len(knot_vias) == 1 and len(knot_pads) == 0:
                    vp = knot_vias[0]
                    rm_sids = internal_sids | {r[0] for r in rays}
                    w_y = max(r[3] for r in rays)
                    # Ray geometry
                    r_info = []
                    for sid, u, v, w in rays:
                        dx, dy = v[0] - u[0], v[1] - u[1]
                        L = math.hypot(dx, dy)
                        if L < 0.03:
                            break
                        r_info.append((sid, u, v, w, L, dx / L, dy / L))
                    if len(r_info) == 2:
                        # Subcase A1: Direct obtuse pass-through A1 -> V -> B1 (no T-junction at all!)
                        for d_try in (0.60, 0.45, 0.35, 0.25, 0.18):
                            pts_ab = []
                            ok_ab = True
                            for sid, u, v, w, L, ux, uy in r_info:
                                d = min(d_try, L * 0.90)
                                p1 = (round(u[0] + ux * d, 4), round(u[1] + uy * d, 4))
                                if math.hypot(p1[0] - vp[0], p1[1] - vp[1]) < 0.04:
                                    ok_ab = False
                                    break
                                if math.hypot(v[0] - p1[0], v[1] - p1[1]) > 1e-3:
                                    if bp.interior_angle(v[0], v[1], p1[0], p1[1], vp[0], vp[1]) < 120.0:
                                        ok_ab = False
                                        break
                                pts_ab.append((v, p1, w))
                            if not ok_ab:
                                continue
                            ang_v = bp.interior_angle(pts_ab[0][1][0], pts_ab[0][1][1], vp[0], vp[1], pts_ab[1][1][0], pts_ab[1][1][1])
                            if ang_v >= 122.0:
                                new_segs = []
                                for v_out, p1, w in pts_ab:
                                    if math.hypot(v_out[0] - p1[0], v_out[1] - p1[1]) > 1e-3:
                                        new_segs.append((v_out, p1, w))
                                    new_segs.append((p1, vp, max(w, w_y)))
                                if all(idx.seg_is_clear(net, lyr, a[0], a[1], b[0], b[1], w, ignore_sids=rm_sids, check_self=True)
                                       for a, b, w in new_segs):
                                    saved = [idx.segs[s] for s in rm_sids]
                                    for s in rm_sids:
                                        idx.remove_seg(s)
                                    added = [idx.add_seg(net, lyr, a[0], a[1], b[0], b[1], w) for a, b, w in new_segs]
                                    na, nr = count_net_bad_angles(idx, net)
                                    if (bp.net_pad_connectivity(idx, net, net_pads, strict_graph=True) == strict_conn and
                                            bp.net_pad_connectivity(idx, net, net_pads, strict_graph=False) == expected_conn and
                                            na <= base_acute and nr < base_right):
                                        fixed += 1
                                        solved = True
                                        did = True
                                        break
                                    for s in added:
                                        idx.remove_seg(s)
                                    rm_sids = {idx.add_seg(*st) for st in saved}
                        if solved:
                            break

                        # Subcase A2: 3-way Fermat Y with anchors (A1, B1, V)!
                        for da_try, db_try in (
                            (0.90, 0.90), (0.70, 0.70), (0.55, 0.55), (0.45, 0.45),
                            (0.35, 0.35), (0.28, 0.28), (0.22, 0.22), (0.16, 0.16),
                            (0.80, 0.40), (0.40, 0.80), (0.60, 0.30), (0.30, 0.60),
                        ):
                            (_, u0, v0, w0, L0, ux0, uy0) = r_info[0]
                            (_, u1, v1, w1, L1, ux1, uy1) = r_info[1]
                            d0 = min(da_try, L0 * 0.92)
                            d1 = min(db_try, L1 * 0.92)
                            a1 = (round(u0[0] + ux0 * d0, 4), round(u0[1] + uy0 * d0, 4))
                            b1 = (round(u1[0] + ux1 * d1, 4), round(u1[1] + uy1 * d1, 4))
                            q = fermat_point(a1, b1, vp)
                            if q is None:
                                continue
                            anchors = [(v0, a1, w0, False), (v1, b1, w1, False), (None, vp, w_y, True)]
                            if _try_commit_3way_y(idx, net, lyr, net_pads, expected_conn, strict_conn,
                                                  rm_sids, anchors, q, w_y, adj, base_acute, base_right,
                                                  allow_equal_right=(micro_thr > 0.0)):
                                fixed += 1
                                solved = True
                                did = True
                                break
                        if solved:
                            break

                # Case B: 3 boundary rays (no via inside the knot!)
                if len(rays) == 3 and len(knot_vias) == 0 and len(knot_pads) == 0:
                    rm_sids = internal_sids | {r[0] for r in rays}
                    w_y = max(r[3] for r in rays)
                    r_info = []
                    for sid, u, v, w in rays:
                        dx, dy = v[0] - u[0], v[1] - u[1]
                        L = math.hypot(dx, dy)
                        if L < 0.025:
                            break
                        # Check if v is a fixed via/pad endpoint on a short stub
                        is_via_end = bp.pt_hits_same_net_via(v[0], v[1], via_coords, tol=0.04)
                        is_pad_end = bp.pt_hits_same_net_pad(v[0], v[1], lyr, net_pads, tol=0.04)
                        r_info.append((sid, u, v, w, L, dx / L, dy / L, is_via_end or is_pad_end))
                    if len(r_info) != 3:
                        continue

                    # Generate pullback schedules (equal + asymmetric for [45, 90, 135] & tight legs!)
                    schedules = [
                        (1.10, 1.10, 1.10), (0.85, 0.85, 0.85), (0.65, 0.65, 0.65),
                        (0.50, 0.50, 0.50), (0.38, 0.38, 0.38), (0.28, 0.28, 0.28),
                        (0.20, 0.20, 0.20), (0.14, 0.14, 0.14),
                        (0.90, 0.90, 0.35), (0.90, 0.35, 0.90), (0.35, 0.90, 0.90),
                        (0.65, 0.65, 0.25), (0.65, 0.25, 0.65), (0.25, 0.65, 0.65),
                        (1.20, 0.55, 0.55), (0.55, 1.20, 0.55), (0.55, 0.55, 1.20),
                        (0.45, 0.45, 0.15), (0.45, 0.15, 0.45), (0.15, 0.45, 0.45),
                        (0.30, 0.80, 0.80), (0.80, 0.30, 0.80), (0.80, 0.80, 0.30),
                    ]
                    for ds in schedules:
                        anchors = []
                        pts = []
                        for k in range(3):
                            sid, u, v, w, L, ux, uy, is_end = r_info[k]
                            if is_end and L <= max(ds[k], 0.35):
                                # Anchor directly at the via/pad!
                                p1 = v
                                anchors.append((v, p1, w, True))
                            else:
                                d = min(ds[k], L * 0.92)
                                if d < 0.04:
                                    p1 = v
                                    anchors.append((v, p1, w, True))
                                else:
                                    p1 = (round(u[0] + ux * d, 4), round(u[1] + uy * d, 4))
                                    anchors.append((v, p1, w, False))
                            pts.append(p1)

                        # Candidate Qs: exact Fermat point first, then gentle nearby obtuse points
                        q_cands = []
                        qf = fermat_point(pts[0], pts[1], pts[2])
                        if qf is not None:
                            q_cands.append(qf)
                        # Centroid & slight shifts as backup if Fermat point is blocked by clearance
                        cx = (pts[0][0] + pts[1][0] + pts[2][0]) / 3.0
                        cy = (pts[0][1] + pts[1][1] + pts[2][1]) / 3.0
                        q_cands.append((round(cx, 4), round(cy, 4)))
                        if qf is not None:
                            for ox, oy in ((0.06, 0), (-0.06, 0), (0, 0.06), (0, -0.06),
                                           (0.05, 0.05), (-0.05, 0.05), (0.05, -0.05), (-0.05, -0.05)):
                                q_cands.append((round(qf[0] + ox, 4), round(qf[1] + oy, 4)))

                        for q in q_cands:
                            if _try_commit_3way_y(idx, net, lyr, net_pads, expected_conn, strict_conn,
                                                  rm_sids, anchors, q, w_y, adj, base_acute, base_right,
                                                  allow_equal_right=(micro_thr > 0.0)):
                                fixed += 1
                                solved = True
                                did = True
                                break
                        if solved:
                            break
                    if solved:
                        break
            if did:
                break
        if not did:
            break
    return fixed


# =============================================================================
# Solver 2: Deg=2 90-deg Jogs, Via V-Dips & Tiny Micro-Chamfer Enlarger
# =============================================================================

def fix_deg2_and_micro_90s(idx, net, net_pads, expected_conn, strict_conn):
    """Eliminate remaining deg=2 90-deg staircases, 90-deg V-dips on vias (e.g. /LED_SW8 205.9,59.7),
    and tiny deg=2 micro-chamfers (< max(0.32, w*0.9)) between ~90-deg macro legs."""
    fixed = 0
    via_coords = [(idx.vias[v][1], idx.vias[v][2]) for v in idx.net_via_ids[net]]

    # Part A: Collapse short 2-3 segment deg=2 staircase chains containing a 90-deg bend
    for _ in range(5):
        adj = bp.build_net_graph(idx, net)
        did = False
        for (lyr, p), ed in list(adj.items()):
            if len(ed) != 2:
                continue
            (s1, a, w1), (s2, c, w2) = ed
            if s1 not in idx.segs or s2 not in idx.segs:
                continue
            ang = bp.interior_angle(a[0], a[1], p[0], p[1], c[0], c[1])
            if not (82.0 <= ang <= 98.0):
                continue

            # Walk short deg=2 chain up to 0.25 mm on each side (not crossing vias/pads)
            def walk_short(start_pt, first_sid, first_nb):
                chain_sids = [first_sid]
                cur = first_nb
                prev = start_pt
                for _ in range(3):
                    if bp.pt_hits_same_net_via(cur[0], cur[1], via_coords, tol=0.04):
                        break
                    if bp.pt_hits_same_net_pad(cur[0], cur[1], lyr, net_pads, tol=0.04):
                        break
                    ced = adj.get((lyr, cur), [])
                    if len(ced) != 2:
                        break
                    nxt = ced[0] if ced[0][0] != chain_sids[-1] else ced[1]
                    L_cur = math.hypot(cur[0] - prev[0], cur[1] - prev[1])
                    if L_cur > 0.22:
                        break
                    chain_sids.append(nxt[0])
                    prev, cur = cur, nxt[1]
                return chain_sids, prev, cur

            # First try direct chamfer / V-dip flattening ON a via (e.g. /LED_SW8 205.9,59.7)!
            on_via = bp.pt_hits_same_net_via(p[0], p[1], via_coords, tol=0.04)
            if on_via:
                l1 = math.hypot(a[0] - p[0], a[1] - p[1])
                l2 = math.hypot(c[0] - p[0], c[1] - p[1])
                if l1 >= 0.30 and l2 >= 0.30:
                    # Flatten the V-dip at P into a tangent line perpendicular to the angle bisector!
                    u1x, u1y = (a[0] - p[0]) / l1, (a[1] - p[1]) / l1
                    u2x, u2y = (c[0] - p[0]) / l2, (c[1] - p[1]) / l2
                    # Tangent unit vector perpendicular to bisector (u1+u2): u1 - u2 normalized!
                    tx, ty = u1x - u2x, u1y - u2y
                    tl = math.hypot(tx, ty)
                    if tl > 1e-6:
                        tx, ty = tx / tl, ty / tl
                        # Check outer continuations at a and c so we can extend past a/c along the outer trunks!
                        ed_a = adj.get((lyr, a), [])
                        ed_c = adj.get((lyr, c), [])
                        if len(ed_a) == 2 and len(ed_c) == 2:
                            ea_out = ed_a[0] if ed_a[0][0] != s1 else ed_a[1]
                            ec_out = ed_c[0] if ed_c[0][0] != s2 else ed_c[1]
                            sa_out, pa_out, wa_out = ea_out
                            sc_out, pc_out, wc_out = ec_out
                            la_out = math.hypot(pa_out[0] - a[0], pa_out[1] - a[1])
                            lc_out = math.hypot(pc_out[0] - c[0], pc_out[1] - c[1])
                            ua_ox, ua_oy = (pa_out[0] - a[0]) / la_out, (pa_out[1] - a[1]) / la_out
                            uc_ox, uc_oy = (pc_out[0] - c[0]) / lc_out, (pc_out[1] - c[1]) / lc_out
                            # Shift the two diagonal walls outward by `s` so P sits in the middle of a 2*s flat!
                            base_acute, base_right = count_net_bad_angles(idx, net)
                            for s_half in (0.35, 0.28, 0.22, 0.18):
                                if s_half > min(la_out, lc_out) * 0.80:
                                    continue
                                p_left = (round(p[0] + tx * s_half, 4), round(p[1] + ty * s_half, 4))
                                p_right = (round(p[0] - tx * s_half, 4), round(p[1] - ty * s_half, 4))
                                a_shift = (round(a[0] + ua_ox * s_half, 4), round(a[1] + ua_oy * s_half, 4))
                                c_shift = (round(c[0] + uc_ox * s_half, 4), round(c[1] + uc_oy * s_half, 4))
                                # Check angles >= 120 deg
                                if (bp.interior_angle(pa_out[0], pa_out[1], a_shift[0], a_shift[1], p_left[0], p_left[1]) < 120.0 or
                                        bp.interior_angle(a_shift[0], a_shift[1], p_left[0], p_left[1], p[0], p[1]) < 120.0 or
                                        bp.interior_angle(p[0], p[1], p_right[0], p_right[1], c_shift[0], c_shift[1]) < 120.0 or
                                        bp.interior_angle(p_right[0], p_right[1], c_shift[0], c_shift[1], pc_out[0], pc_out[1]) < 120.0):
                                    continue
                                rm_s = {s1, s2, sa_out, sc_out}
                                w_m = max(w1, w2)
                                c_segs = [
                                    (pa_out, a_shift, wa_out),
                                    (a_shift, p_left, w1),
                                    (p_left, p, w_m),
                                    (p, p_right, w_m),
                                    (p_right, c_shift, w2),
                                    (c_shift, pc_out, wc_out),
                                ]
                                if all(idx.seg_is_clear(net, lyr, x[0], x[1], y[0], y[1], ww, ignore_sids=rm_s, check_self=True)
                                       for x, y, ww in c_segs):
                                    saved = [idx.segs[s] for s in rm_s]
                                    for s in rm_s:
                                        idx.remove_seg(s)
                                    added = [idx.add_seg(net, lyr, x[0], x[1], y[0], y[1], ww) for x, y, ww in c_segs]
                                    na, nr = count_net_bad_angles(idx, net)
                                    if (bp.net_pad_connectivity(idx, net, net_pads, strict_graph=True) == strict_conn and
                                            bp.net_pad_connectivity(idx, net, net_pads, strict_graph=False) == expected_conn and
                                            na <= base_acute and nr < base_right):
                                        fixed += 1
                                        did = True
                                        break
                                    for s in added:
                                        idx.remove_seg(s)
                                    rm_s = {idx.add_seg(*st) for st in saved}
                            if did:
                                break

            # Otherwise try collapsing the tiny staircase chain into a smooth direct diagonal!
            if not on_via and not bp.pt_hits_same_net_pad(p[0], p[1], lyr, net_pads, tol=0.04):
                cs1, prev1, end1 = walk_short(p, s1, a)
                cs2, prev2, end2 = walk_short(p, s2, c)
                rm_s = set(cs1) | set(cs2)
                l_end1 = math.hypot(end1[0] - prev1[0], end1[1] - prev1[1])
                l_end2 = math.hypot(end2[0] - prev2[0], end2[1] - prev2[1])
                if l_end1 < 0.03 or l_end2 < 0.03:
                    continue
                u1x, u1y = (end1[0] - prev1[0]) / l_end1, (end1[1] - prev1[1]) / l_end1
                u2x, u2y = (end2[0] - prev2[0]) / l_end2, (end2[1] - prev2[1]) / l_end2
                w_m = max(idx.segs[s][6] for s in rm_s)
                base_acute, base_right = count_net_bad_angles(idx, net)
                for d1_try, d2_try in (
                    (0.35, 0.35), (0.25, 0.25), (0.18, 0.18), (0.12, 0.12), (0.08, 0.08),
                    (0.35, 0.0), (0.0, 0.35), (0.20, 0.0), (0.0, 0.20), (0.0, 0.0),
                ):
                    p1 = prev1 if d1_try == 0.0 else (round(prev1[0] + u1x * min(d1_try, l_end1 * 0.85), 4),
                                                      round(prev1[1] + u1y * min(d1_try, l_end1 * 0.85), 4))
                    p2 = prev2 if d2_try == 0.0 else (round(prev2[0] + u2x * min(d2_try, l_end2 * 0.85), 4),
                                                      round(prev2[1] + u2y * min(d2_try, l_end2 * 0.85), 4))
                    # Check if prev1/prev2 is end1/end2 or intermediate
                    if math.hypot(p1[0] - p2[0], p1[1] - p2[1]) < 0.03:
                        continue
                    c_segs = []
                    if math.hypot(end1[0] - p1[0], end1[1] - p1[1]) > 1e-3:
                        if bp.interior_angle(end1[0], end1[1], p1[0], p1[1], p2[0], p2[1]) < 115.0:
                            continue
                        c_segs.append((end1, p1, w_m))
                    else:
                        if not vertex_min_angle_ok(adj, lyr, end1, p2, rm_s, min_ang=105.0):
                            continue
                    c_segs.append((p1, p2, w_m))
                    if math.hypot(end2[0] - p2[0], end2[1] - p2[1]) > 1e-3:
                        if bp.interior_angle(end2[0], end2[1], p2[0], p2[1], p1[0], p1[1]) < 115.0:
                            continue
                        c_segs.append((p2, end2, w_m))
                    else:
                        if not vertex_min_angle_ok(adj, lyr, end2, p1, rm_s, min_ang=105.0):
                            continue
                    if all(idx.seg_is_clear(net, lyr, x[0], x[1], y[0], y[1], ww, ignore_sids=rm_s, check_self=True)
                           for x, y, ww in c_segs):
                        saved = [idx.segs[s] for s in rm_s]
                        for s in rm_s:
                            idx.remove_seg(s)
                        added = [idx.add_seg(net, lyr, x[0], x[1], y[0], y[1], ww) for x, y, ww in c_segs]
                        na, nr = count_net_bad_angles(idx, net)
                        if (bp.net_pad_connectivity(idx, net, net_pads, strict_graph=True) == strict_conn and
                                bp.net_pad_connectivity(idx, net, net_pads, strict_graph=False) == expected_conn and
                                na <= base_acute and nr < base_right):
                            fixed += 1
                            did = True
                            break
                        for s in added:
                            idx.remove_seg(s)
                        rm_s = {idx.add_seg(*st) for st in saved}
                if did:
                    break
        if not did:
            break

    # Part B: Enlarge tiny deg=2 micro-chamfers (L < max(0.32, w*0.9)) between ~90-deg macro legs
    for _ in range(5):
        adj = bp.build_net_graph(idx, net)
        did = False
        for sid in list(idx.net_seg_ids[net]):
            if sid not in idx.segs:
                continue
            _, lyr, x1, y1, x2, y2, w = idx.segs[sid]
            L = math.hypot(x2 - x1, y2 - y1)
            thr = max(0.32, w * 0.90)
            if L >= thr or L < 0.005:
                continue
            p1, p2 = (round(x1, 3), round(y1, 3)), (round(x2, 3), round(y2, 3))
            e1 = adj.get((lyr, p1), [])
            e2 = adj.get((lyr, p2), [])
            if len(e1) != 2 or len(e2) != 2:
                continue
            if (bp.pt_hits_same_net_pad(p1[0], p1[1], lyr, net_pads, tol=0.04) or
                    bp.pt_hits_same_net_pad(p2[0], p2[1], lyr, net_pads, tol=0.04)):
                continue
            p1_via = bp.pt_hits_same_net_via(p1[0], p1[1], via_coords, tol=0.04)
            p2_via = bp.pt_hits_same_net_via(p2[0], p2[1], via_coords, tol=0.04)
            o1 = e1[0] if e1[0][0] != sid else e1[1]
            o2 = e2[0] if e2[0][0] != sid else e2[1]
            s_a, pa, wa = o1
            s_b, pb, wb = o2
            la = math.hypot(pa[0] - p1[0], pa[1] - p1[1])
            lb = math.hypot(pb[0] - p2[0], pb[1] - p2[1])
            if la < 0.22 or lb < 0.22:
                continue
            ua = ((pa[0] - p1[0]) / la, (pa[1] - p1[1]) / la)
            ub = ((pb[0] - p2[0]) / lb, (pb[1] - p2[1]) / lb)
            dot = max(-1.0, min(1.0, ua[0] * ub[0] + ua[1] * ub[1]))
            ang_out = math.degrees(math.acos(dot))
            if not (82.0 <= ang_out <= 98.0):
                continue
            base_acute, base_right = count_net_bad_angles(idx, net)
            rm_s = {sid, s_a, s_b}

            # Case B1: One endpoint is a via (e.g. /LED_CS6 B.Cu 154.3,23.4) -> convert into
            # clean 120-deg Fermat Y connecting (a1, b1, via)!
            if p1_via ^ p2_via:
                vp = p1 if p1_via else p2
                for da_try, db_try in ((0.65, 0.65), (0.50, 0.50), (0.40, 0.40), (0.30, 0.30)):
                    ea = min(da_try, la * 0.85)
                    eb = min(db_try, lb * 0.85)
                    a1 = (round(p1[0] + ua[0] * ea, 4), round(p1[1] + ua[1] * ea, 4))
                    b1 = (round(p2[0] + ub[0] * eb, 4), round(p2[1] + ub[1] * eb, 4))
                    qf = fermat_point(a1, b1, vp)
                    if qf is None:
                        continue
                    anchors = [(pa, a1, wa, False), (pb, b1, wb, False), (None, vp, max(w, wa, wb), True)]
                    if _try_commit_3way_y(idx, net, lyr, net_pads, expected_conn, strict_conn,
                                          rm_s, anchors, qf, max(w, wa, wb), adj, base_acute, base_right,
                                          allow_equal_right=True):
                        fixed += 1
                        did = True
                        break
                if did:
                    break
                continue

            if p1_via or p2_via:
                continue

            # Case B2: Plain deg=2 micro-chamfer -> enlarge by pulling p1 along ua and p2 along ub!
            for extra in (0.40, 0.30, 0.22, 0.16, 0.12, 0.08, 0.05, 0.04):
                ea = min(extra, la * 0.85)
                eb = min(extra, lb * 0.85)
                q1 = (round(p1[0] + ua[0] * ea, 4), round(p1[1] + ua[1] * ea, 4))
                q2 = (round(p2[0] + ub[0] * eb, 4), round(p2[1] + ub[1] * eb, 4))
                new_L = math.hypot(q2[0] - q1[0], q2[1] - q1[1])
                if new_L < max(0.29, w * 0.90):
                    continue
                if (bp.interior_angle(pa[0], pa[1], q1[0], q1[1], q2[0], q2[1]) < 120.0 or
                        bp.interior_angle(pb[0], pb[1], q2[0], q2[1], q1[0], q1[1]) < 120.0):
                    continue
                c_segs = []
                if math.hypot(pa[0] - q1[0], pa[1] - q1[1]) > 1e-3:
                    c_segs.append((pa, q1, wa))
                c_segs.append((q1, q2, max(w, wa, wb)))
                if math.hypot(pb[0] - q2[0], pb[1] - q2[1]) > 1e-3:
                    c_segs.append((q2, pb, wb))
                if all(idx.seg_is_clear(net, lyr, a[0], a[1], b[0], b[1], ww, ignore_sids=rm_s, check_self=True)
                       for a, b, ww in c_segs):
                    saved = [idx.segs[s] for s in rm_s]
                    for s in rm_s:
                        idx.remove_seg(s)
                    added = [idx.add_seg(net, lyr, a[0], a[1], b[0], b[1], ww) for a, b, ww in c_segs]
                    na, nr = count_net_bad_angles(idx, net)
                    if (bp.net_pad_connectivity(idx, net, net_pads, strict_graph=True) == strict_conn and
                            bp.net_pad_connectivity(idx, net, net_pads, strict_graph=False) == expected_conn and
                            na <= base_acute and nr <= base_right):
                        fixed += 1
                        did = True
                        break
                    for s in added:
                        idx.remove_seg(s)
                    rm_s = {idx.add_seg(*st) for st in saved}
            if did:
                break

            # Case B3: Tiny flat apex between two ~90-deg diagonals (e.g. /COL11 216.5,52.196->52.216)
            # Shift the flat segment OUTWARD along -(ua+ub) so it widens to >= 0.30 mm!
            if not did and L < 0.15:
                bx, by = -(ua[0] + ub[0]), -(ua[1] + ub[1])
                bl = math.hypot(bx, by)
                if bl > 1e-6:
                    bx, by = bx / bl, by / bl
                    tx, ty = (p2[0] - p1[0]) / L, (p2[1] - p1[1]) / L
                    for shift in (0.18, 0.15, 0.12):
                        q1 = (round(p1[0] + bx * shift - tx * shift, 4), round(p1[1] + by * shift - ty * shift, 4))
                        q2 = (round(p2[0] + bx * shift + tx * shift, 4), round(p2[1] + by * shift + ty * shift, 4))
                        # Check angles at q1 and q2 >= 120 deg and incident angles at pa, pb >= 115 deg
                        if (bp.interior_angle(pa[0], pa[1], q1[0], q1[1], q2[0], q2[1]) < 120.0 or
                                bp.interior_angle(pb[0], pb[1], q2[0], q2[1], q1[0], q1[1]) < 120.0):
                            continue
                        if not (vertex_min_angle_ok(adj, lyr, pa, q1, rm_s, min_ang=115.0) and
                                vertex_min_angle_ok(adj, lyr, pb, q2, rm_s, min_ang=115.0)):
                            continue
                        c_segs = [(pa, q1, wa), (q1, q2, max(w, wa, wb)), (q2, pb, wb)]
                        if all(idx.seg_is_clear(net, lyr, a[0], a[1], b[0], b[1], ww, ignore_sids=rm_s, check_self=True)
                               for a, b, ww in c_segs):
                            saved = [idx.segs[s] for s in rm_s]
                            for s in rm_s:
                                idx.remove_seg(s)
                            added = [idx.add_seg(net, lyr, a[0], a[1], b[0], b[1], ww) for a, b, ww in c_segs]
                            na, nr = count_net_bad_angles(idx, net)
                            if (bp.net_pad_connectivity(idx, net, net_pads, strict_graph=True) == strict_conn and
                                    bp.net_pad_connectivity(idx, net, net_pads, strict_graph=False) == expected_conn and
                                    na <= base_acute and nr <= base_right):
                                fixed += 1
                                did = True
                                break
                            for s in added:
                                idx.remove_seg(s)
                            rm_s = {idx.add_seg(*st) for st in saved}
            if did:
                break
        if not did:
            break

    # Part C: Widen narrow 2-segment flat chamfers straddling a via (e.g. /LED_SW8 In1.Cu 186.7,60.173)
    # Pattern: A --(diag1)--> P1 --(short)--> V(via) --(short)--> P2 --(diag2)--> B where P1-V-P2 is 180 deg
    # and diag1 perp diag2, with total bridge L = |P1-V| + |V-P2| < max(0.38, w * 1.15).
    adj = bp.build_net_graph(idx, net)
    for vx, vy in via_coords:
        vp = (round(vx, 3), round(vy, 3))
        for lyr in (bp.L_BCU, bp.L_IN1):
            ved = adj.get((lyr, vp), [])
            if len(ved) != 2:
                continue
            (sv1, p1, w1), (sv2, p2, w2) = ved
            if sv1 not in idx.segs or sv2 not in idx.segs:
                continue
            if bp.interior_angle(p1[0], p1[1], vp[0], vp[1], p2[0], p2[1]) < 175.0:
                continue
            bridge_L = math.hypot(p1[0] - vp[0], p1[1] - vp[1]) + math.hypot(p2[0] - vp[0], p2[1] - vp[1])
            w_m = max(w1, w2)
            if bridge_L >= max(0.38, w_m * 1.15):
                continue
            e1 = adj.get((lyr, p1), [])
            e2 = adj.get((lyr, p2), [])
            if len(e1) != 2 or len(e2) != 2:
                continue
            s_a, pa, wa = e1[0] if e1[0][0] != sv1 else e1[1]
            s_b, pb, wb = e2[0] if e2[0][0] != sv2 else e2[1]
            la = math.hypot(pa[0] - p1[0], pa[1] - p1[1])
            lb = math.hypot(pb[0] - p2[0], pb[1] - p2[1])
            if la < 0.40 or lb < 0.40:
                continue
            ua = ((pa[0] - p1[0]) / la, (pa[1] - p1[1]) / la)
            ub = ((pb[0] - p2[0]) / lb, (pb[1] - p2[1]) / lb)
            if not (82.0 <= math.degrees(math.acos(max(-1.0, min(1.0, ua[0] * ub[0] + ua[1] * ub[1])))) <= 98.0):
                continue
            # Also check outer continuations at pa and pb so we can slide the two diagonal walls outward!
            ea_o = adj.get((lyr, pa), [])
            eb_o = adj.get((lyr, pb), [])
            if len(ea_o) != 2 or len(eb_o) != 2:
                continue
            s_ao, pao, wao = ea_o[0] if ea_o[0][0] != s_a else ea_o[1]
            s_bo, pbo, wbo = eb_o[0] if eb_o[0][0] != s_b else eb_o[1]
            lao = math.hypot(pao[0] - pa[0], pao[1] - pa[1])
            lbo = math.hypot(pbo[0] - pb[0], pbo[1] - pb[1])
            if lao < 0.30 or lbo < 0.30:
                continue
            # Tangent unit vector along P1->V->P2
            tx, ty = p1[0] - vp[0], p1[1] - vp[1]
            tl = math.hypot(tx, ty)
            if tl < 1e-6:
                continue
            tx, ty = tx / tl, ty / tl
            uao = ((pao[0] - pa[0]) / lao, (pao[1] - pa[1]) / lao)
            ubo = ((pbo[0] - pb[0]) / lbo, (pbo[1] - pb[1]) / lbo)
            base_acute, base_right = count_net_bad_angles(idx, net)
            rm_s = {sv1, sv2, s_a, s_b, s_ao, s_bo}
            for shift in (0.20, 0.15, 0.12):
                if shift > min(lao, lbo) * 0.70:
                    continue
                np1 = (round(p1[0] + tx * shift, 4), round(p1[1] + ty * shift, 4))
                np2 = (round(p2[0] - tx * shift, 4), round(p2[1] - ty * shift, 4))
                npa = (round(pa[0] + uao[0] * shift, 4), round(pa[1] + uao[1] * shift, 4))
                npb = (round(pb[0] + ubo[0] * shift, 4), round(pb[1] + ubo[1] * shift, 4))
                c_segs = [
                    (pao, npa, wao), (npa, np1, wa), (np1, vp, w1),
                    (vp, np2, w2), (np2, npb, wb), (npb, pbo, wbo),
                ]
                if all(idx.seg_is_clear(net, lyr, a[0], a[1], b[0], b[1], ww, ignore_sids=rm_s, check_self=True)
                       for a, b, ww in c_segs):
                    saved = [idx.segs[s] for s in rm_s]
                    for s in rm_s:
                        idx.remove_seg(s)
                    added = [idx.add_seg(net, lyr, a[0], a[1], b[0], b[1], ww) for a, b, ww in c_segs]
                    na, nr = count_net_bad_angles(idx, net)
                    if (bp.net_pad_connectivity(idx, net, net_pads, strict_graph=True) == strict_conn and
                            bp.net_pad_connectivity(idx, net, net_pads, strict_graph=False) == expected_conn and
                            na <= base_acute and nr <= base_right):
                        fixed += 1
                        break
                    for s in added:
                        idx.remove_seg(s)
                    rm_s = {idx.add_seg(*st) for st in saved}

    return fixed


# =============================================================================
# Solver 3: In-Place Cross-Via 90-deg Eliminator (WITHOUT moving pinned vias!)
# =============================================================================

def fix_remaining_cross_via_90s(idx, net, net_pads, expected_conn, strict_conn):
    """For any remaining cross-via 90-deg turn where sliding the via was blocked,
    keep the via 100% FIXED and add a gentle 135-deg/125-deg exit dogleg on In1.Cu
    (or B.Cu) right at the via so the cross-via angle becomes strictly obtuse (>= 115 deg)!"""
    fixed = 0
    items = fr.find_cross_via_90s(idx, net)
    for vid, vp, sb, pb, wb, si, pi, wi in items:
        if vid not in idx.vias or sb not in idx.segs or si not in idx.segs:
            continue
        vx, vy = vp
        base_acute, base_right = count_net_bad_angles(idx, net)
        adj = bp.build_net_graph(idx, net)

        # Try bending In1.Cu first, then B.Cu
        # If B.Cu comes from direction u_other, we want the bent layer to leave V
        # angled AWAY from u_other (towards -u_other, i.e., obtuse angle > 115 deg!).
        solved = False
        for bent_lyr, bent_sid, bent_p, bent_w, other_p in (
            (bp.L_IN1, si, pi, wi, pb),
            (bp.L_BCU, sb, pb, wb, pi),
        ):
            dx_b, dy_b = bent_p[0] - vx, bent_p[1] - vy
            Lb = math.hypot(dx_b, dy_b)
            dx_o, dy_o = other_p[0] - vx, other_p[1] - vy
            Lo = math.hypot(dx_o, dy_o)
            if Lb < 0.20 or Lo < 0.002:
                continue
            ubx, uby = dx_b / Lb, dy_b / Lb
            uox, uoy = dx_o / Lo, dy_o / Lo
            # Opposite of u_other is (-uox, -uoy), perpendicular to u_b!
            # Leaving V along (ub - k*uo) creates angle atan2(1, -k) = 90 + atan(k) deg with uo!
            # k = 1.0 -> 135 deg! k = 0.70 -> 125 deg! k = 0.55 -> 119 deg!
            for d_out in (0.60, 0.45, 0.35, 0.25, 0.18):
                for k_shift in (1.0, 0.75, 0.60):
                    # Bend point m = V + d_step * (ub - k_shift * uo)
                    # Return point r = V + d_ret * ub (on original segment)
                    d_step = min(d_out * 0.45, Lb * 0.35)
                    d_ret = min(d_out * 1.4, Lb * 0.90)
                    if d_step < 0.08 or d_ret <= d_step * 1.5:
                        continue
                    mx = round(vx + d_step * (ubx - k_shift * uox), 4)
                    my = round(vy + d_step * (uby - k_shift * uoy), 4)
                    rx = round(vx + d_ret * ubx, 4)
                    ry = round(vy + d_ret * uby, 4)
                    # Check cross-via angle >= 115 deg and all same-layer bends >= 120 deg!
                    if bp.interior_angle(other_p[0], other_p[1], vx, vy, mx, my) < 115.0:
                        continue
                    if bp.interior_angle(vx, vy, mx, my, rx, ry) < 120.0:
                        continue
                    if math.hypot(bent_p[0] - rx, bent_p[1] - ry) > 1e-3:
                        if bp.interior_angle(mx, my, rx, ry, bent_p[0], bent_p[1]) < 120.0:
                            continue
                    else:
                        if not vertex_min_angle_ok(adj, bent_lyr, bent_p, (mx, my), {bent_sid}, min_ang=110.0):
                            continue

                    c_segs = [((vx, vy), (mx, my), bent_w), ((mx, my), (rx, ry), bent_w)]
                    if math.hypot(bent_p[0] - rx, bent_p[1] - ry) > 1e-3:
                        c_segs.append(((rx, ry), bent_p, bent_w))

                    if all(idx.seg_is_clear(net, bent_lyr, a[0], a[1], b[0], b[1], ww,
                                            ignore_sids={bent_sid}, check_self=True)
                           for a, b, ww in c_segs):
                        saved = idx.segs[bent_sid]
                        idx.remove_seg(bent_sid)
                        added = [idx.add_seg(net, bent_lyr, a[0], a[1], b[0], b[1], ww) for a, b, ww in c_segs]
                        na, nr = count_net_bad_angles(idx, net)
                        if (bp.net_pad_connectivity(idx, net, net_pads, strict_graph=True) == strict_conn and
                                bp.net_pad_connectivity(idx, net, net_pads, strict_graph=False) == expected_conn and
                                na <= base_acute and nr <= base_right):
                            fixed += 1
                            solved = True
                            break
                        for s in added:
                            idx.remove_seg(s)
                        bent_sid = idx.add_seg(*saved)
                if solved:
                    break
            if solved:
                break
    return fixed


# =============================================================================
# Surgical Special Spots (off-center overlap & RN3.6-RN3.7 pad-edge 90 deg)
# =============================================================================

def fix_special_spots(idx, pad_lookup, base_conn, strict_conn):
    """Fix surgical pad/overlap spots cleanly."""
    notes = []

    # Spot 1: 3V3 B.Cu (68.30, 76.60)->(77.40, 76.60) off-center overlap -> snap to X=77.60
    target_sid = None
    for sid in list(idx.net_seg_ids["3V3"]):
        _, lyr, x1, y1, x2, y2, w = idx.segs[sid]
        if lyr == bp.L_BCU and abs(y1 - 76.60) < 0.05 and abs(y2 - 76.60) < 0.05 and 77.2 < max(x1, x2) < 77.55:
            target_sid = sid
            break
    if target_sid is not None:
        _, lyr, x1, y1, x2, y2, w = idx.segs[target_sid]
        lx = min(x1, x2)
        if idx.seg_is_clear("3V3", bp.L_BCU, lx, 76.60, 77.60, 76.60, w, ignore_sids=(target_sid,)):
            saved = idx.segs[target_sid]
            idx.remove_seg(target_sid)
            s_a = idx.add_seg("3V3", bp.L_BCU, lx, 76.60, 77.60, 76.60, w)
            bp.split_t_junctions(idx, "3V3")
            if bp.net_pad_connectivity(idx, "3V3", pad_lookup["3V3"], strict_graph=False) == base_conn["3V3"]:
                notes.append("Snapped 3V3 B.Cu (77.4,76.6) -> (77.6,76.6) for 120-deg Y-junction conversion")
            else:
                idx.remove_seg(s_a); idx.add_seg(*saved)

    # Spot 2: 5V_SYS B.Cu (23.5, 37.1) micro-jog T -> clean 45-deg into C1.1 (23.48, 38.0)
    rm_sids = []
    for sid in list(idx.net_seg_ids["5V_SYS"]):
        _, lyr, x1, y1, x2, y2, w = idx.segs[sid]
        if lyr != bp.L_BCU:
            continue
        pts_s = {(round(x1, 2), round(y1, 2)), (round(x2, 2), round(y2, 2))}
        if pts_s in (
            {(26.0, 37.0), (24.0, 37.0)},
            {(24.0, 37.0), (23.9, 37.1)},
            {(23.9, 37.1), (23.5, 37.1)},
        ):
            rm_sids.append(sid)
    if len(rm_sids) == 3:
        if (idx.seg_is_clear("5V_SYS", bp.L_BCU, 26.0, 37.0, 24.48, 37.0, 0.5, ignore_sids=rm_sids) and
                idx.seg_is_clear("5V_SYS", bp.L_BCU, 24.48, 37.0, 23.48, 38.0, 0.5, ignore_sids=rm_sids)):
            saved = [idx.segs[s] for s in rm_sids]
            for s in rm_sids:
                idx.remove_seg(s)
            sa = idx.add_seg("5V_SYS", bp.L_BCU, 26.0, 37.0, 24.48, 37.0, 0.5)
            sb = idx.add_seg("5V_SYS", bp.L_BCU, 24.48, 37.0, 23.48, 38.0, 0.5)
            if bp.net_pad_connectivity(idx, "5V_SYS", pad_lookup["5V_SYS"], strict_graph=False) == base_conn["5V_SYS"]:
                bp.clean_hygiene(idx, "5V_SYS", pad_lookup["5V_SYS"], base_conn["5V_SYS"])
                notes.append("Fixed 5V_SYS B.Cu (23.5,37.1) -> clean 45-deg straight into C1.1 (23.48,38.0)")
            else:
                idx.remove_seg(sa); idx.remove_seg(sb)
                for st in saved:
                    idx.add_seg(*st)

    # Spot 3: 3V3 B.Cu (117.3, 77.3) pad-edge 90-deg between RN3.6 (117.9,77.3) and RN3.7 (117.1,77.3)
    # Replace (117.9,77.3)->(117.3,77.3) and (117.3,77.3)->(117.3,78.521) with clean 120-deg Y at (117.5,77.53):
    #   RN3.6 (117.9,77.3) -> (117.5,77.53), RN3.7 (117.1,77.3) -> (117.5,77.53),
    #   (117.5,77.53) -> (117.3,77.88) -> (117.3,78.521)
    s_hor = s_ver = None
    for sid in list(idx.net_seg_ids["3V3"]):
        _, lyr, x1, y1, x2, y2, w = idx.segs[sid]
        if lyr != bp.L_BCU:
            continue
        p_set = {(round(x1, 2), round(y1, 2)), (round(x2, 2), round(y2, 2))}
        if p_set == {(117.9, 77.3), (117.3, 77.3)}:
            s_hor = sid
        elif (round(x1, 2), round(y1, 2)) == (117.3, 77.3) and abs(x2 - 117.3) < 0.02 and y2 > 78.0:
            s_ver = (sid, (round(x2, 4), round(y2, 4)), w)
        elif (round(x2, 2), round(y2, 2)) == (117.3, 77.3) and abs(x1 - 117.3) < 0.02 and y1 > 78.0:
            s_ver = (sid, (round(x1, 4), round(y1, 4)), w)
    if s_hor is not None and s_ver is not None:
        sv_id, sv_end, w_v = s_ver
        rm_3v3 = {s_hor, sv_id}
        q_y = (117.50, 77.53)
        p_b = (117.30, 77.88)
        c_segs = [
            ((117.90, 77.30), q_y, w_v),
            ((117.10, 77.30), q_y, w_v),
            (q_y, p_b, w_v),
            (p_b, sv_end, w_v),
        ]
        if all(idx.seg_is_clear("3V3", bp.L_BCU, a[0], a[1], b[0], b[1], ww, ignore_sids=rm_3v3, check_self=True)
               for a, b, ww in c_segs):
            saved = [idx.segs[s] for s in rm_3v3]
            for s in rm_3v3:
                idx.remove_seg(s)
            added = [idx.add_seg("3V3", bp.L_BCU, a[0], a[1], b[0], b[1], ww) for a, b, ww in c_segs]
            if bp.net_pad_connectivity(idx, "3V3", pad_lookup["3V3"], strict_graph=False) == base_conn["3V3"]:
                notes.append("Converted 3V3 B.Cu (117.3,77.3) RN3.6/RN3.7 90-deg corner -> smooth 120-deg Y-junction")
            else:
                for s in added:
                    idx.remove_seg(s)
                for st in saved:
                    idx.add_seg(*st)

    return notes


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

    t90_b = sum(len(find_90_t_junctions(idx, n)) for n in nets if n != "GND")
    s3_b = sum(len(find_all_3way_90_seeds(idx, n)) for n in nets if n != "GND")
    print(f"[Before] 90_T={t90_b}, all_3way_90_seeds={s3_b}", flush=True)

    # 1. Special surgical fixes
    notes = fix_special_spots(idx, pad_lookup, base_conn, strict_conn)
    for msg in notes:
        print("  [Special]", msg, flush=True)
    for sn in ("3V3", "5V_SYS"):
        bp.split_t_junctions(idx, sn)
        strict_conn[sn] = bp.net_pad_connectivity(idx, sn, pad_lookup[sn], strict_graph=True)

    # Keep high-speed USB diff pair strictly untouched; allow /USB_D- FS A7/B7 bridge cleanup!
    protected = bp.PROTECTED_NETS
    prio_nets = ["VBUS", "5V_SYS", "/5V_LED", "3V3"] + [n for n in nets if n not in ("VBUS", "5V_SYS", "/5V_LED", "3V3")]

    # 2. Fast symmetric 120-deg Y-junction conversion for clean 90_T
    for rnd in range(1, 4):
        ry = 0
        for net in prio_nets:
            if net == "GND" or net in protected:
                continue
            bp.split_t_junctions(idx, net)
            ry_n = convert_90_t_to_120_y(idx, net, pad_lookup[net], base_conn[net], strict_conn[net])
            ry += ry_n
            if ry_n:
                bp.clean_hygiene(idx, net, pad_lookup[net], base_conn[net], strict_conn[net])
        print(f"[Y-Conv {rnd}] converted {ry} clean 90-deg T -> 120-deg Y", flush=True)
        if ry == 0:
            break

    # 3. Unified Fermat-Torricelli 120-deg Y solver for ALL remaining 3-way 90-deg clusters!
    for rnd in range(1, 4):
        rf = 0
        for net in prio_nets:
            if net == "GND" or net in protected:
                continue
            bp.split_t_junctions(idx, net)
            rf_n = eliminate_3way_90_clusters(idx, net, pad_lookup[net], base_conn[net], strict_conn[net])
            rf += rf_n
            if rf_n:
                bp.clean_hygiene(idx, net, pad_lookup[net], base_conn[net], strict_conn[net])
        print(f"[Fermat-Y {rnd}] converted {rf} 3-way 90-deg clusters -> 120-deg Y", flush=True)
        if rf == 0:
            break

    # 4. Remaining deg=2 90-deg jogs, via V-dips & tiny micro-chamfers
    rd2 = 0
    for net in prio_nets:
        if net == "GND" or net in protected:
            continue
        r_n = fix_deg2_and_micro_90s(idx, net, pad_lookup[net], base_conn[net], strict_conn[net])
        rd2 += r_n
        if r_n:
            bp.clean_hygiene(idx, net, pad_lookup[net], base_conn[net], strict_conn[net])
    print(f"[Deg2+Micro] fixed {rd2} deg=2 90-deg / micro-chamfer spots", flush=True)

    # 5. Final sweep of open/via/cross-via 90-deg (sliding + in-place dogleg!)
    ro = rv = rc = rci = 0
    for net in prio_nets:
        if net == "GND" or net in protected:
            continue
        ro += fr.chamfer_open_90(idx, net, pad_lookup[net], base_conn[net], strict_conn[net])
        rv += fr.fix_via_90s(idx, net, pad_lookup[net], base_conn[net], strict_conn[net])
        rc += fr.fix_cross_via_90s(idx, net, pad_lookup[net], base_conn[net], strict_conn[net])
        rci += fix_remaining_cross_via_90s(idx, net, pad_lookup[net], base_conn[net], strict_conn[net])
    print(f"[Final90] open90={ro}, via90={rv}, cross_via_slide={rc}, cross_via_inplace={rci}", flush=True)

    t90_a = sum(len(find_90_t_junctions(idx, n)) for n in nets if n != "GND")
    a1_a = sum(len(fr.find_exact_90s(idx, n)) for n in nets if n != "GND")
    cv_a = sum(len(fr.find_cross_via_90s(idx, n)) for n in nets if n != "GND")
    d3_a = sum(len(fr.find_non_t_deg3_90s(idx, n)) for n in nets if n != "GND")
    s3_a = sum(len(find_all_3way_90_seeds(idx, n)) for n in nets if n != "GND")
    broken = [n for n in nets if n != "GND" and bp.net_pad_connectivity(idx, n, pad_lookup[n], strict_graph=False) != base_conn[n]]
    print(f"[After]  90_T={t90_a}, deg2_90={a1_a}, deg3_L_90={d3_a}, all_3way_90={s3_a}, cross_via_90={cv_a}", flush=True)
    print(f"[Verify] Broken nets = {len(broken)} {broken}", flush=True)

    net_segs_out, net_vias_out = idx.export_routing()
    args.output.write_text(bp.emit_pcb(base_text, net_segs_out, net_vias_out), encoding="utf-8")
    print(f"Saved {args.output}", flush=True)


if __name__ == "__main__":
    main()
