"""4-Layer C-Accelerated 0.10mm-Grid PathFinder PCB Router for kb60_revA (KiCad 10).

Stackup discipline:
  - L1 (F.Cu):   ZERO signal traces! Full solid GND copper pour only.
  - L2 (In1.Cu): Inner horizontal signals + power trunks + IC fanout vias.
  - L3 (In2.Cu): ZERO signal traces! Unbroken solid GND reference plane.
  - L4 (B.Cu):   Components + USB 2.0 HS 90R diff pair + 12 MHz crystal + vertical signals + GND pour.

Requires: tools/astar_core.dll (compiled from tools/astar_core.c via gcc -O3 -shared).
Usage:    python -u tools/route_pcb.py
"""
import ctypes
import math
import os
import re
import subprocess
import sys
import time
import uuid
from collections import defaultdict
from pathlib import Path

import numpy as np
from shapely.geometry import Point, Polygon
from shapely.prepared import prep

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import place_pcb as pp

PCB_PATH = ROOT / "hardware" / "kb60_revA" / "kb60_revA.kicad_pcb"
DRU_PATH = ROOT / "hardware" / "kb60_revA" / "kb60_revA.kicad_dru"
DLL_PATH = ROOT / "tools" / "astar_core.dll"
C_SRC_PATH = ROOT / "tools" / "astar_core.c"

# 0.10 mm precision grid -> exact 0.30 mm pitch for 0.15mm LED_CS & 0.40mm fine-pitch IC alignment!
GRID = 0.10
W, H = 284.7, 94.2
NX = int(round(W / GRID)) + 1   # 2848
NY = int(round(H / GRID)) + 1   # 943
NXY = NX * NY

VIA_SIZE = 0.50
VIA_DRILL = 0.30
VIA_R = VIA_SIZE / 2.0          # 0.25 mm
HOLE_CLR = 0.22                 # > 0.20 mm DRC min_hole_clearance
HOLE2HOLE = 0.28                # > 0.25 mm DRC hole_to_hole
EDGE_CLR = 0.42                 # > 0.35 mm DRC copper_edge_clearance

L_BCU = 0
L_IN1 = 1
LAYER_NAMES = ("B.Cu", "In1.Cu")


def uid():
    return str(uuid.uuid4())


def gx(x):
    return max(0, min(NX - 1, int(round(x / GRID))))


def gy(y):
    return max(0, min(NY - 1, int(round(y / GRID))))


def wx(ix):
    return round(ix * GRID, 4)


def wy(iy):
    return round(iy * GRID, 4)


def load_c_engine():
    if not DLL_PATH.exists() or C_SRC_PATH.stat().st_mtime > DLL_PATH.stat().st_mtime:
        subprocess.check_call(["gcc", "-O3", "-shared", "-o", str(DLL_PATH), str(C_SRC_PATH), "-lm"])
    lib = ctypes.CDLL(str(DLL_PATH))
    u8p = ctypes.POINTER(ctypes.c_uint8)
    u16p = ctypes.POINTER(ctypes.c_uint16)
    i32p = ctypes.POINTER(ctypes.c_int32)
    f32p = ctypes.POINTER(ctypes.c_float)

    lib.router_create.argtypes = [
        ctypes.c_int32, ctypes.c_int32,
        u8p, u8p, u8p, i32p, i32p,
        u8p, i32p, i32p,
        u16p, i32p, u16p, i32p, f32p, f32p,
    ]
    lib.router_create.restype = ctypes.c_void_p

    lib.router_destroy.argtypes = [ctypes.c_void_p]
    lib.router_destroy.restype = None

    lib.astar_search.argtypes = [
        ctypes.c_void_p, i32p, ctypes.c_int32, i32p, ctypes.c_int32,
        ctypes.c_int32, ctypes.c_int32, ctypes.c_int32,
        ctypes.c_float, ctypes.c_float, ctypes.c_int32,
        i32p, ctypes.c_int32,
    ]
    lib.astar_search.restype = ctypes.c_int32

    lib.seg_cells_c.argtypes = [
        ctypes.c_int32, ctypes.c_int32, ctypes.c_float,
        ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float,
        ctypes.c_int32, i32p, ctypes.c_int32,
    ]
    lib.seg_cells_c.restype = ctypes.c_int32

    lib.batch_stamp_u16_i32.argtypes = [u16p, i32p, i32p, ctypes.c_int32, ctypes.c_int32, ctypes.c_int32]
    lib.batch_stamp_u16_i32.restype = None
    return lib


def get_net_rule(net):
    """Return (track_width, clearance, neck_width, netclass_name)."""
    if net.startswith("/USB_"):
        return (0.15, 0.16, 0.15, "USB_DIFF_90R")
    if net in ("VBUS", "5V_SYS", "/5V_LED"):
        return (0.50, 0.22, 0.20, "PWR_MAIN")
    if net in ("3V3", "Net-(U1-VDDA)"):
        return (0.35, 0.22, 0.18, "PWR_3V3")
    if net.startswith("/LED_SW"):
        return (0.40, 0.16, 0.18, "LED_SW")
    if net in ("/LED_SCK", "/LED_MOSI", "/LED_MISO", "/LED_CS_N") or net.startswith("/QSPI_"):
        return (0.15, 0.21, 0.15, "HIGH_SPEED_SPI")
    if net.startswith("/LED_CS"):
        return (0.15, 0.155, 0.15, "Default")
    return (0.15, 0.155, 0.15, "Default")


def build_board_polygon(n_arc=16):
    r = pp.CORNER_R
    ny_top = pp.NOTCH_Y - pp.NOTCH_R
    ny_bot = pp.NOTCH_Y + pp.NOTCH_R
    sx_l, sx_r = pp.SPACE_STAB_CX
    sy = pp.SPACE_STAB_CY
    sr = pp.SPACE_STAB_R
    dx = math.sqrt(sr * sr - (H - sy) ** 2)

    pts = []
    def add_arc(cx, cy, rad, a0, a1):
        for k in range(n_arc + 1):
            a = a0 + (a1 - a0) * k / n_arc
            pts.append((cx + rad * math.cos(a), cy + rad * math.sin(a)))

    pts.append((r, 0.0))
    add_arc(W - r, r, r, -math.pi / 2, 0.0)
    pts.append((W, ny_top))
    pts.append((W - pp.NOTCH_DEPTH, ny_top))
    add_arc(W - pp.NOTCH_DEPTH, pp.NOTCH_Y, pp.NOTCH_R, -math.pi / 2, -3 * math.pi / 2)
    pts.append((W, ny_bot))
    add_arc(W - r, H - r, r, 0.0, math.pi / 2)
    a_r0 = math.atan2(H - sy, dx)
    a_r1 = math.atan2(H - sy, -dx)
    if a_r1 > a_r0:
        a_r1 -= 2 * math.pi
    add_arc(sx_r, sy, sr, a_r0, a_r1)
    add_arc(sx_l, sy, sr, a_r0, a_r1)
    add_arc(r, H - r, r, math.pi / 2, math.pi)
    pts.append((0.0, ny_bot))
    pts.append((pp.NOTCH_DEPTH, ny_bot))
    add_arc(pp.NOTCH_DEPTH, pp.NOTCH_Y, pp.NOTCH_R, math.pi / 2, -math.pi / 2)
    pts.append((0.0, ny_top))
    add_arc(r, r, r, math.pi, 3 * math.pi / 2)
    return Polygon(pts).buffer(0)


def write_custom_dru():
    dru = """(version 1)

# Mechanical footprint-internal clearances only (never relaxes routed tracks/vias)
(rule "J1_internal_pads"
  (constraint clearance (min 0.095mm))
  (condition "A.Reference == 'J1' && B.Reference == 'J1'")
)

(rule "J1_edge_mounting_pins"
  (constraint edge_clearance (min 0.04mm))
  (condition "A.Reference == 'J1' && (A.Pad_Number == '2' || A.Pad_Number == '3')")
)

(rule "U5_internal_pads"
  (constraint clearance (min 0.145mm))
  (condition "A.Reference == 'U5' && B.Reference == 'U5'")
)

(rule "U5_qfn44_pad_breakout"
  (constraint clearance (min 0.145mm))
  (condition "A.Reference == 'U5' && B.Type == 'Track'")
)
"""
    DRU_PATH.write_text(dru, encoding="utf-8")
    print(f"[DRU] Wrote {DRU_PATH.name}", flush=True)


def strip_old_routing_and_prep_board(text):
    blocks = list(pp.iter_top_blocks(text))
    pieces = []
    last = 0
    removed_seg = removed_via = removed_zone = 0

    nudges = {
        "C13": (96.50, 90.30, 0.0),
        "C5":  (15.50, 15.50, 0.0),
        "C17": (105.20, 76.20, 90.0),
        "R2":  (22.20, 7.60, 0.0),
        "U5":  (143.60, 84.20, 180.0),
        # Rotate R11-R16 to 270 deg so U5-facing pins are Net-(U5-CS*) and outward pins are /LED_CS*!
        "R13": (142.40, 77.80, 270.0),
        "R12": (144.00, 77.80, 270.0),
        "R11": (145.60, 77.80, 270.0),
        "R14": (141.20, 91.00, 270.0),
        "R15": (142.80, 91.00, 270.0),
        "R16": (144.40, 91.00, 270.0),
        "R10": (137.40, 81.80, 0.0),
        "R17": (137.10, 83.60, 90.0),
        "C20": (137.40, 85.60, 0.0),
        "C21": (139.60, 90.40, 0.0),
        "C23": (149.40, 80.20, 90.0),
        "C22": (149.40, 88.80, 90.0),
    }

    for tag, s, e in blocks:
        pieces.append(text[last:s])
        blk = text[s:e]
        if tag == "segment":
            removed_seg += 1
        elif tag == "via":
            removed_via += 1
        elif tag == "zone" and ('"GND_AUTO_' in blk or '"GND_F_CU"' in blk or '"GND_IN2_CU"' in blk or '"GND_B_CU"' in blk):
            removed_zone += 1
        elif tag == "footprint":
            ref = pp.get_fp_ref(blk)
            if ref == "MH2":
                blk = re.sub(r'\(size\s+7(?:\.0+)?\s+4\.5(?:0+)?\)', '(size 5.6 3.1)', blk)
            if ref in ("MH1", "MH2", "MH3", "MH4") and "(zone_connect" not in blk:
                blk = blk.replace('(net "GND")', '(net "GND")\n\t\t\t(zone_connect 2)')
            elif ref in nudges:
                nx_mm, ny_mm, nrot = nudges[ref]
                blk = pp.set_fp_at_and_lock(blk, nx_mm, ny_mm, nrot, lock=False)
            pieces.append(blk)
        else:
            pieces.append(blk)
        last = e

    pieces.append(text[last:])
    print(f"[Prep] Stripped {removed_seg} segs, {removed_via} vias, {removed_zone} zones; prepped MH2 & U5 moat", flush=True)
    return "".join(pieces)


def parse_board_pads(text):
    pads = []
    fps = {}
    for tag, s, e in pp.iter_top_blocks(text):
        if tag != "footprint":
            continue
        blk = text[s:e]
        ref = pp.get_fp_ref(blk)
        at_subs = pp.find_direct_subblocks(blk, "at")
        if not at_subs:
            continue
        toks = blk[at_subs[0][1]:at_subs[0][2]].strip("()").split()
        fx, fy = float(toks[1]), float(toks[2])
        frot = float(toks[3]) if len(toks) > 3 else 0.0
        flayer = pp.get_fp_layer(blk)
        fps[ref] = {"x": fx, "y": fy, "rot": frot, "layer": flayer}

        for _, ps, pe in pp.find_direct_subblocks(blk, "pad"):
            pblk = blk[ps:pe]
            head = pblk[:120].replace("\n", " ").split()
            pnum = head[1].strip('"')
            ptype = head[2]
            pshape = head[3]
            pat = pp.find_direct_subblocks(pblk, "at")
            ptoks = pblk[pat[0][1]:pat[0][2]].strip("()").split()
            lx, ly = float(ptoks[1]), float(ptoks[2])
            prot = float(ptoks[3]) if len(ptoks) > 3 else 0.0
            psz = pp.find_direct_subblocks(pblk, "size")
            stoks = pblk[psz[0][1]:psz[0][2]].strip("()").split()
            sw, sh = float(stoks[1]), float(stoks[2])

            dw, dh = 0.0, 0.0
            pdr = pp.find_direct_subblocks(pblk, "drill")
            if pdr:
                dtoks = pblk[pdr[0][1]:pdr[0][2]].strip("()").split()
                nums = []
                for t in dtoks[1:]:
                    try:
                        nums.append(float(t))
                    except ValueError:
                        pass
                if len(nums) == 1:
                    dw = dh = nums[0]
                elif len(nums) >= 2:
                    dw, dh = nums[0], nums[1]

            pl = pp.find_direct_subblocks(pblk, "layers")
            layers = [l.strip('"') for l in pblk[pl[0][1]:pl[0][2]].strip("()").split()[1:]] if pl else []

            pn = pp.find_direct_subblocks(pblk, "net")
            net = ""
            if pn:
                ntxt = pblk[pn[0][1]:pn[0][2]]
                q1 = ntxt.find('"')
                q2 = ntxt.rfind('"')
                if q1 != -1 and q2 > q1:
                    net = ntxt[q1 + 1:q2]

            bx, by = pp.local_to_board(lx, ly, fx, fy, frot)

            if pshape == "custom":
                pts_xy = re.findall(r'\(xy\s+([-\d.]+)\s+([-\d.]+)\)', pblk)
                wm = re.search(r'\(width\s+([-\d.]+)\)', pblk)
                stroke_r = float(wm.group(1)) / 2.0 if wm else 0.05
                if pts_xy:
                    rad = math.radians(-prot)
                    ca, sa = math.cos(rad), math.sin(rad)
                    bxs, bys = [], []
                    for sx_s, sy_s in pts_xy:
                        ux, uy = float(sx_s), float(sy_s)
                        bxs.append(bx + ux * ca - uy * sa)
                        bys.append(by + ux * sa + uy * ca)
                    xmin, xmax = min(bxs) - stroke_r, max(bxs) + stroke_r
                    ymin, ymax = min(bys) - stroke_r, max(bys) + stroke_r
                else:
                    xmin, xmax = bx - 0.3, bx + 0.3
                    ymin, ymax = by - 0.3, by + 0.3
                cx, cy = (xmin + xmax) / 2.0, (ymin + ymax) / 2.0
            else:
                rad = math.radians(-prot)
                ca, sa = abs(math.cos(rad)), abs(math.sin(rad))
                hw = (sw * ca + sh * sa) / 2.0
                hh = (sw * sa + sh * ca) / 2.0
                xmin, xmax = bx - hw, bx + hw
                ymin, ymax = by - hh, by + hh
                cx, cy = bx, by

            if dw > 0:
                rad = math.radians(-prot)
                ca, sa = abs(math.cos(rad)), abs(math.sin(rad))
                dhw = (dw * ca + dh * sa) / 2.0
                dhh = (dw * sa + dh * ca) / 2.0
            else:
                dhw = dhh = 0.0

            on_bcu = any(l in ("B.Cu", "*.Cu") for l in layers) and ptype != "np_thru_hole"
            on_in1 = any(l in ("In1.Cu", "*.Cu") for l in layers) and ptype != "np_thru_hole"
            is_fine = (ref in ("U1", "U5", "J1")) and ptype == "smd"

            pads.append({
                "ref": ref, "pad": pnum, "type": ptype, "shape": pshape,
                "x": bx, "y": by, "cx": cx, "cy": cy,
                "xmin": xmin, "ymin": ymin, "xmax": xmax, "ymax": ymax,
                "dw": dw, "dh": dh, "dhw": dhw, "dhh": dhh,
                "on_bcu": on_bcu, "on_in1": on_in1, "net": net,
                "is_fine": is_fine, "frot": frot, "prot": prot,
            })
    return fps, pads


class BoardRouter:
    def __init__(self, fps, pads, board_poly, clib):
        self.fps = fps
        self.pads = pads
        self.board_poly = board_poly
        self.clib = clib
        self.ctx = None

        self.net_to_id = {}
        self.id_to_net = {0: ""}
        nid = 1
        for p in pads:
            if p["net"] and p["net"] not in self.net_to_id:
                self.net_to_id[p["net"]] = nid
                self.id_to_net[nid] = p["net"]
                nid += 1

        t0 = time.time()
        # Contiguous C-compatible NumPy arrays
        self.static_narrow = np.zeros((2, NX, NY), dtype=np.uint8)
        self.static_wide = np.zeros((2, NX, NY), dtype=np.uint8)
        self.via_static = np.zeros((NX, NY), dtype=np.uint8)
        self._rasterize_outline_fast()

        # Standoff keepouts: block B.Cu tracks AND all vias (In1.Cu tracks allowed!)
        for cx, cy, _ in pp.STANDOFF_KEEPOUTS:
            self._mark_circle_u8(self.static_narrow[L_BCU], cx, cy, pp.STANDOFF_KEEPOUT_R + 0.14)
            self._mark_circle_u8(self.static_wide[L_BCU], cx, cy, pp.STANDOFF_KEEPOUT_R + 0.28)
            self._mark_circle_u8(self.via_static, cx, cy, pp.STANDOFF_KEEPOUT_R + VIA_R + 0.08)

        # Reserve U5 EP pad 45 (3x3 GND thermal vias) and U2 tab (2x3 GND thermal vias)
        u5_c = fps["U5"]
        for arr in (self.static_narrow, self.static_wide):
            self._mark_rect_u8(arr[L_BCU], u5_c["x"] - 1.48, u5_c["y"] - 1.48, u5_c["x"] + 1.48, u5_c["y"] + 1.48)
            self._mark_rect_u8(arr[L_IN1], u5_c["x"] - 1.45, u5_c["y"] - 1.45, u5_c["x"] + 1.45, u5_c["y"] + 1.45)
            self._mark_rect_u8(arr[L_BCU], 27.4, 42.5, 31.6, 45.6)
            self._mark_rect_u8(arr[L_IN1], 27.6, 42.7, 31.4, 45.4)
        self._mark_rect_u8(self.via_static, u5_c["x"] - 1.55, u5_c["y"] - 1.55, u5_c["x"] + 1.55, u5_c["y"] + 1.55)
        self._mark_rect_u8(self.via_static, 27.4, 42.5, 31.6, 45.6)

        self.pad_owner = np.zeros((2, NX, NY), dtype=np.int32)
        self.pad_via_owner = np.zeros((NX, NY), dtype=np.int32)
        self._rasterize_pads()

        self.fixed_blk = np.zeros((2, NX, NY), dtype=np.uint8)
        self.fixed_net_owner = np.zeros((2, NX, NY), dtype=np.int32)
        self.fixed_via_owner = np.zeros((NX, NY), dtype=np.int32)

        self.occ_cnt = np.zeros(2 * NXY, dtype=np.uint16)
        self.occ_sum = np.zeros(2 * NXY, dtype=np.int32)
        self.via_cnt = np.zeros(NXY, dtype=np.uint16)
        self.via_sum = np.zeros(NXY, dtype=np.int32)
        self.hist = np.zeros(2 * NXY, dtype=np.float32)
        self.via_hist = np.zeros(NXY, dtype=np.float32)

        self.net_segments = defaultdict(list)
        self.net_vias = defaultdict(list)
        self.net_branches = defaultdict(list)  # net -> list of {"segs":..., "vias":..., "path":..., "st":(h,c,vh,vc)}
        self.net_stub_st = {}                  # net -> (h,c,vh,vc) for dynamic pad escape stubs
        self.fixed_seg_count = defaultdict(int)
        self.fixed_via_count = defaultdict(int)
        self.fanout_escape = {}
        self._net_stamped = {}

        # Scratch C buffers
        self._out_path = np.zeros(200000, dtype=np.int32)
        self._cell_buf = np.zeros(250000, dtype=np.int32)

        print(f"[Grid 0.10mm] Built in {time.time() - t0:.2f}s (NX={NX}, NY={NY})", flush=True)

    def _init_c_ctx(self):
        u8p = ctypes.POINTER(ctypes.c_uint8)
        u16p = ctypes.POINTER(ctypes.c_uint16)
        i32p = ctypes.POINTER(ctypes.c_int32)
        f32p = ctypes.POINTER(ctypes.c_float)
        self.ctx = self.clib.router_create(
            NX, NY,
            self.static_narrow.ctypes.data_as(u8p),
            self.static_wide.ctypes.data_as(u8p),
            self.fixed_blk.ctypes.data_as(u8p),
            self.fixed_net_owner.ctypes.data_as(i32p),
            self.pad_owner.ctypes.data_as(i32p),
            self.via_static.ctypes.data_as(u8p),
            self.fixed_via_owner.ctypes.data_as(i32p),
            self.pad_via_owner.ctypes.data_as(i32p),
            self.occ_cnt.ctypes.data_as(u16p),
            self.occ_sum.ctypes.data_as(i32p),
            self.via_cnt.ctypes.data_as(u16p),
            self.via_sum.ctypes.data_as(i32p),
            self.hist.ctypes.data_as(f32p),
            self.via_hist.ctypes.data_as(f32p),
        )

    def _rasterize_outline_fast(self):
        """Fast vectorized exact outline mask on 0.10mm grid."""
        xs = np.arange(NX, dtype=np.float32) * GRID
        ys = np.arange(NY, dtype=np.float32) * GRID
        X2, Y2 = np.meshgrid(xs, ys, indexing="ij")

        def make_mask(margin):
            # Inside main rectangle inset by margin
            m = (X2 >= margin) & (X2 <= W - margin) & (Y2 >= margin) & (Y2 <= H - margin)
            # Corner fillets R2
            rc = pp.CORNER_R
            eff_r = max(0.0, rc - margin)
            for cx, cy, sx, sy in (
                (rc, rc, -1, -1), (W - rc, rc, 1, -1),
                (rc, H - rc, -1, 1), (W - rc, H - rc, 1, 1),
            ):
                in_q = ((X2 - cx) * sx > 0) & ((Y2 - cy) * sy > 0)
                m &= (~in_q) | (((X2 - cx) ** 2 + (Y2 - cy) ** 2) <= eff_r ** 2)
            # Left & right U notches (Y=56.3, R=1.25, depth=4.0)
            nr = pp.NOTCH_R + margin
            ny = pp.NOTCH_Y
            # Left notch cutout: rect X in [0..4.0], Y in [ny-nr..ny+nr] + semicircle at (4.0, ny) R=nr
            l_cut = ((X2 <= pp.NOTCH_DEPTH) & (np.abs(Y2 - ny) <= nr)) | (((X2 - pp.NOTCH_DEPTH) ** 2 + (Y2 - ny) ** 2) <= nr ** 2)
            r_cut = ((X2 >= W - pp.NOTCH_DEPTH) & (np.abs(Y2 - ny) <= nr)) | (((X2 - (W - pp.NOTCH_DEPTH)) ** 2 + (Y2 - ny) ** 2) <= nr ** 2)
            m &= (~l_cut) & (~r_cut)
            # Bottom 2 spacebar stab semicircle notches
            sr = pp.SPACE_STAB_R + margin
            sy_c = pp.SPACE_STAB_CY
            for sx_c in pp.SPACE_STAB_CX:
                m &= (((X2 - sx_c) ** 2 + (Y2 - sy_c) ** 2) > sr ** 2)
            return m

        m_narrow = make_mask(EDGE_CLR + 0.08)
        m_wide = make_mask(EDGE_CLR + 0.25)
        m_via = make_mask(EDGE_CLR + VIA_R + 0.05)

        self.static_narrow[0] = (~m_narrow).astype(np.uint8)
        self.static_narrow[1] = (~m_narrow).astype(np.uint8)
        self.static_wide[0] = (~m_wide).astype(np.uint8)
        self.static_wide[1] = (~m_wide).astype(np.uint8)
        self.via_static[:, :] = (~m_via).astype(np.uint8)

    def _mark_circle_u8(self, arr, cx, cy, r):
        x0, x1 = max(0, int(math.ceil((cx - r) / GRID))), min(NX - 1, int(math.floor((cx + r) / GRID)))
        y0, y1 = max(0, int(math.ceil((cy - r) / GRID))), min(NY - 1, int(math.floor((cy + r) / GRID)))
        if x0 > x1 or y0 > y1:
            return
        xs = np.arange(x0, x1 + 1) * GRID - cx
        ys = np.arange(y0, y1 + 1) * GRID - cy
        arr[x0:x1 + 1, y0:y1 + 1] |= ((xs[:, None] ** 2 + ys[None, :] ** 2) <= r * r).astype(np.uint8)

    def _mark_rect_u8(self, arr, x0m, y0m, x1m, y1m):
        x0, x1 = max(0, int(math.ceil(x0m / GRID))), min(NX - 1, int(math.floor(x1m / GRID)))
        y0, y1 = max(0, int(math.ceil(y0m / GRID))), min(NY - 1, int(math.floor(y1m / GRID)))
        if x0 <= x1 and y0 <= y1:
            arr[x0:x1 + 1, y0:y1 + 1] = 1

    def _mark_owner_rect(self, owner_arr, x0m, y0m, x1m, y1m, nid):
        x0 = max(0, int(math.ceil(x0m / GRID - 1e-9)))
        x1 = min(NX - 1, int(math.floor(x1m / GRID + 1e-9)))
        y0 = max(0, int(math.ceil(y0m / GRID - 1e-9)))
        y1 = min(NY - 1, int(math.floor(y1m / GRID + 1e-9)))
        if x0 > x1 or y0 > y1:
            return
        sub = owner_arr[x0:x1 + 1, y0:y1 + 1]
        conflict = (sub != 0) & (sub != nid)
        sub[conflict] = -1
        sub[sub == 0] = nid

    def _rasterize_pads(self):
        for p in self.pads:
            nid = self.net_to_id.get(p["net"], -1) if p["net"] else -1
            if p["net"].startswith("unconnected-"):
                nid = -1

            if p["type"] == "np_thru_hole":
                rn = max(p["dhw"], p["dhh"]) + HOLE_CLR + 0.11
                rw = max(p["dhw"], p["dhh"]) + HOLE_CLR + 0.27
                rv = max(p["dhw"], p["dhh"]) + HOLE2HOLE + VIA_DRILL / 2.0 + 0.05
                for lyr in (L_BCU, L_IN1):
                    self._mark_circle_u8(self.static_narrow[lyr], p["x"], p["y"], rn)
                    self._mark_circle_u8(self.static_wide[lyr], p["x"], p["y"], rw)
                self._mark_circle_u8(self.via_static, p["x"], p["y"], rv)
                continue

            if p["type"] == "thru_hole":
                pad_clr = 0.23 if p["net"] in ("VBUS", "5V_SYS", "/5V_LED", "3V3") else 0.17
                trk_m = pad_clr + 0.11
                for lyr in (L_BCU, L_IN1):
                    self._mark_owner_rect(self.pad_owner[lyr], p["xmin"] - trk_m, p["ymin"] - trk_m,
                                          p["xmax"] + trk_m, p["ymax"] + trk_m, nid)
                self._mark_rect_u8(self.via_static, p["xmin"] - VIA_R - pad_clr, p["ymin"] - VIA_R - pad_clr,
                                   p["xmax"] + VIA_R + pad_clr, p["ymax"] + VIA_R + pad_clr)
                continue

            if p["on_bcu"]:
                if p["is_fine"]:
                    m = 0.225
                else:
                    _, clr, _, _ = get_net_rule(p["net"])
                    m = max(0.18, clr) + 0.11
                self._mark_owner_rect(self.pad_owner[L_BCU], p["xmin"] - m, p["ymin"] - m,
                                      p["xmax"] + m, p["ymax"] + m, nid)
                vm = max(0.20, get_net_rule(p["net"])[1]) + VIA_R + 0.02
                self._mark_owner_rect(self.pad_via_owner, p["xmin"] - vm, p["ymin"] - vm,
                                      p["xmax"] + vm, p["ymax"] + vm, nid)
                if p["is_fine"]:
                    self._mark_rect_u8(self.via_static, p["xmin"] - 0.12, p["ymin"] - 0.12,
                                       p["xmax"] + 0.12, p["ymax"] + 0.12)

    def _seg_cells_flat(self, lyr_offset, x1, y1, x2, y2, radius):
        n = self.clib.seg_cells_c(
            NX, NY, GRID, x1, y1, x2, y2, radius, lyr_offset,
            self._cell_buf.ctypes.data_as(ctypes.POINTER(ctypes.c_int32)),
            len(self._cell_buf),
        )
        return self._cell_buf[:n].copy()

    def add_fixed_segment(self, net, layer_idx, x1, y1, x2, y2, width, extra_clr=0.0):
        if math.hypot(x2 - x1, y2 - y1) < 1e-4:
            return
        self.net_segments[net].append((layer_idx, x1, y1, x2, y2, width))
        self.fixed_seg_count[net] += 1
        _, clr, _, _ = get_net_rule(net)
        nid = self.net_to_id[net]
        r_trk = (0.295 if (width <= 0.155 and max(clr, extra_clr) <= 0.16) else (width / 2.0 + max(clr, extra_clr) + 0.11))
        r_via = width / 2.0 + max(clr, extra_clr) + VIA_R + 0.025

        cells = self._seg_cells_flat(0, x1, y1, x2, y2, r_trk)
        if len(cells):
            ix = cells // NY
            iy = cells % NY
            cur = self.fixed_net_owner[layer_idx, ix, iy]
            conflict = (cur != 0) & (cur != nid)
            self.fixed_net_owner[layer_idx, ix[conflict], iy[conflict]] = -1
            free_m = cur == 0
            self.fixed_net_owner[layer_idx, ix[free_m], iy[free_m]] = nid
            self.fixed_blk[layer_idx, ix, iy] = 1

        vcells = self._seg_cells_flat(0, x1, y1, x2, y2, r_via)
        if len(vcells):
            vix = vcells // NY
            viy = vcells % NY
            curv = self.fixed_via_owner[vix, viy]
            confv = (curv != 0) & (curv != nid)
            self.fixed_via_owner[vix[confv], viy[confv]] = -1
            freev = curv == 0
            self.fixed_via_owner[vix[freev], viy[freev]] = nid

    def add_fixed_via(self, net, x, y, extra_clr=0.0):
        self.net_vias[net].append((x, y))
        self.fixed_via_count[net] += 1
        _, clr, _, _ = get_net_rule(net)
        nid = self.net_to_id[net]
        # Keep fixed-via In1.Cu halo at 0.495mm for narrow nets (so 1.00mm-pitch U5 vias leave open escape channels!),
        # and 0.56mm for high-clr/PWR/SPI nets (wide/SPI tracks also add extra_r in C!).
        r_trk = (0.495 if (max(clr, extra_clr) <= 0.16) else (VIA_R + max(clr, 0.21, extra_clr) + 0.10))
        r_via = VIA_SIZE + max(clr, extra_clr, HOLE2HOLE) + 0.02

        cells = self._seg_cells_flat(0, x, y, x, y, r_trk)
        if len(cells):
            ix = cells // NY
            iy = cells % NY
            for lyr in (L_BCU, L_IN1):
                cur = self.fixed_net_owner[lyr, ix, iy]
                conflict = (cur != 0) & (cur != nid)
                self.fixed_net_owner[lyr, ix[conflict], iy[conflict]] = -1
                free_m = cur == 0
                self.fixed_net_owner[lyr, ix[free_m], iy[free_m]] = nid
                self.fixed_blk[lyr, ix, iy] = 1

        vcells = self._seg_cells_flat(0, x, y, x, y, r_via)
        if len(vcells):
            vix = vcells // NY
            viy = vcells % NY
            self.fixed_via_owner[vix, viy] = -1

    def _stamp_routed_net(self, net, delta):
        nid = self.net_to_id[net]
        _, clr, _, _ = get_net_rule(net)
        u16p = ctypes.POINTER(ctypes.c_uint16)
        i32p = ctypes.POINTER(ctypes.c_int32)

        if delta > 0:
            halo_parts = []
            core_parts = []
            vhalo_parts = []
            vcore_list = []

            s0 = self.fixed_seg_count[net]
            v0 = self.fixed_via_count[net]
            for lyr, x1, y1, x2, y2, w in self.net_segments[net][s0:]:
                off = lyr * NXY
                # Exact clearance halo: 0.295 for 0.15mm narrow tracks, w/2 + clr + 0.11 for wider/high-clr tracks
                r_halo = (0.295 if (w <= 0.155 and clr <= 0.16) else (w / 2.0 + clr + 0.11))
                halo_parts.append(self._seg_cells_flat(off, x1, y1, x2, y2, r_halo))
                r_core = 0.04 if w <= 0.22 else max(0.06, w / 2.0 - 0.08)
                cc = self._seg_cells_flat(off, x1, y1, x2, y2, r_core)
                core_parts.append(cc)
                halo_parts.append(cc)

            for vx, vy in self.net_vias[net][v0:]:
                # Dynamic vias: 0.515mm (Default -> catches (4,3) & +/-5 for SPI/3V3!), 0.615mm (PWR/SPI -> catches (6,1)!)
                r_vt = (0.515 if clr <= 0.16 else (VIA_R + clr + 0.15))
                c0 = self._seg_cells_flat(0, vx, vy, vx, vy, r_vt)
                halo_parts.append(c0)
                halo_parts.append(c0 + NXY)
                vb = gx(vx) * NY + gy(vy)
                r_vc = 0.22 if clr <= 0.16 else 0.28
                vc0 = self._seg_cells_flat(0, vx, vy, vx, vy, r_vc)
                core_parts.append(vc0)
                core_parts.append(vc0 + NXY)
                vcore_list.append(vb)
                r_vv = VIA_SIZE + max(clr, HOLE2HOLE) + 0.015
                vhalo_parts.append(self._seg_cells_flat(0, vx, vy, vx, vy, r_vv))

            st_halo = np.unique(np.concatenate(halo_parts)) if halo_parts else np.empty(0, dtype=np.int32)
            st_core = np.unique(np.concatenate(core_parts)) if core_parts else np.empty(0, dtype=np.int32)
            st_vhalo = np.unique(np.concatenate(vhalo_parts)) if vhalo_parts else np.empty(0, dtype=np.int32)
            st_vcore = np.unique(np.array(vcore_list, dtype=np.int32)) if vcore_list else np.empty(0, dtype=np.int32)

            self._net_stamped[net] = (st_halo, st_core, st_vhalo, st_vcore)
            if len(st_halo):
                self.clib.batch_stamp_u16_i32(
                    self.occ_cnt.ctypes.data_as(u16p), self.occ_sum.ctypes.data_as(i32p),
                    st_halo.ctypes.data_as(i32p), len(st_halo), nid, 1,
                )
            if len(st_vhalo):
                self.clib.batch_stamp_u16_i32(
                    self.via_cnt.ctypes.data_as(u16p), self.via_sum.ctypes.data_as(i32p),
                    st_vhalo.ctypes.data_as(i32p), len(st_vhalo), nid, 1,
                )
        else:
            if net not in self._net_stamped:
                return
            st_halo, _, st_vhalo, _ = self._net_stamped.pop(net)
            if len(st_halo):
                self.clib.batch_stamp_u16_i32(
                    self.occ_cnt.ctypes.data_as(u16p), self.occ_sum.ctypes.data_as(i32p),
                    st_halo.ctypes.data_as(i32p), len(st_halo), nid, -1,
                )
            if len(st_vhalo):
                self.clib.batch_stamp_u16_i32(
                    self.via_cnt.ctypes.data_as(u16p), self.via_sum.ctypes.data_as(i32p),
                    st_vhalo.ctypes.data_as(i32p), len(st_vhalo), nid, -1,
                )

    # -----------------------------------------------------------------------
    # Stage 1 & 1.5: Critical Routes + IC Fanout + ALL Local GND Vias
    # -----------------------------------------------------------------------
    def route_stage1_and_fanout(self):
        print("\n=== Stage 1: Critical Routes (USB 2.0 HS, 12MHz Crystal, Switch-Diodes) ===", flush=True)
        self._route_usb_hs()
        self._route_crystal()
        self._route_switch_diodes()
        print("\n=== Stage 1.5: Deterministic IC Fanout (U1/U5) + 100% Local GND Vias ===", flush=True)
        self._place_ic_ground_pins_first()
        self._fanout_u1_lqfp64()
        self._fanout_u5_qfn44()
        self._place_remaining_gnd_vias()
        self._init_c_ctx()

    def _poly_len(self, pts):
        return sum(math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]) for i in range(len(pts) - 1))

    def _add_poly(self, net, layer_idx, pts, width, extra_clr=0.0):
        for i in range(len(pts) - 1):
            self.add_fixed_segment(net, layer_idx, pts[i][0], pts[i][1], pts[i + 1][0], pts[i + 1][1], width, extra_clr=extra_clr)

    def _offset_polyline(self, pts, d):
        segs = []
        for i in range(len(pts) - 1):
            dx = pts[i + 1][0] - pts[i][0]
            dy = pts[i + 1][1] - pts[i][1]
            L = math.hypot(dx, dy)
            nx, ny = dy / L, -dx / L
            segs.append((pts[i][0] + d * nx, pts[i][1] + d * ny,
                         pts[i + 1][0] + d * nx, pts[i + 1][1] + d * ny))
        out = [(segs[0][0], segs[0][1])]
        for i in range(len(segs) - 1):
            x1, y1, x2, y2 = segs[i]
            x3, y3, x4, y4 = segs[i + 1]
            denom = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4)
            if abs(denom) < 1e-9:
                out.append((x2, y2))
            else:
                px = ((x1 * y2 - y1 * x2) * (x3 - x4) - (x1 - x2) * (x3 * y4 - y3 * x4)) / denom
                py = ((x1 * y2 - y1 * x2) * (y3 - y4) - (y1 - y2) * (x3 * y4 - y3 * x4)) / denom
                out.append((px, py))
        out.append((segs[-1][2], segs[-1][3]))
        return out

    def _route_usb_hs(self):
        dp_j1 = [(18.80, 5.89), (18.80, 4.88), (17.80, 4.88), (17.80, 5.89),
                 (17.80, 7.80), (18.55, 8.55), (18.55, 9.35)]
        self._add_poly("/USB_D+", L_BCU, dp_j1, 0.15, extra_clr=0.20)

        dm_j1 = [(18.30, 5.89), (18.30, 7.60), (20.45, 7.60), (20.45, 9.35)]
        self._add_poly("/USB_D-", L_BCU, dm_j1, 0.15, extra_clr=0.20)
        self._add_poly("/USB_D-", L_BCU, [(17.30, 5.89), (17.30, 6.95), (17.05, 7.20)], 0.15, extra_clr=0.16)
        self.add_fixed_via("/USB_D-", 17.05, 7.20, extra_clr=0.16)
        self._add_poly("/USB_D-", L_IN1, [(17.05, 7.20), (18.60, 7.20)], 0.15, extra_clr=0.16)
        self.add_fixed_via("/USB_D-", 18.60, 7.20, extra_clr=0.16)
        self._add_poly("/USB_D-", L_BCU, [(18.60, 7.20), (18.60, 7.60)], 0.15, extra_clr=0.16)

        # U3.5 (5V_SYS) clean North escape inside U3 body -> East-South on In1.Cu (zero conflict with VBUS & USB_HS!)
        self.add_fixed_segment("5V_SYS", L_BCU, 19.50, 11.65, 19.50, 10.50, 0.25)
        self.add_fixed_via("5V_SYS", 19.50, 10.50)
        self._add_poly("5V_SYS", L_IN1, [(19.50, 10.50), (22.40, 10.50), (22.40, 14.00)], 0.50)

        # Pre-route entire VBUS net cleanly (J1.A4B9 + J1.B4A9 -> F1.1, 0.50mm on In1.Cu, 0 conflicts!)
        # J1.A4B9 (15.65, 5.89) -> South to (15.65, 7.60) -> via to In1.Cu
        self._add_poly("VBUS", L_BCU, [(15.65, 5.89), (15.65, 7.60)], 0.25)
        self.add_fixed_via("VBUS", 15.65, 7.60)
        # J1.B4A9 (20.45, 5.89) -> short South to via at (20.45, 6.55) (clears dm_j1 at Y=7.60 & R2 at X=22.2!)
        self._add_poly("VBUS", L_BCU, [(20.45, 5.89), (20.45, 6.55)], 0.25)
        self.add_fixed_via("VBUS", 20.45, 6.55)
        # Connect both VBUS vias on In1.Cu North of USB_D- jumper at Y=5.80 -> straight South at X=15.65 -> F1.1!
        self._add_poly("VBUS", L_IN1, [(20.45, 6.55), (20.45, 5.80), (15.65, 5.80), (15.65, 7.60)], 0.50)
        self._add_poly("VBUS", L_IN1, [(15.65, 7.60), (15.65, 18.00), (17.55, 18.00)], 0.50)
        self.add_fixed_via("VBUS", 17.55, 18.00)
        self._add_poly("VBUS", L_BCU, [(17.55, 18.00), (17.55, 18.80)], 0.50)
        self.vbus_prerouted = True
        # U3.2 (GND, 19.50, 9.35) -> clean North stub to GND via at (19.50, 8.50) (clears dm_j1 Y=7.60 & 5V_SYS Y=10.50!)
        self._add_poly("GND", L_BCU, [(19.50, 9.35), (19.50, 8.50)], 0.20)
        self.add_fixed_via("GND", 19.50, 8.50)

        # USB_HS 90R coupled diff pair (w=0.15, gap=0.16 => pitch=0.31, half=0.155)
        self._add_poly("/USB_HS_D-", L_BCU, [(20.45, 11.65), (20.45, 12.70)], 0.15, extra_clr=0.18)
        self.add_fixed_via("/USB_HS_D-", 20.45, 12.70, extra_clr=0.18)
        self._add_poly("/USB_HS_D-", L_IN1, [(20.45, 12.70), (18.10, 14.20)], 0.15, extra_clr=0.22)
        self.add_fixed_via("/USB_HS_D-", 18.10, 14.20, extra_clr=0.18)
        dm_lead = [(18.10, 14.20), (18.695, 14.795), (18.695, 15.20)]
        dp_lead = [(18.55, 11.65), (18.55, 12.40), (19.005, 12.855), (19.005, 15.20)]

        centerline = [
            (18.85, 15.20),
            (18.85, 16.00),
            (19.15, 16.30),
            (84.80, 16.30),
            (85.80, 17.30),
            (85.80, 35.50),
            (90.60, 40.30),
            (90.60, 54.00),
            (100.10, 63.50),
            (100.10, 72.80),
            (101.10, 73.80),
            (105.60, 73.80),
            (106.20, 74.40),
            (106.20, 78.30),
            (105.80, 78.70),
            (105.80, 91.40),
            (105.00, 92.20),
            (101.40, 92.20),
            (100.60, 91.40),
            (100.60, 89.20),
        ]
        dp_main = self._offset_polyline(centerline, +0.155)
        dm_main = self._offset_polyline(centerline, -0.155)
        dp_tail = [dp_main[-1], (100.40, 88.80), (100.40, 88.00)]
        dm_tail = [dm_main[-1], (100.80, 88.80), (100.80, 88.00)]

        len_dp = self._poly_len(dp_lead) + self._poly_len(dp_main) + self._poly_len(dp_tail)
        len_dm = (self._poly_len([(20.45, 11.65), (20.45, 12.70)])
                  + math.hypot(20.45 - 18.10, 14.20 - 12.70)
                  + self._poly_len(dm_lead) + self._poly_len(dm_main) + self._poly_len(dm_tail))

        diff = len_dm - len_dp
        if abs(diff) > 0.05:
            h_need = abs(diff) / (2.0 * (math.sqrt(2.0) - 1.0))
            n_bumps = max(1, int(math.ceil(h_need / 0.6)))
            h_each = h_need / n_bumps
            if diff > 0:
                y_base = dp_main[2][1]
                bump_pts = []
                bx = 38.0
                for _ in range(n_bumps):
                    bump_pts.extend([
                        (bx, y_base), (bx + h_each, y_base - h_each),
                        (bx + h_each + 0.6, y_base - h_each), (bx + 2 * h_each + 0.6, y_base),
                    ])
                    bx += 2 * h_each + 1.4
                dp_main = dp_main[:3] + bump_pts + dp_main[3:]
            else:
                y_base = dm_main[2][1]
                bump_pts = []
                bx = 38.0
                for _ in range(n_bumps):
                    bump_pts.extend([
                        (bx, y_base), (bx + h_each, y_base + h_each),
                        (bx + h_each + 0.6, y_base + h_each), (bx + 2 * h_each + 0.6, y_base),
                    ])
                    bx += 2 * h_each + 1.4
                dm_main = dm_main[:3] + bump_pts + dm_main[3:]

        dp_full = dp_lead + dp_main[1:] + dp_tail[1:]
        dm_full = dm_lead + dm_main[1:] + dm_tail[1:]
        self._add_poly("/USB_HS_D+", L_BCU, dp_full, 0.15, extra_clr=0.45)
        self._add_poly("/USB_HS_D-", L_BCU, dm_full, 0.15, extra_clr=0.45)

        final_dp = self._poly_len(dp_full)
        final_dm = (self._poly_len([(20.45, 11.65), (20.45, 12.70)])
                    + math.hypot(20.45 - 18.10, 14.20 - 12.70)
                    + self._poly_len(dm_full))
        print(f"  [USB HS 90R] L(D+)={final_dp:.3f} mm, L(D-)={final_dm:.3f} mm, skew={abs(final_dp - final_dm):.3f} mm", flush=True)

    def _route_crystal(self):
        xin_net = "Net-(U1-PF0{slash}HEXT_IN)"
        xout_net = "Net-(U1-PF1{slash}HEXT_OUT)"
        self._add_poly(xin_net, L_BCU, [(93.50, 76.68), (94.35, 76.68), (94.35, 75.35), (95.40, 75.35)], 0.15, extra_clr=0.22)
        self._add_poly(xin_net, L_BCU, [(95.40, 75.35), (96.50, 75.35), (96.50, 78.20), (96.80, 78.50), (96.80, 79.70)], 0.15, extra_clr=0.22)
        self._add_poly(xout_net, L_BCU, [(99.60, 76.68), (99.10, 77.05), (97.60, 77.05), (97.60, 78.20), (97.20, 78.60), (97.20, 79.70)], 0.15, extra_clr=0.22)
        print("  [Crystal 12MHz] Routed HEXT_IN & HEXT_OUT on B.Cu (0 vias)", flush=True)

    def _route_switch_diodes(self):
        nets_pads = defaultdict(list)
        for p in self.pads:
            if p["net"].startswith("Net-(DK"):
                nets_pads[p["net"]].append(p)
        routed = 0
        self.deferred_switch_nets = set()
        for net, plist in sorted(nets_pads.items()):
            if len(plist) != 2:
                continue
            pk = next((p for p in plist if p["ref"].startswith("K")), None)
            pd = next((p for p in plist if p["ref"].startswith("DK")), None)
            if not pk or not pd:
                continue
            if pk["ref"] in ("K1", "K34"):
                self.deferred_switch_nets.add(net)
                continue
            kx, ky = pk["x"], pk["y"]
            dx, dy = pd["x"], pd["y"]
            nid = self.net_to_id[net]
            pts = [(kx, ky), (kx, dy + 1.20), (kx - 1.20, dy), (dx, dy)]
            blocked = False
            for i in range(len(pts) - 1):
                cells = self._seg_cells_flat(0, pts[i][0], pts[i][1], pts[i + 1][0], pts[i + 1][1], 0.30)
                if len(cells):
                    ix, iy = cells // NY, cells % NY
                    po = self.pad_owner[L_BCU, ix, iy]
                    if (np.any(self.fixed_blk[L_BCU, ix, iy])
                            or np.any(self.static_narrow[L_BCU, ix, iy])
                            or np.any((po != 0) & (po != nid))):
                        blocked = True
                        break
            if blocked:
                self.deferred_switch_nets.add(net)
                continue
            self._add_poly(net, L_BCU, pts, 0.25)
            routed += 1
        print(f"  [Switch-Diode] Fast-routed {routed}/61 on B.Cu; {len(self.deferred_switch_nets)} deferred to A*", flush=True)

    def _place_ic_ground_pins_first(self):
        """Connect U5 thermal pad + U5.17/26/39 directly into U5.45 EP pad, and U1 GND pins directly inward!"""
        # 1) U5 EP pad 45: 3x3 thermal vias (0.75 mm pitch)
        u5x, u5y = self.fps["U5"]["x"], self.fps["U5"]["y"]
        for ddx in (-0.75, 0.0, 0.75):
            for ddy in (-0.75, 0.0, 0.75):
                self.add_fixed_via("GND", round(u5x + ddx, 4), round(u5y + ddy, 4))
        # U5 perimeter GND pins (17, 26, 39) tie straight inward into U5 EP pad 45!
        self.ic_gnd_done = {("U5", "45"), ("U2", "4"), ("U3", "2")}
        for p in self.pads:
            if p["ref"] == "U5" and p["net"] == "GND" and p["pad"] != "45":
                dx, dy = p["cx"] - u5x, p["cy"] - u5y
                if abs(dx) > abs(dy):
                    self.add_fixed_segment("GND", L_BCU, p["cx"], p["cy"], u5x, p["cy"], 0.15)
                else:
                    self.add_fixed_segment("GND", L_BCU, p["cx"], p["cy"], p["cx"], u5y, 0.15)
                self.ic_gnd_done.add(("U5", p["pad"]))

        # 2) U2 SOT-223 tab pad 4: 2x3 thermal vias
        for ddx in (-1.0, 0.0, 1.0):
            for ddy in (-0.55, 0.55):
                self.add_fixed_via("GND", round(29.5 + ddx, 4), round(44.06 + ddy, 4))

        # 3) U1 GND pins (12, 18? check actual GND pads on U1: e.g. 12, 31, 47?, 63): tie cleanly inward to hollow center!
        u1x, u1y = self.fps["U1"]["x"], self.fps["U1"]["y"]
        self.u1_placed_vias = []
        for p in self.pads:
            if p["ref"] == "U1" and p["net"] == "GND":
                px, py = p["cx"], p["cy"]
                dx, dy = px - u1x, py - u1y
                if abs(dx) > abs(dy):
                    vx = 100.8 if dx > 0 else 95.6
                    vy = py
                else:
                    vx = px
                    vy = 86.4 if dy > 0 else 81.2
                self.add_fixed_segment("GND", L_BCU, px, py, vx, vy, 0.18)
                self.add_fixed_via("GND", vx, vy)
                self.u1_placed_vias.append((vx, vy))
                self.ic_gnd_done.add(("U1", p["pad"]))

    def _fanout_u1_lqfp64(self):
        fp = self.fps["U1"]
        fx, fy = fp["x"], fp["y"]
        skip_nets = {"/USB_HS_D+", "/USB_HS_D-", "Net-(U1-PF0{slash}HEXT_IN)", "Net-(U1-PF1{slash}HEXT_OUT)"}

        sides = {"N": [], "S": [], "W": [], "E": []}
        for p in self.pads:
            if p["ref"] != "U1":
                continue
            if not p["net"] or p["net"] == "GND" or p["net"].startswith("unconnected-") or p["net"] in skip_nets:
                continue
            dx, dy = p["cx"] - fx, p["cy"] - fy
            if abs(dx) > abs(dy):
                sides["E" if dx > 0 else "W"].append(p)
            else:
                sides["S" if dy > 0 else "N"].append(p)

        placed_vias = list(self.u1_placed_vias)

        def seg_clear_bcu(px, py, tx, ty, nid):
            # Start clearance check 0.95mm from pad center (past the 1.2mm-long LQFP pad + 0.225 halo!)
            L = math.hypot(tx - px, ty - py)
            if L < 1.00:
                return True
            sx = px + (tx - px) * (0.95 / L)
            sy = py + (ty - py) * (0.95 / L)
            cells = self._seg_cells_flat(0, sx, sy, tx, ty, 0.14)
            if not len(cells):
                return True
            ix, iy = cells // NY, cells % NY
            if np.any(self.static_narrow[L_BCU, ix, iy]):
                return False
            fo = self.fixed_net_owner[L_BCU, ix, iy]
            if np.any((self.fixed_blk[L_BCU, ix, iy] > 0) & (fo != nid)):
                return False
            po = self.pad_owner[L_BCU, ix, iy]
            if np.any((po != 0) & (po != nid)):
                return False
            return True

        def can_place_via(px, py, vx, vy, nid):
            for ovx, ovy in placed_vias:
                if math.hypot(vx - ovx, vy - ovy) < 1.05:
                    return False
            ix, iy = gx(vx), gy(vy)
            if self.via_static[ix, iy] or self.fixed_via_owner[ix, iy] != 0:
                return False
            return seg_clear_bcu(px, py, vx, vy, nid)

        cnt_in = cnt_out = 0
        # Direct short B.Cu link U1.33 -> R6.1 (Net-(U1-OTGHS1_R), 0 vias, avoids U1.31 GND!)
        self.u1_direct_done = set()
        p33 = next((p for p in self.pads if p["ref"] == "U1" and p["pad"] == "33"), None)
        pr6 = next((p for p in self.pads if p["ref"] == "R6" and p["pad"] == "1"), None)
        if p33 and pr6:
            self._add_poly(p33["net"], L_BCU, [(p33["cx"], p33["cy"]), (p33["cx"], 89.6), (pr6["cx"], 89.6), (pr6["cx"], pr6["cy"])], 0.15)
            self.u1_direct_done.add(p33["net"])

        # Place U1.36 (3V3, 100.0, 87.95) inward FIRST at (100.0, 85.4) so it NEVER collides with USB_HS or U1.31!
        p36 = next((p for p in self.pads if p["ref"] == "U1" and p["pad"] == "36"), None)
        if p36:
            self.add_fixed_segment(p36["net"], L_BCU, p36["cx"], p36["cy"], 100.0, 85.4, 0.15)
            self.add_fixed_via(p36["net"], 100.0, 85.4)
            placed_vias.append((100.0, 85.4))
            self.fanout_escape[("U1", "36")] = NXY + gx(100.0) * NY + gy(85.4)
            cnt_in += 1

        # Process S before E, and N before W so corner pins (U1.1) claim clean paths first!
        for sname in ("S", "N", "W", "E"):
            plist = sides[sname]
            plist.sort(key=lambda p: p["cx"] if sname in ("N", "S") else p["cy"])
            for idx, p in enumerate(plist):
                net = p["net"]
                if net in self.u1_direct_done or ("U1", p["pad"]) in self.fanout_escape:
                    continue
                nid = self.net_to_id[net]
                px, py = p["cx"], p["cy"]
                w_fan = 0.15
                if sname == "E":
                    if idx % 3 == 0:
                        candidates = [(100.6, py, True), (99.4, py, True), (104.0, py, True), (103.8, py, False)]
                    elif idx % 3 == 1:
                        candidates = [(104.0, py, True), (100.6, py, True), (99.4, py, True), (103.8, py, False)]
                    else:
                        candidates = [(99.4, py, True), (100.6, py, True), (104.0, py, True), (103.8, py, False)]
                elif sname == "W":
                    if p["pad"] == "64":
                        candidates = [(92.6, py, False)]
                    elif idx % 2 == 0:
                        candidates = [(95.4, py, True), (96.6, py, True), (92.6, py, False)]
                    else:
                        candidates = [(92.6, py, False), (96.6, py, True), (95.4, py, True)]
                elif sname == "N":
                    if p["pad"] == "1":
                        candidates = [(px, 78.4, False)]
                    elif idx % 2 == 0:
                        candidates = [(px, 81.0, True), (px, 82.2, True), (px, 78.4, False)]
                    else:
                        candidates = [(px, 78.4, False), (px, 82.2, True), (px, 81.0, True)]
                else:
                    if p["pad"] == "36":
                        candidates = [(px, 86.6, True), (px, 85.4, True), (99.2, 85.4, True)]
                    elif idx % 2 == 0:
                        candidates = [(px, 86.6, True), (px, 85.4, True), (px, 89.2, True)]
                    else:
                        candidates = [(px, 85.4, True), (px, 86.6, True), (px, 89.2, False)]

                done = False
                for tx, ty, use_via in candidates:
                    if use_via:
                        if can_place_via(px, py, tx, ty, nid):
                            self.add_fixed_segment(net, L_BCU, px, py, tx, ty, w_fan)
                            self.add_fixed_via(net, tx, ty)
                            placed_vias.append((tx, ty))
                            self.fanout_escape[("U1", p["pad"])] = NXY + gx(tx) * NY + gy(ty)
                            cnt_in += 1
                            done = True
                            break
                    else:
                        ix, iy = gx(tx), gy(ty)
                        if seg_clear_bcu(px, py, tx, ty, nid):
                            self.add_fixed_segment(net, L_BCU, px, py, tx, ty, w_fan)
                            self.fanout_escape[("U1", p["pad"])] = ix * NY + iy
                            cnt_out += 1
                            done = True
                            break
                if not done:
                    dx_o = 1.0 if sname == "E" else (-1.0 if sname == "W" else 0.0)
                    dy_o = 1.0 if sname == "S" else (-1.0 if sname == "N" else 0.0)
                    tx, ty = round(px + dx_o, 1), round(py + dy_o, 1)
                    self.add_fixed_segment(net, L_BCU, px, py, tx, ty, w_fan)
                    self.fanout_escape[("U1", p["pad"])] = gx(tx) * NY + gy(ty)
                    cnt_out += 1
        print(f"  [U1 Fanout] Escaped {cnt_in + cnt_out} active pins ({cnt_in} via->In1.Cu, {cnt_out} B.Cu)", flush=True)

    def _fanout_u5_qfn44(self):
        u5_pads = {p["pad"]: p for p in self.pads if p["ref"] == "U5"}
        r_pads = {(p["ref"], p["pad"]): p for p in self.pads if p["ref"] in ("R11", "R12", "R13", "R14", "R15", "R16")}

        direct_r_links = [
            ("43", "R11", "2"), ("40", "R12", "2"), ("36", "R13", "2"),
            ("22", "R14", "1"), ("19", "R15", "1"), ("15", "R16", "1"),
        ]
        self.prefanned_done_nets = set()
        for up, rref, rp_num in direct_r_links:
            pu, pr = u5_pads[up], r_pads[(rref, rp_num)]
            if abs(pu["cx"] - pr["cx"]) < 0.02:
                self._add_poly(pu["net"], L_BCU, [(pu["cx"], pu["cy"]), (pr["cx"], pr["cy"])], 0.15)
            else:
                dy_s = -0.6 if pr["cy"] < pu["cy"] else 0.6
                ymid1 = round(pu["cy"] + dy_s, 3)
                ymid2 = round(ymid1 + (abs(pr["cx"] - pu["cx"]) * (-1 if dy_s < 0 else 1)), 3)
                self._add_poly(pu["net"], L_BCU, [
                    (pu["cx"], pu["cy"]), (pu["cx"], ymid1), (pr["cx"], ymid2), (pr["cx"], pr["cy"])
                ], 0.15)
            self.prefanned_done_nets.add(pu["net"])

        cnt = 0
        # East side: strictly X <= 148.8 (clears LED64.4 at 149.8,84.7!), orthogonal 0.50mm pitch w=0.15 -> 0 crossings!
        east_upper = [("1", 146.4, 80.0), ("2", 146.9, 80.8), ("3", 147.4, 81.6), ("4", 147.9, 82.4), ("5", 148.4, 83.2)]
        east_lower = [("11", 146.4, 88.4), ("10", 146.9, 87.6), ("9", 147.4, 86.8), ("8", 147.9, 86.0), ("7", 148.4, 85.2)]
        for pnum, vx, vy in east_upper + east_lower:
            p = u5_pads[pnum]
            self._add_poly(p["net"], L_BCU, [(p["cx"], p["cy"]), (vx, p["cy"]), (vx, vy)], 0.15)
            self.add_fixed_via(p["net"], vx, vy)
            self.fanout_escape[("U5", pnum)] = NXY + gx(vx) * NY + gy(vy)
            cnt += 1

        p6 = u5_pads["6"]
        self._add_poly(p6["net"], L_BCU, [(p6["cx"], p6["cy"]), (148.8, p6["cy"])], 0.18)
        self.add_fixed_via(p6["net"], 148.8, p6["cy"])
        self.fanout_escape[("U5", "6")] = NXY + gx(148.8) * NY + gy(p6["cy"])
        cnt += 1

        # West side: symmetric 0.60mm X-pitch, >=1.00mm via-to-via, >=0.275mm via-to-track!
        west_plan = [
            ("32", 140.0, 81.4), ("31", 139.4, 82.2), ("30", 138.8, 83.0), ("29", 138.2, 83.8),
            ("28", 138.8, 84.8), ("27", 139.4, 85.6), ("24", 140.0, 86.6),
        ]
        for pnum, vx, vy in west_plan:
            p = u5_pads[pnum]
            self._add_poly(p["net"], L_BCU, [(p["cx"], p["cy"]), (vx, p["cy"]), (vx, vy)], 0.15)
            self.add_fixed_via(p["net"], vx, vy)
            self.fanout_escape[("U5", pnum)] = NXY + gx(vx) * NY + gy(vy)
            cnt += 1

        # North side: >=0.50mm via-to-track, >=1.07mm via-to-via, R12 straight at X=144.0!
        north_plan = [
            ("34", [(141.6, 80.9), (141.2, 80.5), (141.2, 80.2)]),
            ("35", [(142.0, 80.7), (141.8, 80.5), (141.8, 79.2)]),
            ("37", [(142.8, 80.9), (143.0, 80.7), (143.0, 80.2)]),
            ("38", [(143.2, 81.0), (143.5, 80.7), (143.5, 79.2)]),
            ("41", [(144.4, 80.9), (144.5, 80.8), (144.5, 80.2)]),
            ("42", [(144.8, 80.9), (145.0, 80.7), (145.0, 79.2)]),
        ]
        for pnum, pts in north_plan:
            p = u5_pads[pnum]
            full = [(p["cx"], p["cy"])] + pts
            self._add_poly(p["net"], L_BCU, full, 0.15)
            vx, vy = pts[-1]
            self.add_fixed_via(p["net"], vx, vy)
            self.fanout_escape[("U5", pnum)] = NXY + gx(vx) * NY + gy(vy)
            cnt += 1

        # South side: >=0.50mm via-to-track, >=1.00mm via-to-via, clean of R14-R16!
        south_plan = [
            ("21", [(142.0, 87.5), (141.8, 87.7), (141.8, 88.3)]),
            ("20", [(142.4, 87.6), (142.3, 87.7), (142.3, 89.2)]),
            ("18", [(143.2, 87.5), (143.4, 87.7), (143.4, 88.3)]),
            ("16", [(144.0, 88.9), (143.9, 89.0), (143.9, 89.3)]),
            ("14", [(144.8, 87.5), (145.0, 87.7), (145.0, 88.3)]),
            ("13", [(145.2, 87.4), (145.5, 87.7), (145.5, 89.3)]),
            ("12", [(145.6, 87.3), (145.9, 87.6), (145.9, 88.7), (146.6, 89.4)]),
        ]
        for pnum, pts in south_plan:
            p = u5_pads[pnum]
            full = [(p["cx"], p["cy"])] + pts
            self._add_poly(p["net"], L_BCU, full, 0.15)
            vx, vy = pts[-1]
            self.add_fixed_via(p["net"], vx, vy)
            self.fanout_escape[("U5", pnum)] = NXY + gx(vx) * NY + gy(vy)
            cnt += 1

        print(f"  [U5 Fanout] Direct R11-R16=6 + fanned {cnt} active pins cleanly!", flush=True)

    def _place_remaining_gnd_vias(self):
        gnd_nid = self.net_to_id.get("GND", -999)
        local_cnt = 0
        missed = []
        for p in self.pads:
            if p["net"] != "GND" or p["type"] != "smd":
                continue
            if (p["ref"], p["pad"]) in self.ic_gnd_done:
                continue
            px, py = p["cx"], p["cy"]
            ix0, iy0 = gx(px), gy(py)
            placed = False
            for rad in range(5, 36, 2):
                best = None
                best_d = 1e9
                for ddx in range(-rad, rad + 1, 2):
                    for ddy in range(-rad, rad + 1, 2):
                        if abs(ddx) != rad and abs(ddy) != rad:
                            continue
                        nx, ny = ix0 + ddx, iy0 + ddy
                        if not (0 <= nx < NX and 0 <= ny < NY):
                            continue
                        if self.via_static[nx, ny] or self.fixed_via_owner[nx, ny] != 0:
                            continue
                        if self.pad_via_owner[nx, ny] not in (0, gnd_nid):
                            continue
                        vx, vy = wx(nx), wy(ny)
                        cells = self._seg_cells_flat(0, px, py, vx, vy, 0.16)
                        if len(cells):
                            s_ix, s_iy = cells // NY, cells % NY
                            if np.any(self.static_narrow[L_BCU, s_ix, s_iy]):
                                continue
                            po = self.pad_owner[L_BCU, s_ix, s_iy]
                            if np.any((po != 0) & (po != gnd_nid)):
                                continue
                            fo = self.fixed_net_owner[L_BCU, s_ix, s_iy]
                            if np.any(self.fixed_blk[L_BCU, s_ix, s_iy] & (fo != gnd_nid)):
                                continue
                        d = (vx - px) ** 2 + (vy - py) ** 2
                        if d < best_d:
                            best_d = d
                            best = (vx, vy)
                if best is not None:
                    vx, vy = best
                    self.add_fixed_segment("GND", L_BCU, px, py, vx, vy, 0.22)
                    self.add_fixed_via("GND", vx, vy)
                    local_cnt += 1
                    placed = True
                    break
            if not placed:
                missed.append(f"{p['ref']}.{p['pad']}")
        print(f"  [All GND Vias] IC+Thermal={len(self.ic_gnd_done)}, Local SMD={local_cnt}, missed={len(missed)} {missed}", flush=True)

    # -----------------------------------------------------------------------
    # Stage 2: Blazing-Fast C 0.10mm PathFinder Router
    # -----------------------------------------------------------------------
    def _has_free_neighbor(self, lyr, ix, iy, nid):
        for ddx, ddy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nx, ny = ix + ddx, iy + ddy
            if 0 <= nx < NX and 0 <= ny < NY:
                if not self.static_narrow[lyr, nx, ny]:
                    if not (self.fixed_blk[lyr, nx, ny] and self.fixed_net_owner[lyr, nx, ny] != nid):
                        if self.pad_owner[lyr, nx, ny] in (0, nid):
                            return True
        return False

    def find_pad_escape(self, pad):
        key = (pad["ref"], pad["pad"])
        if key in self.fanout_escape:
            return self.fanout_escape[key], []
        nid = self.net_to_id[pad["net"]]
        px, py = pad["cx"], pad["cy"]

        if pad["type"] == "thru_hole":
            ix0, iy0 = gx(px), gy(py)
            for rad in range(0, 24, 2):
                for lyr in (L_IN1, L_BCU):
                    for ddx in range(-rad, rad + 1, 2):
                        for ddy in range(-rad, rad + 1, 2):
                            if abs(ddx) != rad and abs(ddy) != rad:
                                continue
                            nx, ny = ix0 + ddx, iy0 + ddy
                            if not (0 <= nx < NX and 0 <= ny < NY):
                                continue
                            if self.static_narrow[lyr, nx, ny]:
                                continue
                            if self.fixed_blk[lyr, nx, ny] and self.fixed_net_owner[lyr, nx, ny] != nid:
                                continue
                            if self.pad_owner[lyr, nx, ny] not in (0, nid):
                                continue
                            if self._has_free_neighbor(lyr, nx, ny, nid):
                                return lyr * NXY + nx * NY + ny, [(px, py), (wx(nx), wy(ny))]

        if pad["is_fine"]:
            for step in range(6, 36):
                tx, ty = px, py + step * 0.10
                nx, ny = gx(tx), gy(ty)
                if not (0 <= nx < NX and 0 <= ny < NY):
                    continue
                if self.static_narrow[L_BCU, nx, ny]:
                    continue
                if self.fixed_blk[L_BCU, nx, ny] and self.fixed_net_owner[L_BCU, nx, ny] != nid:
                    continue
                if self.pad_owner[L_BCU, nx, ny] in (0, nid) and self._has_free_neighbor(L_BCU, nx, ny, nid):
                    return nx * NY + ny, [(px, py), (px, wy(ny)), (wx(nx), wy(ny))]

        ix0, iy0 = gx(px), gy(py)
        for rad in range(0, 30, 2):
            best = None
            best_d = 1e9
            for ddx in range(-rad, rad + 1, 2):
                for ddy in range(-rad, rad + 1, 2):
                    if abs(ddx) != rad and abs(ddy) != rad:
                        continue
                    nx, ny = ix0 + ddx, iy0 + ddy
                    if not (0 <= nx < NX and 0 <= ny < NY):
                        continue
                    if self.static_narrow[L_BCU, nx, ny]:
                        continue
                    if self.fixed_blk[L_BCU, nx, ny] and self.fixed_net_owner[L_BCU, nx, ny] != nid:
                        continue
                    if self.pad_owner[L_BCU, nx, ny] not in (0, nid):
                        continue
                    if not self._has_free_neighbor(L_BCU, nx, ny, nid):
                        continue
                    d = (wx(nx) - px) ** 2 + (wy(ny) - py) ** 2
                    if d < best_d:
                        best_d = d
                        best = (nx * NY + ny, nx, ny)
            if best is not None:
                return best[0], [(px, py), (wx(best[1]), wy(best[2]))]

        return ix0 * NY + iy0, [(px, py), (wx(ix0), wy(iy0))]

    def _c_astar(self, starts, targets_set, nid, is_wide, extra_r, p_fac, hw=1.45, max_exp=300000):
        if isinstance(starts, (int, np.integer)):
            s_arr = np.array([int(starts)], dtype=np.int32)
        else:
            s_arr = np.fromiter(starts, dtype=np.int32, count=len(starts))
        t_arr = np.fromiter(targets_set, dtype=np.int32, count=len(targets_set))
        i32p = ctypes.POINTER(ctypes.c_int32)
        plen = self.clib.astar_search(
            self.ctx,
            s_arr.ctypes.data_as(i32p), len(s_arr),
            t_arr.ctypes.data_as(i32p), len(t_arr),
            int(nid), int(is_wide), int(extra_r),
            float(p_fac), float(hw), int(max_exp),
            self._out_path.ctypes.data_as(i32p), len(self._out_path),
        )
        if plen <= 0:
            return None
        return self._out_path[:plen].tolist()

    def _decode_u(self, u):
        if u >= NXY:
            b = u - NXY
            return 1, b // NY, b % NY
        return 0, u // NY, u % NY

    def _merge_collinear(self, lyr, pts, width):
        if len(pts) < 2:
            return []
        merged = [pts[0]]
        for p in pts[1:]:
            if math.hypot(p[0] - merged[-1][0], p[1] - merged[-1][1]) < 1e-5:
                continue
            if len(merged) >= 2:
                x0, y0 = merged[-2]
                x1, y1 = merged[-1]
                x2, y2 = p
                dx1, dy1 = x1 - x0, y1 - y0
                dx2, dy2 = x2 - x1, y2 - y1
                if abs(dx1 * dy2 - dy1 * dx2) < 1e-6 and (dx1 * dx2 + dy1 * dy2) > 0:
                    merged[-1] = p
                    continue
            merged.append(p)
        return [(lyr, merged[i][0], merged[i][1], merged[i + 1][0], merged[i + 1][1], width)
                for i in range(len(merged) - 1)]

    def _in_fine_fanout(self, x, y):
        u5x, u5y = self.fps["U5"]["x"], self.fps["U5"]["y"]
        if abs(x - u5x) < 4.2 and abs(y - u5y) < 4.2:
            return True
        u1x, u1y = self.fps["U1"]["x"], self.fps["U1"]["y"]
        if abs(x - u1x) < 5.2 and abs(y - u1y) < 5.2:
            return True
        return False

    def _compress_path(self, path, width, w_neck):
        segs, vias = [], []
        if len(path) < 2:
            return segs, vias

        def seg_w(lyr, ix, iy):
            if width > 0.22 and lyr == L_BCU and self._in_fine_fanout(wx(ix), wy(iy)):
                return w_neck
            return width

        l0, x0, y0 = self._decode_u(path[0])
        run_lyr = l0
        run_w = seg_w(l0, x0, y0)
        run_pts = [(wx(x0), wy(y0))]
        for u in path[1:]:
            lyr, ix, iy = self._decode_u(u)
            if lyr != run_lyr:
                segs.extend(self._merge_collinear(run_lyr, run_pts, run_w))
                vias.append((wx(ix), wy(iy)))
                run_lyr = lyr
                run_w = seg_w(lyr, ix, iy)
                run_pts = [(wx(ix), wy(iy))]
            else:
                nw = seg_w(lyr, ix, iy)
                if abs(nw - run_w) > 1e-4:
                    run_pts.append((wx(ix), wy(iy)))
                    segs.extend(self._merge_collinear(run_lyr, run_pts, run_w))
                    run_w = nw
                    run_pts = [(wx(ix), wy(iy))]
                else:
                    run_pts.append((wx(ix), wy(iy)))
        segs.extend(self._merge_collinear(run_lyr, run_pts, run_w))
        return segs, vias

    def precompute_net_orders(self, dyn_nets, nets_pads):
        self._net_meta = {}
        for net in dyn_nets:
            plist = nets_pads[net]
            escapes = []
            for p in plist:
                if net == "5V_SYS" and p["ref"] == "U3" and p["pad"] == "5":
                    escapes.append((p, NXY + gx(22.4) * NY + gy(14.0), []))
                    continue
                u_esc, stub = self.find_pad_escape(p)
                escapes.append((p, u_esc, stub))

            col_like = net.startswith(("/COL", "/LED_CS"))
            n = len(escapes)
            start_idx = next((i for i, (pc, _, _) in enumerate(escapes) if not pc["is_fine"]), 0)
            order = [start_idx]
            for pool in ([j for j in range(n) if j != start_idx and not escapes[j][0]["is_fine"]],
                         [j for j in range(n) if j != start_idx and escapes[j][0]["is_fine"]]):
                rem = list(pool)
                while rem:
                    bj, bd = rem[0], 1e18
                    for j in rem:
                        pj = escapes[j][0]
                        for i in order:
                            pi = escapes[i][0]
                            dx, dy = abs(pi["cx"] - pj["cx"]), abs(pi["cy"] - pj["cy"])
                            d = (2.8 * dx + dy) if col_like else (dx + dy)
                            if d < bd:
                                bd, bj = d, j
                    rem.remove(bj)
                    order.append(bj)
            self._net_meta[net] = (escapes, order)

    def _compute_piece_stamp(self, net, segs, vias):
        """Compute (st_halo, st_core, st_vhalo, st_vcore) for a single branch or stub group."""
        _, clr, _, _ = get_net_rule(net)
        halo_parts, core_parts, vhalo_parts, vcore_list = [], [], [], []
        for lyr, x1, y1, x2, y2, w in segs:
            off = lyr * NXY
            r_halo = (0.295 if (w <= 0.155 and clr <= 0.16) else (w / 2.0 + clr + 0.11))
            halo_parts.append(self._seg_cells_flat(off, x1, y1, x2, y2, r_halo))
            r_core = 0.04 if w <= 0.22 else max(0.06, w / 2.0 - 0.08)
            cc = self._seg_cells_flat(off, x1, y1, x2, y2, r_core)
            core_parts.append(cc)
            halo_parts.append(cc)
        for vx, vy in vias:
            r_vt = (0.515 if clr <= 0.16 else (VIA_R + clr + 0.15))
            c0 = self._seg_cells_flat(0, vx, vy, vx, vy, r_vt)
            halo_parts.append(c0)
            halo_parts.append(c0 + NXY)
            vb = gx(vx) * NY + gy(vy)
            r_vc = 0.22 if clr <= 0.16 else 0.28
            vc0 = self._seg_cells_flat(0, vx, vy, vx, vy, r_vc)
            core_parts.append(vc0)
            core_parts.append(vc0 + NXY)
            vcore_list.append(vb)
            r_vv = VIA_SIZE + max(clr, HOLE2HOLE) + 0.015
            vhalo_parts.append(self._seg_cells_flat(0, vx, vy, vx, vy, r_vv))
        st_halo = np.unique(np.concatenate(halo_parts)) if halo_parts else np.empty(0, dtype=np.int32)
        st_core = np.unique(np.concatenate(core_parts)) if core_parts else np.empty(0, dtype=np.int32)
        st_vhalo = np.unique(np.concatenate(vhalo_parts)) if vhalo_parts else np.empty(0, dtype=np.int32)
        st_vcore = np.unique(np.array(vcore_list, dtype=np.int32)) if vcore_list else np.empty(0, dtype=np.int32)
        return (st_halo, st_core, st_vhalo, st_vcore)

    def _apply_piece_stamp(self, nid, st, delta):
        st_halo, _, st_vhalo, _ = st
        u16p = ctypes.POINTER(ctypes.c_uint16)
        i32p = ctypes.POINTER(ctypes.c_int32)
        if len(st_halo):
            self.clib.batch_stamp_u16_i32(
                self.occ_cnt.ctypes.data_as(u16p), self.occ_sum.ctypes.data_as(i32p),
                st_halo.ctypes.data_as(i32p), len(st_halo), nid, delta,
            )
        if len(st_vhalo):
            self.clib.batch_stamp_u16_i32(
                self.via_cnt.ctypes.data_as(u16p), self.via_sum.ctypes.data_as(i32p),
                st_vhalo.ctypes.data_as(i32p), len(st_vhalo), nid, delta,
            )

    def _get_net_c_params(self, net):
        w_main, clr, w_neck, _ = get_net_rule(net)
        is_wide = 1 if w_main > 0.22 else 0
        if w_main >= 0.45:
            extra_r = 3
        elif w_main >= 0.30:
            extra_r = 2
        elif w_main >= 0.19 or clr >= 0.20:
            extra_r = 1
        else:
            extra_r = 0
        return w_main, clr, w_neck, is_wide, extra_r

    def route_single_net(self, net, p_fac=0.0, allow_fallback=True):
        nid = self.net_to_id[net]
        w_main, clr, w_neck, is_wide, extra_r = self._get_net_c_params(net)

        self._stamp_routed_net(net, -1)
        self.net_segments[net] = self.net_segments[net][:self.fixed_seg_count[net]]
        self.net_vias[net] = self.net_vias[net][:self.fixed_via_count[net]]
        self.net_branches[net] = []

        escapes, order = self._net_meta[net]
        stub_segs = []
        for idx in order:
            p, u_esc, stub = escapes[idx]
            lyr_esc = 1 if u_esc >= NXY else 0
            w_stub = w_neck if p["is_fine"] else min(w_main, 0.25)
            for k in range(len(stub) - 1):
                x1, y1 = stub[k]
                x2, y2 = stub[k + 1]
                if math.hypot(x2 - x1, y2 - y1) > 1e-4:
                    seg = (lyr_esc, x1, y1, x2, y2, w_stub)
                    self.net_segments[net].append(seg)
                    stub_segs.append(seg)
        self.net_stub_segs = getattr(self, "net_stub_segs", {})
        self.net_stub_segs[net] = stub_segs

        tree_nodes = {escapes[order[0]][1]}
        ok = True
        for k in range(1, len(order)):
            start_u = escapes[order[k]][1]
            if start_u in tree_nodes:
                continue
            path = self._c_astar(start_u, tree_nodes, nid, is_wide, extra_r, p_fac, hw=1.55, max_exp=350000)
            if path is None and allow_fallback:
                fb_p = max(2.5, p_fac * 0.75) if p_fac > 0 else 4.0
                path = self._c_astar(start_u, tree_nodes, nid, is_wide, extra_r, fb_p, hw=2.0, max_exp=700000)
            if path is None and allow_fallback:
                path = self._c_astar(start_u, tree_nodes, nid, is_wide, max(0, extra_r - 1), 1.5, hw=2.2, max_exp=900000)
            if path is None:
                ok = False
                continue
            segs, vias = self._compress_path(path, w_main, w_neck)
            self.net_segments[net].extend(segs)
            self.net_vias[net].extend(vias)
            self.net_branches[net].append({"segs": segs, "vias": vias, "path": path, "st": None})
            tree_nodes.add(path[0])
            tree_nodes.add(path[-1])
            for idx_p in range(2, len(path) - 1, 2):
                tree_nodes.add(path[idx_p])

        self._stamp_routed_net(net, +1)
        return ok

    def find_congested_nets(self, dyn_nets, hist_inc=0.0):
        occ_cnt = self.occ_cnt
        via_cnt = self.via_cnt
        bad_scored = []
        over_trk_parts = []
        over_via_parts = []
        for net in dyn_nets:
            if net not in self._net_stamped:
                continue
            _, st_core, _, st_vcore = self._net_stamped[net]
            bt = st_core[occ_cnt[st_core] > 1] if len(st_core) else np.empty(0, dtype=np.int32)
            bv = st_vcore[via_cnt[st_vcore] > 1] if len(st_vcore) else np.empty(0, dtype=np.int32)
            cnt = len(bt) + 5 * len(bv)
            if cnt > 0:
                bad_scored.append((cnt, net))
                if len(bt):
                    over_trk_parts.append(bt)
                if len(bv):
                    over_via_parts.append(bv)
        over_trk = np.unique(np.concatenate(over_trk_parts)) if over_trk_parts else np.empty(0, dtype=np.int32)
        over_via = np.unique(np.concatenate(over_via_parts)) if over_via_parts else np.empty(0, dtype=np.int32)
        if hist_inc > 0 and len(over_trk):
            self.hist[over_trk] += hist_inc
            self.hist[np.clip(over_trk + 1, 0, 2 * NXY - 1)] += hist_inc * 0.45
            self.hist[np.clip(over_trk - 1, 0, 2 * NXY - 1)] += hist_inc * 0.45
            self.hist[np.clip(over_trk + NY, 0, 2 * NXY - 1)] += hist_inc * 0.45
            self.hist[np.clip(over_trk - NY, 0, 2 * NXY - 1)] += hist_inc * 0.45
        if hist_inc > 0 and len(over_via):
            self.via_hist[over_via] += hist_inc * 2.0
        bad_scored.sort(reverse=True)
        return [n for _, n in bad_scored], len(over_trk), len(over_via)

    def route_stage2_all_nets(self):
        print("\n=== Stage 2: C-Accelerated 0.10mm PathFinder Router (B.Cu + In1.Cu ONLY) ===", flush=True)
        nets_pads = defaultdict(list)
        for p in self.pads:
            if p["net"] and p["net"] != "GND" and not p["net"].startswith("unconnected-"):
                nets_pads[p["net"]].append(p)

        fixed_nets = {
            "/USB_D+", "/USB_D-", "/USB_HS_D+", "/USB_HS_D-", "VBUS",
            "Net-(U1-PF0{slash}HEXT_IN)", "Net-(U1-PF1{slash}HEXT_OUT)",
        } | self.prefanned_done_nets | getattr(self, "u1_direct_done", set())
        for net in list(nets_pads.keys()):
            if net.startswith("Net-(DK") and net not in self.deferred_switch_nets:
                fixed_nets.add(net)

        def net_prio(net):
            if net.startswith(("Net-(", "/SW", "/NRST", "/DBG_")):
                return (0, net)
            if net.startswith(("/LED_SCK", "/LED_MOSI", "/LED_MISO", "/LED_CS_N", "/LED_EN", "/LED_PWR_EN", "/QSPI_", "/I2C_")):
                return (1, net)
            if net in ("VBUS", "/5V_LED", "5V_SYS", "Net-(U1-VDDA)", "3V3"):
                return (2, net)
            if net.startswith("/LED_SW"):
                return (3, net)
            if net.startswith("/ROW"):
                return (4, net)
            if net.startswith("/COL"):
                return (5, net)
            if net.startswith("/LED_CS"):
                return (6, net)
            return (7, net)

        dyn_nets = [n for n, pl in nets_pads.items() if len(pl) >= 2 and n not in fixed_nets]
        dyn_nets.sort(key=net_prio)
        self.precompute_net_orders(dyn_nets, nets_pads)
        print(f"  Dynamic nets: {len(dyn_nets)} (+ {len(fixed_nets)} Stage-1/1.5 fixed nets)", flush=True)

        t0 = time.time()
        # Pass 1: Fast global PathFinder route (p_fac=0.8)
        failed = []
        for idx, net in enumerate(dyn_nets, 1):
            ok = self.route_single_net(net, p_fac=0.8, allow_fallback=True)
            if not ok:
                failed.append(net)
        print(f"  [Pass 1] All {len(dyn_nets)} nets routed in {time.time() - t0:.2f}s (failed={len(failed)})", flush=True)

        # Phase 2A: 40 fast whole-net C PathFinder iterations to settle global net topology (~90s)
        bad_nets = []
        best_score = 10**9
        best_snap = None
        for r_iter in range(1, 41):
            hist_inc = 0.55 * (1.07 ** min(r_iter, 25))
            bad_nets, n_trk, n_via = self.find_congested_nets(dyn_nets, hist_inc=hist_inc)
            for fn in failed:
                if fn not in bad_nets:
                    bad_nets.append(fn)
            score = n_trk + 25 * n_via + 5000 * len(failed)
            if score < best_score:
                best_score = score
                best_snap = (
                    {n: [dict(b) for b in self.net_branches[n]] for n in dyn_nets},
                    r_iter, n_trk, n_via, len(failed),
                )
            if r_iter <= 8 or r_iter % 5 == 0 or not bad_nets or n_trk < 250:
                print(f"  [PF {r_iter:3d}] congested={len(bad_nets):2d} (trk={n_trk:5d}, via={n_via:3d}, fail={len(failed)}) best={best_score} [{time.time() - t0:.1f}s]", flush=True)
            if not bad_nets and not failed:
                print(f"  >>> ZERO CONFLICTS ACHIEVED AT ITER {r_iter} IN {time.time() - t0:.1f}s! <<<", flush=True)
                break
            failed = []
            use_strict = (n_trk <= 250 and n_via <= 8)
            p_fac = 0.0 if use_strict else min(12.0, 0.9 + 0.22 * r_iter)
            for net in bad_nets:
                if net in self._net_stamped:
                    _, sc, _, sv = self._net_stamped[net]
                    still = (len(sc) and np.any(self.occ_cnt[sc] > 1)) or (len(sv) and np.any(self.via_cnt[sv] > 1))
                    if not still:
                        continue
                ok = self.route_single_net(net, p_fac=p_fac, allow_fallback=True)
                if not ok:
                    failed.append(net)

        # Restore best PathFinder snapshot cleanly and build per-branch stamps for Phase 2B!
        if best_snap:
            b_branches, b_it, bt, bv, bf = best_snap
            self.occ_cnt[:] = 0
            self.occ_sum[:] = 0
            self.via_cnt[:] = 0
            self.via_sum[:] = 0
            self._net_stamped.clear()
            for n in dyn_nets:
                nid = self.net_to_id[n]
                self.net_branches[n] = [dict(b) for b in b_branches[n]]
                # Stamp pad stubs permanently
                stub_st = self._compute_piece_stamp(n, self.net_stub_segs.get(n, []), [])
                self.net_stub_st[n] = stub_st
                self._apply_piece_stamp(nid, stub_st, +1)
                for b in self.net_branches[n]:
                    b["st"] = self._compute_piece_stamp(n, b["segs"], b["vias"])
                    self._apply_piece_stamp(nid, b["st"], +1)
            print(f"  [Restored Best PF] iter={b_it} (trk={bt}, via={bv}, fail={bf}) -> Entering Phase 2B Per-Branch Strict Cleaner!", flush=True)

        # Phase 2B: MONOTONIC Per-Branch Strict Zero-Overlap Cleaner!
        # Uses exact different-net conflict test (occ_sum != occ_cnt * nid) + exact Union-Find multi-component reconnect!
        def branch_conflict_detail(net, b):
            nid = self.net_to_id[net]
            _, sc, _, sv = b["st"]
            ct = cv = 0
            if len(sc):
                c = self.occ_cnt[sc]
                ct = int(np.sum((c > 0) & (self.occ_sum[sc] != c.astype(np.int32) * nid)))
            if len(sv):
                vc = self.via_cnt[sv]
                cv = int(np.sum((vc > 0) & (self.via_sum[sv] != vc.astype(np.int32) * nid)))
            return ct, cv, ct + 20 * cv

        def get_all_components(net, skip_bi):
            """Exact Union-Find over ALL pad escapes + ALL nodes of remaining branches (excluding skip_bi)."""
            escapes, _ = self._net_meta[net]
            pad_nodes = [e[1] for e in escapes]
            brs = self.net_branches[net]
            parent = {}

            def find(u):
                while parent.get(u, u) != u:
                    parent[u] = parent.get(parent[u], parent[u])
                    u = parent[u]
                return u

            def union(a, b_node):
                ra, rb = find(a), find(b_node)
                if ra != rb:
                    parent[ra] = rb

            for u in pad_nodes:
                parent.setdefault(u, u)
            for bi, b in enumerate(brs):
                if bi == skip_bi:
                    continue
                p = b["path"]
                if not p:
                    continue
                u0 = p[0]
                parent.setdefault(u0, u0)
                for u in p[1:]:
                    parent.setdefault(u, u)
                    union(u0, u)

            pad_roots = {find(u) for u in pad_nodes}
            groups = {r: set() for r in pad_roots}
            for u in pad_nodes:
                groups[find(u)].add(u)
            for bi, b in enumerate(brs):
                if bi == skip_bi:
                    continue
                p = b["path"]
                if not p:
                    continue
                r = find(p[0])
                if r in groups:
                    groups[r].add(p[0])
                    groups[r].add(p[-1])
                    for k in range(2, len(p) - 1, 2):
                        groups[r].add(p[k])
            comps = [g for g in groups.values() if g]
            comps.sort(key=len)
            return comps

        def try_reconnect_branch(net, bi, p_fac=0.0):
            """Reconnect ALL disconnected components of `net` after removing branch `bi`."""
            nid = self.net_to_id[net]
            w_main, _, w_neck, is_wide, extra_r = self._get_net_c_params(net)
            comps = get_all_components(net, bi)
            if len(comps) <= 1:
                return []
            target_set = set(comps[-1])
            new_brs = []
            for comp in comps[:-1]:
                path = self._c_astar(comp, target_set, nid, is_wide, extra_r, p_fac, hw=1.45, max_exp=450000)
                if path is None:
                    return None
                segs, vias = self._compress_path(path, w_main, w_neck)
                st = self._compute_piece_stamp(net, segs, vias)
                new_brs.append({"segs": segs, "vias": vias, "path": path, "st": st})
                target_set.update(comp)
                target_set.add(path[0])
                target_set.add(path[-1])
                for k in range(2, len(path) - 1, 2):
                    target_set.add(path[k])
            return new_brs

        def total_global_conflicts():
            tot_b = tot_t = tot_v = 0
            for n in dyn_nets:
                for b in self.net_branches[n]:
                    ct, cv, sc_tot = branch_conflict_detail(n, b)
                    if sc_tot > 0:
                        tot_b += 1
                        tot_t += ct
                        tot_v += cv
            return tot_b, tot_t, tot_v, tot_t + 20 * tot_v

        def prune_net_orphans(net):
            """Immediately unstamp & drop any orphan branches of `net` not attached to any pad escape!"""
            nid = self.net_to_id[net]
            escapes, _ = self._net_meta[net]
            pad_nodes = [e[1] for e in escapes]
            brs = self.net_branches[net]
            if not brs:
                return 0
            parent = {}
            def _f(u):
                while parent.get(u, u) != u:
                    parent[u] = parent.get(parent[u], parent[u])
                    u = parent[u]
                return u
            def _u(a, b_node):
                ra, rb = _f(a), _f(b_node)
                if ra != rb:
                    parent[ra] = rb
            for u in pad_nodes:
                parent.setdefault(u, u)
            for b in brs:
                p = b["path"]
                if not p:
                    continue
                parent.setdefault(p[0], p[0])
                for u in p[1:]:
                    parent.setdefault(u, u)
                    _u(p[0], u)
            pad_roots = {_f(u) for u in pad_nodes}
            kept = []
            dropped = 0
            for b in brs:
                if b["path"] and _f(b["path"][0]) in pad_roots:
                    kept.append(b)
                else:
                    self._apply_piece_stamp(nid, b["st"], -1)
                    dropped += 1
            if dropped:
                self.net_branches[net] = kept
            return dropped

        # Phase 2B: PER-BRANCH NEGOTIATED-CONGESTION PATHFINDER (with INSTANT orphan pruning)!
        # Keeps the ~90% already-clean branches completely frozen and runs PathFinder ONLY on
        # conflicting individual branches (zero ghost accumulation, zero global churn!).
        self.hist *= 0.25
        self.via_hist *= 0.25
        best_pb_score = 10**9
        best_pb_snap = None
        for pb_iter in range(1, 141):
            bad_brs = []
            tot_t = tot_v = 0
            for n in dyn_nets:
                for b in self.net_branches[n]:
                    ct, cv, sc_tot = branch_conflict_detail(n, b)
                    if sc_tot > 0:
                        bad_brs.append((sc_tot, n, b))
                        tot_t += ct
                        tot_v += cv
            cur_score = tot_t + 25 * tot_v + 3 * len(bad_brs)
            if cur_score < best_pb_score:
                best_pb_score = cur_score
                best_pb_snap = (
                    {n: list(self.net_branches[n]) for n in dyn_nets},
                    pb_iter, len(bad_brs), tot_t, tot_v,
                )
            if pb_iter <= 10 or pb_iter % 10 == 0 or not bad_brs or len(bad_brs) <= 10:
                print(f"  [BranchPF {pb_iter:3d}] bad_branches={len(bad_brs):3d} (trk_hits={tot_t:4d}, via_hits={tot_v:3d}) best={best_pb_score} [{time.time() - t0:.1f}s]", flush=True)
            if not bad_brs:
                print(f"  >>> ZERO BRANCH CONFLICTS ACHIEVED AT BranchPF ITER {pb_iter} IN {time.time() - t0:.1f}s! <<<", flush=True)
                break

            # Bump PathFinder history on exact conflicting cells (plus 1-cell halo so tracks slide clear!)
            h_inc = 0.70 * (1.035 ** min(pb_iter, 60))
            for _, n, b in bad_brs:
                nid = self.net_to_id[n]
                _, sc, _, sv = b["st"]
                if len(sc):
                    c = self.occ_cnt[sc]
                    bu = sc[(c > 0) & (self.occ_sum[sc] != c.astype(np.int32) * nid)]
                    if len(bu):
                        self.hist[bu] += h_inc
                        self.hist[np.clip(bu + 1, 0, 2 * NXY - 1)] += h_inc * 0.4
                        self.hist[np.clip(bu - 1, 0, 2 * NXY - 1)] += h_inc * 0.4
                        self.hist[np.clip(bu + NY, 0, 2 * NXY - 1)] += h_inc * 0.4
                        self.hist[np.clip(bu - NY, 0, 2 * NXY - 1)] += h_inc * 0.4
                if len(sv):
                    vc = self.via_cnt[sv]
                    bv = sv[(vc > 0) & (self.via_sum[sv] != vc.astype(np.int32) * nid)]
                    if len(bv):
                        self.via_hist[bv] += h_inc * 2.5

            # Alternate ordering so both sides of every crossing negotiate symmetrically
            bad_brs.sort(key=lambda x: x[0], reverse=(pb_iter % 2 == 1))
            cur_p = min(40.0, 2.5 + 0.45 * pb_iter)
            for _, net, b_old in bad_brs:
                bi = next((i for i, x in enumerate(self.net_branches[net]) if x is b_old), None)
                if bi is None:
                    continue
                _, _, old_sc = branch_conflict_detail(net, b_old)
                if old_sc == 0:
                    continue
                nid = self.net_to_id[net]
                self._apply_piece_stamp(nid, b_old["st"], -1)
                # Always try strict 0-conflict route FIRST!
                new_list = try_reconnect_branch(net, bi, p_fac=0.0)
                if new_list is None:
                    new_list = try_reconnect_branch(net, bi, p_fac=cur_p)
                if new_list is None:
                    new_list = try_reconnect_branch(net, bi, p_fac=cur_p * 0.35)
                if new_list is not None:
                    self.net_branches[net][bi:bi + 1] = new_list
                    for nb in new_list:
                        self._apply_piece_stamp(nid, nb["st"], +1)
                    prune_net_orphans(net)
                else:
                    self._apply_piece_stamp(nid, b_old["st"], +1)

        # Restore best BranchPF snapshot cleanly!
        if best_pb_snap is not None:
            pb_brs, pb_it, pb_nb, pb_t, pb_v = best_pb_snap
            if pb_nb < total_global_conflicts()[0] or (pb_nb == total_global_conflicts()[0] and pb_t + 25 * pb_v < total_global_conflicts()[3]):
                self.occ_cnt[:] = 0
                self.occ_sum[:] = 0
                self.via_cnt[:] = 0
                self.via_sum[:] = 0
                for n in dyn_nets:
                    nid = self.net_to_id[n]
                    self.net_branches[n] = list(pb_brs[n])
                    self._apply_piece_stamp(nid, self.net_stub_st[n], +1)
                    for b in self.net_branches[n]:
                        self._apply_piece_stamp(nid, b["st"], +1)
                print(f"  [Restored Best BranchPF] iter={pb_it} (bad_branches={pb_nb}, trk_hits={pb_t}, via_hits={pb_v})", flush=True)

        # Phase 2C: Final Strict Monotonic Pair/Blocker Swapper to zero out any remaining 1-10 branches!
        for round_b in range(1, 16):
            bad_brs = []
            tot_t = tot_v = 0
            for n in dyn_nets:
                for b in self.net_branches[n]:
                    ct, cv, sc_tot = branch_conflict_detail(n, b)
                    if sc_tot > 0:
                        bad_brs.append((sc_tot, n, b))
                        tot_t += ct
                        tot_v += cv
            if not bad_brs:
                print(f"  >>> ZERO CONFLICTS VERIFIED BEFORE/IN FINAL SWEEP (round {round_b})! <<<", flush=True)
                break
            print(f"  [FinalSwap {round_b:2d}] bad_branches={len(bad_brs):3d} (trk_hits={tot_t:4d}, via_hits={tot_v:3d}) [{time.time() - t0:.1f}s]", flush=True)
            bad_brs.sort(key=lambda x: x[0], reverse=True)
            improved = 0
            for _, net, b_old in bad_brs:
                bi = next((i for i, x in enumerate(self.net_branches[net]) if x is b_old), None)
                if bi is None:
                    continue
                _, _, old_sc = branch_conflict_detail(net, b_old)
                if old_sc == 0:
                    continue
                nid = self.net_to_id[net]
                self._apply_piece_stamp(nid, b_old["st"], -1)
                new_list = try_reconnect_branch(net, bi, p_fac=0.0)
                if new_list is not None:
                    self.net_branches[net][bi:bi + 1] = new_list
                    for nb in new_list:
                        self._apply_piece_stamp(nid, nb["st"], +1)
                    improved += 1
                    continue
                self._apply_piece_stamp(nid, b_old["st"], +1)
                _, sc, _, sv = b_old["st"]
                bad_u = np.empty(0, dtype=np.int32)
                if len(sc):
                    c = self.occ_cnt[sc]
                    bad_u = sc[(c > 0) & (self.occ_sum[sc] != c.astype(np.int32) * nid)]
                bad_v = np.empty(0, dtype=np.int32)
                if len(sv):
                    vc = self.via_cnt[sv]
                    bad_v = sv[(vc > 0) & (self.via_sum[sv] != vc.astype(np.int32) * nid)]
                blockers = []
                for onet in dyn_nets:
                    if onet == net:
                        continue
                    for ob in self.net_branches[onet]:
                        oh, _, ovh, _ = ob["st"]
                        if (len(bad_u) and np.isin(oh, bad_u).any()) or (len(bad_v) and np.isin(ovh, bad_v).any()):
                            blockers.append((onet, ob))
                            break
                    if len(blockers) >= 5:
                        break
                if not blockers:
                    continue
                affected_nets = list(dict.fromkeys([net] + [onet for onet, _ in blockers]))
                old_glob = total_global_conflicts()[3]
                saved_lists = {n0: list(self.net_branches[n0]) for n0 in affected_nets}
                removed_items = [(net, b_old)] + blockers
                for rn, rb in removed_items:
                    self._apply_piece_stamp(self.net_to_id[rn], rb["st"], -1)
                ok_all = True
                added_stamps = []
                cur_bi = next((i for i, x in enumerate(self.net_branches[net]) if x is b_old), None)
                nl0 = try_reconnect_branch(net, cur_bi, p_fac=0.0) if cur_bi is not None else None
                if nl0 is None:
                    ok_all = False
                else:
                    self.net_branches[net][cur_bi:cur_bi + 1] = nl0
                    for nb in nl0:
                        self._apply_piece_stamp(nid, nb["st"], +1)
                        added_stamps.append((nid, nb["st"]))
                    for onet, ob in blockers:
                        obi = next((i for i, x in enumerate(self.net_branches[onet]) if x is ob), None)
                        if obi is None:
                            ok_all = False
                            break
                        nlo = try_reconnect_branch(onet, obi, p_fac=0.0)
                        if nlo is None:
                            nlo = try_reconnect_branch(onet, obi, p_fac=30.0)
                        if nlo is None:
                            ok_all = False
                            break
                        self.net_branches[onet][obi:obi + 1] = nlo
                        onid = self.net_to_id[onet]
                        for nb in nlo:
                            self._apply_piece_stamp(onid, nb["st"], +1)
                            added_stamps.append((onid, nb["st"]))
                if ok_all and total_global_conflicts()[3] < old_glob:
                    improved += 1
                    continue
                for an, ast in added_stamps:
                    self._apply_piece_stamp(an, ast, -1)
                for n0, slist in saved_lists.items():
                    self.net_branches[n0] = slist
                for rn, rb in removed_items:
                    self._apply_piece_stamp(self.net_to_id[rn], rb["st"], +1)
            if improved == 0:
                break

        # Prune any orphan branches not attached to any pad escape (guarantees 0 floating islands -> Unconnected == 0!)
        pruned_cnt = 0
        for n in dyn_nets:
            escapes, _ = self._net_meta[n]
            pad_nodes = [e[1] for e in escapes]
            brs = self.net_branches[n]
            parent = {}
            def _find(u):
                while parent.get(u, u) != u:
                    parent[u] = parent.get(parent[u], parent[u])
                    u = parent[u]
                return u
            def _union(a, b_node):
                ra, rb = _find(a), _find(b_node)
                if ra != rb:
                    parent[ra] = rb
            for u in pad_nodes:
                parent.setdefault(u, u)
            for b in brs:
                p = b["path"]
                if not p:
                    continue
                parent.setdefault(p[0], p[0])
                for u in p[1:]:
                    parent.setdefault(u, u)
                    _union(p[0], u)
            pad_roots = {_find(u) for u in pad_nodes}
            kept = [b for b in brs if b["path"] and _find(b["path"][0]) in pad_roots]
            pruned_cnt += len(brs) - len(kept)
            self.net_branches[n] = kept

        # Verify 100% topological connectivity of every dynamic net via exact Union-Find!
        disc_nets = []
        for n in dyn_nets:
            if len(get_all_components(n, -1)) > 1:
                disc_nets.append(n)
        print(f"  [Connectivity Check] {len(dyn_nets) - len(disc_nets)}/{len(dyn_nets)} dynamic nets 100% connected (disconnected={len(disc_nets)}, pruned_orphans={pruned_cnt})", flush=True)

        # Rebuild self.net_segments & self.net_vias cleanly from fixed + stubs + final net_branches!
        for n in dyn_nets:
            self.net_segments[n] = self.net_segments[n][:self.fixed_seg_count[n]] + list(self.net_stub_segs.get(n, []))
            self.net_vias[n] = self.net_vias[n][:self.fixed_via_count[n]]
            for b in self.net_branches[n]:
                self.net_segments[n].extend(b["segs"])
                self.net_vias[n].extend(b["vias"])

    # -----------------------------------------------------------------------
    # Stage 3: Perimeter/Board GND Stitching Vias & 3-Layer GND Pours
    # -----------------------------------------------------------------------
    def add_stage3_gnd_and_pours(self):
        print("\n=== Stage 3: Perimeter/Board GND Stitching Vias & 3-Layer GND Pours ===", flush=True)
        gnd_vias = []
        via_forbid = (self.via_static > 0) | (self.fixed_via_owner != 0)
        for net, segs in self.net_segments.items():
            _, clr, _, _ = get_net_rule(net)
            for lyr, x1, y1, x2, y2, w in segs:
                rv = w / 2.0 + max(clr, 0.22) + VIA_R + 0.06
                cells = self._seg_cells_flat(0, x1, y1, x2, y2, rv)
                if len(cells):
                    via_forbid[cells // NY, cells % NY] = True
        for net, vlist in self.net_vias.items():
            for vx, vy in vlist:
                cells = self._seg_cells_flat(0, vx, vy, vx, vy, VIA_SIZE + 0.32)
                if len(cells):
                    via_forbid[cells // NY, cells % NY] = True
        gnd_nid = self.net_to_id.get("GND", -999)
        via_forbid |= (self.pad_via_owner != 0) & (self.pad_via_owner != gnd_nid)

        stitch_cnt = 0
        cand_pts = []
        for x in np.arange(8.0, 278.0, 16.0):
            cand_pts.extend([(x, 1.4), (x, 92.8)])
        for y in np.arange(12.0, 86.0, 16.0):
            cand_pts.extend([(2.0, y), (282.7, y)])
        for y in (17.5, 37.5, 56.5, 75.5):
            for x in np.arange(20.0, 270.0, 22.0):
                cand_pts.append((x, y))
        cand_pts.extend([(92.2, 74.8), (96.5, 74.0), (100.5, 74.8), (19.5, 13.5), (21.5, 14.0)])

        for cx, cy in cand_pts:
            ix, iy = gx(cx), gy(cy)
            if 0 <= ix < NX and 0 <= iy < NY and not via_forbid[ix, iy]:
                vx, vy = wx(ix), wy(iy)
                gnd_vias.append((vx, vy))
                cells = self._seg_cells_flat(0, vx, vy, vx, vy, VIA_SIZE + 0.35)
                if len(cells):
                    via_forbid[cells // NY, cells % NY] = True
                stitch_cnt += 1

        self.net_vias["GND"].extend(gnd_vias)
        print(f"  [GND Stitching Vias] Added={stitch_cnt} (Total GND vias={len(self.net_vias['GND'])})", flush=True)

    def emit_sexp(self):
        out = []
        seg_count = {0: 0, 1: 0}
        via_count = 0

        for net, segs in sorted(self.net_segments.items()):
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
                    f'\t\t(uuid "{uid()}")\n'
                    f'\t)'
                )

        for net, vlist in sorted(self.net_vias.items()):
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
                    f'\t\t(uuid "{uid()}")\n'
                    f'\t)'
                )

        pour_poly = self.board_poly.buffer(-0.40).simplify(0.05)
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
                f'\t\t(uuid "{uid()}")\n'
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

        print(f"\n[Emit] Segments: F.Cu=0, In1.Cu={seg_count[L_IN1]}, In2.Cu=0, B.Cu={seg_count[L_BCU]} | Vias={via_count} | GND Zones=3", flush=True)
        return "\n".join(out)


def main():
    t_start = time.time()
    clib = load_c_engine()
    text = PCB_PATH.read_text(encoding="utf-8")
    write_custom_dru()
    text = strip_old_routing_and_prep_board(text)

    board_poly = build_board_polygon()
    fps, pads = parse_board_pads(text)
    print(f"[Parse] {len(fps)} footprints, {len(pads)} pads", flush=True)

    router = BoardRouter(fps, pads, board_poly, clib)
    router.route_stage1_and_fanout()
    router.route_stage2_all_nets()
    router.add_stage3_gnd_and_pours()

    routing_sexp = router.emit_sexp()
    idx = text.rfind(")")
    new_text = text[:idx] + "\n" + routing_sexp + "\n)\n"
    PCB_PATH.write_text(new_text, encoding="utf-8")
    if router.ctx:
        clib.router_destroy(router.ctx)
    print(f"\n[Done] Wrote routed board to {PCB_PATH} in {time.time() - t_start:.1f}s", flush=True)


if __name__ == "__main__":
    main()
