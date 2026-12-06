"""纯 Python 版 KiCad 10 一键布局脚本（不依赖 pcbnew，彻底杜绝 KiCad 闪退/卡死）。

功能：
  1. 写入精确 Edge.Cuts 板框：284.7 x 94.2 mm（四角 R2 + 左右 U 形缺口 + 下边缘 2 个空格卫星轴半圆缺口）
  2. 写入机械孔：4 个托盘椭圆螺丝孔 (MH1-MH4, 接 GND) + 18 个 Cherry 卫星轴 NPTH 孔 + 2 个工艺孔
  3. 写入 6 处背面外壳螺柱禁布区 (B.Cu, Ø5.5 mm)
  4. 精准定位并锁定 188 颗机械定位器件（读取 hardware/placement/key_cell_placement.csv）：
       - J1 (USB-C): 自动按前固定脚精确对齐 Y = 0.950 mm
       - K1-K61 (热插拔座): 180°，自动给 K34 (G 键) 焊盘 1 东北角切 1.25 mm 倒角
       - DK1-DK61 (二极管): 自动按焊盘坐标核对旋转角，保证阳极 (2 脚) 朝东、阴极 (1 脚) 朝西
       - LED1-LED65 (含空格 4 颗): 统一朝向

推荐 4 步工作流（全程 0 崩溃、支持重复运行、自动备份 .bak）：
  1. 在 KiCad PCB 编辑器打开 hardware/kb60_revA/kb60_revA.kicad_pcb，按 F8「从原理图更新 PCB」导入全部器件
  2. 将贴背面元件翻到 B.Cu（最快捷方法）：
       - 按 Ctrl+A 全选 → 按 F 全部翻到背面 (B.Cu)
       - 按 Ctrl+F 打开查找 → 勾选「正则表达式」搜 ^K\\d+$ → 点「全选」→ 按 F 把 K1-K61 翻回正面 (F.Cu)
  3. 按 Ctrl+S 保存，并**关闭 PCB 编辑器**
  4. 在终端执行：
       python -P tools/place_pcb.py
     完成后重新打开 KiCad PCB 编辑器检查即可！
"""
import csv
import math
import re
import shutil
import sys
import uuid
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
CSV_PATH = ROOT / "hardware" / "placement" / "key_cell_placement.csv"
PCB_PATH = ROOT / "hardware" / "kb60_revA" / "kb60_revA.kicad_pcb"

# ---------- 机械参数（与 docs/06_结构_外壳与PCB机械数据.md 一致） ----------
W, H = 284.7, 94.2
CORNER_R = 2.0
NOTCH_Y = 56.3
NOTCH_R = 1.25
NOTCH_DEPTH = 4.0

SPACE_STAB_CX = (80.444, 180.444)
SPACE_STAB_CY = 93.455
SPACE_STAB_R = 1.994

TRAY_HOLES = [
    ("MH1", 25.050, 27.700),
    ("MH2", 128.062, 46.800),
    ("MH3", 190.350, 85.000),
    ("MH4", 259.900, 27.700),
]

STAB_HOLES = [
    (266.175, 9.000, 11.938, True),    # Bksp 2U
    (263.794, 47.100, 11.938, True),   # Enter 2.25U
    (20.906, 66.150, 11.938, True),    # LShift 2.25U
    (259.031, 66.150, 11.938, True),   # RShift 2.75U
    (130.444, 85.200, 50.000, False),  # Space 6.25U
]

TOOLING_HOLES = [
    ("TOOL1", 2.000, 2.000),
    ("TOOL2", 282.700, 92.200),
]

STANDOFF_KEEPOUTS = [
    (25.050, 27.700, False),
    (128.062, 46.800, False),
    (190.350, 85.000, False),
    (259.900, 27.700, False),
    (2.000, NOTCH_Y, True),
    (W - 2.000, NOTCH_Y, True),
]
STANDOFF_KEEPOUT_R = 2.75  # Ø5.0 螺柱 + 0.25 mm 余量


def uid():
    return str(uuid.uuid4())


def iter_top_blocks(text):
    """遍历 (kicad_pcb ...) 内部所有顶层子 S 表达式，返回 (tag, start_idx, end_idx)。"""
    # 找到最外层 '('
    p0 = text.find("(")
    i = p0 + 1
    n = len(text)
    # 跳过 kicad_pcb 头部 token
    while i < n and text[i] not in " \t\r\n()":
        i += 1
    while i < n:
        while i < n and text[i] in " \t\r\n":
            i += 1
        if i >= n or text[i] == ")":
            break
        if text[i] == "(":
            start = i
            j = i + 1
            while j < n and text[j] not in " \t\r\n()":
                j += 1
            tag = text[i + 1:j]
            depth = 1
            in_str = False
            k = j
            while k < n and depth > 0:
                c = text[k]
                if in_str:
                    if c == "\\" and k + 1 < n:
                        k += 2
                        continue
                    elif c == '"':
                        in_str = False
                else:
                    if c == '"':
                        in_str = True
                    elif c == "(":
                        depth += 1
                    elif c == ")":
                        depth -= 1
                k += 1
            yield tag, start, k
            i = k
        else:
            # 非括号 token
            while i < n and text[i] not in " \t\r\n()":
                i += 1


def find_direct_subblocks(block_text, want_tag=None):
    """在某个 S 表达式块内查找直接子块，返回 [(tag, start, end), ...]。"""
    out = []
    n = len(block_text)
    i = 1
    # 跳过父 tag
    while i < n and block_text[i] not in " \t\r\n()":
        i += 1
    while i < n:
        c = block_text[i]
        if c in " \t\r\n":
            i += 1
        elif c == '"':
            i += 1
            while i < n:
                if block_text[i] == "\\" and i + 1 < n:
                    i += 2
                elif block_text[i] == '"':
                    i += 1
                    break
                else:
                    i += 1
        elif c == "(":
            start = i
            j = i + 1
            while j < n and block_text[j] not in " \t\r\n()":
                j += 1
            tag = block_text[i + 1:j]
            depth = 1
            in_str = False
            k = j
            while k < n and depth > 0:
                ch = block_text[k]
                if in_str:
                    if ch == "\\" and k + 1 < n:
                        k += 2
                        continue
                    elif ch == '"':
                        in_str = False
                else:
                    if ch == '"':
                        in_str = True
                    elif ch == "(":
                        depth += 1
                    elif ch == ")":
                        depth -= 1
                k += 1
            if want_tag is None or tag == want_tag:
                out.append((tag, start, k))
            i = k
        elif c == ")":
            break
        else:
            while i < n and block_text[i] not in " \t\r\n()":
                i += 1
    return out


def get_fp_ref(fp_text):
    m = re.search(r'\(property\s+"Reference"\s+"([^"]*)"', fp_text)
    if m:
        return m.group(1)
    m = re.search(r'\(fp_text\s+reference\s+"?([^"\s)]+)"?', fp_text)
    return m.group(1) if m else ""


def get_fp_value(fp_text):
    m = re.search(r'\(property\s+"Value"\s+"([^"]*)"', fp_text)
    if m:
        return m.group(1)
    m = re.search(r'\(fp_text\s+value\s+"?([^"\s)]+)"?', fp_text)
    return m.group(1) if m else ""


def get_fp_layer(fp_text):
    for _, s, e in find_direct_subblocks(fp_text, "layer"):
        m = re.search(r'\(layer\s+"?([^"\s)]+)"?\)', fp_text[s:e])
        if m:
            return m.group(1)
    return "F.Cu"


def get_fp_pads(fp_text):
    """返回 {pad_num: (lx, ly, sx, sy, pad_rot, start, end)}。"""
    pads = {}
    for _, s, e in find_direct_subblocks(fp_text, "pad"):
        pt = fp_text[s:e]
        pm = re.match(r'\(pad\s+"([^"]*)"', pt)
        if not pm:
            continue
        pnum = pm.group(1)
        am = re.search(r'\(at\s+([-\d.]+)\s+([-\d.]+)(?:\s+([-\d.]+))?\)', pt)
        sm = re.search(r'\(size\s+([-\d.]+)\s+([-\d.]+)\)', pt)
        if am and sm:
            lx, ly = float(am.group(1)), float(am.group(2))
            prot = float(am.group(3)) if am.group(3) else 0.0
            sx, sy = float(sm.group(1)), float(sm.group(2))
            pads[pnum] = (lx, ly, sx, sy, prot, s, e)
    return pads


def local_to_board(lx, ly, fx, fy, frot_deg):
    """KiCad .kicad_pcb 局部坐标转板坐标（+X 右，+Y 下；旋转角 CCW 为正）。"""
    rad = math.radians(-frot_deg)
    ca, sa = math.cos(rad), math.sin(rad)
    return fx + lx * ca - ly * sa, fy + lx * sa + ly * ca


def set_fp_at_and_lock(fp_text, x_mm, y_mm, rot_deg, lock=True):
    """更新 footprint 顶层 (at ...) 并确保 (locked yes)，同时把子 pad 相对旋转角差值同步。"""
    # 读取旧旋转角（KiCad .kicad_pcb 中 pad 的旋转角存的是绝对角度！）
    old_rot = 0.0
    at_subs = find_direct_subblocks(fp_text, "at")
    if not at_subs:
        return fp_text
    _, at_s, at_e = at_subs[0]
    m_old = re.search(r'\(at\s+[-\d.]+\s+[-\d.]+(?:\s+([-\d.]+))?\)', fp_text[at_s:at_e])
    if m_old and m_old.group(1):
        old_rot = float(m_old.group(1))

    delta_rot = (rot_deg - old_rot) % 360.0
    if delta_rot > 180.0:
        delta_rot -= 360.0

    # 1) 替换 footprint 自身 (at ...)
    new_at = f"(at {x_mm:.4f} {y_mm:.4f}" + (f" {rot_deg:g}" if abs(rot_deg) > 1e-6 else "") + ")"
    fp_text = fp_text[:at_s] + new_at + fp_text[at_e:]

    # 2) 确保 (locked yes)
    if lock:
        lock_subs = find_direct_subblocks(fp_text, "locked")
        if not lock_subs:
            at_subs2 = find_direct_subblocks(fp_text, "at")
            _, _, ins = at_subs2[0]
            fp_text = fp_text[:ins] + "\n\t\t(locked yes)" + fp_text[ins:]
        else:
            _, ls, le = lock_subs[0]
            fp_text = fp_text[:ls] + "(locked yes)" + fp_text[le:]

    # 3) 若旋转角发生变化，同步更新每个 pad 的绝对角度 (at lx ly pad_abs_angle)
    if abs(delta_rot) > 1e-6:
        pad_subs = find_direct_subblocks(fp_text, "pad")
        pieces = []
        last = 0
        for _, ps, pe in pad_subs:
            pieces.append(fp_text[last:ps])
            pt = fp_text[ps:pe]
            def _upd_pad_at(m):
                lx_s, ly_s, pa_s = m.group(1), m.group(2), m.group(3)
                old_pa = float(pa_s) if pa_s else 0.0
                new_pa = (old_pa + delta_rot) % 360.0
                if new_pa > 180.0:
                    new_pa -= 360.0
                if abs(new_pa) < 1e-6:
                    return f"(at {lx_s} {ly_s})"
                return f"(at {lx_s} {ly_s} {new_pa:g})"
            # 只替换 pad 块内的第一个 (at ...)
            pt = re.sub(r'\(at\s+([-\d.]+)\s+([-\d.]+)(?:\s+([-\d.]+))?\)', _upd_pad_at, pt, count=1)
            pieces.append(pt)
            last = pe
        pieces.append(fp_text[last:])
        fp_text = "".join(pieces)

    return fp_text


def apply_k34_pad1_chamfer(fp_text, fx, fy, frot_deg):
    """给 K34 (G 键) 焊盘 1 离 2 号螺丝孔 (128.062, 46.800) 最近的角切 0.5 比例倒角。"""
    pads = get_fp_pads(fp_text)
    if "1" not in pads:
        print("  [警告] K34 未找到焊盘 1，跳过切角")
        return fp_text

    lx, ly, sx, sy, prot, ps, pe = pads["1"]
    px, py = local_to_board(lx, ly, fx, fy, frot_deg)
    hx, hy = 128.062, 46.800

    # 计算焊盘 1 四个角在板坐标下的位置
    ang = math.radians(-prot)
    ca, sa = math.cos(ang), math.sin(ang)
    corners = [
        ("top_left", -sx / 2, -sy / 2),
        ("top_right", sx / 2, -sy / 2),
        ("bottom_left", -sx / 2, sy / 2),
        ("bottom_right", sx / 2, sy / 2),
    ]
    best = None
    for cname, cx_l, cy_l in corners:
        wx = px + cx_l * ca - cy_l * sa
        wy = py + cx_l * sa + cy_l * ca
        dist = math.hypot(wx - hx, wy - hy)
        if best is None or dist < best[0]:
            best = (dist, cname, wx, wy)

    pt = fp_text[ps:pe]
    # 确保形状为 roundrect（KiCad 中倒角矩形是 roundrect + chamfer_ratio + chamfer）
    pt = re.sub(r'(\(pad\s+"1"\s+\S+\s+)rect\b', r'\1roundrect', pt, count=1)
    # 清除旧的 chamfer_ratio / chamfer
    pt = re.sub(r'\s*\(chamfer_ratio\s+[-\d.]+\)', '', pt)
    pt = re.sub(r'\s*\(chamfer\s+[^)]+\)', '', pt)
    if "(roundrect_rratio" not in pt:
        pt = pt[:-1] + "\n\t\t\t(roundrect_rratio 0.1)" + ")"
    pt = pt[:-1] + f"\n\t\t\t(chamfer_ratio 0.5)\n\t\t\t(chamfer {best[1]})\n\t\t)"
    print(f"  K34 (G键) 焊盘 1 已切角: {best[1]} (原角 ({best[2]:.2f}, {best[3]:.2f}), 距孔2={best[0]:.2f} mm -> 倒角比例 0.5)")
    return fp_text[:ps] + pt + fp_text[pe:]


def gen_edge_cuts_sexp():
    r = CORNER_R
    d45 = r * (1.0 - math.sqrt(0.5))
    dy = H - SPACE_STAB_CY
    dx = math.sqrt(SPACE_STAB_R ** 2 - dy ** 2)
    sx_l, sx_r = SPACE_STAB_CX
    ny_top = NOTCH_Y - NOTCH_R
    ny_bot = NOTCH_Y + NOTCH_R

    lines = []

    def ln(x1, y1, x2, y2):
        lines.append(
            f'\t(gr_line\n'
            f'\t\t(start {x1:.6f} {y1:.6f})\n'
            f'\t\t(end {x2:.6f} {y2:.6f})\n'
            f'\t\t(stroke (width 0.1) (type solid))\n'
            f'\t\t(layer "Edge.Cuts")\n'
            f'\t\t(locked yes)\n'
            f'\t\t(uuid "{uid()}")\n'
            f'\t)'
        )

    def arc(sx, sy, mx, my, ex, ey):
        lines.append(
            f'\t(gr_arc\n'
            f'\t\t(start {sx:.6f} {sy:.6f})\n'
            f'\t\t(mid {mx:.6f} {my:.6f})\n'
            f'\t\t(end {ex:.6f} {ey:.6f})\n'
            f'\t\t(stroke (width 0.1) (type solid))\n'
            f'\t\t(layer "Edge.Cuts")\n'
            f'\t\t(locked yes)\n'
            f'\t\t(uuid "{uid()}")\n'
            f'\t)'
        )

    # 顶边 + 右上圆角
    ln(r, 0.0, W - r, 0.0)
    arc(W - r, 0.0, W - d45, d45, W, r)
    # 右边 + 右侧 U 缺口 + 右下圆角
    ln(W, r, W, ny_top)
    ln(W, ny_top, W - NOTCH_DEPTH, ny_top)
    arc(W - NOTCH_DEPTH, ny_top, W - NOTCH_DEPTH - NOTCH_R, NOTCH_Y, W - NOTCH_DEPTH, ny_bot)
    ln(W - NOTCH_DEPTH, ny_bot, W, ny_bot)
    ln(W, ny_bot, W, H - r)
    arc(W, H - r, W - d45, H - d45, W - r, H)
    # 底边 + 2 个空格半圆缺口 + 左下圆角
    ln(W - r, H, sx_r + dx, H)
    arc(sx_r + dx, H, sx_r, SPACE_STAB_CY - SPACE_STAB_R, sx_r - dx, H)
    ln(sx_r - dx, H, sx_l + dx, H)
    arc(sx_l + dx, H, sx_l, SPACE_STAB_CY - SPACE_STAB_R, sx_l - dx, H)
    ln(sx_l - dx, H, r, H)
    arc(r, H, d45, H - d45, 0.0, H - r)
    # 左边 + 左侧 U 缺口 + 左上圆角
    ln(0.0, H - r, 0.0, ny_bot)
    ln(0.0, ny_bot, NOTCH_DEPTH, ny_bot)
    arc(NOTCH_DEPTH, ny_bot, NOTCH_DEPTH + NOTCH_R, NOTCH_Y, NOTCH_DEPTH, ny_top)
    ln(NOTCH_DEPTH, ny_top, 0.0, ny_top)
    ln(0.0, ny_top, 0.0, r)
    arc(0.0, r, d45, d45, r, 0.0)
    return "\n".join(lines)


def gen_hole_fp_sexp(ref, x, y, pw, ph, dw, dh, plated=False, gnd_net_id=0):
    is_oval = abs(pw - ph) > 1e-3 or abs(dw - dh) > 1e-3
    shape = "oval" if is_oval else "circle"
    drill = f"(drill oval {dw:g} {dh:g})" if is_oval else f"(drill {dw:g})"
    if plated:
        pad_head = f'(pad "1" thru_hole {shape}'
        layers = '(layers "*.Cu" "*.Mask")'
        if gnd_net_id > 0:
            net_line = f'\n\t\t\t(net {gnd_net_id} "GND")\n\t\t\t(zone_connect 2)'
        else:
            net_line = '\n\t\t\t(net "GND")\n\t\t\t(zone_connect 2)'
    else:
        pad_head = f'(pad "" np_thru_hole {shape}'
        layers = '(layers "*.Cu" "*.Mask")'
        net_line = ""

    return (
        f'\t(footprint "kb60:AUTO_GEN_HOLE"\n'
        f'\t\t(layer "F.Cu")\n'
        f'\t\t(uuid "{uid()}")\n'
        f'\t\t(at {x:.4f} {y:.4f})\n'
        f'\t\t(locked yes)\n'
        f'\t\t(property "Reference" "{ref}" (at 0 0 0) (layer "F.SilkS") (hide yes) (uuid "{uid()}") (effects (font (size 1 1) (thickness 0.15))))\n'
        f'\t\t(property "Value" "AUTO_GEN_KB60_{ref}" (at 0 0 0) (layer "F.Fab") (hide yes) (uuid "{uid()}") (effects (font (size 1 1) (thickness 0.15))))\n'
        f'\t\t(attr board_only exclude_from_pos_files exclude_from_bom)\n'
        f'\t\t{pad_head}\n'
        f'\t\t\t(at 0 0)\n'
        f'\t\t\t(size {pw:g} {ph:g})\n'
        f'\t\t\t{drill}\n'
        f'\t\t\t{layers}{net_line}\n'
        f'\t\t\t(uuid "{uid()}")\n'
        f'\t\t)\n'
        f'\t)'
    )


def gen_all_holes_sexp(gnd_net_id):
    out = []
    for ref, x, y in TRAY_HOLES:
        # MH2 位于 G/H 键之间，缩小铜环至 5.6x3.1 (保留 5.0x2.5 椭圆槽 + 0.30mm 镀铜环) 以彻底避让 K34 焊盘 1 与定位孔
        pw, ph = (5.6, 3.1) if ref == "MH2" else (7.0, 4.5)
        out.append(gen_hole_fp_sexp(ref, x, y, pw, ph, 5.0, 2.5, plated=True, gnd_net_id=gnd_net_id))
    idx = 1
    for kx, ky, dx, has_large in STAB_HOLES:
        for sx in (-1, 1):
            out.append(gen_hole_fp_sexp(f"STAB{idx}", kx + sx * dx, ky - 6.985, 3.05, 3.05, 3.05, 3.05, plated=False))
            idx += 1
            if has_large:
                out.append(gen_hole_fp_sexp(f"STAB{idx}", kx + sx * dx, ky + 8.255, 3.988, 3.988, 3.988, 3.988, plated=False))
                idx += 1
    for ref, x, y in TOOLING_HOLES:
        out.append(gen_hole_fp_sexp(ref, x, y, 1.152, 1.152, 1.152, 1.152, plated=False))
    return "\n".join(out)


def gen_standoff_keepouts_sexp():
    out = []
    n_pts = 32
    for i, (cx, cy, block_fp) in enumerate(STANDOFF_KEEPOUTS, 1):
        pts = []
        for k in range(n_pts):
            ang = 2.0 * math.pi * k / n_pts
            px = cx + STANDOFF_KEEPOUT_R * math.cos(ang)
            py = cy + STANDOFF_KEEPOUT_R * math.sin(ang)
            pts.append(f"(xy {px:.4f} {py:.4f})")
        fp_rule = "not_allowed" if block_fp else "allowed"
        out.append(
            f'\t(zone\n'
            f'\t\t(net 0)\n'
            f'\t\t(net_name "")\n'
            f'\t\t(layer "B.Cu")\n'
            f'\t\t(uuid "{uid()}")\n'
            f'\t\t(name "KB60_STANDOFF_{i}")\n'
            f'\t\t(locked yes)\n'
            f'\t\t(hatch edge 0.5)\n'
            f'\t\t(connect_pads (clearance 0))\n'
            f'\t\t(min_thickness 0.25)\n'
            f'\t\t(keepout\n'
            f'\t\t\t(tracks not_allowed)\n'
            f'\t\t\t(vias not_allowed)\n'
            f'\t\t\t(pads allowed)\n'
            f'\t\t\t(copperpour not_allowed)\n'
            f'\t\t\t(footprints {fp_rule})\n'
            f'\t\t)\n'
            f'\t\t(fill (thermal_gap 0.5) (thermal_bridge_width 0.5))\n'
            f'\t\t(polygon\n'
            f'\t\t\t(pts {" ".join(pts)})\n'
            f'\t\t)\n'
            f'\t)'
        )
    return "\n".join(out)


def main():
    if not PCB_PATH.exists():
        print(f"[错误] 找不到 PCB 文件: {PCB_PATH}")
        sys.exit(1)
    if not CSV_PATH.exists():
        print(f"[错误] 找不到坐标 CSV: {CSV_PATH}")
        sys.exit(1)

    text = PCB_PATH.read_text(encoding="utf-8")
    if "(footprint " not in text:
        print("[提示] 当前 kb60_revA.kicad_pcb 尚未导入器件！")
        print("请先在 KiCad PCB 编辑器中：")
        print("  1. 按 F8「从原理图更新 PCB」导入全部 254 个器件")
        print("  2. 按 Ctrl+A 全选 → 按 F 翻到背面 (B.Cu)；再按 Ctrl+F 正则搜 ^K\\d+$ → 全选 → 按 F 把 K1-K61 翻回正面 (F.Cu)")
        print("  3. 按 Ctrl+S 保存并关闭 PCB 编辑器，再重新运行: python -P tools/place_pcb.py")
        sys.exit(1)

    # 读取 GND 网络号
    gnd_m = re.search(r'\(net\s+(\d+)\s+"GND"\)', text)
    gnd_net_id = int(gnd_m.group(1)) if gnd_m else 0

    # 读取 CSV 坐标表
    target_k = {}
    target_dk = {}
    target_led = {}
    with CSV_PATH.open("r", encoding="utf-8-sig") as f:
        for row in csv.DictReader(f):
            if row["socket_ref"].strip():
                target_k[row["socket_ref"].strip()] = (
                    float(row["socket_x"]), float(row["socket_y"]),
                    float(row["socket_rot"]), row["socket_variant"].strip()
                )
            if row["diode_ref"].strip():
                target_dk[row["diode_ref"].strip()] = (float(row["diode_x"]), float(row["diode_y"]))
            if row["led_ref"].strip():
                target_led[row["led_ref"].strip()] = (float(row["led_x"]), float(row["led_y"]))

    # 扫描所有顶层块：删除旧脚本生成的 Edge.Cuts / AUTO_GEN_KB60 / KB60_STANDOFF_，并原地更新 188 颗器件
    edits = []  # (start, end, replacement)
    cnt_k = cnt_dk = cnt_led = 0
    j1_done = False
    wrong_layer_warn = []
    dk_rot_logged = None

    for tag, s, e in iter_top_blocks(text):
        blk = text[s:e]
        if tag in ("gr_line", "gr_arc", "gr_rect", "gr_circle") and '"Edge.Cuts"' in blk:
            edits.append((s, e, ""))
            continue
        if tag == "zone" and '"KB60_STANDOFF_' in blk:
            edits.append((s, e, ""))
            continue
        if tag == "footprint":
            val = get_fp_value(blk)
            if val.startswith("AUTO_GEN_KB60_"):
                edits.append((s, e, ""))
                continue

            ref = get_fp_ref(blk)
            layer = get_fp_layer(blk)

            if ref == "J1":
                if layer != "B.Cu":
                    wrong_layer_warn.append("J1 (当前在 F.Cu，应在 B.Cu)")
                pads = get_fp_pads(blk)
                # 自动挑选信号焊盘 A6 朝南 (Y 更大)、前固定脚 2 朝北 (Y≈0.95) 的旋转角
                best_rot = 180.0
                if "2" in pads and "A6" in pads:
                    for cand in (180.0, 0.0):
                        _, fy = local_to_board(pads["2"][0], pads["2"][1], 18.050, 3.420, cand)
                        _, sy = local_to_board(pads["A6"][0], pads["A6"][1], 18.050, 3.420, cand)
                        if sy > fy:
                            best_rot = cand
                            break
                y0 = 3.420
                if "2" in pads:
                    _, fy = local_to_board(pads["2"][0], pads["2"][1], 18.050, y0, best_rot)
                    y0 += (0.950 - fy)
                new_blk = set_fp_at_and_lock(blk, 18.050, y0, best_rot, lock=True)
                edits.append((s, e, new_blk))
                j1_done = True
                if "1" in pads and "2" in pads and "A6" in pads:
                    _, y_f = local_to_board(pads["2"][0], pads["2"][1], 18.050, y0, best_rot)
                    _, y_r = local_to_board(pads["1"][0], pads["1"][1], 18.050, y0, best_rot)
                    _, y_s = local_to_board(pads["A6"][0], pads["A6"][1], 18.050, y0, best_rot)
                    print(f"  J1 已定位: {layer} @ (18.050, {y0:.3f}), rot={best_rot:g}° | 前脚Y={y_f:.3f}, 后脚Y={y_r:.3f}, 信号Y={y_s:.3f}")

            elif ref in target_k:
                if layer != "F.Cu":
                    wrong_layer_warn.append(f"{ref} (当前在 {layer}，热插拔座须留在 F.Cu!)")
                kx, ky, krot, variant = target_k[ref]
                new_blk = set_fp_at_and_lock(blk, kx, ky, krot, lock=True)
                if variant == "pad1_chamfer_1.25":
                    new_blk = apply_k34_pad1_chamfer(new_blk, kx, ky, krot)
                edits.append((s, e, new_blk))
                cnt_k += 1

            elif ref in target_dk:
                if layer != "B.Cu":
                    wrong_layer_warn.append(f"{ref} (当前在 {layer}，应在 B.Cu)")
                dx_mm, dy_mm = target_dk[ref]
                pads = get_fp_pads(blk)
                rot = 180.0
                if "1" in pads and "2" in pads:
                    for cand in (180.0, 0.0):
                        x1, _ = local_to_board(pads["1"][0], pads["1"][1], dx_mm, dy_mm, cand)
                        x2, _ = local_to_board(pads["2"][0], pads["2"][1], dx_mm, dy_mm, cand)
                        if x2 > x1:  # 2 脚阳极朝东 (+X), 1 脚阴极朝西 (-X)
                            rot = cand
                            break
                if dk_rot_logged is None:
                    dk_rot_logged = rot
                new_blk = set_fp_at_and_lock(blk, dx_mm, dy_mm, rot, lock=True)
                edits.append((s, e, new_blk))
                cnt_dk += 1

            elif ref in target_led:
                if layer != "B.Cu":
                    wrong_layer_warn.append(f"{ref} (当前在 {layer}，应在 B.Cu)")
                lx_mm, ly_mm = target_led[ref]
                new_blk = set_fp_at_and_lock(blk, lx_mm, ly_mm, 0.0, lock=True)
                edits.append((s, e, new_blk))
                cnt_led += 1

    # 按位置重组全文
    edits.sort(key=lambda x: x[0])
    pieces = []
    last = 0
    for s, e, rep in edits:
        pieces.append(text[last:s])
        pieces.append(rep)
        last = e
    pieces.append(text[last:])
    out_text = "".join(pieces)

    # 在最外层最后一个 ')' 之前插入板框、机械孔与螺柱禁布区
    gen_block = (
        "\n"
        + gen_edge_cuts_sexp() + "\n"
        + gen_all_holes_sexp(gnd_net_id) + "\n"
        + gen_standoff_keepouts_sexp() + "\n"
    )
    end_pos = out_text.rfind(")")
    out_text = out_text[:end_pos].rstrip() + gen_block + ")\n"

    # 备份并写入
    bak_path = PCB_PATH.with_suffix(".kicad_pcb.bak")
    shutil.copy2(PCB_PATH, bak_path)
    PCB_PATH.write_text(out_text, encoding="utf-8")

    print(f"=== 完成！已备份至 {bak_path.name} 并更新 {PCB_PATH.name} ===")
    print(f"  Edge.Cuts 板框: 284.7 x 94.2 mm (R2 + 左右 U 缺口 + 下边 2 半圆缺口)")
    print(f"  机械孔: 4 托盘孔 (GND net={gnd_net_id}) + 18 卫星轴孔 + 2 工艺孔 + 6 处螺柱禁布区")
    dk_rot_str = f"{dk_rot_logged:g}°" if dk_rot_logged is not None else "N/A"
    print(f"  J1: {'已定位' if j1_done else '未找到'} | K: {cnt_k}/61 | DK: {cnt_dk}/61 (rot={dk_rot_str}) | LED: {cnt_led}/65")
    if wrong_layer_warn:
        print(f"\n[⚠️ 图层提醒] 发现 {len(wrong_layer_warn)} 颗器件所在层与预期不符（仅列出前 8 个）：")
        for w in wrong_layer_warn[:8]:
            print(f"    - {w}")
        print("  请按脚本顶部提示在 KiCad 中翻转好层并保存后，重新运行 python -P tools/place_pcb.py 即可自动对齐！")


if __name__ == "__main__":
    main()
