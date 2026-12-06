"""KiCad 10 一键布局脚本：写入 GH60 板框、机械孔、螺柱禁布区，并精准定位 188 颗机械定位器件。

覆盖对象：
  1. Edge.Cuts 板框：284.7 x 94.2 mm（四角 R2 + 左右 U 形缺口 + 下边缘 2 个空格卫星轴半圆缺口）
  2. 4 个 GH60 托盘椭圆螺丝孔（MH1-MH4，5.0x2.5 槽孔 / 7.0x4.5 镀铜焊盘，接 GND）
  3. 18 个 Cherry 卫星轴 NPTH 孔（STAB1-STAB18）+ 2 个贴片工艺孔（TOOL1-TOOL2）
  4. 6 个背面外壳螺柱禁布区（B.Cu，Ø5.5 mm，禁止走线/铺铜/放元件）
  5. 188 颗机械定位器件精准坐标 + 朝向 + 锁定：
       - J1 (USB-C): B.Cu，前固定脚对齐 Y=0.950 mm（约 (18.050, 3.420)）
       - K1-K61 (热插拔座): 保持 F.Cu（不翻转！），180°；自动给 K34 (G 键) 焊盘 1 东北角切 1.25 mm 倒角
       - DK1-DK61 (二极管): B.Cu，自动核对使阳极(2脚)朝东、阴极(1脚)朝西
       - LED1-LED65 (反贴 RGB 灯，含空格 4 颗): B.Cu，统一朝向

使用方式（推荐方式 A，在 KiCad PCB 编辑器内实时生效、支持 Ctrl+Z 撤销）：
  1. 在 KiCad PCB 编辑器打开 hardware/kb60_revA/kb60_revA.kicad_pcb
  2. 按 F8（从原理图更新 PCB）导入全部器件与网络，点确认
  3. 打开「工具 -> 脚本控制台（Scripting Console）」，粘贴并回车：
       exec(open(r"C:\\Users\\lt\\Desktop\\mechanical_keyboard\\tools\\place_pcb.py", encoding="utf-8").read())
  4. 检查无误后按 Ctrl+S 保存

方式 B（命令行通过 KiCad 自带 python.exe 执行）：
  "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" tools/place_pcb.py
"""
import csv
import math
import os
import sys
from pathlib import Path

try:
    import pcbnew
except ImportError:
    print("[错误] 未检测到 pcbnew 模块。请在 KiCad PCB 编辑器「工具 -> 脚本控制台」中运行，或使用 KiCad 自带的 python.exe 运行。")
    sys.exit(1)

# 定位项目根目录（兼容 exec() 与直接命令行运行）
if "__file__" in globals():
    ROOT = Path(__file__).resolve().parent.parent
else:
    ROOT = Path(r"C:\Users\lt\Desktop\mechanical_keyboard")

CSV_PATH = ROOT / "hardware" / "placement" / "key_cell_placement.csv"
PCB_PATH = ROOT / "hardware" / "kb60_revA" / "kb60_revA.kicad_pcb"

# ---------- 机械参数（与 docs/06_结构_外壳与PCB机械数据.md 完全一致） ----------
W, H = 284.7, 94.2
CORNER_R = 2.0
NOTCH_Y = 56.3
NOTCH_R = 1.25
NOTCH_DEPTH = 4.0  # 半圆圆心距板边距离，内端深度 = 4.0 + 1.25 = 5.25 mm

SPACE_STAB_CX = (80.444, 180.444)
SPACE_STAB_CY = 93.455
SPACE_STAB_R = 1.994

TRAY_HOLES = [
    ("MH1", 25.050, 27.700),
    ("MH2", 128.062, 46.800),  # G/H 之间
    ("MH3", 190.350, 85.000),
    ("MH4", 259.900, 27.700),
]

STAB_HOLES = [
    # (键中心X, 键中心Y, 半距dx, 是否含大孔)
    (266.175, 9.000, 11.938, True),    # Bksp 2U
    (263.794, 47.100, 11.938, True),   # Enter 2.25U
    (20.906, 66.150, 11.938, True),    # LShift 2.25U
    (259.031, 66.150, 11.938, True),   # RShift 2.75U
    (130.444, 85.200, 50.000, False),  # Space 6.25U（大孔已并入下边缘半圆缺口）
]

TOOLING_HOLES = [
    ("TOOL1", 2.000, 2.000),
    ("TOOL2", 282.700, 92.200),
]

STANDOFF_KEEPOUTS = [
    (25.050, 27.700),
    (128.062, 46.800),
    (190.350, 85.000),
    (259.900, 27.700),
    (2.000, NOTCH_Y),
    (W - 2.000, NOTCH_Y),
]
STANDOFF_KEEPOUT_R = 2.75  # Ø5.0 螺柱 + 0.25 mm 余量 -> 半径 2.75 mm


def v2i(x_mm, y_mm):
    return pcbnew.VECTOR2I(pcbnew.FromMM(x_mm), pcbnew.FromMM(y_mm))


def mm_of(pos):
    return pcbnew.ToMM(pos.x), pcbnew.ToMM(pos.y)


def ensure_layer(fp, target_layer):
    if fp.GetLayer() != target_layer:
        fp.Flip(fp.GetPosition(), False)


def set_fp_pose(fp, x_mm, y_mm, rot_deg, target_layer, lock=True):
    ensure_layer(fp, target_layer)
    fp.SetPosition(v2i(x_mm, y_mm))
    fp.SetOrientationDegrees(rot_deg)
    fp.SetLocked(lock)


def get_pad_by_num(fp, num_str):
    for p in fp.Pads():
        if p.GetNumber() == num_str:
            return p
    return None


def clear_previous_generated(board):
    """清除上次脚本生成的板框、机械孔与螺柱禁布区，支持重复运行不叠加。"""
    # 1) 清除 Edge.Cuts 图形
    to_remove = [d for d in board.GetDrawings() if d.GetLayer() == pcbnew.Edge_Cuts]
    for d in to_remove:
        board.Remove(d)

    # 2) 清除脚本生成的机械孔封装 (MH*, STAB*, TOOL*)
    fps_remove = []
    for fp in board.GetFootprints():
        ref = fp.GetReference()
        if ref.startswith(("MH", "STAB", "TOOL")) and fp.GetDescription().startswith("AUTO_GEN_KB60"):
            fps_remove.append(fp)
    for fp in fps_remove:
        board.Remove(fp)

    # 3) 清除脚本生成的背面螺柱禁布区
    zones_remove = [z for z in board.Zones() if z.GetIsRuleArea() and z.GetZoneName().startswith("KB60_STANDOFF_")]
    for z in zones_remove:
        board.Remove(z)


def add_edge_line(board, x1, y1, x2, y2):
    seg = pcbnew.PCB_SHAPE(board)
    seg.SetShape(pcbnew.SHAPE_T_SEGMENT)
    seg.SetLayer(pcbnew.Edge_Cuts)
    seg.SetWidth(pcbnew.FromMM(0.10))
    seg.SetStart(v2i(x1, y1))
    seg.SetEnd(v2i(x2, y2))
    seg.SetLocked(True)
    board.Add(seg)


def add_edge_arc(board, sx, sy, mx, my, ex, ey):
    arc = pcbnew.PCB_SHAPE(board)
    arc.SetShape(pcbnew.SHAPE_T_ARC)
    arc.SetLayer(pcbnew.Edge_Cuts)
    arc.SetWidth(pcbnew.FromMM(0.10))
    arc.SetStart(v2i(sx, sy))
    arc.SetArcMid(v2i(mx, my))
    arc.SetEnd(v2i(ex, ey))
    arc.SetLocked(True)
    board.Add(arc)


def draw_board_outline(board):
    r = CORNER_R
    d45 = r * (1.0 - math.sqrt(0.5))  # 0.585786 mm

    # 空格下边缘半圆缺口与 Y=H 的交点偏移
    dy = H - SPACE_STAB_CY
    dx = math.sqrt(SPACE_STAB_R ** 2 - dy ** 2)
    sx_l, sx_r = SPACE_STAB_CX
    ny_top = NOTCH_Y - NOTCH_R
    ny_bot = NOTCH_Y + NOTCH_R

    # 顶边 + 右上圆角
    add_edge_line(board, r, 0.0, W - r, 0.0)
    add_edge_arc(board, W - r, 0.0, W - d45, d45, W, r)

    # 右边 + 右侧 U 形缺口 + 右下圆角
    add_edge_line(board, W, r, W, ny_top)
    add_edge_line(board, W, ny_top, W - NOTCH_DEPTH, ny_top)
    add_edge_arc(board, W - NOTCH_DEPTH, ny_top, W - NOTCH_DEPTH - NOTCH_R, NOTCH_Y, W - NOTCH_DEPTH, ny_bot)
    add_edge_line(board, W - NOTCH_DEPTH, ny_bot, W, ny_bot)
    add_edge_line(board, W, ny_bot, W, H - r)
    add_edge_arc(board, W, H - r, W - d45, H - d45, W - r, H)

    # 底边 + 2 个空格卫星轴半圆缺口 + 左下圆角
    add_edge_line(board, W - r, H, sx_r + dx, H)
    add_edge_arc(board, sx_r + dx, H, sx_r, SPACE_STAB_CY - SPACE_STAB_R, sx_r - dx, H)
    add_edge_line(board, sx_r - dx, H, sx_l + dx, H)
    add_edge_arc(board, sx_l + dx, H, sx_l, SPACE_STAB_CY - SPACE_STAB_R, sx_l - dx, H)
    add_edge_line(board, sx_l - dx, H, r, H)
    add_edge_arc(board, r, H, d45, H - d45, 0.0, H - r)

    # 左边 + 左侧 U 形缺口 + 左上圆角
    add_edge_line(board, 0.0, H - r, 0.0, ny_bot)
    add_edge_line(board, 0.0, ny_bot, NOTCH_DEPTH, ny_bot)
    add_edge_arc(board, NOTCH_DEPTH, ny_bot, NOTCH_DEPTH + NOTCH_R, NOTCH_Y, NOTCH_DEPTH, ny_top)
    add_edge_line(board, NOTCH_DEPTH, ny_top, 0.0, ny_top)
    add_edge_line(board, 0.0, ny_top, 0.0, r)
    add_edge_arc(board, 0.0, r, d45, d45, r, 0.0)


def make_hole_fp(board, ref, x_mm, y_mm, pad_w, pad_h, drill_w, drill_h, plated=False, net=None):
    fp = pcbnew.FOOTPRINT(board)
    fp.SetReference(ref)
    fp.SetValue(ref)
    fp.SetDescription("AUTO_GEN_KB60_HOLE")
    fp.SetPosition(v2i(x_mm, y_mm))
    fp.SetExcludedFromBOM(True)
    fp.SetExcludedFromPosFiles(True)
    fp.Reference().SetVisible(False)
    fp.Value().SetVisible(False)

    pad = pcbnew.PAD(fp)
    pad.SetPos0(v2i(0.0, 0.0))
    pad.SetPosition(v2i(x_mm, y_mm))
    if plated:
        pad.SetAttribute(pcbnew.PAD_ATTRIB_PTH)
        pad.SetNumber("1")
        pad.SetLayerSet(pad.PTHMask())
        if net is not None:
            pad.SetNet(net)
    else:
        pad.SetAttribute(pcbnew.PAD_ATTRIB_NPTH)
        pad.SetNumber("")
        pad.SetLayerSet(pad.UnplatedHoleMask())

    if abs(pad_w - pad_h) > 1e-3 or abs(drill_w - drill_h) > 1e-3:
        pad.SetShape(pcbnew.PAD_SHAPE_OVAL)
        pad.SetDrillShape(pcbnew.PAD_DRILL_SHAPE_OBLONG)
    else:
        pad.SetShape(pcbnew.PAD_SHAPE_CIRCLE)
        pad.SetDrillShape(pcbnew.PAD_DRILL_SHAPE_CIRCLE)

    pad.SetSize(v2i(pad_w, pad_h))
    pad.SetDrillSize(v2i(drill_w, drill_h))
    fp.Add(pad)
    fp.SetLocked(True)
    board.Add(fp)


def add_mechanical_holes(board):
    gnd_net = board.FindNet("GND")
    for ref, x, y in TRAY_HOLES:
        make_hole_fp(board, ref, x, y, 7.0, 4.5, 5.0, 2.5, plated=True, net=gnd_net)

    idx = 1
    for kx, ky, dx, has_large in STAB_HOLES:
        for sx in (-1, 1):
            make_hole_fp(board, f"STAB{idx}", kx + sx * dx, ky - 6.985, 3.05, 3.05, 3.05, 3.05, plated=False)
            idx += 1
            if has_large:
                make_hole_fp(board, f"STAB{idx}", kx + sx * dx, ky + 8.255, 3.988, 3.988, 3.988, 3.988, plated=False)
                idx += 1

    for ref, x, y in TOOLING_HOLES:
        make_hole_fp(board, ref, x, y, 1.152, 1.152, 1.152, 1.152, plated=False)


def add_standoff_keepouts(board):
    for i, (cx, cy) in enumerate(STANDOFF_KEEPOUTS, 1):
        zone = pcbnew.ZONE(board)
        zone.SetLayer(pcbnew.B_Cu)
        zone.SetIsRuleArea(True)
        zone.SetZoneName(f"KB60_STANDOFF_{i}")
        zone.SetDoNotAllowCopperPour(True)
        zone.SetDoNotAllowTracks(True)
        zone.SetDoNotAllowFootprints(True)
        zone.SetDoNotAllowVias(True)
        outline = zone.Outline()
        outline.NewOutline()
        n_pts = 32
        for k in range(n_pts):
            ang = 2.0 * math.pi * k / n_pts
            outline.Append(pcbnew.FromMM(cx + STANDOFF_KEEPOUT_R * math.cos(ang)),
                           pcbnew.FromMM(cy + STANDOFF_KEEPOUT_R * math.sin(ang)))
        zone.SetLocked(True)
        board.Add(zone)


def place_usb_j1(board):
    fp = board.FindFootprintByReference("J1")
    if fp is None:
        print("  [警告] 未找到 J1，跳过 USB-C 摆放")
        return

    # 翻到 B.Cu 并自动挑选信号焊盘朝南 (Y 更大)、前固定脚朝北 (Y≈0.95) 的旋转角
    ensure_layer(fp, pcbnew.B_Cu)
    best_rot = 180.0
    for rot in (180.0, 0.0):
        fp.SetPosition(v2i(18.050, 3.420))
        fp.SetOrientationDegrees(rot)
        p_front = get_pad_by_num(fp, "2")
        p_sig = get_pad_by_num(fp, "A6")
        if p_front and p_sig:
            _, fy = mm_of(p_front.GetPosition())
            _, sy = mm_of(p_sig.GetPosition())
            if sy > fy:
                best_rot = rot
                break

    fp.SetPosition(v2i(18.050, 3.420))
    fp.SetOrientationDegrees(best_rot)
    # 按前固定脚精确对齐 Y = 0.950 mm
    p_front = get_pad_by_num(fp, "2")
    if p_front:
        _, fy = mm_of(p_front.GetPosition())
        dy = 0.950 - fy
        fp.SetPosition(v2i(18.050, 3.420 + dy))
    fp.SetLocked(True)

    ox, oy = mm_of(fp.GetPosition())
    p1 = get_pad_by_num(fp, "1")
    p2 = get_pad_by_num(fp, "2")
    pa6 = get_pad_by_num(fp, "A6")
    print(f"  J1 已定位: B.Cu @ ({ox:.3f}, {oy:.3f}), rot={best_rot:.0f}° | "
          f"前脚Y={mm_of(p2.GetPosition())[1]:.3f}, 后脚Y={mm_of(p1.GetPosition())[1]:.3f}, "
          f"信号焊盘Y={mm_of(pa6.GetPosition())[1]:.3f}")


def chamfer_k34_pad1(fp):
    """自动识别 K34 焊盘 1 离 2 号螺丝孔 (128.062, 46.800) 最近的角，做 1.25 mm (比例 0.5) 倒角。"""
    pad1 = get_pad_by_num(fp, "1")
    if pad1 is None:
        print("  [警告] K34 未找到焊盘 1，无法切角")
        return

    px, py = mm_of(pad1.GetPosition())
    sx, sy = pcbnew.ToMM(pad1.GetSizeX()), pcbnew.ToMM(pad1.GetSizeY())
    hx, hy = 128.062, 46.800  # 2 号托盘螺丝孔中心

    # 焊盘自身朝向（含封装旋转）
    ang = math.radians(-pad1.GetOrientationDegrees())  # KiCad 角度 CCW -> 屏幕 +Y 向下取负
    ca, sa = math.cos(ang), math.sin(ang)

    corners = [
        (getattr(pcbnew, "RECT_CHAMFER_TOP_LEFT", 1), -sx / 2, -sy / 2, "TOP_LEFT"),
        (getattr(pcbnew, "RECT_CHAMFER_TOP_RIGHT", 2), sx / 2, -sy / 2, "TOP_RIGHT"),
        (getattr(pcbnew, "RECT_CHAMFER_BOTTOM_LEFT", 4), -sx / 2, sy / 2, "BOTTOM_LEFT"),
        (getattr(pcbnew, "RECT_CHAMFER_BOTTOM_RIGHT", 8), sx / 2, sy / 2, "BOTTOM_RIGHT"),
    ]
    best = None
    for flag, lx, ly, name in corners:
        wx = px + lx * ca - ly * sa
        wy = py + lx * sa + ly * ca
        dist = math.hypot(wx - hx, wy - hy)
        if best is None or dist < best[0]:
            best = (dist, flag, name, wx, wy)

    pad1.SetShape(pcbnew.PAD_SHAPE_CHAMFERED_RECT)
    pad1.SetChamferRectRatio(0.5)
    pad1.SetChamferPositions(best[1])
    print(f"  K34 (G键) 焊盘 1 已切角: {best[2]} (原角坐标 ({best[3]:.2f}, {best[4]:.2f}), 距孔2={best[0]:.2f} mm -> 倒角比例 0.5)")


def place_matrix_and_leds(board):
    if not CSV_PATH.exists():
        raise FileNotFoundError(f"找不到坐标文件: {CSV_PATH}")

    cnt_k = cnt_dk = cnt_led = 0
    missing = []
    dk_rot_chosen = None

    with CSV_PATH.open("r", encoding="utf-8-sig") as f:
        for row in csv.DictReader(f):
            # 1) 热插拔座 K1-K61：必须保持在 F.Cu（封装焊盘已在 B.Cu），旋转 180°
            kref = row["socket_ref"].strip()
            if kref:
                fp = board.FindFootprintByReference(kref)
                if fp is None:
                    missing.append(kref)
                else:
                    set_fp_pose(fp, float(row["socket_x"]), float(row["socket_y"]),
                                float(row["socket_rot"]), pcbnew.F_Cu, lock=True)
                    if row["socket_variant"].strip() == "pad1_chamfer_1.25":
                        chamfer_k34_pad1(fp)
                    cnt_k += 1

            # 2) 二极管 DK1-DK61：放 B.Cu，自动保证 2 脚(阳极 A)在东 (+X)、1 脚(阴极 K)在西 (-X)
            dkref = row["diode_ref"].strip()
            if dkref:
                fp = board.FindFootprintByReference(dkref)
                if fp is None:
                    missing.append(dkref)
                else:
                    dx_mm, dy_mm = float(row["diode_x"]), float(row["diode_y"])
                    ensure_layer(fp, pcbnew.B_Cu)
                    if dk_rot_chosen is None:
                        for cand in (180.0, 0.0):
                            fp.SetPosition(v2i(dx_mm, dy_mm))
                            fp.SetOrientationDegrees(cand)
                            p1, p2 = get_pad_by_num(fp, "1"), get_pad_by_num(fp, "2")
                            if p1 and p2 and mm_of(p2.GetPosition())[0] > mm_of(p1.GetPosition())[0]:
                                dk_rot_chosen = cand
                                break
                        if dk_rot_chosen is None:
                            dk_rot_chosen = 180.0
                    set_fp_pose(fp, dx_mm, dy_mm, dk_rot_chosen, pcbnew.B_Cu, lock=True)
                    cnt_dk += 1

            # 3) 反贴灯珠 LED1-LED65：放 B.Cu，全部统一 0°
            lref = row["led_ref"].strip()
            if lref:
                fp = board.FindFootprintByReference(lref)
                if fp is None:
                    missing.append(lref)
                else:
                    set_fp_pose(fp, float(row["led_x"]), float(row["led_y"]), 0.0, pcbnew.B_Cu, lock=True)
                    cnt_led += 1

    print(f"  热插拔座已定位: {cnt_k}/61 (F.Cu, 180°)")
    print(f"  二极管已定位:   {cnt_dk}/61 (B.Cu, {dk_rot_chosen:.0f}°, 阳极朝东/阴极朝西)")
    print(f"  RGB 灯已定位:   {cnt_led}/65 (B.Cu, 0°)")
    if missing:
        print(f"  [警告] 以下 {len(missing)} 个位号在 PCB 中未找到（请先按 F8 从原理图更新 PCB）: {missing[:15]}")


def run():
    gui_board = pcbnew.GetBoard()
    is_gui = gui_board is not None
    board = gui_board if is_gui else pcbnew.LoadBoard(str(PCB_PATH))

    print("=== 开始执行 kb60_revA 一键精准布局 ===")
    clear_previous_generated(board)
    draw_board_outline(board)
    print("  Edge.Cuts 板框已写入 (284.7 x 94.2 mm, R2 + 左右 U 缺口 + 下边 2 半圆缺口)")
    add_mechanical_holes(board)
    print("  机械孔已写入 (4 托盘孔接 GND + 18 卫星轴孔 + 2 工艺孔)")
    add_standoff_keepouts(board)
    print("  6 处背面螺柱禁布区 (B.Cu, Ø5.5 mm) 已写入")
    place_usb_j1(board)
    place_matrix_and_leds(board)

    if is_gui:
        pcbnew.Refresh()
        print("=== 完成！请在 PCB 编辑器中核对外观并按 Ctrl+S 保存 ===")
    else:
        pcbnew.SaveBoard(str(PCB_PATH), board)
        print(f"=== 完成！已保存到 {PCB_PATH} ===")


run()
