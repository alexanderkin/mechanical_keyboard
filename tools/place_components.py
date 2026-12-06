"""一键自动布局脚本：将剩余 66 颗电子元器件（MCU、灯驱动、电源、保护、存储、排阻、调试与阻容）
按功能分区与最优信号流向精准摆放到 PCB 背面 (B.Cu) 空余区域，并用 Shapely 严格验证 0 碰撞。

前置条件：
  - 已先运行 tools/place_pcb.py（188 颗机械定位器件已就位并锁定）
  - 剩余 66 颗器件均已在 B.Cu

用法（请先关闭 KiCad PCB 编辑器，避免文件冲突）：
  python -P tools/place_components.py

输出：
  - 更新 hardware/kb60_revA/kb60_revA.kicad_pcb（自动备份 .bak2；新摆放的 66 颗器件保持未锁定，方便布线微调）
  - 生成布局预览图 mechanical/footprint_check/components_layout.png
"""
import importlib.util
import math
import re
import shutil
import sys
from pathlib import Path

from shapely.geometry import Polygon, box
from shapely.ops import unary_union

ROOT = Path(__file__).resolve().parent.parent
PCB_PATH = ROOT / "hardware" / "kb60_revA" / "kb60_revA.kicad_pcb"
PREVIEW_PATH = ROOT / "mechanical" / "footprint_check" / "components_layout.png"

# 复用 place_pcb.py 的 S 表达式解析与原地更新工具
_spec = importlib.util.spec_from_file_location("place_pcb", ROOT / "tools" / "place_pcb.py")
_pp = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_pp)


# ---------- 66 颗器件的工程规划目标坐标 (ref: (x_mm, y_mm, rot_deg, group)) ----------
# 坐标系：板左上角 (0, 0)，X 右，Y 下；全部在 B.Cu
TARGETS = {
    # === 1. USB-C 入口与保护（紧贴 J1 (18.05, 3.42) 南侧/东侧）===
    "U3":  (19.2, 10.6,  0.0, "USB"),    # USBLC6: 1/3 脚朝北接 J1，4/6 脚朝南去 MCU
    "C5":  (20.0, 14.5,  0.0, "USB"),    # U3.VBUS 去耦
    "R1":  (16.6,  8.6,  0.0, "USB"),    # CC1 5.1k
    "R2":  (21.4,  8.6,  0.0, "USB"),    # CC2 5.1k
    "R5":  (23.8,  4.0, 90.0, "USB"),    # 外壳屏蔽 0Ω（紧贴 J1 右侧固定脚）
    "F1":  (19.0, 18.8,  0.0, "PWR"),    # 1206 自恢复保险丝（紧接 J1 VBUS）
    "D1":  (24.5, 18.8,  0.0, "PWR"),    # SMF5.0A TVS（在 F1 后）
    "TP1": (28.5, 18.8,  0.0, "PWR"),    # 5V_SYS 测试点

    # === 2. 3.3V LDO 电源区（Tab/Caps 之间大绿区 X=23..35, Y=36..47）===
    "U2":  (29.5, 41.2, 90.0, "PWR"),    # AP7361C SOT-223（留大片铜皮散热）
    "C1":  (24.8, 37.8,  0.0, "PWR"),    # 4.7uF 5V_SYS 输入
    "C2":  (24.8, 40.0,  0.0, "PWR"),    # 1uF LDO 输入
    "C3":  (34.2, 43.2, 90.0, "PWR"),    # 10uF LDO 输出
    "C4":  (32.0, 44.8,  0.0, "PWR"),    # 0.1uF LDO 输出高频去耦
    "TP2": (34.5, 37.5,  0.0, "PWR"),    # 3V3 测试点

    # === 3. MCU 核心区（空格左侧 LED62(87.0) 与 LED63(109.4) 之间）===
    # U1 @ rot=0°: 北=晶振(5/6)+NRST(7)+VDDA(13)+VDD(1); 东=LED_EN/PWR_EN/SPI+QSPI;
    #              南=USB_HS(34/35)+R6(33)+VDD(36)+ROW0-4; 西=I2C(58/59)+BOOT0(60)+VDD(64)+SWCLK
    "U1":  (98.2, 83.8,  0.0, "MCU"),
    # 晶振与模拟电源（紧贴 U1 北侧）
    "Y1":  (96.5, 76.2,  0.0, "MCU"),    # 12MHz 紧贴 U1.5/6
    "C10": (93.5, 76.2, 90.0, "MCU"),    # 27pF
    "C11": (99.6, 76.2, 90.0, "MCU"),    # 27pF
    "FB1": (102.2, 76.2, 90.0, "MCU"),   # VDDA 磁珠（贴 U1.13）
    "C16": (104.0, 76.2, 90.0, "MCU"),   # VDDA 1uF
    "C17": (105.6, 76.2, 90.0, "MCU"),   # VDDA 100nF
    # VDD 去耦与 NRST/BOOT0/USB_RREF（紧贴对应引脚）
    "C12": (91.5, 78.2,  0.0, "MCU"),    # 贴 U1.1 (VDD)
    "C18": (94.0, 78.5,  0.0, "MCU"),    # 贴 U1.7 (NRST)
    "C13": (100.0, 90.3,  0.0, "MCU"),   # 贴 U1.36 (VDD_USB)
    "R6":  (102.4, 90.3,  0.0, "MCU"),   # 12kΩ 贴 U1.33 (OTGHS1_R)
    "C14": (92.0, 80.5, 90.0, "MCU"),    # 贴 U1.64 (VDD)
    "C15": (91.6, 84.5, 90.0, "MCU"),    # 4.7uF 3V3 主储能
    "R7":  (92.0, 87.6,  0.0, "MCU"),    # BOOT0 10k 下拉（贴 U1.60）
    "R8":  (92.0, 89.2,  0.0, "MCU"),    # BOOT0 1k 限流

    # === 4. QSPI Flash (DNP) + 列上拉排阻 RN1-RN4（U1 东侧/北侧，紧贴 PB/PC 脚）===
    "U7":  (117.0, 84.5, 90.0, "MEM"),   # W25Q128JV (DNP)，紧贴 U1.26-32 (QSPI < 22 mm)
    "R22": (111.6, 80.5,  0.0, "MEM"),   # QSPI_CS_N 10k (DNP)
    "R23": (111.6, 82.0,  0.0, "MEM"),   # QSPI_IO2 10k (DNP)
    "R24": (114.2, 80.5,  0.0, "MEM"),   # QSPI_IO3 10k (DNP)
    "C31": (116.8, 80.5,  0.0, "MEM"),   # U7 去耦 100nF (DNP)
    "RN1": (108.5, 76.5,  0.0, "MAT"),   # COL0-3 上拉
    "RN2": (113.0, 76.5,  0.0, "MAT"),   # COL4-7 上拉
    "RN3": (117.5, 76.5,  0.0, "MAT"),   # COL8-11 上拉
    "RN4": (121.8, 76.5,  0.0, "MAT"),   # COL12-13 上拉

    # === 5. 复位/BOOT 按键 + SWD/UART 调试口（空格左侧宽阔无轴区 X=66..92, Y=74..92）===
    "J2":  (69.4, 89.6,  0.0, "DBG"),    # SWD 1x5 竖排于无正面轴体区 (X≈67.6..71.2, Y≈77.7..91.4)
    "JX1": (89.5, 76.2, 90.0, "DBG"),    # DEBUG_UART 1x3 水平放 U1 左上无正面轴体区 (X≈82.6..91.3, Y≈74.4..78.0)
    "SW1": (75.8, 81.8,  0.0, "DBG"),    # NRST 轻触按键（与 SW2 并排方便单手按）
    "SW2": (75.8, 88.2,  0.0, "DBG"),    # BOOT0 轻触按键
    # EEPROM 放在空格右侧上方宽阔区（I2C 速率低，位置不敏感）
    "U6":  (166.5, 77.2, 90.0, "MEM"),   # AT24C256C EEPROM
    "R20": (160.8, 76.0,  0.0, "MEM"),   # I2C_SCL 4.7k
    "R21": (160.8, 77.8,  0.0, "MEM"),   # I2C_SDA 4.7k
    "C30": (171.8, 77.2, 90.0, "MEM"),   # U6 去耦 100nF

    # === 6. LED 驱动 AW20216S + 串联电阻（Space 右侧全板中点 X=139..150, Y=76..91）===
    # U5 @ rot=180°: 西=SPI+EN+VCC+ISET(朝向 U1!); 东=PVCC+SW1-11; 北=CS1-9; 南=CS10-18
    "U5":  (143.5, 84.2, 180.0, "LED"),
    "R10": (139.2, 82.0,  0.0, "LED"),   # 20kΩ ISET（贴 U5.32）
    "R17": (139.2, 84.2,  0.0, "LED"),   # 10kΩ CSN 上拉（贴 U5.28）
    "C20": (139.2, 86.4,  0.0, "LED"),   # 1uF VCC（贴 U5.24）
    "C21": (139.2, 88.0,  0.0, "LED"),   # 0.1uF VCC
    # 红色通道 49.9Ω 串联电阻（北侧 CS1/4/7，南侧 CS10/13/16）
    "R11": (145.6, 79.4, 90.0, "LED"),   # CS1 (U5.43)
    "R12": (143.8, 79.4, 90.0, "LED"),   # CS4 (U5.40)
    "R13": (142.0, 79.4, 90.0, "LED"),   # CS7 (U5.36)
    "R14": (141.6, 89.2, 90.0, "LED"),   # CS10 (U5.22)
    "R15": (143.4, 89.2, 90.0, "LED"),   # CS13 (U5.19)
    "R16": (145.2, 89.2, 90.0, "LED"),   # CS16 (U5.15)
    # PVCC 去耦（紧贴 U5.6 东侧）
    "C22": (148.0, 84.2, 90.0, "LED"),   # 1uF PVCC
    "C23": (148.0, 81.8, 90.0, "LED"),   # 0.1uF PVCC

    # === 7. 5V_LED 负载开关 SY6280AAC 区（LED64(151.5) 与 LED65(173.9) 之间）===
    "U4":  (161.5, 84.2,  0.0, "PWR"),   # SY6280AAC: 1=OUT(5V_LED) 朝左去 U5，5=IN(5V_SYS)
    "C6":  (157.2, 84.2, 90.0, "PWR"),   # 22uF 0805 5V_LED 储能（紧贴 U4.1）
    "C7":  (159.0, 81.2,  0.0, "PWR"),   # 0.1uF 5V_LED 去耦
    "R3":  (164.6, 82.6,  0.0, "PWR"),   # 10kΩ ISET
    "R4":  (164.6, 85.4,  0.0, "PWR"),   # 100kΩ EN 下拉
    "TP3": (160.5, 88.8,  0.0, "PWR"),   # 5V_LED 测试点
    "TP4": (164.0, 88.8,  0.0, "PWR"),   # GND 测试点
}


def footprint_local_bbox(blk):
    """提取器件局部焊盘 + Courtyard 外包矩形 (xmin, ymin, xmax, ymax)。"""
    xs, ys = [], []
    for pnum, (lx, ly, sx, sy, pr, _, _) in _pp.get_fp_pads(blk).items():
        # pad 在自身本地（注意此时按封装 rot=0 基准还原，先取未旋转外包）
        m_at = re.search(r'\(at\s+[-\d.]+\s+[-\d.]+(?:\s+([-\d.]+))?\)', blk[_pp.find_direct_subblocks(blk, "at")[0][1]:_pp.find_direct_subblocks(blk, "at")[0][2]])
        frot = float(m_at.group(1)) if (m_at and m_at.group(1)) else 0.0
        rel_pr = pr - frot
        rad = math.radians(-rel_pr)
        hw = (abs(sx * math.cos(rad)) + abs(sy * math.sin(rad))) / 2
        hh = (abs(sx * math.sin(rad)) + abs(sy * math.cos(rad))) / 2
        xs.extend([lx - hw, lx + hw])
        ys.extend([ly - hh, ly + hh])
    # 同时计入 B.CrtYd / F.CrtYd 线条（防止封装塑料体碰撞）
    for tag in ("fp_line", "fp_rect"):
        for _, s, e in _pp.find_direct_subblocks(blk, tag):
            sub = blk[s:e]
            if "CrtYd" not in sub:
                continue
            for x_s, y_s in re.findall(r'\((?:start|end)\s+([-\d.]+)\s+([-\d.]+)\)', sub):
                xs.append(float(x_s))
                ys.append(float(y_s))
    if not xs:
        return (-0.5, -0.5, 0.5, 0.5)
    return (min(xs), min(ys), max(xs), max(ys))


def bbox_at_pose(local_bb, fx, fy, rot_deg):
    x0, y0, x1, y1 = local_bb
    pts = [
        _pp.local_to_board(x0, y0, fx, fy, rot_deg),
        _pp.local_to_board(x1, y0, fx, fy, rot_deg),
        _pp.local_to_board(x1, y1, fx, fy, rot_deg),
        _pp.local_to_board(x0, y1, fx, fy, rot_deg),
    ]
    return Polygon(pts)


def build_static_obstacles(text):
    """构建全板所有已锁定器件、机械孔、螺柱禁布区的障碍多边形（以及正面轴体禁布区）。"""
    back_occ = []
    front_switches = []

    for tag, s, e in _pp.iter_top_blocks(text):
        blk = text[s:e]
        if tag == "zone" and '"KB60_STANDOFF_' in blk:
            pts = [(float(x), float(y)) for x, y in re.findall(r'\(xy\s+([-\d.]+)\s+([-\d.]+)\)', blk)]
            if len(pts) >= 3:
                back_occ.append(Polygon(pts))
        elif tag == "footprint":
            if not _pp.find_direct_subblocks(blk, "locked"):
                continue
            at_s = _pp.find_direct_subblocks(blk, "at")[0]
            m = re.search(r'\(at\s+([-\d.]+)\s+([-\d.]+)(?:\s+([-\d.]+))?\)', blk[at_s[1]:at_s[2]])
            fx, fy, frot = float(m.group(1)), float(m.group(2)), float(m.group(3) or 0)
            ref = _pp.get_fp_ref(blk)
            for pnum, (lx, ly, sx, sy, pr, _, _) in _pp.get_fp_pads(blk).items():
                bx, by = _pp.local_to_board(lx, ly, fx, fy, frot)
                rad = math.radians(-pr)
                hw = (abs(sx * math.cos(rad)) + abs(sy * math.sin(rad))) / 2
                hh = (abs(sx * math.sin(rad)) + abs(sy * math.cos(rad))) / 2
                back_occ.append(box(bx - hw, by - hh, bx + hw, by + hh))
            if re.match(r'^K\d+$', ref):
                # 热插拔座背面本体（180° 旋转后）
                back_occ.append(box(fx - 4.8, fy + 0.8, fx + 6.0, fy + 6.8))
                # 正面 14x14 mm 轴体范围（用于给通孔排针 J2/JX1 避让）
                front_switches.append(box(fx - 7.5, fy - 7.5, fx + 7.5, fy + 7.5))
            elif ref == "J1":
                back_occ.append(box(fx - 4.6, fy - 3.6, fx + 4.6, fy + 3.2))

    # 空格下边缘两个半圆缺口也纳入障碍
    for cx in _pp.SPACE_STAB_CX:
        back_occ.append(box(cx - 2.3, _pp.SPACE_STAB_CY - 2.3, cx + 2.3, _pp.H))

    return unary_union(back_occ), unary_union(front_switches)


def find_free_spot(local_bb, tx, ty, rot_deg, static_occ, placed_polys, board_inner, clr=0.40, max_r=14.0):
    """围绕目标 (tx, ty) 螺旋搜索无碰撞的最近坐标；若目标点直接无碰撞则零偏移采用。"""
    existing = unary_union([static_occ] + placed_polys) if placed_polys else static_occ
    occ_buf = existing.buffer(clr)

    def ok(cx, cy):
        poly = bbox_at_pose(local_bb, cx, cy, rot_deg)
        return board_inner.contains(poly) and not poly.intersects(occ_buf)

    if ok(tx, ty):
        return tx, ty, 0.0

    step = 0.25
    max_steps = int(max_r / step)
    for ring in range(1, max_steps + 1):
        d = ring * step
        # 优先在圆环 16~32 个方向上取点，保证离目标最近
        n_ang = max(16, min(48, ring * 6))
        for k in range(n_ang):
            ang = 2.0 * math.pi * k / n_ang
            cx = round((tx + d * math.cos(ang)) * 4) / 4
            cy = round((ty + d * math.sin(ang)) * 4) / 4
            if ok(cx, cy):
                return cx, cy, math.hypot(cx - tx, cy - ty)
    return None


def render_preview(static_occ, placed_info):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return

    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    colors = {
        "USB": "#e76f51", "PWR": "#f4a261", "MCU": "#2a9d8f",
        "MEM": "#457b9d", "MAT": "#8ab17d", "LED": "#9b5de5", "DBG": "#e9c46a",
    }
    fig, ax = plt.subplots(figsize=(18, 6.5))
    ax.add_patch(plt.Rectangle((0, 0), _pp.W, _pp.H, fill=False, ec="k", lw=1.2))
    geoms = list(static_occ.geoms) if hasattr(static_occ, "geoms") else [static_occ]
    for g in geoms:
        xs, ys = g.exterior.xy
        ax.fill(xs, ys, color="#d8dde6", ec="#9aa5b1", lw=0.4, alpha=0.85)
    for ref, grp, poly, (cx, cy, rot) in placed_info:
        xs, ys = poly.exterior.xy
        ax.fill(xs, ys, color=colors.get(grp, "#6c757d"), ec="k", lw=0.6, alpha=0.85)
        fs = 6.5 if ref.startswith(("U", "Y", "J", "SW", "F", "D", "RN")) else 4.5
        ax.text(cx, cy, ref, ha="center", va="center", fontsize=fs, fontweight="bold", color="white" if grp in ("MCU", "LED", "MEM", "USB") else "black")
    ax.set_xlim(-2, _pp.W + 2)
    ax.set_ylim(_pp.H + 2, -2)
    ax.set_aspect("equal")
    ax.set_xticks(range(0, 290, 10))
    ax.set_yticks(range(0, 100, 10))
    ax.grid(alpha=0.25)
    ax.set_title("kb60_revA 背面 66 颗电子元器件自动布局预览（灰=轴座/灯/二极管/孔/螺柱，彩色=新摆放器件）")
    fig.tight_layout()
    PREVIEW_PATH.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(PREVIEW_PATH, dpi=150)
    plt.close(fig)


def main():
    text = PCB_PATH.read_text(encoding="utf-8")
    static_occ, front_switches = build_static_obstacles(text)
    board_inner = box(1.2, 1.2, _pp.W - 1.2, _pp.H - 1.2)

    # 收集所有待摆放的 66 颗封装
    fp_blocks = {}
    for tag, s, e in _pp.iter_top_blocks(text):
        if tag != "footprint":
            continue
        blk = text[s:e]
        if _pp.find_direct_subblocks(blk, "locked"):
            continue
        ref = _pp.get_fp_ref(blk)
        if ref:
            fp_blocks[ref] = (s, e, blk, footprint_local_bbox(blk))

    missing_targets = sorted(set(fp_blocks.keys()) - set(TARGETS.keys()))
    if missing_targets:
        print(f"[警告] 以下未锁定器件不在规划表中: {missing_targets}")

    # 按芯片/大器件优先、周边阻容其次的顺序摆放
    order = [r for r in TARGETS if r in fp_blocks]
    placed_polys = []
    placed_info = []
    edits = []
    failed = []
    shifted = []

    for ref in order:
        s, e, blk, lbb = fp_blocks[ref]
        tx, ty, rot, grp = TARGETS[ref]
        # 通孔调试排针 J2/JX1 额外避开正面 14x14 轴体区域
        extra_occ = unary_union([static_occ, front_switches]) if ref in ("J2", "JX1") else static_occ
        clr = 0.45 if ref.startswith(("U", "Y", "J", "SW", "RN")) else 0.35

        res = find_free_spot(lbb, tx, ty, rot, extra_occ, placed_polys, board_inner, clr=clr)
        if res is None:
            # 尝试旋转 90° 再找一次
            rot2 = (rot + 90.0) % 360.0
            res = find_free_spot(lbb, tx, ty, rot2, extra_occ, placed_polys, board_inner, clr=clr)
            if res is not None:
                rot = rot2
        if res is None:
            failed.append(ref)
            continue

        fx, fy, shift = res
        poly = bbox_at_pose(lbb, fx, fy, rot)
        placed_polys.append(poly)
        placed_info.append((ref, grp, poly, (fx, fy, rot)))
        if shift > 0.01:
            shifted.append((ref, tx, ty, fx, fy, shift))

        # 写入坐标，保持未锁定 (lock=False) 方便用户布线微调
        new_blk = _pp.set_fp_at_and_lock(blk, fx, fy, rot, lock=False)
        edits.append((s, e, new_blk))

    if failed:
        print(f"[错误] 以下器件未能找到无碰撞位置: {failed}")
        sys.exit(1)

    # 最终交叉碰撞复检（验证任意两颗新器件、以及与静态障碍之间的最小距离）
    min_pair_clr = 999.0
    min_pair = None
    for i in range(len(placed_info)):
        for j in range(i + 1, len(placed_info)):
            d = placed_info[i][2].distance(placed_info[j][2])
            if d < min_pair_clr:
                min_pair_clr = d
                min_pair = (placed_info[i][0], placed_info[j][0])
    min_static_clr = min(p[2].distance(static_occ) for p in placed_info)

    # 原地写回 .kicad_pcb
    edits.sort(key=lambda x: x[0])
    pieces, last = [], 0
    for s, e, rep in edits:
        pieces.append(text[last:s])
        pieces.append(rep)
        last = e
    pieces.append(text[last:])
    out_text = "".join(pieces)

    bak_path = PCB_PATH.with_suffix(".kicad_pcb.bak2")
    shutil.copy2(PCB_PATH, bak_path)
    PCB_PATH.write_text(out_text, encoding="utf-8")
    render_preview(static_occ, placed_info)

    print(f"=== 66 颗元器件全部无碰撞摆放完成！（{len(placed_info)}/{len(fp_blocks)}）===")
    print(f"  新器件两两最小间距: {min_pair_clr:.2f} mm ({min_pair[0]} <-> {min_pair[1]})")
    print(f"  距静态机械/轴座最小间距: {min_static_clr:.2f} mm")
    print(f"  已备份至 {bak_path.name}，更新 {PCB_PATH.name}")
    print(f"  布局预览图已生成: {PREVIEW_PATH}")
    if shifted:
        print(f"  自动微调避让 ({len(shifted)} 颗):")
        for r, tx, ty, fx, fy, sh in shifted[:15]:
            print(f"    {r:5s}: ({tx:.1f},{ty:.1f}) -> ({fx:.2f},{fy:.2f}) [微调 {sh:.2f} mm]")
        if len(shifted) > 15:
            print(f"    ... 等共 {len(shifted)} 颗")


if __name__ == "__main__":
    main()
