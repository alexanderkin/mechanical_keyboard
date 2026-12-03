"""单键封装验证 + 全板机械干涉检查 (GH60 托盘式外壳 + ZXLAB Wooting 60HE 定位板（GH60 兼容）)

用法:  python -P tools/keycell_check.py [--flip 键名,键名] [--out 目录]

坐标: PCB 坐标, 原点左上角, X 右, Y 下, mm (板框 284.7 x 94.2, 同 HE60)。
单键局部坐标以键中心为原点, Y 向下 (北为负)。

当前设计 (docs/07):
  - 灯在北: 灯窗朝北, 灯中心 (0, -5.08)
  - 热插拔座在南: Kailh CPG151101S11 封装整体旋转 180°
  - 二极管 (0, -3.00)
  - 所有元件在 PCB 背面

器件尺寸来源:
  - MX 孔、Kailh 热插拔座: perigoso/keyswitch-kicad-library SW_Hotswap_Kailh_MX_1.00u
  - 灯珠: MEIHUA MHT151RGBCT 数据手册 (开孔 Ø2.1, 焊盘外包 3.9 x 1.8)
  - 机械孔、USB-C 位置: GH60 (komar007/gh60) 与 HE60 (peppapighs/HE60) PCB 文件, 见 docs/06
"""
import argparse, json, os
from shapely.geometry import Point, box, LineString
from shapely.affinity import rotate, translate
from shapely.ops import unary_union
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
W, H = 284.7, 94.2
CLR = 0.20                      # 器件之间最小间距 (mm)
LIGHT_HALF = 6.8                # 灯的开孔必须在 14x14 轴体范围内

# ---------- 单键 (先按 "座子在北" 的库封装定义, 最后整体旋转 180°) ----------
def rect(w, h, cx, cy):
    return box(cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2)

SOCKET_BODY = unary_union([box(-4.0, -6.8, 4.8, -2.8), box(-6.0, -4.8, -0.3, -0.8)])
SOCKET_PADS = unary_union([rect(2.55, 2.5, -7.085, -2.54), rect(2.55, 2.5, 5.842, -5.08)])
HOLES = unary_union([Point(0, 0).buffer(2.0), Point(-5.08, 0).buffer(0.875), Point(5.08, 0).buffer(0.875),
                     Point(-3.81, -2.54).buffer(1.525), Point(2.54, -5.08).buffer(1.525)])
LED_HOLE = Point(0, 5.08).buffer(1.05)          # 灯窗一侧 (库封装里是 +Y, 旋转后到北)
LED_PADS = rect(3.9, 1.8, 0, 5.08)
DIODE = rect(3.6, 1.5, 0, 3.00)                  # SOD-323 外包

CELL = {'socket': SOCKET_BODY, 'socket_pads': SOCKET_PADS, 'holes': HOLES,
        'led_hole': LED_HOLE, 'led_pads': LED_PADS, 'diode': DIODE}
CELL = {k: rotate(v, 180, origin=(0, 0)) for k, v in CELL.items()}   # 灯到北, 座子到南

PART_HEIGHT = {'socket': 1.85, 'socket_pads': 1.85, 'diode': 1.1, 'led_pads': 0.6}
BOTTOM_PARTS = ['socket', 'socket_pads', 'led_pads', 'diode']

# ---------- GH60 机械数据 (见 docs/06) ----------
# GH60 托盘螺丝孔: 椭圆孔 5.0 x 2.5 (水平), 共 4 个; (128.062, 46.8) 在 G 和 H 两键之间
TRAY_SLOTS = [(25.05, 27.7), (128.062, 46.8), (190.35, 85.0), (259.9, 27.7)]
SIDE_NOTCH_Y = 56.3                                                              # 两侧 U 形缺口, 宽 2.5
STAB_KEYS = {'Bksp': 11.938, 'Enter': 11.938, 'LShift': 11.938, 'RShift': 11.938, 'Space': 50.0}
USB_ORIGIN = (18.05, 2.0)
STANDOFF_R = 2.5                # 外壳螺柱半径 (常见 GH60 托盘壳约 Ø4.5-5), 螺柱在孔中心       # HRO TYPE-C-31-M-12 封装原点 (背面, 插口朝 -Y)

# 空格键额外的 4 颗灯 (只有灯, 没有座子/二极管), 透过定位板空格下的两条长槽照上来。
# 定位板: ZXLAB Wooting 60HE 定位板, 槽位按 Wooting 60HE v2 官方 STEP 换算到本板坐标:
PLATE_SPACE_SLOTS = [box(85.499, 82.901, 118.449, 87.501), box(142.449, 82.901, 175.399, 87.501)]
SPACE_EXTRA_LEDS = [('SPC_L2', 87.0, 85.2), ('SPC_L1', 109.4, 85.2), ('SPC_R1', 151.5, 85.2), ('SPC_R2', 173.9, 85.2)]

def extra_leds():
    return [(n, {'led_hole': Point(x, y).buffer(1.05), 'led_pads': rect(3.9, 1.8, x, y)}) for n, x, y in SPACE_EXTRA_LEDS]

def usb_keepout():
    ox, oy = USB_ORIGIN
    parts = [box(ox - 4.47, oy - 3.65, ox + 4.47, oy + 3.65),          # 本体
             box(ox - 3.55, oy + 3.32, ox + 3.55, oy + 4.77)]          # 信号焊盘
    for sx in (-1, 1):
        parts.append(rect(1.0, 1.6, ox + sx * 4.32, oy - 1.05))        # 前固定脚
        parts.append(rect(1.0, 2.1, ox + sx * 4.32, oy + 3.13))        # 后固定脚
    return unary_union(parts)

def keepouts(keys):
    k = []
    for x, y in TRAY_SLOTS:
        slot = LineString([(x - 1.25, y), (x + 1.25, y)])
        k.append(('托盘螺丝孔', slot.buffer(1.25), 'both'))
        k.append(('托盘螺丝头 (正面)', slot.buffer(2.2), 'top'))
        k.append(('外壳螺柱 Ø5 (背面, 在孔中心)', Point(x, y).buffer(STANDOFF_R), 'bottom'))
    for x0, x1 in ((0.0, 4.0), (W - 4.0, W)):
        slot = LineString([(x0, SIDE_NOTCH_Y), (x1, SIDE_NOTCH_Y)])
        k.append(('侧边缺口', slot.buffer(1.25), 'both'))
        k.append(('侧边螺丝头 (正面)', slot.buffer(2.2), 'top'))
        k.append(('侧边外壳螺柱 Ø5 (背面)', Point((x0 + x1) / 2, SIDE_NOTCH_Y).buffer(STANDOFF_R), 'bottom'))
    for kk in keys:
        if kk['name'] in STAB_KEYS:
            dx = STAB_KEYS[kk['name']]
            for sx in (-1, 1):
                k.append((f'卫星轴小孔 Ø3.05 ({kk["name"]})', Point(kk['x_mm'] + sx * dx, kk['y_mm'] - 6.985).buffer(1.525), 'both'))
                k.append((f'卫星轴大孔 Ø3.988 ({kk["name"]})', Point(kk['x_mm'] + sx * dx, kk['y_mm'] + 8.255).buffer(1.994), 'both'))
    k.append(('USB-C 插座 J1 (背面)', usb_keepout(), 'bottom'))
    return k

def load_keys():
    return json.load(open(os.path.join(ROOT, 'mechanical', 'gh60', 'keys_ansi60.json'), encoding='utf-8'))['keys']

def standoffs():
    """外壳螺柱 (背面), 在各托盘孔 / 侧边缺口中心"""
    pts = list(TRAY_SLOTS) + [(2.0, SIDE_NOTCH_Y), (W - 2.0, SIDE_NOTCH_Y)]
    return [Point(x, y).buffer(STANDOFF_R) for x, y in pts]

RELIEF = []     # 记录切角的焊盘: (键名, 切掉面积, 剩余比例)

def place(keys, flips=(), relief=True):
    """摆放 61 个键; relief=True 时, 座子焊盘碰到外壳螺柱的, 按螺柱 + 0.2 mm 切掉一个圆弧角"""
    out = []
    RELIEF.clear()
    cut = unary_union([c.buffer(CLR + 0.05) for c in standoffs()])   # 螺柱 + 0.25 mm
    for k in keys:
        src = {n: rotate(p, 180, origin=(0, 0)) for n, p in CELL.items()} if k['name'] in flips else CELL
        g = {n: translate(p, k['x_mm'], k['y_mm']) for n, p in src.items()}
        if relief and g['socket_pads'].intersects(cut):
            before = g['socket_pads']
            g['socket_pads'] = before.difference(cut)
            RELIEF.append((k['name'], before.area - g['socket_pads'].area, g['socket_pads'].area / before.area))
        out.append((k, g))
    return out

def check(keys, placed):
    board = box(0, 0, W, H)
    kos = keepouts(keys)
    conflicts = []
    # 单键内部
    for a, b in (('socket', 'led_pads'), ('socket', 'diode'), ('socket_pads', 'led_pads'), ('socket_pads', 'diode'),
                 ('led_pads', 'diode'), ('holes', 'led_pads'), ('holes', 'diode'), ('holes', 'socket_pads')):
        if CELL[a].distance(CELL[b]) < CLR:
            conflicts.append(f'单键内: {a} 和 {b} 间距不足')
    if not box(-LIGHT_HALF, -LIGHT_HALF, LIGHT_HALF, LIGHT_HALF).contains(CELL['led_hole']):
        conflicts.append('单键内: 灯开孔超出 14x14 轴体范围')
    # 全板
    for k, g in placed:
        for name, shp, side in kos:
            for pn in BOTTOM_PARTS + ['led_hole']:
                if side == 'top' and pn in BOTTOM_PARTS:
                    continue
                if g[pn].distance(shp) < CLR:
                    conflicts.append(f'{k["name"]:>7}: {pn} 碰到 {name}')
        for pn in BOTTOM_PARTS:
            if not board.buffer(-0.3).contains(g[pn]):
                conflicts.append(f'{k["name"]:>7}: {pn} 离板边不足 0.3 mm')
    # 空格额外的灯: 开孔必须完全在定位板槽内, 灯焊盘不能碰任何键的背面元件、外壳禁布
    allparts = unary_union([g[p] for _, g in placed for p in BOTTOM_PARTS + ['holes']])
    for n, g in extra_leds():
        if not any(sl.buffer(-0.2).contains(g['led_hole']) for sl in PLATE_SPACE_SLOTS):
            conflicts.append(f'{n}: 灯开孔不在定位板空格槽内')
        if g['led_pads'].union(g['led_hole']).distance(allparts) < CLR:
            conflicts.append(f'{n}: 灯和键位元件间距不足')
        for name, shp, side in kos:
            if side != 'top' and g['led_pads'].distance(shp) < CLR:
                conflicts.append(f'{n}: 灯焊盘碰到 {name}')
            if g['led_hole'].distance(shp) < CLR:
                conflicts.append(f'{n}: 灯开孔碰到 {name}')
    # 相邻键之间
    for i, (ka, ga) in enumerate(placed):
        for kb, gb in placed[i + 1:]:
            if abs(ka['x_mm'] - kb['x_mm']) > 40 or abs(ka['y_mm'] - kb['y_mm']) > 25:
                continue
            A = unary_union([ga[p] for p in BOTTOM_PARTS]); B = unary_union([gb[p] for p in BOTTOM_PARTS])
            if A.distance(B) < CLR:
                conflicts.append(f'{ka["name"]} 和 {kb["name"]} 的背面元件间距不足')
    return conflicts, kos

STYLE = {'socket': ('#f4a261', '热插拔座本体'), 'socket_pads': ('#e76f51', '座子焊盘'), 'holes': ('#adb5bd', 'MX 孔'),
         'led_pads': ('#8ecae6', '灯焊盘外包'), 'led_hole': ('#2a9d8f', '灯开孔 Ø2.1'), 'diode': ('#457b9d', '二极管 SOD-323')}
ORDER = ['led_pads', 'socket', 'socket_pads', 'diode', 'holes', 'led_hole']

def draw(out, placed, kos, nconf):
    plt.rcParams['font.sans-serif'] = ['Microsoft YaHei', 'SimHei', 'DejaVu Sans']
    plt.rcParams['axes.unicode_minus'] = False
    fig, ax = plt.subplots(figsize=(7, 7))
    ax.add_patch(plt.Rectangle((-9.525, -9.525), 19.05, 19.05, fill=False, ls='--', ec='k', lw=0.8))
    ax.add_patch(plt.Rectangle((-7, -7), 14, 14, fill=False, ls=':', ec='gray', lw=0.8))
    for n in ORDER:
        c, lab = STYLE[n]
        for i, gm in enumerate(getattr(CELL[n], 'geoms', [CELL[n]])):
            xs, ys = gm.exterior.xy
            ax.fill(xs, ys, color=c, alpha=0.75, label=lab if i == 0 else None, ec='k', lw=0.4)
    ax.set_xlim(-10, 10); ax.set_ylim(10, -10); ax.set_aspect('equal'); ax.grid(alpha=0.3)
    ax.set_title('单键布局（俯视，元件在背面）\n灯在北、热插拔座在南；虚线 19.05 键位，点线 14×14 轴体')
    ax.legend(loc='upper left', fontsize=7, bbox_to_anchor=(1.01, 1))
    fig.tight_layout(); fig.savefig(os.path.join(out, 'keycell.png'), dpi=150); plt.close(fig)

    fig, ax = plt.subplots(figsize=(16, 6))
    ax.add_patch(plt.Rectangle((0, 0), W, H, fill=False, ec='k'))
    for k, g in placed:
        for n in ORDER:
            for gm in getattr(g[n], 'geoms', [g[n]]):
                xs, ys = gm.exterior.xy
                ax.fill(xs, ys, color=STYLE[n][0], alpha=0.7, lw=0)
    for name, shp, side in kos:
        for gm in getattr(shp, 'geoms', [shp]):
            xs, ys = gm.exterior.xy
            ax.plot(xs, ys, color={'top': 'magenta', 'bottom': 'red', 'both': 'blue'}[side], lw=0.8)
    for sl in PLATE_SPACE_SLOTS:
        xs, ys = sl.exterior.xy
        ax.plot(xs, ys, color='green', lw=0.8, ls='--')
    for n, g in extra_leds():
        for part in ('led_pads', 'led_hole'):
            xs, ys = g[part].exterior.xy
            ax.fill(xs, ys, color=STYLE[part][0], alpha=0.9, lw=0)
    ax.set_xlim(-2, W + 2); ax.set_ylim(H + 2, -2); ax.set_aspect('equal')
    ax.set_title(f'全板机械干涉检查（GH60）  蓝=贯穿孔  红=背面禁布  品红=正面禁布   冲突 {nconf} 处')
    fig.tight_layout(); fig.savefig(os.path.join(out, 'board.png'), dpi=110); plt.close(fig)

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--flip', default='', help='单独旋转 180° 的键, 逗号分隔')
    ap.add_argument('--out', default=os.path.join(ROOT, 'mechanical', 'footprint_check'))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    keys = load_keys()
    placed = place(keys, {x for x in a.flip.split(',') if x})
    conflicts, kos = check(keys, placed)
    rep = ['外壳: GH60 托盘式 + ZXLAB Wooting 60HE 定位板（GH60 兼容） (托盘孔 4 个 + 两侧缺口, 螺柱按 Ø5 计)',
           '朝向: 灯在北 (0, -5.08)、热插拔座在南、二极管 (0, -3.00)'] +           [f'空格额外灯 {len(SPACE_EXTRA_LEDS)} 颗: ' + ', '.join(f'{n}({x}, {y})' for n, x, y in SPACE_EXTRA_LEDS)] +           [f'{n}: 座子焊盘切角 {a:.2f} mm² 避让外壳螺柱 (剩余 {r * 100:.0f}%)' for n, a, r in RELIEF] + [
           f'全板检查: {len(keys)} 个键, {len(conflicts)} 处冲突'] + ['  ' + c for c in conflicts]
    txt = '\n'.join(rep)
    open(os.path.join(a.out, 'report.txt'), 'w', encoding='utf-8').write(txt + '\n')
    print(txt)
    draw(a.out, placed, kos, len(conflicts))

if __name__ == '__main__':
    main()
