"""单键封装验证 + 全板机械干涉检查

用法:  python -P tools/keycell_check.py [--orient S|N] [--out mechanical/footprint_check]

坐标: PCB 坐标(原点左上角, X 右, Y 下, mm)。单键局部坐标以键中心为原点, Y 向下(北为负)。

检查内容:
  1. 单键内: 热插拔座(本体+焊盘)、MX 孔位、两颗反贴灯(开孔+焊盘)、二极管 是否互相重叠
  2. 全板: 每个键的器件 vs 定位板螺柱 / 硅胶塞 / Alumaze60 螺丝柱 / 定位销 / 卫星轴孔 / 板边限高区

器件尺寸来源:
  - MX 孔位、Kailh 热插拔座: perigoso/keyswitch-kicad-library SW_Hotswap_Kailh_MX_1.00u
  - 灯珠: 参数化(LED_* 常量), 选定型号后按数据手册改
  - 机械孔: docs/06_结构_Wooting60HEv2外壳数据.md
"""
import argparse, json, math, os
from shapely.geometry import Point, Polygon, box
from shapely.affinity import rotate, translate
from shapely.ops import unary_union
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CLR = 0.20  # 器件之间最小间距 (mm)

# ---------- 热插拔座 (Kailh CPG151101S11, 南向灯窗时座子在北半边) ----------
def socket_body():
    # B.CrtYd 轮廓: 两个矩形瓣 + 圆角, 近似成多边形
    lobe_ur = box(-4.0, -6.8, 4.8, -2.8)       # 右上瓣 (含左上圆角区)
    lobe_ll = box(-6.0, -4.8, -0.3, -0.8)      # 左下瓣
    return unary_union([lobe_ur, lobe_ll])

SOCKET_PADS = [box(-7.085 - 1.275, -2.54 - 1.25, -7.085 + 1.275, -2.54 + 1.25),
               box(5.842 - 1.275, -5.08 - 1.25, 5.842 + 1.275, -5.08 + 1.25)]
HOLES = {  # 贯穿孔 (所有层)
    'center': Point(0, 0).buffer(2.0),
    'post_l': Point(-5.08, 0).buffer(0.875),
    'post_r': Point(5.08, 0).buffer(0.875),
    'pin1': Point(-3.81, -2.54).buffer(1.525),
    'pin2': Point(2.54, -5.08).buffer(1.525),
}

# ---------- 灯珠 ----------
# 反贴共阳 RGB, 1206 尺寸 (3.2 x 1.25 x 1.1 mm), 立创上能买到的最小规格。
# 按 Amicc A-SP1513R6GHB1C-A01-2A (C5355463) / MEIHUA MHT151RGBCT (C409782) 数据手册:
#   PCB 开孔 Ø2.1 (圆孔); 背面 4 个焊盘, 外包 3.9 x 1.8 mm
# hole 为 (直径,) 时按圆孔处理; 为 (宽, 高) 时按矩形处理
LED_WIN = dict(name='窗口侧灯', hole=(2.1,), pads_extent=(3.9, 1.8))
LED_POCKET = dict(name='座子侧灯', hole=(2.1,), pads_extent=(3.9, 1.8))
WIN_POS = (0.0, 5.08)   # 灯窗中心 (南向)
LIGHT_HALF = 6.8        # 开孔(透光部分)必须在 14x14 轴体范围内, 否则光被定位板挡住

# 二极管 SOD-323 (1N4148WS) 外包 (含焊盘)
DIODE = (3.6, 1.5)

# 背面器件高度 (mm), 用于和外壳凸台的间隙比较
PART_HEIGHT = {'socket': 1.85, 'socket_pads': 1.85, 'diode': 1.1,
               'led_win_pads': 0.6, 'led_pocket_pads': 0.6}

def rect(w, h, cx, cy, rot=0):
    r = box(cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2)
    return rotate(r, rot, origin=(cx, cy)) if rot else r

def led_shapes(spec, cx, cy, rot=0):
    h = spec['hole']
    hole = Point(cx, cy).buffer(h[0] / 2) if len(h) == 1 else rect(*h, cx, cy, rot)
    pads = rect(*spec['pads_extent'], cx, cy, rot)
    return hole, pads

def find_pocket(spec, blockers, cell_half=9.0):
    """在北半边找能放下 spec 的位置, 离 (0,-5.08) 越近越好.
    开孔必须在 14x14 轴体内 (LIGHT_HALF); 背面焊盘只要不出 19.05 键位."""
    best = None
    light = box(-LIGHT_HALF, -LIGHT_HALF, LIGHT_HALF, LIGHT_HALF)
    for rot in (0, 90):
        for ix in range(-170, 171, 5):
            for iy in range(-170, 1, 5):
                cx, cy = ix / 20, iy / 20
                hole, pads = led_shapes(spec, cx, cy, rot)
                fp = pads.union(hole)
                if not light.contains(hole):
                    continue
                if not box(-cell_half, -cell_half, cell_half, cell_half).contains(fp):
                    continue
                if any(fp.distance(b) < CLR for b in blockers):
                    continue
                d = math.hypot(cx, cy + 5.08)
                if best is None or d < best[0]:
                    best = (d, cx, cy, rot)
    return best

def find_diode(blockers):
    best = None
    for rot in (0, 90):
        for ix in range(-170, 171, 5):
            for iy in range(-170, 171, 5):
                cx, cy = ix / 20, iy / 20
                d = rect(*DIODE, cx, cy, rot)
                if not box(-9.0, -9.0, 9.0, 9.0).contains(d):
                    continue
                if any(d.distance(b) < CLR for b in blockers):
                    continue
                score = abs(cx) + abs(cy - 2.5)   # 偏好在中心孔下方附近
                if best is None or score < best[0]:
                    best = (score, cx, cy, rot)
    return best

SOCKET_TYPE = 'kailh'   # 'kailh' = Kailh 贴片热插拔座; 'pillar' = 铜柱式(Mill-Max 0305/7305 类)

# 铜柱式热插拔: 只在两个轴脚孔处压入铜套。尺寸为占位值(待按选定型号的数据手册核实):
# 铜套法兰外径约 2.0 mm, 推荐开孔约 1.7 mm, 另加 0.3 mm 环形焊盘 → 按 Ø2.6 禁布
PILLAR_KEEPOUT_R = 1.3

def build_cell():
    if SOCKET_TYPE == 'pillar':
        sock = unary_union([Point(-3.81, -2.54).buffer(PILLAR_KEEPOUT_R),
                            Point(2.54, -5.08).buffer(PILLAR_KEEPOUT_R)])
        HOLES['pin1'] = Point(-3.81, -2.54).buffer(0.85)
        HOLES['pin2'] = Point(2.54, -5.08).buffer(0.85)
        pads = []
    else:
        sock = socket_body()
        pads = SOCKET_PADS
    blockers_b = [sock] + pads + list(HOLES.values())
    win_hole, win_pads = led_shapes(LED_WIN, *WIN_POS)
    ok_win = all(win_pads.union(win_hole).distance(b) >= CLR for b in blockers_b)
    pocket = None if SINGLE_LED else find_pocket(LED_POCKET, blockers_b + [win_pads, win_hole])
    parts = {'socket': sock, 'socket_pads': unary_union(pads) if pads else Point(0, 0).buffer(0.001),
             'holes': unary_union(list(HOLES.values())),
             'led_win_hole': win_hole, 'led_win_pads': win_pads}
    if pocket:
        _, px, py, prot = pocket
        ph, pp = led_shapes(LED_POCKET, px, py, prot)
        parts['led_pocket_hole'] = ph; parts['led_pocket_pads'] = pp
    dio = find_diode(blockers_b + [win_pads, win_hole] + ([parts['led_pocket_pads']] if pocket else []))
    if dio:
        _, dx, dy, drot = dio
        parts['diode'] = rect(*DIODE, dx, dy, drot)
    return parts, ok_win, pocket, dio

# ---------- 机械禁布 (PCB 坐标) ----------
PLUG = [(3.800, 47.000), (74.824, 6.000), (151.024, 6.000), (208.174, 6.000),
        (279.000, 66.047), (46.249, 85.097), (212.937, 85.097)]
PLATE_SCREW = [(3.000, 19.000), (132.000, 18.000), (259.049, 21.500), (65.300, 37.000),
               (198.700, 37.000), (22.500, 85.000), (260.500, 85.000), (141.500, 90.399)]
ALU_POST = [(24.199, 27.599), (259.049, 27.599), (127.209, 47.000), (189.499, 84.899),
            (2.813, 56.199), (280.254, 56.198)]
LOC_PIN = [(141.500, 37.300), (2.999, 37.299)]
# PCB 螺丝卫星轴: 小孔 Ø3.0 (背面拧螺丝, 螺丝头约 Ø4.5) / 大孔 Ø4.0 (卫星轴本体定位柱, 正面)
STAB_SMALL = [(253.423, 1.897), (277.223, 1.897), (251.042, 39.999), (274.842, 39.999),
              (8.154, 59.047), (31.954, 59.047), (246.279, 59.047), (270.079, 59.047),
              (79.594, 92.097), (179.593, 92.097)]
STAB_LARGE = [(253.423, 17.247), (277.223, 17.247), (251.042, 55.349), (274.842, 55.349),
              (8.154, 74.397), (31.954, 74.397), (246.279, 74.397), (270.079, 74.397),
              (79.594, 76.747), (179.593, 76.747)]

# Alumaze60 螺丝柱: 柱顶到 PCB 底面的间隙 (mm)。热插拔座高 1.8 mm, 间隙 < 2.0 时座子不能压在柱顶上方
ALU_POST_GAP = {(24.199, 27.599): 1.5, (259.049, 27.599): 1.5, (127.209, 47.000): 4.5,
                (189.499, 84.899): 4.5, (2.813, 56.199): 1.4, (280.254, 56.198): 1.5}
ALU_LEFT_BLOCK = box(0.0, 47.35, 4.0, 65.05)   # 左侧螺丝柱旁的凸台, 距 PCB 底面 1.5 mm

def keepouts(case):
    k = []
    for x, y in PLATE_SCREW:
        k.append(('定位板螺柱 Ø4 (正面)', Point(x, y).buffer(2.0), 'top'))
        k.append(('M2 螺丝头 Ø4 (背面)', Point(x, y).buffer(2.0), 'bottom'))
    for x, y in LOC_PIN:
        k.append(('定位销 Ø3.2 (双面)', Point(x, y).buffer(1.6), 'both'))
    for x, y in STAB_SMALL:   # 卫星轴装在定位板上: 保留 PCB 孔(给卫星轴脚让位), 背面没有螺丝头
        k.append(('卫星轴小孔 Ø3.0', Point(x, y).buffer(1.5), 'both'))
    for x, y in STAB_LARGE:
        k.append(('卫星轴大孔 Ø4.0', Point(x, y).buffer(2.0), 'both'))
    if case in ('stock', 'both'):
        for x, y in PLUG:
            k.append(('硅胶塞 Ø7 (双面)', Point(x, y).buffer(3.5), 'both'))
        feats = json.load(open(os.path.join(ROOT, 'mechanical', 'wooting_60he_v2', 'stock_case_keepouts.json'),
                               encoding='utf-8'))['features']
        for f in feats:
            k.append((f'原厂底壳凸台 (背面, 间隙 {f["gap_mm"]} mm)', Polygon(f['polygon']), ('gap', f['gap_mm'])))
    if case in ('alumaze', 'both'):  # alumaze: 螺丝从正面穿过 PCB 长条孔/缺口拧进底壳柱子
        for (x, y), gap in ALU_POST_GAP.items():
            k.append(('Alumaze60 螺丝头 Ø4 (正面)', Point(x, y).buffer(2.0), 'top'))
            k.append(('Alumaze60 螺丝杆 Ø2.8 (背面)', Point(x, y).buffer(1.4), 'bottom'))
            if gap < 2.0:
                k.append((f'Alumaze60 柱顶 Ø4.4 (背面, 间隙 {gap} mm)', Point(x, y).buffer(2.2), 'bottom'))
        k.append(('Alumaze60 左侧凸台 (背面, 间隙 1.5 mm)', ALU_LEFT_BLOCK, 'bottom'))
    return k

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--orient', default='S', choices=['S', 'N'],
                    help='S: 灯窗朝南(座子在北); N: 灯窗朝北(整体旋转 180°)')
    ap.add_argument('--out', default=os.path.join(ROOT, 'mechanical', 'footprint_check'))
    ap.add_argument('--socket', default='kailh', choices=['kailh', 'pillar'])
    ap.add_argument('--pocket-led', default=None, help='座子侧灯 开孔宽,开孔高,焊盘外包宽,焊盘外包高 (mm)')
    ap.add_argument('--flip', default='', help='单独旋转 180° 的键, 逗号分隔, 如 Esc')
    ap.add_argument('--trim-edge', action='store_true',
                    help='靠 PCB 边缘的座子焊盘削到离板边 0.3 mm (板厂铜皮到板边最小距离)')
    ap.add_argument('--leds', type=int, default=2, choices=[1, 2], help='每键灯数: 1 = 只放灯窗侧')
    ap.add_argument('--case', default='both', choices=['alumaze', 'stock', 'both'],
                    help='alumaze: 用户的镂空铝壳(Alumaze60 结构); stock: 原厂 60HE v2 底壳(硅胶塞 + 边缘凸台)')
    a = ap.parse_args()
    global SOCKET_TYPE, SINGLE_LED
    SOCKET_TYPE = a.socket
    SINGLE_LED = a.leds == 1
    if a.pocket_led:
        v = [float(x) for x in a.pocket_led.split(',')]
        LED_POCKET['hole'] = (v[0], v[1]); LED_POCKET['pads_extent'] = (v[2], v[3])
    tag = f'{a.orient}_{a.socket}_{a.leds}led_{a.case}' + ('_trim' if a.trim_edge else '') + ('_flip-' + a.flip.replace(',', '-') if a.flip else '')
    os.makedirs(a.out, exist_ok=True)
    parts, ok_win, pocket, dio = build_cell()
    rot = 180 if a.orient == 'N' else 0
    if rot:
        parts = {k: rotate(v, 180, origin=(0, 0)) for k, v in parts.items()}

    rep = []
    rep.append(f'朝向: {"灯窗朝南, 热插拔座在北" if a.orient == "S" else "灯窗朝北, 热插拔座在南"}')
    rep.append(f'窗口侧灯 {LED_WIN["hole"]} 开孔, 焊盘外包 {LED_WIN["pads_extent"]}: {"放得下" if ok_win else "与座子/孔干涉!"}')
    if SINGLE_LED:
        rep.append('座子侧灯: 不放 (每键单灯)')
    elif pocket:
        _, px, py, prot = pocket
        if rot: px, py = -px, -py
        rep.append(f'座子侧灯 {LED_POCKET["hole"]} 开孔, 焊盘外包 {LED_POCKET["pads_extent"]}: 最佳位置 ({px:+.2f}, {py:+.2f}) 旋转 {prot}°, 离理想位置 {pocket[0]:.2f} mm')
    else:
        rep.append(f'座子侧灯 {LED_POCKET["hole"]}: 单键内找不到不干涉的位置!')
    if dio:
        _, dx, dy, drot = dio
        if rot: dx, dy = -dx, -dy
        rep.append(f'二极管 SOD-323 外包 {DIODE}: 位置 ({dx:+.2f}, {dy:+.2f}) 旋转 {drot}°')
    else:
        rep.append('二极管: 找不到位置!')

    # ---- 全板检查 ----
    keys = json.load(open(os.path.join(ROOT, 'mechanical', 'wooting_60he_v2', 'keys_ansi60.json'), encoding='utf-8'))['keys']
    kos = keepouts(a.case)
    rep.append('外壳: ' + {'alumaze': 'Alumaze60 结构(用户的镂空铝壳)', 'stock': '原厂 60HE v2 底壳',
                            'both': '同时兼容原厂 60HE v2 底壳 和 Alumaze60 结构'}[a.case])
    edge = box(0, 0, 283.0, 94.0)
    edge_band = edge.difference(box(3, 3, 280, 91))
    bottom_parts = ['socket', 'socket_pads', 'led_win_pads', 'led_pocket_pads', 'diode']
    through_parts = ['led_win_hole', 'led_pocket_hole']
    conflicts = []
    placed = []
    flips = {x for x in a.flip.split(',') if x}
    if flips:
        rep.append(f'单独旋转 180° 的键: {", ".join(sorted(flips))}')
    for k in keys:
        src = {n: rotate(p, 180, origin=(0, 0)) for n, p in parts.items()} if k['name'] in flips else parts
        g = {n: translate(p, k['x_mm'], k['y_mm']) for n, p in src.items()}
        if a.trim_edge and not edge.buffer(-0.3).contains(g['socket_pads']):
            before = g['socket_pads']
            g['socket_pads'] = before.intersection(edge.buffer(-0.3, join_style=2))
            cut = before.area - g['socket_pads'].area
            rep.append(f'{k["name"]}: 座子焊盘削掉 {cut:.2f} mm² 以保持离板边 0.3 mm '
                       f'(剩余焊盘外包 {g["socket_pads"].bounds[0]:.2f}..{g["socket_pads"].bounds[2]:.2f} mm)')
        placed.append((k, g))
        for name, shp, side in kos:
            for pn in bottom_parts + through_parts:
                if pn not in g: continue
                if isinstance(side, tuple):          # 外壳凸台: 只有器件比间隙高才算冲突
                    if pn not in PART_HEIGHT or PART_HEIGHT[pn] + 0.2 <= side[1]:
                        continue
                elif side == 'top' and pn in bottom_parts:
                    continue
                if g[pn].distance(shp) < CLR:
                    conflicts.append(f'{k["name"]:>7}: {pn}(高 {PART_HEIGHT.get(pn, "孔")}) 碰到 {name}')
        for pn in ['socket', 'socket_pads', 'diode']:
            if pn in g and not edge.contains(g[pn]):
                conflicts.append(f'{k["name"]:>7}: {pn} 超出 PCB 外形!')
    rep.append('')
    rep.append(f'全板检查: {len(keys)} 个键, {len(conflicts)} 处冲突')
    rep += ['  ' + c for c in conflicts]
    txt = '\n'.join(rep)
    open(os.path.join(a.out, f'report_{tag}.txt'), 'w', encoding='utf-8').write(txt + '\n')
    print(txt)

    # ---- 画图 ----
    plt.rcParams['font.sans-serif'] = ['Microsoft YaHei', 'SimHei', 'DejaVu Sans']
    plt.rcParams['axes.unicode_minus'] = False
    style = {'socket': ('#f4a261', '热插拔座本体(背面)'), 'socket_pads': ('#e76f51', '座子焊盘'),
             'holes': ('#adb5bd', 'MX 孔'), 'led_win_hole': ('#2a9d8f', '窗口侧灯开孔'),
             'led_win_pads': ('#8ecae6', '窗口侧灯焊盘外包'), 'led_pocket_hole': ('#6a4c93', '座子侧灯开孔'),
             'led_pocket_pads': ('#cdb4db', '座子侧灯焊盘外包'), 'diode': ('#457b9d', '二极管 SOD-323')}
    fig, ax = plt.subplots(figsize=(7, 7))
    ax.add_patch(plt.Rectangle((-9.525, -9.525), 19.05, 19.05, fill=False, ls='--', ec='k', lw=0.8))
    ax.add_patch(plt.Rectangle((-7, -7), 14, 14, fill=False, ls=':', ec='gray', lw=0.8))
    order = ['led_win_pads', 'led_pocket_pads', 'socket', 'socket_pads', 'diode', 'holes', 'led_win_hole', 'led_pocket_hole']
    for n in order:
        if n not in parts: continue
        c, lab = style[n]
        geoms = getattr(parts[n], 'geoms', [parts[n]])
        for i, gm in enumerate(geoms):
            xs, ys = gm.exterior.xy
            ax.fill(xs, ys, color=c, alpha=0.75, label=lab if i == 0 else None, ec='k', lw=0.4)
    ax.set_xlim(-10, 10); ax.set_ylim(10, -10); ax.set_aspect('equal'); ax.grid(alpha=0.3)
    ax.set_title(f'单键封装验证 (从背面看要左右镜像)  朝向={a.orient}\n虚线=19.05 键位, 点线=14×14 轴体开孔')
    ax.legend(loc='upper left', fontsize=7, bbox_to_anchor=(1.01, 1))
    fig.tight_layout(); fig.savefig(os.path.join(a.out, f'keycell_{tag}.png'), dpi=150); plt.close(fig)

    fig, ax = plt.subplots(figsize=(16, 6))
    ax.add_patch(plt.Rectangle((0, 0), 283, 94, fill=False, ec='k'))
    for k, g in placed:
        for n in order:
            if n not in g: continue
            for gm in getattr(g[n], 'geoms', [g[n]]):
                xs, ys = gm.exterior.xy
                ax.fill(xs, ys, color=style[n][0], alpha=0.7, lw=0)
    for name, shp, side in kos:
        xs, ys = shp.exterior.xy
        ax.plot(xs, ys, color='magenta' if side == 'top' else ('orange' if isinstance(side, tuple) else 'red'), lw=0.8)
    ax.set_xlim(-2, 285); ax.set_ylim(96, -2); ax.set_aspect('equal')
    ax.set_title(f'全板机械干涉检查 朝向={a.orient}  红=背面/双面禁布  品红=正面禁布  冲突 {len(conflicts)} 处')
    fig.tight_layout(); fig.savefig(os.path.join(a.out, f'board_{tag}.png'), dpi=110); plt.close(fig)

if __name__ == '__main__':
    main()
