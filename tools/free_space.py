"""PCB 背面空余区域分析: 找出能放 MCU / 灯驱动 / 电源等芯片的空地

用法: python -P tools/free_space.py
输出: mechanical/footprint_check/free_space.png 和终端里的候选区域列表

已占用 = 每个键的热插拔座(本体+焊盘)、MX 孔、灯(开孔+焊盘)、二极管 + 托盘螺柱、卫星轴孔、USB-C 插座 + 板边 1 mm
"""
import json, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import keycell_check as kc
from shapely.geometry import box, Point
from shapely.ops import unary_union
from shapely.affinity import translate
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT = kc.ROOT
W, H = kc.W, kc.H
keys = kc.load_keys()

occ = []
for k, g in kc.place(keys):
    occ += [g[n] for n in ('socket', 'socket_pads', 'holes', 'led_hole', 'led_pads', 'diode')]
for n, g in kc.extra_leds():
    occ += [g['led_pads'], g['led_hole']]
for name, shp, side in kc.keepouts(keys):
    if side != 'top':
        occ.append(shp)
occ = unary_union(occ).buffer(0.5)                 # 0.5 mm 间距
board = box(0, 0, W, H).buffer(-1.0)               # 板边留 1 mm
free = board.difference(occ)

def largest_rects(region, sizes, step=0.5):
    """对每种尺寸, 扫描所有能完整放下的位置, 合并成候选区域列表"""
    res = {}
    for name, (w, h) in sizes.items():
        spots = []
        y = 0.0
        while y + h <= H:
            x = 0.0
            while x + w <= W:
                if region.contains(box(x, y, x + w, y + h)):
                    spots.append((x + w / 2, y + h / 2))
                x += step
            y += step
        # 聚类
        clusters = []
        for p in spots:
            for c in clusters:
                if abs(c[-1][0] - p[0]) <= step * 2 and abs(c[-1][1] - p[1]) <= step * 30 or \
                   any(abs(q[0] - p[0]) <= step and abs(q[1] - p[1]) <= step for q in c[-40:]):
                    c.append(p); break
            else:
                clusters.append([p])
        res[name] = [(min(p[0] for p in c), max(p[0] for p in c), min(p[1] for p in c), max(p[1] for p in c), len(c))
                     for c in clusters]
    return res

SIZES = {
    'MCU 区 (LQFP64 + 去耦 + 晶振) 14x14': (14, 14),
    '灯驱动区 (QFN44 + 外围) 10x10': (10, 10),
    'LDO + 负载开关区 10x8': (10, 8),
    'SWD 排针 1.27mm 2x5 9x5': (9, 5),
    'SOIC-8 EEPROM / Flash 7x6': (7, 6),
}
res = largest_rects(free, SIZES)
for name, cl in res.items():
    print(f'== {name}: {len(cl)} 个候选区')
    for x0, x1, y0, y1, n in sorted(cl, key=lambda c: -c[4])[:8]:
        print(f'   中心可在 X {x0:6.1f}~{x1:6.1f}, Y {y0:5.1f}~{y1:5.1f}  ({n} 个位置)')

plt.rcParams['font.sans-serif'] = ['Microsoft YaHei', 'SimHei', 'DejaVu Sans']
fig, ax = plt.subplots(figsize=(16, 6))
for g in getattr(free, 'geoms', [free]):
    xs, ys = g.exterior.xy
    ax.fill(xs, ys, color='#90be6d', alpha=0.8, lw=0)
    for hole in g.interiors:
        xs, ys = hole.xy
        ax.fill(xs, ys, color='white', lw=0)
ax.add_patch(plt.Rectangle((0, 0), W, H, fill=False, ec='k'))
ax.set_xlim(-2, 285); ax.set_ylim(96, -2); ax.set_aspect('equal')
ax.set_xticks(range(0, 290, 10)); ax.set_yticks(range(0, 100, 10)); ax.grid(alpha=0.3)
ax.set_title('PCB 背面空余区域（绿色）——已扣除热插拔座、灯、二极管、MX 孔、托盘螺柱、卫星轴孔、USB-C 插座，间距 0.5 mm')
fig.tight_layout()
fig.savefig(os.path.join(ROOT, 'mechanical', 'footprint_check', 'free_space.png'), dpi=110)
