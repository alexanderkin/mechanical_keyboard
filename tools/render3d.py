"""3D 示意渲染 (matplotlib): PCB + 背面元件 + 定位板 + 简化 MX 轴体

用法: python -P tools/render3d.py
输出: mechanical/render/*.png

几何来源 (都是项目里的真实数据):
  - PCB 外形、孔位、61 键座子/二极管/灯、空格额外灯、USB-C: tools/keycell_check.py
  - 定位板外形和开孔: mechanical/gh60/plate_wooting60he.json
  - MCU / 灯驱动 / LDO / EEPROM: **示意位置** (在背面空余区内, 正式位置见 docs/16)
  - MX 轴体: 按 MX 外形简化成方块 (下壳 14x14, 上壳 15.6x15.6, 轴芯十字)
"""
import json, math, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import keycell_check as kc
import shapely
from shapely.geometry import Polygon, Point, box, LineString
from shapely.ops import unary_union
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

ROOT = kc.ROOT
OUT = os.path.join(ROOT, 'mechanical', 'render')
os.makedirs(OUT, exist_ok=True)
plt.rcParams['font.sans-serif'] = ['Microsoft YaHei', 'SimHei', 'DejaVu Sans']
plt.rcParams['axes.unicode_minus'] = False

W, H, T = kc.W, kc.H, 1.6
keys = kc.load_keys()
placed = kc.place(keys)
extras = kc.extra_leds()

# ---------------- 几何 ----------------
def pcb_outline():
    b = box(0, 0, W, H).buffer(-2, join_style=1).buffer(2, join_style=1)          # R2 圆角
    for x0, x1 in ((0, 4.0), (W - 4.0, W)):
        b = b.difference(LineString([(x0 - 1, kc.SIDE_NOTCH_Y), (x1, kc.SIDE_NOTCH_Y)]).buffer(1.25))
    for kk in keys:
        if kk['name'] == 'Space':
            for sx in (-1, 1):
                b = b.difference(Point(kk['x_mm'] + sx * 50.0, kk['y_mm'] + 8.255).buffer(1.994, 24))
    return b

def pcb_holes():
    h = [g['holes'] for _, g in placed] + [g['led_hole'] for _, g in placed] + [g['led_hole'] for _, g in extras]
    for name, shp, side in kc.keepouts(keys):
        if side == 'both' and ('孔' in name or '缺口' in name):
            h.append(shp)
    return unary_union(h)

board = pcb_outline().difference(pcb_holes())

plate_data = json.load(open(os.path.join(ROOT, 'mechanical', 'gh60', 'plate_wooting60he.json'), encoding='utf-8'))
plate = Polygon(plate_data['outer']).buffer(0)
for hring in plate_data['holes']:
    if len(hring) >= 3:
        plate = plate.difference(Polygon(hring).buffer(0))

# ---------------- 三角形生成 ----------------
import numpy as np
from matplotlib.colors import to_rgb

def flat_tris(poly, z):
    tris = shapely.constrained_delaunay_triangles(poly)
    return [[(x, y, z) for x, y in list(t.exterior.coords)[:3]] for t in getattr(tris, 'geoms', [tris])]

def wall_tris(ring, z0, z1):
    c = list(ring.coords); out = []
    for i in range(len(c) - 1):
        (x0, y0), (x1, y1) = c[i][:2], c[i + 1][:2]
        out += [[(x0, y0, z0), (x1, y1, z0), (x1, y1, z1)], [(x0, y0, z0), (x1, y1, z1), (x0, y0, z1)]]
    return out

def prism(poly, z0, z1, walls_holes=True):
    out = []
    for p in getattr(poly, 'geoms', [poly]):
        if p.is_empty or p.area < 1e-6:
            continue
        out += flat_tris(p, z0) + flat_tris(p, z1) + wall_tris(p.exterior, z0, z1)
        if walls_holes:
            for r in p.interiors:
                out += wall_tris(r, z0, z1)
    return out

def boxp(cx, cy, w, h):
    return box(cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2)

# ---------------- 场景: [(三角形列表, 颜色)] , 每一项是一个独立物体 ----------------
def scene(with_plate=True, with_switches=True, explode=0.0, only_bottom=False, region=None):
    S = []
    keep = (lambda g: True) if region is None else (lambda g: region.contains(g))   # 特写只画完整落在范围内的元件
    clip = (lambda g: g) if region is None else (lambda g: g.intersection(region))
    S.append((prism(clip(board), -T, 0), '#1f7a45'))
    for k, g in placed:
        if not keep(g['socket']):
            continue
        S.append((prism(g['socket'], -T - 1.85, -T), '#ece6d6'))
        S.append((prism(g['socket_pads'], -T - 0.12, -T), '#d4af37'))
        S.append((prism(g['diode'], -T - 1.1, -T), '#2b2b2b'))
        S.append((prism(g['led_pads'], -T - 0.6, -T), '#f8f8f8'))
        if not only_bottom:
            c = g['led_hole'].centroid
            S.append((prism(Point(c.x, c.y).buffer(0.75, 8), -0.3, 0.1), '#4dd0e1'))
    for n, g in extras:
        if not keep(g['led_pads']):
            continue
        S.append((prism(g['led_pads'], -T - 0.6, -T), '#f8f8f8'))
        if not only_bottom:
            c = g['led_hole'].centroid
            S.append((prism(Point(c.x, c.y).buffer(0.75, 8), -0.3, 0.1), '#f06292'))
    ox, oy = kc.USB_ORIGIN
    usb = boxp(ox, oy, 8.94, 7.3)
    if keep(usb):
        S.append((prism(usb, -T - 3.2, -T), '#b8b8b8'))
    for (cx, cy, w, h, z) in [(98.0, 83.0, 9.0, 9.0, 1.4), (162.5, 83.0, 5.0, 5.0, 0.75),
                              (144.0, 83.5, 6.5, 7.0, 1.8), (117.0, 84.0, 5.0, 6.0, 1.75)]:
        p = boxp(cx, cy, w, h)
        if keep(p):
            S.append((prism(p, -T - z, -T), '#3a3a3a'))
    if only_bottom:
        return S
    if with_plate:
        S.append((prism(clip(plate), 3.5 + explode, 5.0 + explode), '#1a1a1a'))
    if with_switches:
        dz = explode * 2
        for k, g in placed:
            x, y = k['x_mm'], k['y_mm']
            if not keep(boxp(x, y, 15.6, 15.6)):
                continue
            S.append((prism(boxp(x, y, 14.0, 14.0), 0 + dz, 5.0 + dz), '#d9d9d9'))
            S.append((prism(boxp(x, y, 15.6, 15.6), 5.0 + dz, 11.6 + dz), '#f2f2f2'))
            S.append((prism(unary_union([boxp(x, y, 4.0, 1.3), boxp(x, y, 1.3, 4.0)]), 11.6 + dz, 15.6 + dz), '#e53935'))
    return S

# ---------------- z-buffer 光栅化 ----------------
def render(S, fname, elev, azim, title, labels=(), px=2400, zscale=1.0):
    tris, cols, oids = [], [], []
    for oid, (tl, col) in enumerate(S):
        rgb = to_rgb(col)
        for t in tl:
            tris.append(t); cols.append(rgb); oids.append(oid)
    P = np.array(tris, dtype=float)                 # (N,3,3)
    P[:, :, 1] *= -1                                 # PCB Y 向下 -> 世界 Y 向上 (北朝上)
    P[:, :, 2] *= zscale
    C = np.array(cols); O = np.array(oids)
    e, a = math.radians(elev), math.radians(azim)
    d = np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])   # 指向相机
    up = np.array([0, 0, 1.0]) if abs(elev) < 80 else np.array([0, 1.0, 0])
    right = np.cross(up, d); right /= np.linalg.norm(right)
    upv = np.cross(d, right)
    sx, sy, sz = P @ right, P @ upv, P @ d
    xmin, xmax, ymin, ymax = sx.min(), sx.max(), sy.min(), sy.max()
    scale = (px - 40) / (xmax - xmin)
    Wp, Hp = px, int((ymax - ymin) * scale) + 40
    X = (sx - xmin) * scale + 20; Y = (ymax - sy) * scale + 20
    nrm = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])
    nl = np.linalg.norm(nrm, axis=1); ok = nl > 1e-12
    nrm[ok] /= nl[ok][:, None]
    nrm[(nrm @ d) < 0] *= -1                          # 双面
    L = d + np.array([0.35, 0.25, 0.6]); L /= np.linalg.norm(L)
    shade = 0.45 + 0.55 * np.clip(np.abs(nrm @ L), 0, 1)
    zbuf = np.full((Hp, Wp), -np.inf); img = np.ones((Hp, Wp, 3)); obuf = np.full((Hp, Wp), -1); nbuf = np.zeros((Hp, Wp, 3))
    for i in np.nonzero(ok)[0]:
        x0, y0, x1, y1, x2, y2 = X[i, 0], Y[i, 0], X[i, 1], Y[i, 1], X[i, 2], Y[i, 2]
        bx0, bx1 = int(max(0, math.floor(min(x0, x1, x2)))), int(min(Wp - 1, math.ceil(max(x0, x1, x2))))
        by0, by1 = int(max(0, math.floor(min(y0, y1, y2)))), int(min(Hp - 1, math.ceil(max(y0, y1, y2))))
        if bx1 < bx0 or by1 < by0:
            continue
        den = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2)
        if abs(den) < 1e-9:
            continue
        gx, gy = np.meshgrid(np.arange(bx0, bx1 + 1) + 0.5, np.arange(by0, by1 + 1) + 0.5)
        w0 = ((y1 - y2) * (gx - x2) + (x2 - x1) * (gy - y2)) / den
        w1 = ((y2 - y0) * (gx - x2) + (x0 - x2) * (gy - y2)) / den
        w2 = 1 - w0 - w1
        m = (w0 >= -1e-4) & (w1 >= -1e-4) & (w2 >= -1e-4)
        if not m.any():
            continue
        z = w0 * sz[i, 0] + w1 * sz[i, 1] + w2 * sz[i, 2]
        sub = zbuf[by0:by1 + 1, bx0:bx1 + 1]
        upd = m & (z > sub)
        if upd.any():
            sub[upd] = z[upd]
            img[by0:by1 + 1, bx0:bx1 + 1][upd] = C[i] * shade[i]
            obuf[by0:by1 + 1, bx0:bx1 + 1][upd] = O[i]
            nbuf[by0:by1 + 1, bx0:bx1 + 1][upd] = nrm[i]
    # 描边: 不同物体交界、法线突变 (折角) 处画深色线
    edge = np.zeros((Hp, Wp), bool)
    for dy, dx in ((0, 1), (1, 0)):
        o1, o2 = obuf[:Hp - dy, :Wp - dx], obuf[dy:, dx:]
        n1, n2 = nbuf[:Hp - dy, :Wp - dx], nbuf[dy:, dx:]
        e_ = (o1 != o2) | ((n1 * n2).sum(axis=2) < 0.9)
        edge[:Hp - dy, :Wp - dx] |= e_
    img[edge & (obuf >= 0)] *= 0.35
    fig = plt.figure(figsize=(Wp / 150, Hp / 150 + 0.6), dpi=150)
    ax = fig.add_axes([0, 0, 1, Hp / (Hp + 90)])
    ax.imshow(np.clip(img, 0, 1)); ax.set_axis_off()
    for (lx, ly, lz, t) in labels:
        q = np.array([lx, -ly, lz * zscale])
        ax.text((q @ right - xmin) * scale + 20, (ymax - q @ upv) * scale + 20, t, fontsize=11, color='#d50000',
                ha='center', va='center', fontweight='bold')
    fig.suptitle(title, fontsize=13, y=0.995)
    fig.savefig(os.path.join(OUT, fname), dpi=150, facecolor='white')
    plt.close(fig)
    print('saved', fname, f'{len(P)} 个三角形')

NOTE = '（芯片 U1/U2/U5/U6 为示意位置，正式位置见 16 号文档）'
if __name__ == '__main__':
    render(scene(), '1_组装_正面等轴.png', 35, -65, 'PCB + ZXLAB Wooting 60HE 定位板 + MX 轴体（键帽未画）组装示意')
    render(scene(explode=25), '2_爆炸图.png', 25, -65, '爆炸图：PCB / 定位板 / MX 轴体')
    render(scene(with_plate=False, with_switches=False), '3_正面_PCB.png', 50, -70,
           'PCB 正面（不装定位板）：每键北侧的灯开孔（青色）和空格下额外 4 颗灯（粉色）')
    render(scene(only_bottom=True), '4_背面等轴.png', -40, -65, '背面（元件面）等轴视图 ' + NOTE,
           labels=[(18, -4, -3, 'USB-C'), (98, 83, -6, 'U1'), (162.5, 83, -6, 'U5'), (144, 83.5, -6, 'U2'), (117, 84, -6, 'U6')])
    render(scene(only_bottom=True), '5_背面平面.png', -89.9, -90, '背面平面图（从下往上看，左右镜像） ' + NOTE,
           labels=[(18, 11, -5, 'USB-C'), (98, 75, -5, 'U1 MCU'), (162.5, 77, -5, 'U5'), (144, 77, -5, 'U2'), (117, 77, -5, 'U6')])
    g_key = [k for k in keys if k['name'] == 'G'][0]
    reg = box(g_key['x_mm'] - 29, g_key['y_mm'] - 13, g_key['x_mm'] + 29, g_key['y_mm'] + 13)
    render(scene(region=reg, explode=8, with_switches=False), '6_特写_G_H_正面爆炸.png', 30, -60,
           'G / H 键特写（定位板抬高 8 mm）：灯孔在北；G、H 之间是托盘螺丝孔，定位板在此开口', px=1800)
    render(scene(region=reg, only_bottom=True), '7_特写_G_H_背面.png', -45, -60,
           'G / H 键背面特写：热插拔座、二极管、灯焊盘；G 键座子焊盘已倒角避让螺柱', px=1800)
