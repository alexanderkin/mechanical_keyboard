"""生成 61 键的矩阵分配、灯驱动分配和摆放坐标

用法: python -P tools/gen_placement.py
输出:
  hardware/placement/key_cell_placement.csv   每个键的座子/二极管/灯的位号和 PCB 坐标
  docs/13_设计_灯驱动.md     GEN:LED_TABLE 标记之间的灯驱动分配表
  docs/14_设计_键盘矩阵.md   GEN:MATRIX_TABLE 标记之间的矩阵分配表

坐标: PCB 坐标, 原点左上角, X 右 Y 下, 单位 mm (和 KiCad 一致)。
单键布局 (见 docs/07): 灯在北, 中心 (0,-5.08); 二极管中心 (0,-3.00), 水平;
热插拔座在南 (库封装旋转 180°): 焊盘 1 (7.085, 2.54) / 焊盘 2 (-5.842, 5.08)。所有元件在背面。
"""
import csv, json, os, sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
keys = json.load(open(os.path.join(ROOT, 'mechanical', 'gh60', 'keys_ansi60.json'),
                      encoding='utf-8'))['keys']

# ---------- 按键矩阵: 5 行 x 14 列 ----------
# 每行从左到右依次分配列号; 少于 14 键的行按物理位置跳列
COLS = {
    0: list(range(14)),                               # Esc .. Bksp
    1: list(range(14)),                               # Tab .. \
    2: list(range(12)) + [13],                        # Caps .. ' , Enter -> C13
    3: [0] + list(range(1, 11)) + [13],               # LShift, Z.. / , RShift -> C13
    4: [0, 1, 2, 6, 10, 11, 12, 13],                  # LCtrl LWin LAlt Space RAlt RWin Menu RCtrl
}
rows = {}
for k in keys:
    rows.setdefault(k['row'], []).append(k)
for r in rows:
    rows[r].sort(key=lambda k: k['x_mm'])
    assert len(rows[r]) == len(COLS[r]), (r, len(rows[r]))
    for k, c in zip(rows[r], COLS[r]):
        k['col'] = c

# ---------- 灯驱动分配: 11 组 x 最多 6 颗, 每组一根 SW ----------
# 原则: 每根 SW 带物理上相邻的 6 颗灯 (SW 线电流大, 要短); 槽位 s -> CS(3s+1..3s+3) = R/G/B
GROUPS = [
    ('SW1', 0, ['Esc', '1', '2', '3', '4', '5']),
    ('SW2', 0, ['6', '7', '8', '9', '0', '-']),
    ('SW3', 1, ['Tab', 'Q', 'W', 'E', 'R', 'T']),
    ('SW4', 1, ['Y', 'U', 'I', 'O', 'P', '[']),
    ('SW5', 2, ['Caps', 'A', 'S', 'D', 'F', 'G']),
    ('SW6', 2, ['H', 'J', 'K', 'L', ';', "'"]),
    ('SW7', 3, ['LShift', 'Z', 'X', 'C', 'V', 'B']),
    ('SW8', 3, ['N', 'M', ',', '.', '/', 'RShift']),
    ('SW9', 4, ['LCtrl', 'LWin', 'LAlt', 'Space', 'SPC_L2', 'SPC_L1']),
    ('SW10', None, ['=', 'Bksp', ']', '\\', 'Enter']),
    ('SW11', 4, ['RAlt', 'RWin', 'Menu', 'RCtrl', 'SPC_R1', 'SPC_R2']),
]
# 空格额外 4 颗灯 (只有灯, 透过定位板空格槽), 位置的唯一来源是 keycell_check.SPACE_EXTRA_LEDS
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from keycell_check import SPACE_EXTRA_LEDS
extras = [{'name': n, 'x_mm': x, 'y_mm': y, 'extra': True} for n, x, y in SPACE_EXTRA_LEDS]
by_name = {k['name']: k for k in keys}
assert len(by_name) == 61
by_name.update({e['name']: e for e in extras})
seen = set()
for sw, _, names in GROUPS:
    for s, n in enumerate(names):
        k = by_name[n]
        k['sw'] = sw; k['slot'] = s
        k['cs_r'], k['cs_g'], k['cs_b'] = 3 * s + 1, 3 * s + 2, 3 * s + 3
        seen.add(n)
assert seen == set(by_name), set(by_name) - seen
EXTRA_LABEL = {'SPC_L2': '空格左外', 'SPC_L1': '空格左内', 'SPC_R1': '空格右内', 'SPC_R2': '空格右外'}

# ---------- 位号和坐标 ----------
order = sorted(keys, key=lambda k: (k['row'], k['x_mm']))
for i, k in enumerate(order, 1):
    k['idx'] = i
    k['ref_k'] = f'K{i}'; k['ref_d'] = f'DK{i}'; k['ref_led'] = f'LED{i}'
for i, e in enumerate(sorted(extras, key=lambda e: e['x_mm']), len(order) + 1):
    e['ref_led'] = f'LED{i}'

out_dir = os.path.join(ROOT, 'hardware', 'placement')
os.makedirs(out_dir, exist_ok=True)
with open(os.path.join(out_dir, 'key_cell_placement.csv'), 'w', newline='', encoding='utf-8') as f:
    w = csv.writer(f)
    w.writerow(['key', 'width_u', 'row', 'col', 'key_x', 'key_y',
                'socket_ref', 'socket_x', 'socket_y', 'socket_rot', 'socket_variant',
                'diode_ref', 'diode_x', 'diode_y', 'diode_rot',
                'led_ref', 'led_x', 'led_y', 'led_hole_dia',
                'led_sw', 'led_cs_r', 'led_cs_g', 'led_cs_b'])
    for k in order:
        x, y = k['x_mm'], k['y_mm']
        w.writerow([k['name'], k['w_u'], f"ROW{k['row']}", f"COL{k['col']}", f'{x:.3f}', f'{y:.3f}',
                    k['ref_k'], f'{x:.3f}', f'{y:.3f}', 180, 'pad1_chamfer_1.25' if k['name'] == 'G' else '',
                    k['ref_d'], f'{x:.3f}', f'{y - 3.00:.3f}', 0,
                    k['ref_led'], f'{x:.3f}', f'{y - 5.08:.3f}', 2.1,
                    k['sw'], f"CS{k['cs_r']}", f"CS{k['cs_g']}", f"CS{k['cs_b']}"])
    for e in sorted(extras, key=lambda e: e['x_mm']):
        w.writerow([e['name'], '', '', '', '', '', '', '', '', '', '', '', '', '', '',
                    e['ref_led'], f"{e['x_mm']:.3f}", f"{e['y_mm']:.3f}", 2.1,
                    e['sw'], f"CS{e['cs_r']}", f"CS{e['cs_g']}", f"CS{e['cs_b']}"])

# ---------- 文档表格 ----------
def md_matrix():
    lines = ['|  | ' + ' | '.join(f'C{c}' for c in range(14)) + ' |',
             '|---|' + '---|' * 14]
    for r in range(5):
        cells = [''] * 14
        for k in rows[r]:
            cells[k['col']] = f"{k['name'].replace('|', '/')}<br>{k['ref_k']}"
        lines.append(f'| **ROW{r}** | ' + ' | '.join(cells) + ' |')
    lines.append('')
    lines.append('| 位号 | 键 | 行 | 列 | 键中心 X | 键中心 Y | 二极管 | 二极管中心 (X, Y) |')
    lines.append('|---|---|---|---|---|---|---|---|')
    for k in order:
        lines.append(f"| {k['ref_k']} | `{k['name']}` | ROW{k['row']} | COL{k['col']} | {k['x_mm']:.3f} | {k['y_mm']:.3f} | {k['ref_d']} | ({k['x_mm']:.3f}, {k['y_mm'] - 3.0:.3f}) |")
    return '\n'.join(lines)

def md_led():
    lines = ['| SW | 槽位 0（CS1/2/3） | 槽位 1（CS4/5/6） | 槽位 2（CS7/8/9） | 槽位 3（CS10/11/12） | 槽位 4（CS13/14/15） | 槽位 5（CS16/17/18） |',
             '|---|---|---|---|---|---|---|']
    for sw, _, names in GROUPS + [('SW12', None, [])]:
        cells = []
        for s in range(6):
            if s < len(names):
                k = by_name[names[s]]
                cells.append(f"`{EXTRA_LABEL.get(names[s], names[s])}` {k['ref_led']}")
            else:
                cells.append('—')
        lines.append(f'| **{sw}** | ' + ' | '.join(cells) + ' |')
    lines.append('')
    lines.append('| 位号 | 键 | 灯中心 (X, Y) | 阳极（1 脚） | R（4 脚） | G（3 脚） | B（2 脚） | QMK 灯位 |')
    lines.append('|---|---|---|---|---|---|---|---|')
    for k in order + sorted(extras, key=lambda e: e['x_mm']):
        n = int(k['sw'][2:])
        yy = k['y_mm'] if k.get('extra') else k['y_mm'] - 5.08
        q = f"{{0, SW{n}_CS{k['cs_r']}, SW{n}_CS{k['cs_g']}, SW{n}_CS{k['cs_b']}}}"
        lines.append(f"| {k['ref_led']} | `{EXTRA_LABEL.get(k['name'], k['name'])}` | ({k['x_mm']:.3f}, {yy:.3f}) | `LED_{k['sw']}` | `LED_CS{k['cs_r']}` | `LED_CS{k['cs_g']}` | `LED_CS{k['cs_b']}` | `{q}` |")
    return '\n'.join(lines)

def fill(doc, tag, body):
    """把生成的表格写进文档里 <!-- GEN:tag:BEGIN --> 和 <!-- GEN:tag:END --> 之间"""
    path = os.path.join(ROOT, 'docs', doc)
    if not os.path.exists(path):
        print('skip (not found):', doc); return
    s = open(path, encoding='utf-8').read()
    b, e = f'<!-- GEN:{tag}:BEGIN -->', f'<!-- GEN:{tag}:END -->'
    if b not in s:
        print('skip (no marker):', doc, tag); return
    head, rest = s.split(b, 1)
    _, tail = rest.split(e, 1)
    open(path, 'w', encoding='utf-8').write(head + b + '\n' + body + '\n' + e + tail)
    print('filled', doc, tag)

fill('13_设计_灯驱动.md', 'LED_TABLE', md_led())
fill('14_设计_键盘矩阵.md', 'MATRIX_TABLE', md_matrix())
cnt = {}
for k in keys:
    cnt[k['col']] = cnt.get(k['col'], 0) + 1
print('keys', len(keys), 'keys per column', dict(sorted(cnt.items())))
print('LEDs per SW', {sw: len(n) for sw, _, n in GROUPS})
