"""BOM 生成: 嘉立创贴片 BOM (CSV) + 成本估算 (写进 docs/17 的 GEN:BOM 标记之间)

用法: python -P tools/bom.py [打样数量, 默认 5]

器件清单只在本文件维护 (见 BOM 列表)。价格为 2026-12-02 立创 / 嘉立创接口快照 (美元),
格式 [(起订数量, 单价), ...]; 实际以下单时为准。
"""
import csv, os, sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
N = int(sys.argv[1]) if len(sys.argv) > 1 else 5

def refs(prefix, a, b):
    return [f'{prefix}{i}' for i in range(a, b + 1)]

# (位号列表, 值/型号, 封装, 立创编号, 库(base/expand/user), 价格阶梯, 备注, 是否贴片)
BOM = [
    # ---- MCU ----
    (['U1'], 'AT32F408RET7-7', 'LQFP-64 7x7 P0.4', '', 'user', [], '用户自购，收板后自行手焊', False),
    (['Y1'], '12MHz 20pF ±10ppm X322512MSB4SI', 'SMD3225-4P', 'C9002', 'base', [(1, .0934), (50, .0743), (150, .0644)], '', True),
    (['C10', 'C11'], '27pF 50V C0G', '0402', 'C1557', 'expand', [(1, .002), (1000, .0016)], '', True),
    (['FB1'], '600Ω@100MHz BLM15AG601SN1D', '0402', 'C76884', 'expand', [(1, .0087), (1000, .007)], 'VDDA 磁珠', True),
    (['SW1', 'SW2'], 'TS-1187A-B-A-B 轻触开关', 'SMD 5.1x5.1x1.5', 'C318884', 'base', [(1, .0197), (200, .015)], '复位 / BOOT', True),
    (['J2'], '1.27mm 2x5 排针 1.27-2*5PLTM', 'SMD 2x5 P1.27', 'C59983', 'expand', [(1, .2232), (70, .1737)], 'SWD，高 4.3 mm，默认不贴', False),
    # ---- 电源 / USB ----
    (['J1'], 'USB-C 16P TYPE-C-31-M-12', 'HRO TYPE-C-31-M-12', 'C165948', 'expand', [(1, .1872), (50, .1478), (150, .1285)], '背面', True),
    (['F1'], '0.75A 自恢复保险丝 1206L075THYR', '1206', 'C99563', 'expand', [(1, .0548), (100, .0441)], '', True),
    (['D1'], 'TVS SMF5.0A', 'SOD-123FL', 'C151296', 'expand', [(1, .1179), (50, .0936)], '', True),
    (['U2'], '3.3V LDO AP7361C-33E-13', 'SOT-223', 'C500795', 'expand', [(1, 1.0863), (10, .8979), (30, .7947)], '', True),
    (['U3'], 'USB ESD USBLC6-2SC6', 'SOT-23-6', 'C7519', 'expand', [(1, .1523), (50, .1152)], '', True),
    (['U4'], '负载开关 SY6280AAC', 'SOT-23-5', 'C55136', 'expand', [(1, .0866), (50, .0682)], '', True),
    # ---- 灯 ----
    (['U5'], 'LED 驱动 AW20216SQNR (SPI)', 'QFN-44 5x5 P0.4', 'C7385556', 'expand', [(1, 1.2338), (10, 1.0175), (30, .8979)], '不能用 AW20216QNR', True),
    (refs('LED', 1, 65), '反贴共阳 RGB MHT151RGBCT', '1206 反贴 开孔Ø2.1', 'C409782', 'expand', [(1, .1359), (50, .11), (150, .097)], '', True),
    # ---- 按键矩阵 ----
    (refs('K', 1, 61), 'MX 热插拔座 CPG151101S11-16', 'Kailh MX Hotswap (旋转180°)', 'C41430893', 'expand', [(1, .0449), (100, .0369), (300, .0328)], 'G 键 K34 焊盘倒角', True),
    (refs('DK', 1, 61), '1N4148WS', 'SOD-323', 'C2128', 'base', [(1, .0097), (500, .0072)], '', True),
    (refs('RN', 1, 4), '4.7kΩ x4 排阻 4D03WGJ0472T5E', '0603x4', 'C1980', 'base', [(1, .0068), (1000, .0053)], '列上拉', True),
    # ---- 存储 ----
    (['U6'], 'EEPROM AT24C256C-SSHL-T', 'SOIC-8', 'C6482', 'expand', [(1, .3769), (10, .2884), (30, .2458)], '', True),
    (['U7'], 'QSPI Flash W25Q128JVSIQ', 'SOIC-8 208mil', 'C97521', 'base', [(1, 2.1464), (10, 1.8564)], '预留，默认不贴', False),
    (['R22', 'R23', 'R24'], '10kΩ 1%', '0402', 'C25744', 'base', [(1, .001), (1000, .0007)], 'QSPI 上拉，随 U7 不贴', False),
    (['C31'], '100nF 16V X7R', '0402', 'C1525', 'base', [(1, .0021), (1000, .0016)], '随 U7 不贴', False),
    # ---- 通用阻容 ----
    (['C4', 'C5', 'C7', 'C12', 'C13', 'C14', 'C17', 'C18', 'C21', 'C23', 'C30'], '100nF 16V X7R', '0402', 'C1525', 'base', [(1, .0021), (1000, .0016)], '', True),
    (['C2', 'C16', 'C20', 'C22'], '1uF 25V X5R', '0402', 'C52923', 'base', [(1, .0047), (1000, .0035)], '', True),
    (['C1', 'C15'], '4.7uF 16V X5R', '0603', 'C19666', 'base', [(1, .0382), (100, .0299)], '', True),
    (['C3'], '10uF 10V X5R', '0603', 'C19702', 'base', [(1, .0111), (200, .0084)], '', True),
    (['C6'], '22uF 25V X5R', '0805', 'C45783', 'base', [(1, .089), (200, .0712)], '', True),
    (['R1', 'R2'], '5.1kΩ 1%', '0402', 'C25905', 'base', [(1, .0008), (1000, .0006)], 'CC 下拉', True),
    (['R3', 'R7', 'R17'], '10kΩ 1%', '0402', 'C25744', 'base', [(1, .001), (1000, .0007)], '', True),
    (['R4'], '100kΩ 1%', '0402', 'C25741', 'base', [(1, .0013), (1000, .001)], '', True),
    (['R5'], '0Ω', '0603', 'C21189', 'base', [(1, .002), (1000, .0015)], '屏蔽接地', True),
    (['R6'], '12kΩ 1%', '0402', 'C25752', 'base', [(1, .0013), (1000, .001)], 'USB PHY 参考电阻', True),
    (['R8'], '1kΩ 1%', '0402', 'C11702', 'base', [(1, .001), (1000, .0008)], '', True),
    (['R10'], '20kΩ 1%', '0402', 'C25765', 'base', [(1, .001), (1000, .0008)], 'AW20216S REXT', True),
    (refs('R', 11, 16), '49.9Ω 1%', '0402', 'C25120', 'base', [(1, .0011), (1000, .0009)], '红色通道串联', True),
    (['R20', 'R21'], '4.7kΩ 1%', '0402', 'C25900', 'base', [(1, .0016), (1000, .0012)], 'I2C 上拉', True),
]

def unit(price, qty):
    p = None
    for q, v in sorted(price):
        if qty >= q:
            p = v
    return p if p is not None else (sorted(price)[0][1] if price else 0.0)

os.makedirs(os.path.join(ROOT, 'hardware', 'bom'), exist_ok=True)
with open(os.path.join(ROOT, 'hardware', 'bom', 'BOM_RevA_JLCPCB.csv'), 'w', newline='', encoding='utf-8-sig') as f:
    w = csv.writer(f)
    w.writerow(['Comment', 'Designator', 'Footprint', 'LCSC Part #'])
    for r, val, fp, code, lib, price, note, fit in BOM:
        if fit and lib != 'user':
            w.writerow([val, ','.join(r), fp, code])

rows, total, ext_types, parts = [], 0.0, set(), 0
for r, val, fp, code, lib, price, note, fit in BOM:
    n = len(r)
    if fit:
        parts += n
    up = unit(price, n * N) if price else 0.0
    sub = up * n if fit else 0.0
    total += sub
    if fit and lib == 'expand':
        ext_types.add(code)
    import re as _re
    nums = [_re.match(r'([A-Z]+)(\d+)$', x) for x in r]
    contiguous = all(nums) and len({m.group(1) for m in nums}) == 1 and         [int(m.group(2)) for m in nums] == list(range(int(nums[0].group(2)), int(nums[0].group(2)) + n))
    ref = f'{r[0]}–{r[-1]}' if (contiguous and n > 3) else ', '.join(r)
    rows.append(f"| {ref} | {n} | {val} | {fp} | {code or '—'} | {'基础' if lib == 'base' else ('扩展' if lib == 'expand' else '自购')} | "
                f"{'贴' if fit else '**不贴**'} | {('$%.4f' % up) if price else '—'} | {('$%.3f' % sub) if fit and price else '—'} | {note} |")
md = [f'按 **{N} 块**打样计价（单价取 {N} 块总用量对应的阶梯）。', '',
      '| 位号 | 数量/板 | 器件 | 封装 | 立创 | 库 | 贴片 | 单价 | 每板小计 | 备注 |',
      '|---|---|---|---|---|---|---|---|---|---|'] + rows + ['',
      '| 汇总 | 数值 |', '|---|---|',
      f'| 每板贴片元件数 | {parts} |',
      f'| **每板物料费（不含 MCU）** | **${total:.2f}** |',
      f'| 扩展库料号种类（贴片时每种收一次换料费） | {len(ext_types)} 种 |',
      '| MCU AT32F408RET7-7 | 用户自购，不计入 |']
path = os.path.join(ROOT, 'docs', '17_BOM与成本.md')
s = open(path, encoding='utf-8').read()
b, e = '<!-- GEN:BOM:BEGIN -->', '<!-- GEN:BOM:END -->'
head, rest = s.split(b, 1); _, tail = rest.split(e, 1)
open(path, 'w', encoding='utf-8').write(head + b + '\n' + '\n'.join(md) + '\n' + e + tail)
print(f'parts/board={parts}  material/board=${total:.2f}  expand types={len(ext_types)}')
