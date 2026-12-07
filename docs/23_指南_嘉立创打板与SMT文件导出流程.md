# 指南 23 — 嘉立创打板、文件导出与 SMT 下单流程 (Rev A)

| 项目 | 内容 |
|---|---|
| 文档版本 | v1.0 |
| 日期 | 2026-12-07 |
| 适用工程 | `hardware/kb60_revA/kb60_revA.kicad_pcb`（KiCad 10.0） |
| 配套文档 | `docs/17_BOM与成本.md`、`docs/22_审查_PCB下单前终审报告.md` |
| 适用场景 | 场景 A：仅打 4 层 PCB 裸板；场景 B：4 层 PCB 打板 + 嘉立创单面 SMT 贴片（背面 `B.Cu`） |

---

## 1. 需要提供给嘉立创的文件总览

| 下单场景 | 必须提交的文件 | 格式 | 来源 |
|---|---|---|---|
| **仅打 PCB 裸板（必交）** | **Gerber + 钻孔压缩包**（如 `kb60_revA_gerber.zip`） | `.zip`（内含各层 Gerber + PTH/NPTH 钻孔文件） | 从 KiCad 10 导出 |
| **加做 SMT 贴片（增交 1）** | **贴片 BOM 表** | `.csv`（含 `Comment, Designator, Footprint, LCSC Part #`） | 项目已有 `hardware/bom/BOM_RevA_JLCPCB.csv`（由 `tools/bom.py` 生成） |
| **加做 SMT 贴片（增交 2）** | **贴片坐标文件（CPL / POS）** | `.csv`（含 `Designator, Mid X, Mid Y, Layer, Rotation`） | 从 KiCad 10 导出背面坐标并按表头格式化 |
| **自焊器件（不交嘉立创）** | 主控 **MCU `U1`（AT32F408RET7-7）** | 用户自购，收板后自行手焊 | 默认已从 BOM 与 CPL 中排除 |

> [!NOTE]
> 本板为**纯单面背面贴片**（`F.Paste = 0`，`B.Paste = 792`），正面（`F.Cu`）没有任何贴片元件。
> 默认 **不贴** 的器件（已在 `BOM_RevA_JLCPCB.csv` 与 `CPL_RevA_JLCPCB.csv` 中排除）：`U1`（MCU，用户自购收板后自行手焊）、`J2`（SWD 排针，高 4.3 mm 调试时手焊）、`U7` / `R22–R24` / `C31`（QSPI Flash 预留）。

---

## 2. 导出生产文件（KiCad 10 操作指南）

建议先在工程下新建导出目录，例如 `hardware/kb60_revA/fab/`（**注意：不要把生成的 Gerber/ZIP 提交进 Git**）。下面同时提供 **KiCad 10 图形界面（GUI）步骤** 与 **命令行（CLI）一键导出步骤**，任选其一即可。

### 方式一：KiCad 10 图形界面（GUI）导出

#### 步骤 1：导出前最后一次确认覆铜
1. 用 KiCad 10 打开 `hardware/kb60_revA/kb60_revA.kicad_pcb`。
2. 按快捷键 **`B`** 重新填充全部覆铜区，按 `Ctrl+S` 保存（当前 `16b4a95` 覆铜已是最新状态，此步为保险确认）。

#### 步骤 2：导出 Gerber 文件
点击菜单 **文件（File）→ 制造输出（Fabrication Outputs）→ Gerbers (.gbr)...**：

1. **输出目录**：选择 `hardware/kb60_revA/fab/gerber/`。
2. **包含的层（Included Layers）——勾选以下 10 层**（`F.Paste` 为空可不勾或勾选无妨）：
   - [x] `F.Cu`（顶层铜皮，整面 GND）
   - [x] `In1.Cu`（内层 1，信号 + 电源）
   - [x] `In2.Cu`（内层 2，完整 GND 参考面）
   - [x] `B.Cu`（底层铜皮，元件面 + 局部走线）
   - [x] `F.Silkscreen`（顶层丝印）
   - [x] `B.Silkscreen`（底层丝印）
   - [x] `F.Mask`（顶层阻焊）
   - [x] `B.Mask`（底层阻焊）
   - [x] `B.Paste`（底层锡膏/钢网层）
   - [x] `Edge.Cuts`（板框外形层）
3. **常规选项（General Options）**：
   - [x] 绘制封装数值（Plot footprint values）：**取消勾选**（Value 已隐藏）
   - [x] 绘制封装位号（Plot reference designators）：**勾选**
   - [ ] 强制绘制不可见值：**取消勾选**
   - [ ] 绘制图纸边框和标题栏：**取消勾选**
   - [x] 从丝印减去阻焊层（Subtract soldermask from silkscreen）：**勾选**
   - [ ] 使用钻孔/放置文件原点：**取消勾选**（与钻孔、坐标保持绝对坐标一致）
   - [x] 绘制前检查覆铜区域（Check zone fills before plotting）：**勾选**
4. **Gerber 选项（Gerber Options）**：
   - [x] **使用 Protel 文件扩展名（Use Protel filename extensions）**：**勾选**（嘉立创识别最稳，生成 `.gtl/.g1/.g2/.gbl/.gts/.gbs/.gto/.gbo/.gbp/.gm1`）
   - [ ] 使用扩展 X2 格式：**取消勾选**（兼容旧版 CAM 解析，防极少数识别异常）
   - [ ] 包含网表属性：**取消勾选**
   - 坐标格式：**4.6（单位 mm）**
5. 点击 **绘制（Plot）**，完成 10 个 Gerber 文件导出。

#### 步骤 3：导出钻孔文件（Excellon）
在同一弹窗点击 **生成钻孔文件（Generate Drill Files...）**（或菜单 **文件 → 制造输出 → 钻孔文件**）：

1. **输出目录**：与 Gerber **相同目录** `hardware/kb60_revA/fab/gerber/`。
2. **钻孔文件格式**：**Excellon**
   - [x] **PTH 和 NPTH 合并到单个文件**：**取消勾选**（强烈建议分开生成 `-PTH.drl` 和 `-NPTH.drl`，嘉立创解析最清晰）
   - 椭圆孔钻孔方式：**路由命令（Route command / G85）**（本板 `J1` 和 `MH1–MH4` 有椭圆 PTH 槽孔，必须用路由命令）
3. **映射文件格式**：Gerber X2 或 PDF（可选，不放进 ZIP 也行）。
4. **钻孔原点**：**绝对坐标（Absolute）**（必须与 Gerber 原点设置一致）。
5. **钻孔单位**：**毫米（Millimeters）**；**零格式**：**小数格式（Decimal format）**。
6. 点击 **生成钻孔文件（Generate Drill File）**，生成 `kb60_revA-PTH.drl` 与 `kb60_revA-NPTH.drl`。

#### 步骤 4：打包 Gerber + 钻孔为 ZIP
进入 `hardware/kb60_revA/fab/gerber/`，全选 10 个 Gerber 文件 + 2 个 `.drl` 钻孔文件，直接右键压缩为 **`kb60_revA_gerber.zip`**（压缩包根目录直接放文件，不要多套一层多余目录或放无关 `.gbrjob`/`.pdf`）。

#### 步骤 5：导出贴片坐标文件（仅 SMT 贴片需要）
点击菜单 **文件（File）→ 制造输出（Fabrication Outputs）→ 元件位置文件（Footprint Position File）**：

1. **输出目录**：`hardware/kb60_revA/fab/`。
2. **格式**：**CSV**；**单位**：**毫米（Millimeters）**。
3. **文件**：选 **合并为单个文件（Single file for board）**（⚠️ **重要**：凯华热插拔轴座 `K1–K61` 封装锚点挂在正面 `F.Cu`，但焊盘在背面 `B.Cu`；若只导背面会漏掉全部 61 颗热插拔轴座！必须双面一起导出后再过滤出贴片器件，并将 `K1–K61` 的层改为 `Bottom`、坐标校正为两个贴片焊盘中点，即相对轴心原点偏移 `(+0.6215 mm, -3.8100 mm)`）。
4. **选项**：
   - [ ] 仅包括 SMD 封装：**取消勾选**（⚠️ 关键：`J1` Type-C 和部分热插拔座带通孔定位脚，若勾选此项可能会把 `J1` 或 `K1–K61` 过滤掉！）
   - [ ] 排除通孔封装：**取消勾选**（原因同上）
   - [ ] 背面坐标取负 X：**取消勾选**（嘉立创要求正坐标，不要取负 X）
   - [ ] 使用钻孔/放置文件原点：**取消勾选**（与 Gerber 一致）
5. 点击 **生成位置文件**，得到 `kb60_revA-bottom-pos.csv`。
6. **修改表头为嘉立创标准表头**：用文本编辑器/Excel 打开 `kb60_revA-bottom-pos.csv`，将第一行表头：
   ```text
   Ref,Val,Package,PosX,PosY,Rot,Side
   ```
   改为嘉立创识别的列名（保留 5 列或直接重命名对应列）：
   ```text
   Designator,Val,Package,Mid X,Mid Y,Rotation,Layer
   ```
   并将 `Layer` 列中的 `bottom` 统一确认/替换为 `Bottom`（嘉立创新版通常可直接识别 KiCad 原生表头，但改成 `Designator / Mid X / Mid Y / Rotation / Layer` 最稳妥）。同时确认表内 **不含** `MH1–MH4`、`STAB1–STAB18`、`TOOL1–TOOL2` 等机械孔（未出现在 BOM 中的行嘉立创会自动跳过，也可直接删去）。

---

### 方式二：一键导出脚本（推荐，直接运行）

项目已在 `tools/export_fab.py` 封装好全流程一键导出脚本，**一行命令**即可完成「KiCad 10 官方 DRC 前置门禁 → 10 层 Gerber 导出 → PTH/NPTH 分离钻孔导出 → ZIP 打包 → 双面坐标导出并自动校正 `K1–K61` 热插拔座中心 → 复制 BOM 至同一输出目录 → 导出文件自动校验」：

```powershell
python tools/export_fab.py
```

运行成功后，直接上传 `hardware/kb60_revA/fab/` 下的 3 个文件即可：
- `kb60_revA_gerber.zip`（PCB 打板压缩包）
- `BOM_RevA_JLCPCB.csv`（SMT 贴片 BOM，自动从 `hardware/bom/` 同步复制）
- `CPL_RevA_JLCPCB.csv`（SMT 贴片坐标，含 242 颗背面贴片件，不含自焊 `U1`）

*(常用可选参数：`--skip-drc` 跳过前置 DRC；`--include-u1` 若改为交嘉立创客供代贴 MCU 则在坐标中加入 `U1`；`--kicad-cli <路径>` 手动指定 KiCad CLI 路径。)*

**手动分步参考命令（`tools/export_fab.py` 内部等价执行的 KiCad 10 CLI 命令）：**

```powershell
$kicad = "D:\Program Files\KiCad\10.0\bin\kicad-cli.exe"
$pcb   = "hardware\kb60_revA\kb60_revA.kicad_pcb"
$out   = "hardware\kb60_revA\fab"
$gerb  = "$out\gerber"
New-Item -ItemType Directory -Force -Path $gerb | Out-Null

# 1. 导出 10 层 Gerber（Protel 扩展名、无 X2、丝印减阻焊、绝对原点、检查覆铜）
& $kicad pcb export gerbers `
  --output "$gerb\" `
  --layers "F.Cu,In1.Cu,In2.Cu,B.Cu,F.Silkscreen,B.Silkscreen,F.Mask,B.Mask,B.Paste,Edge.Cuts" `
  --exclude-value `
  --no-x2 `
  --no-netlist `
  --subtract-soldermask `
  --precision 6 `
  --check-zones `
  $pcb

# 2. 导出 Excellon 钻孔（PTH / NPTH 分离、椭圆槽孔路由命令、毫米、小数格式）
& $kicad pcb export drill `
  --output "$gerb\" `
  --format excellon `
  --drill-origin absolute `
  --excellon-units mm `
  --excellon-zeros-format decimal `
  --excellon-oval-format route `
  --excellon-separate-th `
  $pcb

# 3. 打包 Gerber + 钻孔为嘉立创上传用 ZIP
Remove-Item "$out\kb60_revA_gerber.zip" -ErrorAction SilentlyContinue
Compress-Archive -Path "$gerb\*.g*", "$gerb\*.drl" -DestinationPath "$out\kb60_revA_gerber.zip"

# 4. 导出全板贴片坐标 CSV（必须用 --side both，否则会漏掉挂在 F.Cu 的 K1-K61 热插拔轴座！）
& $kicad pcb export pos `
  --output "$out\kb60_revA_CPL_raw.csv" `
  --side both `
  --format csv `
  --units mm `
  $pcb
```

**将导出的坐标转为嘉立创标准 CPL 格式（自动按 `BOM_RevA_JLCPCB.csv` 过滤 242 颗贴片件，不含自焊 `U1`，统一 `Bottom`，并把 `K1–K61` 坐标从轴心偏移校正到热插拔座中心）：**

```powershell
python -c "import csv; bom={r.strip() for row in csv.DictReader(open(r'hardware\bom\BOM_RevA_JLCPCB.csv',encoding='utf-8-sig')) for r in row['Designator'].split(',') if r.strip()}; raw=list(csv.DictReader(open(r'hardware\kb60_revA\fab\kb60_revA_CPL_raw.csv',encoding='utf-8-sig'))); w=csv.writer(open(r'hardware\kb60_revA\fab\CPL_RevA_JLCPCB.csv','w',newline='',encoding='utf-8')); w.writerow(['Designator','Mid X','Mid Y','Layer','Rotation']); [w.writerow([x['Ref'], f\"{float(x['PosX'])+(0.6215 if x['Ref'].startswith('K') else 0):.4f}mm\", f\"{float(x['PosY'])+(-3.8100 if x['Ref'].startswith('K') else 0):.4f}mm\", 'Bottom', f\"{float(x['Rot']):.2f}\"]) for x in raw if x['Ref'] in bom]"
```

**刷新贴片 BOM 表（如有修改器件清单才需要运行）：**

```powershell
python tools/bom.py
# 输出文件：hardware/bom/BOM_RevA_JLCPCB.csv
```

---

## 3. 导出文件上传前自检清单

在打开嘉立创下单页面前，花 2 分钟用 **KiCad 自带的 GerbView** 检查一次压缩包内容：

- [ ] 打开 **GerbView** → 加载 `fab/gerber/` 下的 10 个 Gerber + 2 个 `.drl` 文件：
  - [ ] 外形框 `Edge.Cuts` 完整闭合，尺寸显示约 `284.7 × 94.2 mm`；
  - [ ] 钻孔层与焊盘、过孔、灯孔、Type-C 槽孔、4 个 `MH` 椭圆孔完全对准无偏移；
  - [ ] `F.Cu` 只有整面铺铜和孔环，没有任何信号走线；
  - [ ] `In2.Cu` 为完整实心 GND 平面，没有任何信号走线；
  - [ ] `B.Paste` 仅背面 SMD 焊盘有锡膏开窗，没有正面锡膏文件；
  - [ ] `B.Silkscreen` 无 Value 文字、无位号压焊盘。
- [ ] 检查 `hardware/bom/BOM_RevA_JLCPCB.csv`：
  - [ ] 确认 `U2` 料号为 **`C500795`（`AP7361C-33E-13`，非 `R` 后缀）**；
  - [ ] 确认 `U5` 料号为 **`C7385556`（`AW20216SQNR` SPI 版）**；
  - [ ] 确认 `J2`、`U7`、`R22–R24`、`C31` 未在贴片 BOM 中；
  - [ ] 确认 `U1`（`AT32F408RET7-7`）不在 BOM 和 CPL 中（收板后自行手焊；嘉立创做 SMT 钢网时会自动跳过未贴片器件，使 `U1` 保持平整沉金裸焊盘方便拖焊）。

---

## 4. 嘉立创下单参数逐项填写指南

登录嘉立创下单助手 / 网页端 → **PCB 下单** → 上传 **`kb60_revA_gerber.zip`**，核对系统自动识别尺寸为 **`284.7 × 94.2 mm`** 后，按以下参数填写：

### 4.1 PCB 工艺参数

| 参数项 | 推荐选项 | 说明 |
|---|---|---|
| **板材类别** | FR-4 | 标准 TG135/TG150 即可 |
| **板子层数** | **4 层** | `F.Cu / In1.Cu / In2.Cu / B.Cu` |
| **板子尺寸** | `284.7 × 94.2 mm` | 上传 Gerber 后自动识别 |
| **打样数量** | 5 片（起步） | 按需选择 |
| **板子厚度** | **1.6 mm** | 匹配键盘外壳与卫星轴卡扣厚度 |
| **4 层层压结构** | **`JLC04161H-3313`** | ⚠️ 必须选 `3313`（外层介质 0.0994 mm），与 PCB 源文件层叠及 USB 90Ω 差分参考层完全一致 |
| **外层铜厚 / 内层铜厚** | **1 oz / 0.5 oz** | 对应 `0.035 mm / 0.0152 mm` |
| **表面处理** | **沉金（ENIG，1U"）** | `U1 (LQFP-64 P0.4)`、`U5 (QFN-44 P0.4)` 和 `J1` 均为 0.4 mm 超密脚距，强烈建议沉金保证焊盘平整度 |
| **过孔覆盖方式** | **走 SMT：盘中孔（树脂塞孔 + 电镀填平 / POFV）**<br>裸板手焊：过孔盖油（或盘中孔） | ⚠️ 全板有 201 处盘中孔（含 166 个小贴片焊盘），SMT 回流焊务必选**盘中孔**防漏锡立碑 |
| **阻焊颜色 / 字符颜色** | 按个人喜好（黑油白字 / 白油黑字 / 哑黑等） | 键盘常见哑黑/黑油；若用黑油，审单更快且背光防漏光更好 |
| **阻焊桥 / 字符** | 默认 | 已清零位号压铜 |
| **阻抗管控** | 不需额外勾选（或按需选 90Ω） | 选 `JLC04161H-3313` 本身已贴近 90Ω 目标，打样通常无需额外付费做阻抗测试条 |
| **确认生产稿** | **建议勾选「确认生产稿」** | 嘉立创工程 EQ 审图后可在客户端二次核对板框、槽孔和字符，零额外费用 |
| **板边工艺 / 邮票孔 / 拼板** | 单片出货（不需要拼板） | 本板已有完整 `Edge.Cuts` 圆角轮廓 |

### 4.2 SMT 贴片参数（如选择嘉立创代贴）

在同一订单下方勾选 **「需要 SMT 贴片」**：

1. **贴片面**：选择 **仅反面（Bottom Side，单面贴片）**。
2. **贴片数量**：按需选择（例如打样 5 片裸板可只贴 2 片试产，降低首版风险）。
3. **是否需要钢网 / 确认贴片位置图**：勾选 **「确认贴片位置图」**（务必目检！）。
4. **上传文件**：
   - BOM 文件：上传 `hardware/bom/BOM_RevA_JLCPCB.csv`
   - 坐标文件：上传 `hardware/kb60_revA/fab/CPL_RevA_JLCPCB.csv`
5. **物料匹配核对**：
   - 核对全部 **242 颗**贴片件（不含自焊 `U1`）均正确匹配到立创料号、库存充足（重点留意 `U5: C7385556`、`K1–K61: C41430893`、`LED1–65: C409782`、`U2: C500795`）；
   - `U1`（`AT32F408RET7-7`）留空不贴，嘉立创 PCBA 工程默认不会对不贴片位号刷锡膏，收板后直接用平整沉金焊盘拖焊即可。
6. **嘉立创 2D/3D 贴片预览人工必检（⚠️ 最关键一步！）**：
   KiCad 封装原点/0° 旋转定义偶尔与嘉立创元件库相差 90°/180°/270°，**提交订单前必须在嘉立创 3D/2D 贴片预览界面逐一核对以下有极性/方向器件的 1 脚朝向**：
   - [ ] **`U1`（AT32F408 LQFP-64）**：确认处于**空位不贴片**状态（留待收板后手焊）
   - [ ] **`U5`（AW20216SQNR QFN-44）**：1 脚圆点朝向是否正确（本板 `U5` 旋转 180°）
   - [ ] **`U2`（AP7361C SOT-223）**：大散热片（Tab 4）与 Pin 1/2/3 方向是否对齐焊盘
   - [ ] **`U3`（USBLC6 SOT-23-6）**、**`U4`（SY6280 SOT-23-5）**、**`U6`（AT24C256 SOIC-8）**：1 脚朝向逐一确认
   - [ ] **`D1`（SMF5.0A TVS）**：阴极白杠端对齐 **Pin 1（接 `5V_SYS` 侧）**
   - [ ] **`DK1–DK61`（1N4148WS 矩阵二极管）**：阴极杠端朝向与焊盘一致
   - [ ] **`LED1–LED65`（MHT151RGBCT 反贴灯珠）**：缺角/1 脚（共阳 `+` 接 `/LED_SWx`）朝向一致，且发光面朝向 Ø2.1 mm 透光孔
   - [ ] **`J1`（Type-C）**：插口朝向板边 `Y = 0`（向外伸出），4 个固定脚精准落入椭圆槽孔
   - [ ] **`K1–K61`（凯华热插拔座）**：塑料本体方向与两只金属弹片焊盘一一对齐（含 `K34` G 键）
   - [ ] **`Y1`（12MHz 晶振）**、**`SW1/SW2`（轻触开关）**：引脚位置与焊盘重合

   *(若发现某颗芯片在 3D 预览里转了 90°/180°，直接在嘉立创预览页点击该器件旋转对齐即可，无需改 PCB。)*

---

## 5. 收板后首次上电自检顺序

1. **断电万用表蜂鸣/电阻档复测**：测量 `VBUS`、`5V_SYS`、`/5V_LED`、`3V3` 对 `GND` 阻值，确认均无短路（正常为 kΩ 级以上，初始电容充电瞬间会有短促导通）。
2. **肉眼/放大镜检查**：重点检视 `U1`、`U5`、`J1` 的 0.4 mm 密脚有无连锡、漏焊。
3. **限流上电**：优先接带限流（如 200 mA）的 USB 电源或电流表上电，测测试点 `TP1 (5V_SYS ≈ 5.0V)`、`TP2 (3V3 ≈ 3.30V)`；此时 `U4` 受 `R4 (100kΩ)` 下拉应处于关闭态，`TP3 (/5V_LED)` 应为 `0V`，整板空载电流应 `< 30 mA`。
4. **烧录与联调**：接 SWD（`J2`）识别 `AT32F408` 内核 → 刷入最小固件测试 USB 枚举与按键矩阵 → 最后开启 `PF4 (/LED_PWR_EN)` 使能 `/5V_LED`，从低亮度（如 10%）逐步拉高测试全灯阵，确保总灯效电流控制在 `≤ 500–600 mA`。
