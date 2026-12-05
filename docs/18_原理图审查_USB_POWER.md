# 原理图审查记录 — USB_POWER (Rev A)

| 项目 | 内容 |
|---|---|
| 审查对象 | `hardware/kb60_revA/usb_power.kicad_sch`、`kb60_revA.kicad_sch` 及关联封装库 `hardware/kb60_revA/lib/kb60.pretty/` |
| 日期 | 2026-12-04（复查更新：2026-12-05） |
| 依据 | `09_设计_总览与引脚分配.md`、`10_设计_电源.md`、`11_设计_USB_HS.md`、`17_BOM与成本.md` 及器件数据手册 |
| 结论 | **电路逻辑正确，跨页/NC/阻容封装已修复；仍待补 `PWR_FLAG` 及 2 个封装 DRC 项** |

---

## 1. 电气连接与器件方向核对（通过）

| 位号 | 型号 / 参数 | 核对内容 | 结果 |
|---|---|---|---|
| `J1` | HRO `TYPE-C-31-M-12` (`C165948`) | `A1B12`/`B1A12` 接 `GND`；`A4B9`/`B4A9` 接 `VBUS`；`A5 (CC1)`、`B5 (CC2)` 分别经 `R1`、`R2`（5.1 kΩ）独立接地；`A6`/`B6` 并联 `USB_DP`，`A7`/`B7` 并联 `USB_DM`；4 个外壳固定脚 `1`–`4` 经 `R5`（0 Ω）接 `GND` | ✅ |
| `F1` | Littelfuse `1206L075THYR` (`C99563`) | 串联于 `VBUS` → `5V_SYS`；查手册 50 °C 降额后保持电流 0.59 A，大于整机最坏电流 0.452 A | ✅ |
| `D1` | `SMF5.0A` (`C151296`) | 位于 `F1` 后方 `5V_SYS` 与 `GND` 之间；核对符号与封装 `SOD-123F_L2.8-W1.8-LS3.7-RD`：Pin 1 为阴极（接 `5V_SYS`），Pin 2 为阳极（接 `GND`），方向正确 | ✅ |
| `U2` | `AP7361C-33E-13` (`C500795`) | 对照手册 SOT223（非 R 版）：`1=IN (5V_SYS)`、`2/4=GND`、`3=OUT (3V3)`；输入电容 `C1 (4.7uF)` + `C2 (1uF)`、输出电容 `C3 (10uF)` + `C4 (0.1uF)` 均满足手册及 `10` 文档要求（`5V_SYS` 总容值 5.8 µF ≤ 10 µF） | ✅ |
| `U3` | `USBLC6-2SC6` (`C7519`) | 对照手册 SOT23-6L：`1 (USB_DP) ↔ 6 (USB_HS_DP)`、`3 (USB_DM) ↔ 4 (USB_HS_DM)`、`2=GND`、`5=5V_SYS` 并接 `C5 (0.1uF)` 去耦 | ✅ |
| `U4` | `SY6280AAC` (`C55136`) | 对照手册 SOT23-5：`5=IN (5V_SYS)`、`2=GND`、`1=OUT (5V_LED)` 接 `C6 (22uF)` + `C7 (0.1uF)`；`4=EN (LED_PWR_EN)` 经 `R4 (100kΩ)` 下拉；`3=ISET` 经 `R3 (10kΩ)` 下拉（$I_{LIM} \approx 0.68\text{ A}$） | ✅ |

---

## 2. 发现的问题与修改建议

| 编号 | 严重程度 | 问题位置 | 问题描述 | 修改建议 | 状态 |
|---|---|---|---|---|---|
| R-01 | **严重**（功能断路） | `usb_power.kicad_sch`、`kb60_revA.kicad_sch` | 跨页网络（`3V3`、`5V_LED`、`LED_PWR_EN`、`USB_HS_DP`、`USB_HS_DM`）全部使用了**本地网络标签（`label`）**，且顶层 `kb60_revA.kicad_sch` 的 `usb_power` 层次框未引出 sheet pin。在 KiCad 中普通 `label` 仅本页有效，后续绘制 `mcu` / `led_drv` 等页面时这些网络不会互通 | 信号线（`LED_PWR_EN`、`USB_HS_DP`、`USB_HS_DM`）改为 `hierarchical_label` 并在顶层 `kb60_revA.kicad_sch` 引出连线（或改用 `global_label`）；电源轨（`3V3`、`5V_LED`，可选含 `5V_SYS`）统一采用全局电源符号或一并通过层次引脚分发 | ✅ 已解决（2026-12-05：已改 `global_label` + KiCad 10 全局电源符号；建议跑 ERC/网表确认 `VBUS`/`5V_SYS`/`5V_LED` 为独立网络） |
| R-02 | **中等**（ERC 报错） | `usb_power.kicad_sch` (`J1.A8`、`J1.B8`) | `J1` 的 `A8 (SBU1)` 和 `B8 (SBU2)` 悬空但未放置 `No Connect (X)` 标记 | 在 `J1.A8`、`J1.B8` 引脚放置 `no_connect` 标记 | ✅ 已解决（2026-12-05） |
| R-03 | **中等**（ERC 报错） | `kb60:AP7361C-33E-13`、`usb_power.kicad_sch` | `U2` 第 3 脚 `OUT` 符号引脚类型为 `power_in` 而非 `power_out`；`J1`、`F1`、`U4` 引脚类型均为 `unspecified`，导致 `3V3`、`5V_SYS`、`GND` 在 ERC 时缺少电源驱动源 | 将 `AP7361C-33E-13` 第 3 脚（及 `SY6280AAC` 第 1 脚）改为 `power_out`；在 `VBUS`（或 `5V_SYS`）与 `GND` 上各加一个 `PWR_FLAG` | 🟡 部分解决（`U2.3`/`U4.1` 已改为 `power_out`；仍缺 `PWR_FLAG`，且库文件 `kb60.kicad_sym` 未同步） |
| R-04 | **中等**（DRC 报错 / 坐标偏差） | `lib/kb60.pretty/USB-C_SMD-TYPE-C-31-M-12_1.kicad_mod` | 1) 两个定位柱孔（`±2.90, -1.21`）定义为 `thru_hole` 且焊盘直径等于孔径（`size 0.60`, `drill 0.60`，0 焊环），DRC 会报错；<br>2) 该 EasyEDA 导入封装原点在器件中心且朝向与 `11_设计_USB_HS.md` 第 4 节所列 KiCad 官方封装（原点 `(18.050, 2.000)`，0°）不一致 | 1) 将两个定位柱孔改为 `np_thru_hole`（非金属化定位孔）；<br>2) 后续摆 PCB 时勿直接套用 `11` 文档坐标，改用 KiCad 官方封装或按定位柱孔/固定脚实际坐标对齐 | ⬜ 待修改 |
| R-05 | **轻微**（DRC 报错） | `lib/kb60.pretty/F1206.kicad_mod` | 第 26 行 `F.CrtYd` 边框线终点错写成 `(-1.60 0.80)`，导致 Courtyard 未闭合且斜穿器件 | 修正为闭合矩形 `(-1.60, -0.80)` | ⬜ 待修改 |
| R-06 | **建议**（SMT 工艺） | `C1`–`C7`、`R1`–`R5` | 全部阻容选用了 `*_HandSolder` 封装（焊盘偏大），面向嘉立创单面 SMT 机贴（尤其 0402 阻容）时容易增加立碑或桥连风险 | 改回标准回流焊封装（去掉 `_HandSolder` 后缀，如 `R_0402_1005Metric`、`C_0402_1005Metric`） | ✅ 已解决（2026-12-05） |

---

## 3. 其他细节备注

1. **`TP1`–`TP4`**：`Value` 已更新为对应网络名（`5V_SYS`、`3V3`、`5V_LED`、`GND`）✅；封装为 `TestPoint_Pad_D1.5mm`（`10_设计_电源.md` 写 Ø1.0 mm，1.5 mm 更易点测，背面布局允许即可）。
2. **被动器件 BOM 字段**：`R1`–`R5`、`C1`–`C7` 使用 KiCad 内置 `Device:R`/`Device:C`，暂未填写立创料号；若后续仍由 `tools/bom.py` 统一生成贴片 BOM 可忽略，若需从 KiCad 直接导出 BOM 则需补全。
3. **文档措辞小差异**：`09_设计_总览与引脚分配.md` 第 3 节写 `VBUS` 接 `USBLC6` 的 `VBUS` 脚，而 `10_设计_电源.md` 与 `11_设计_USB_HS.md` 写明接 `5V_SYS`（保险丝之后）。当前原理图按 `10`/`11` 接在 `5V_SYS` 更安全合理，无需修改电路。
