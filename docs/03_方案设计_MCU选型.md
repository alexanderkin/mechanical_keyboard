# 方案设计 — MCU 选型对比

| 项目 | 内容 |
|---|---|
| 文档版本 | v0.2 (草案) |
| 日期 | 2026-12-02 |
| 依据 | PRD v0.1 + FR-12/FR-13（8K 回报率、同一块 PCB 兼容 QMK 和自研固件） |
| 状态 | 待评审 |

### 修订记录

| 版本 | 内容 |
|---|---|
| v0.1 | 只考虑 Full Speed，推荐 STM32F401CCU6 |
| v0.2 | 新增 8K 需求，必须支持 USB High Speed。**改为推荐 AT32F405**。F401/RP2040 降为不满足需求 |

---

## 1. 关键需求

1. **8K 回报率** → 必须用 USB 2.0 High Speed（480 Mbps，中断端点 bInterval=1 对应 125 µs 微帧）。Full Speed 最快只能到 1 kHz，**主频再高也做不到 8K**。
2. **同一块 PCB 前期跑 QMK** → 芯片要有 QMK/ChibiOS 支持，或者移植工作量可控。
3. **内置 HS PHY 最好** → 外挂 ULPI PHY 要额外加一颗芯片，还要走约 12 根 60 MHz 的信号线。
4. 其他需求不变：约 30 个 GPIO、≥128 KB Flash、RAM 够驱动 122 颗 RGB 灯、有 ROM Bootloader、嘉立创能贴片。

## 2. 调研结论（2026-12 核实，来源见第 7 节）

### 2.1 QMK 和 8K 的现状
- QMK 主线**没有** 8K/HS 支持，也没有相关 PR。
- QMK 的 `USB_POLLING_INTERVAL_MS` 会直接写进端点的 bInterval。设备如果按 **HS 枚举**，bInterval=1 就是 125 µs，也就是 **8K**。所以只要 USB 驱动跑在 HS 上，QMK 在原理上就能直接出 8K。
- **Keychron 的 QMK 分支（GPL 开源）已经在 AT32F405 上实现了 8K**，并且用在量产的 V1/V3/C1 Pro 等 8K 键盘上。分支里用 `usb_report_rate.c` 支持 1K/2K/4K/8K 切换。

### 2.2 带内置 HS PHY 的芯片和 QMK 支持情况

| MCU | 内置 HS PHY | QMK / ChibiOS 支持 | 最小 HS 封装 | 结论 |
|---|---|---|---|---|
| **AT32F405** | ✅ | QMK 支持在 **PR #25215 里（未合并）**；QMK 锁定版本的 ChibiOS-Contrib **已包含 AT32F405 HAL 和 OTG HS 驱动**；**Keychron 分支已量产 8K** | QFN32 / QFN48 / LQFP48 / LQFP64 | ⭐ **推荐** |
| STM32F723 | ✅ | QMK 不支持 F7；ChibiOS 的 OTG 驱动**不支持 F723 内置 HS PHY (USBPHYC)**，要自己补 | VFQFPN68 | 移植工作量大，风险高 |
| STM32U5A5 | ✅ | ChibiOS 的 U5 移植**没有 USB 驱动** | LQFP64（论坛有人报告不能用，未证实） | 不可行 |
| STM32H7R3/H7S3 | ✅ | 无 ChibiOS 移植；Flash 只有 64 KB | LQFP100 | 不可行 |
| STM32H723/H733 | ❌（要外挂 ULPI PHY） | **QMK 主线支持**；ChibiOS 的 ULPI 配置有 QMK 维护者确认过 | — | 备选：多一颗 PHY + 12 根线 |
| CH32V305/V307 | ✅ | QMK 和 ChibiOS 都没有移植 | LQFP64 | 适合纯自研，不满足"前期 QMK" |
| RP2350 | ❌（只有 FS） | — | — | 排除 |
| STM32F401/F411/G474、RP2040 | ❌（只有 FS） | 主线支持 | — | **不满足 8K，排除** |

## 3. 推荐：雅特力 AT32F405

| 参数 | 数值 |
|---|---|
| 内核 | Cortex-M4F，216 MHz |
| Flash / RAM | 最大 256 KB / 102 KB |
| USB | **1 个 OTG HS（片内 PHY）** |
| 封装 | QFN32 / QFN48 / LQFP48 / LQFP64 |
| Bootloader | ROM 内置 USB DFU（QMK 里的 `at32-dfu`） |
| 晶振 | QMK PR 和 Keychron 的板子都用 **12 MHz**（HS PHY 对频率的要求还要查数据手册确认） |
| 原厂资源 | 雅特力官方开源了 **8K 磁轴键盘参考设计**（Gitee: arterytek/High-Speed_USB_Magnetic_Switch_Keyboard） |

### 推荐理由
1. **唯一一颗能在同一块 PCB 上走通"QMK 验证 → 8K"的芯片**，而且已经有量产产品证明可行。
2. **两个阶段都有参考可以照着做**：QMK 阶段参考 PR #25215 和 Keychron 分支，自研阶段参考雅特力 SDK 和官方 8K 键盘参考设计。
3. 内置 HS PHY，**外围电路和 STM32 一样简单**，不用外挂 ULPI。
4. 架构和 STM32F4 非常像（外设寄存器风格接近），你有 STM32 基础的话上手很快。
5. 216 MHz、102 KB RAM，跑 8K 加 122 颗灯的灯效余量足够。

### 风险和应对

| 编号 | 风险 | 应对 |
|---|---|---|
| M-R1 | QMK 的 AT32F405 支持 PR 没合并，一直被标为 stale | 我们自己维护 QMK 分支，以 PR #25215 或 Keychron 分支为基础 |
| M-R2 | Keychron 的 8K 切换功能依赖它自己改过的 ChibiOS | QMK 阶段只要求 1K 能用（PRD 允许），8K 放到自研固件阶段实现；也可以研究 Keychron 的补丁 |
| M-R3 | 嘉立创是否有货、价格多少 | 器件选型阶段核实。没货的话可以自己买芯片，让嘉立创代贴 |
| M-R4 | 调试工具链：AT-Link / J-Link / OpenOCD 支持 | 方案阶段确认。雅特力官方的 AT-Link 很便宜，J-Link 支持 AT32 |
| M-R5 | 资料比 STM32 少 | 雅特力有中文参考手册和 SDK。**画原理图前要通读数据手册里的 USB HS、时钟、电源章节** |

### 备选方案
- **备选 1：STM32H723 + USB3300 ULPI PHY**。QMK 主线支持，但多一颗芯片和 12 根高速线，H723 本身的电源配置也比较复杂。只有在 AT32F405 买不到时才考虑。
- **备选 2：STM32F723**。硬件最合适，但要自己给 ChibiOS 写 HS PHY 驱动、给 QMK 加 F7 平台支持，工作量相当于另一个项目。

## 4. GPIO 需求（初步，等灯方案定了再细化）

| 功能 | 引脚数 | 备注 |
|---|---|---|
| 矩阵 | 5 + 14 = 19 | |
| 灯驱动（如果选矩阵扫描 + SPI 驱动芯片） | SCK、MOSI、(MISO)、CS×2、SDB = 5–6 | Keychron 的做法：SPI1 + 2 个片选 + 1 个 SDB |
| USB HS | 2 | 专用引脚 |
| SWD | 2 | |
| CC1/CC2 检测 | 2 | 可选 |
| 余量 | ≥ 3 | |
| **合计** | **约 33–35** | **QFN48 可能不够用，倾向 LQFP64**，引脚分配时最终决定 |

## 5. 对原理图的要求

| 编号 | 设计要点 |
|---|---|
| D-01 | 12 MHz 无源晶振（**对照数据手册确认 HS PHY 的时钟要求**） |
| D-02 | 照抄数据手册对 USB HS PHY 外围电路的要求（类似 STM32 的 REXT 电阻、PHY 电源去耦，**以 AT32F405 数据手册为准**） |
| D-03 | D+/D- 按 90Ω 差分阻抗走线，长度尽量短，ESD 器件选支持 HS 的型号 |
| D-04 | BOOT0 + 复位按键，SWD 接口 |
| D-05 | 参考雅特力 8K 键盘参考设计的原理图 |

## 6. 待确认

- [ ] 评审：确定选用 AT32F405
- [ ] 封装：LQFP64 还是 QFN48（引脚分配时定）
- [ ] 读数据手册：HS PHY 时钟和外围电路、电源、Bootloader 进入方式
- [ ] 核实嘉立创/立创商城的库存和价格
- [ ] 下载雅特力 8K 键盘参考设计，研究原理图
- [ ] 确认调试器（AT-Link / J-Link）

## 7. 资料来源

- QMK 支持的 MCU：https://docs.qmk.fm/compatible_microcontrollers
- QMK AT32F402/405 PR：https://github.com/qmk/qmk_firmware/pull/25215
- QMK H723 ULPI 配置：https://github.com/qmk/qmk_firmware/issues/20137
- Keychron QMK 分支（2025q3，`keyboards/keychron/v3_8k` 等）：https://github.com/Keychron/qmk_firmware
- AT32F405 产品页：https://www.arterychip.com/en/product/AT32F405.jsp
- 雅特力 8K 磁轴键盘参考设计：https://gitee.com/arterytek/High-Speed_USB_Magnetic_Switch_Keyboard
- STM32F723 数据手册 DS11853：https://www.st.com/resource/en/datasheet/stm32f723ie.pdf
- ChibiOS（QMK 锁定版本）：https://github.com/qmk/ChibiOS
- RP2350 只有 FS：https://www.raspberrypi.com/documentation/microcontrollers/rp2350.html
