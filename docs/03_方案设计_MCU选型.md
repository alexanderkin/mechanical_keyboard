# 方案设计 — MCU 选型对比

| 项目 | 内容 |
|---|---|
| 文档版本 | v0.5 |
| 日期 | 2026-12-02 |
| 依据 | PRD v0.1 + FR-12/FR-13（8K 回报率、同一块 PCB 兼容 QMK 和自研固件） |
| 状态 | **已决策：雅特力 AT32F408RET7-7（内置 USB HS PHY）+ 预留 QSPI Flash** |

### 修订记录

| 版本 | 内容 |
|---|---|
| v0.1 | 只考虑 Full Speed，推荐 STM32F401CCU6 |
| v0.2 | 新增 8K 需求，必须支持 USB High Speed。推荐 AT32F405。F401/RP2040 降为不满足需求 |
| v0.3 | 评估了 MCU+FPGA（不采用，原因见 0.3 节）和 STM32H7（不采用）。决定用 STM32F723，QMK 通过自己移植来支持 |
| v0.4 | **立创库存调研：F723 所有常用封装库存为 0**，带内置 HS PHY 的 STM32 全部缺货。用户要求继续用 STM32、改成好买的型号 → 改为 STM32F407VGT6 + USB3300 |
| v0.5 | 用户放开"立创能买到"的约束，要求在 ST / GD / AT / ESP / 先楫中优先选内置 HS PHY、看单价。对比 AT32F405、HPM5321、F723、H7R3、GD32H7、ESP32-P4 后，**用户选定 AT32F408**（512 KB / 192 KB，内置 HS PHY，QSPI），并预留一颗 SPI Flash |

---

## 000. 最终决策（v0.5，取代 v0.4 / v0.3）

数据来源：《AT32F408/406 系列数据手册》V2.01（2026-09-04，用户提供，本地 `docs/datasheets/`，不入库）。

### 000.1 结论

| 项目 | 决定 |
|---|---|
| MCU | **AT32F408RET7-7**：Cortex-M4F 216 MHz，**512 KB Flash + 26 KB 启动区（可改作用户区），192 KB SRAM**，LQFP64 **7 × 7 mm（0.4 mm 间距）**，54 个 GPIO，−40 ~ +105 °C |
| 为什么选 -7 不选 -7R | -7R 的 PC3 换成了独立的 VREF+ 引脚；我们只用 ADC 读 CC 电压，不需要精密参考，-7 多一个 GPIO |
| USB | **OTGHS1，片上 HS PHY**；D+/D-、OTGHS1_R 是专用引脚（33–35 脚） |
| 外部存储 | **预留一颗 QSPI Flash**（W25Q 系列，SOIC-8 / WSON-8），挂在 QSPI1 上，支持地址映射；默认可以不贴 |
| 固件路线 | 前期 QMK（用户移植，参考 ChibiOS-Contrib 的 AT32F402_405 移植和 Keychron 的 AT32F405 8K 分支），后期自研 8K |

### 000.2 关键数据（数据手册原文）

| 项目 | 数值 | 出处 |
|---|---|---|
| HS PHY 时钟 | **只能用外部 12 MHz 晶振（HEXT）**，不支持内部时钟或其他频率 | 2.13.5 节 |
| OTGHS1_R | **外接 12 kΩ ± 1% 到数字地** | 表 9、表 44 |
| OTGHS 工作电压 | 3.0 – 3.6 V | 表 44 |
| OTGHS 运行电流 | 数据传输比空闲多 **约 30 mA**（192 MHz） | 表 44 |
| 运行电流 @216 MHz，外设全开 | **84.3 mA 典型**；**105.0 mA 最大（85 °C）** | 表 21、表 23 |
| 运行电流 @216 MHz，外设全关 | 33.7 mA 典型 | 表 21 |
| 深睡眠（LDO 额外低功耗模式） | **0.81 mA 典型 / 1.19 mA 最大（25 °C）**；85 °C 最大 8.1 mA | 表 25 |
| ⚠️ 深睡眠前提 | **必须先对 OTGHS 做低功耗设置**，详见勘误手册 | 表 25 注 2 |
| BOOT0 | **上电复位期间没有内置下拉** → 外部必须加下拉电阻 | 表 9 注 9 |
| Bootloader | 支持通过 OTGHS1 下载（要求 12 MHz HEXT）、I2C、SPI1 | 2.x 节 |
| VCAP | **没有 VCAP 引脚**（内部 LDO） | 引脚表 |
| DMA | 2 × 7 通道，**完全弹性映射** | 功能列表 |

### 000.2b 勘误手册（ES0020 V2.0.0，2026-06-03，用户提供）

| 条目 | 问题 | 处理 | 影响硬件? |
|---|---|---|---|
| 1.1.1 | VDD 高于 PVM 阈值时使能 PVM，会误触发一次 PVM 事件 | 初始化时清掉 | 否 |
| 1.1.2 | **AHB 分频后，深睡眠无法唤醒** | 进深睡眠前 AHB 改成不分频，唤醒后再设回 | 否 |
| 1.1.3 | **OTGHS PHY 默认状态让深睡眠电流达 3.5 mA 以上** | 按官方例程 `project/at_start_f406/examples/pwc/deepsleep_ertc_alarm` 配置 | 否（但 USB 挂起合规依赖它） |
| 1.1.4 | 进深睡眠的过渡期被唤醒后，马上配时钟会失败 | 唤醒后先等约 3 个 LICK 周期 | 否 |
| 1.2.1 | 手动关掉 HICK 再打开，HICKSTBL 提前置位 | 多等 10 µs，或不要关 HICK | 否 |
| 1.3.1 | QSPI 命令端口模式 + DMA 读（P2M）的限制 | MSIZE 选 word，长度是 4 的倍数 | 否 |

**结论：勘误全部是固件注意事项，不影响原理图。** 参考手册（RM）还没有拿到。

### 000.3 风险

| 编号 | 风险 | 应对 |
|---|---|---|
| A-1 | **采购渠道**：立创 / 嘉立创目前查不到 | 用户找代理商或雅特力官方渠道；打样时自己提供芯片给嘉立创代贴 |
| A-2 | **ChibiOS 没有 AT32F408 的移植** | 从 AT32F402_405 的移植改过来（同一家族）。要拿到**参考手册**确认 CRM 时钟、OTGHS、DMA、GPIO 和 F405 的差异 |
| A-3 | 勘误手册已拿到；**参考手册还没拿到** | 向雅特力官网或 FAE 要 |
| A-4 | 没有 8K 量产先例（F405 有） | HS PHY 的规格和 F405 相同（12 MHz、4 KB 专用缓存），参考 Keychron 的 F405 代码 |
| A-5 | LQFP64 是 0.4 mm 间距，手工焊接和返修难 | 嘉立创贴片；准备好热风枪返修 |
| A-6 | 硬件矩阵扫描用 DMA 读写 GPIO：AT32 的 DMA 能不能访问 GPIO 所在的总线 | **查参考手册确认**；不行就改成定时器中断扫描（一样能做到每秒几万次） |
| A-7 | HS PHY 挂起时的电流没有单独给出 | 开发板 / 首版样板上实测 |

> 下面 00 节（F407 + USB3300）和 0 节（F723）是历史决策记录。

---

## 00. v0.4 决策记录（已被 000 节取代）

### 00.1 结论

| 项目 | 决定 | 立创 |
|---|---|---|
| MCU | **STM32F407VGT6**（LQFP100，Cortex-M4F 168 MHz，1 MB Flash，192 KB RAM） | C12345，库存 6052，$5.16 |
| USB HS PHY | **USB3300-EZK-TR**（Microchip，QFN-32 5×5，ULPI） | C108383，库存 9551，$1.42 |
| 固件路线 | 前期 QMK（**用户自己移植**，QMK 主线已支持 F407），后期 8K | |

### 00.2 立创库存调研（2026-12-02）

| 候选 | 内置 HS PHY | 立创库存 | 结论 |
|---|---|---|---|
| STM32F723VET6 / REV6 / ZET6 | ✅ | 0 / 没有上架 / 0 | ❌ 买不到 |
| STM32F723ZCT6 / ZEI6 / IET6 | ✅ | 7 / 28 / 3（LQFP144、BGA、LQFP176） | ❌ 量少、封装大、$20+ |
| STM32F733、STM32U5A5/A9/G9 | ✅ | 0 | ❌ |
| STM32H7R3 / H7S3 | ✅ | 0–13 | ❌ |
| **STM32F407VGT6** | ❌ ULPI | **6052** | ✅ **选用** |
| STM32F446VET6 | ❌ ULPI | 361 | 备选（180 MHz） |
| STM32H723VGT6 | ❌ ULPI | 2840 | 备选（550 MHz，电源复杂，$13.4） |
| USB3300-EZK-TR | — | 9551 | ✅ |

结论：**立创上能买到的 STM32 里，做 USB HS 只能走"MCU + 外挂 ULPI PHY"**。

### 00.3 选 F407 的理由
1. 库存最多、价格最低（MCU + PHY 约 $6.6）
2. QMK 主线支持 F407；ChibiOS 的 OTG2 + ULPI 支持（`BOARD_OTG2_USES_ULPI`）最早就是在 F4 上实现的，移植工作集中在 HS 描述符和 8K 速率逻辑
3. 168 MHz 跑 8K 绰绰有余；电源只有一路 3.3 V，比 H7 简单
4. 资料和社区最丰富

### 00.4 代价和风险

| 编号 | 风险 | 应对 |
|---|---|---|
| U-1 | ULPI 有 12 根 60 MHz 信号线（CLK、DIR、STP、NXT、D0–D7） | 4 层板，USB3300 紧挨 MCU，走线 ≤ 20 mm，按数据手册要求控制长度差；参考 ST 官方带 USB3300 的开发板布局 |
| U-2 | USB3300 要一颗 24 MHz 晶振 | 立创有货（器件选型时确认） |
| U-3 | 社区有报告：部分 ULPI PHY 和 STM32 配合时 HS 握手（chirp）失败、退回 FS | ChibiOS 有 chirp 延时相关的配置；开发板上先验证。**先买一块带 USB3300 的 F4 开发板**，在 PCB 回来之前把 HS 枚举跑通 |
| U-4 | ULPI 占用 PA3、PA5、PB0、PB1、PB5、PB10–PB13、PC0、PC2、PC3 | 列线改放到完整的 GPIOE（PE0–PE13），见引脚分配 |
| U-5 | USB3300 本身的工作电流和挂起电流 | 数据手册调研中，结果写进电源方案 |

> 下面 0 节是 v0.3（F723）的决策记录，保留作为历史。

---

## 0. v0.3 决策记录（已被 00 节取代）

### 0.1 结论

| 项目 | 决定 |
|---|---|
| MCU | **STM32F723，512 KB Flash 版本（F723xE）** |
| 封装 | 优先 **VFQFPN68**（8×8 mm，体积小）；LQFP100 作为备选（好测试、好返修，多一个 VDDPHYHS 引脚）。引脚分配时最终确定，完整料号核实后再写进 BOM |
| USB | **只用内置 HS PHY（PB14/PB15）**，不用 OTG_FS，D+/D- 上不留分支 |
| ⚠️ 型号注意 | **F722 没有 HS PHY，不能代替 F723**；F730 只有 LQFP144/UFBGA176 带 HS PHY |
| 固件路线 | 前期：自己把 QMK 移植到 F723，跑 1K；后期：8K（在 QMK 分支或自研固件里实现） |

### 0.2 选择理由
1. 内置 HS PHY，单芯片，硬件上**不用外挂 PHY**，外围只要 REXT 电阻、PHY 电源去耦和指定频率的晶振。
2. ST 生态成熟：CubeMX/HAL 已经有 HS PHY 初始化（`USB_HS_PHYCInit`），自研固件和硬件测试固件都能快速跑起来。
3. ChibiOS 已经有 STM32F7 的 HAL 移植（registry 包含 F723），QMK 移植不用从头写 RTOS 底层。
4. 用户是嵌入式工程师，软件移植可以接受。

### 0.3 没采用的方案
| 方案 | 原因 |
|---|---|
| MCU + FPGA | 机械轴键盘的延迟瓶颈是 USB HS 125 µs 的微帧，FPGA 只能把扫描从约 10–20 µs 降到约 1 µs，收益可以忽略，而硬件复杂度和成本大约翻倍。FPGA 更适合磁轴的多路模拟采样 |
| STM32H723 + ULPI | QMK 主线支持，但要外挂 PHY 和 12 根 60 MHz 并行线，电源复杂，功耗高；550 MHz 对键盘没有可测的收益 |
| STM32H7R3/H7S3 | 片内 Flash 只有 64 KB，ChibiOS 没有移植 |
| AT32F405 | 技术上最省事，用户选择 ST 生态 |

### 0.4 F723 USB HS 硬件要求（来源：DS11853、ST HAL）

| 项目 | 要求 |
|---|---|
| D+/D- | PB14 / PB15（HS PHY 专用） |
| OTG_HS_REXT | 3.00 kΩ ±1% 到 GND |
| VDD12OTGHS | 2.2 µF 去耦 |
| VDDUSB | 3.0–3.6 V |
| HSE | 必须是 HS PHY PLL 支持的频率：12 / 12.5 / 16 / 24 / 25 MHz（原理图阶段在 12 和 25 MHz 中选一个，同时满足 216 MHz 主频和 48 MHz 时钟） |

### 0.5 QMK 移植工作项

| 编号 | 工作项 | 说明 | 风险 |
|---|---|---|---|
| Q-1 | ChibiOS OTGv1 驱动加入 F723 内置 HS PHY 初始化 | 参考 ST HAL `USB_HS_PHYCInit`（LDO、PLL、OTGPHYC 时钟）；论坛有 PHY 复位超时的踩坑记录 | **中** |
| Q-2 | QMK 加 F7 平台支持 | `mcu_selection.mk` 加 F723 配置块、板级文件、链接脚本 | 低 |
| Q-3 | EEPROM（保存键位/灯效设置） | F723 的 Flash 扇区很大（16/64/128 KB），ChibiOS 是否有 F7 的 Flash 驱动给 QMK 做磨损均衡**待核实**。**硬件上预留一颗 I²C EEPROM（如 24C 系列）**，QMK 原生支持，可以绕开这个问题 | 中 → 加 EEPROM 后低 |
| Q-4 | Cortex-M7 D-Cache 和 DMA 一致性 | SPI DMA 的缓冲区要放在不缓存的内存区，或者手动维护缓存 | 中 |
| Q-5 | HS 描述符 | 设备限定描述符、HS 最大包长；HS 枚举后 bInterval=1 就是 125 µs（8K） | 中 |
| Q-6 | 8K 速率切换 | 参考 Keychron 分支的 `usb_report_rate.c` 做法 | 后期 |

### 0.6 建议：先买开发板，软件和硬件并行开发
买一块 **32F723E-DISCO（ST 官方开发板，板载 USB HS）**，在 PCB 设计和打样期间先做 Q-1 到 Q-5。PCB 回来时固件基本就绪，可以大幅缩短调试周期。开发板原理图也是我们画原理图时的参考。（开发板型号和板载 HS 配置在购买前核实。）

---

> 以下第 1–7 节是 v0.2 的分析过程，保留作为选型记录。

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
