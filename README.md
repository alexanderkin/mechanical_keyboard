# 60% 机械键盘项目 (Rev A)

60% ANSI 有线机械键盘：PCB 外形同 Wooting 60HE v2，装进 Alumaze60 结构的镂空铝壳；MX 热插拔（南向）；每键一颗 RGB（南侧）；AT32F408 + USB HS（目标 8K 回报率）。

原理图和 PCB 由作者在 KiCad 中绘制，设计参考见 `docs/09` 起的设计文档。

## 目录结构

```
docs/        工程文档（需求、方案、设计、评审记录、测试报告）
docs/datasheets/  AT32F408 数据手册、参考手册、勘误手册
tools/       辅助脚本（STEP 解析、单键封装检查）
hardware/    KiCad 工程（原理图、PCB、封装库，作者绘制）
mechanical/  定位板、外壳相关 DXF/STEP
firmware/    QMK 键盘定义 & 自研固件
production/  Gerber、BOM、坐标文件（按版本存放）
```

## 进度

| 阶段 | 状态 |
|---|---|
| 0. 需求定义 | ✅ PRD v1.0 |
| 1. 方案设计 | ✅ 评审有条件通过（`docs/08_方案设计评审记录.md`） |
| 2. 原理图 | 🟡 设计文档编写中（`docs/09` 起） |
| 3. PCB | ⬜ |
| 4. 结构/定位板 | ⬜ |
| 5. 打样 | ⬜ |
| 6. 固件 (QMK) | ⬜ |
| 7. 测试验证 | ⬜ |
| 8. 自研固件 | ⬜ |
