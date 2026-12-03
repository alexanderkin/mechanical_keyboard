# 60% 机械键盘项目 (Rev A)

60% ANSI 有线机械键盘：GH60 规格 PCB（284.7 × 94.2 mm），装进 GH60 托盘式外壳，配 ZXLAB Wooting 60HE 定位板（GH60 兼容）；MX 热插拔；每键一颗 RGB（北侧）；AT32F408 + USB HS（目标 8K 回报率）。

原理图和 PCB 由作者在 KiCad 中绘制，设计参考见 `docs/09` 起的设计文档。

## 目录结构

```
docs/        工程文档（需求、方案、设计、评审记录、测试报告）
docs/datasheets/  本设计所用器件的数据手册（reference/ 为评估过但未采用的器件）
tools/       辅助脚本：单键 / 全板机械检查、摆放坐标生成、背面空余区域分析、KiCad PCB 数据提取
hardware/placement/  61 键的座子、二极管、灯的摆放坐标（脚本生成）
hardware/    KiCad 工程（原理图、PCB、封装库，作者绘制）
mechanical/  机械数据（GH60 键位坐标、定位板开孔）、单键 / 全板检查结果图、3D 示意渲染（render/，`tools/render3d.py` 生成）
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
