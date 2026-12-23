# `docs/adr/` — 架构决策记录（Architecture Decision Records）

本目录沉淀项目在 Phase 0 实机探针验证后锁定的核心架构决策，每条决策均附对应实测依据与工程后果分析。

| 编号 | 决策主题 | 核心拍板结论 | 实测依据 |
| --- | --- | --- | --- |
| [`ADR-0001`](./0001-plc-pid-and-wincc-architecture.md) | S7-1500 `PID_Compact` 定周期架构、`DWeighting` 无扰切换与 WinCC HMI 选型 | 锁定 `OB30 = 20 ms` 显式写入 `PID_Compact` 周期避免默认 `1.0 s` 暗坑；通过 `HOMING (10)` 原点过渡实现 `DWeighting (0↔1)` 零冲击切换；锁定 `KTP1200 Basic PN`（`WinCC RT Advanced Simulator`）+ Web 60 FPS 互补分工；强制 `DB100` `SimSensor (72..103)` 分区写隔离 | [`Probe-A 报告`](../eval/phase0-probe-a-plc-wincc.md) |
| [`ADR-0002`](./0002-sw-linkage-and-adams-workflow.md) | SolidWorks 2026 R-S-S 球铰驱动策略与 ADAMS 物理复验工作流 | 全部球铰采用一等 `RefPoint` + 90° 偏置角驱动（双 R-S-S 连杆自动随动、零翻转、`15+ FPS`）；`TC-07A` 采用“脚本导出 CSV + 极简 Motion GUI 清单 + 脚本拟合标定”，`TC-07B` 采用全自动 COM 模型页签渲染 | [`Probe-B 报告`](../eval/phase0-probe-b-sw-motion.md) |
