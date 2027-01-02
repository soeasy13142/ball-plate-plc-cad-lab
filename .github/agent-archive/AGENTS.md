# AGENTS.md — ball-plate-plc-cad-lab 多 Agent 工程总控宪章

本文件是 `ball-plate-plc-cad-lab` 面向所有 AI 编码代理（Antigravity、Claude Code、Codex、Cursor 等）的**唯一通用规范真源**。

## 核心工作原则

1. **不确定先问，事实自己查**：遇到需求模糊、工程取舍（尺寸、控制律变更、覆盖已有 CAD/PLC 工程文件或跨阶段切换）时，先通过交互式选项向用户确认；纯事实查证（读文件、只读命令、只读查询）直接执行。
2. **契约优先（Contract-First）**：[`specs/`](./specs/README.md) 是机械尺寸、R-S-S 连杆参数、`DB100`（`196 B`）偏移、安全状态机与 `TC-01 ~ TC-07B` 验收门控的唯一真源。PLC 程序、SolidWorks 装配体与联调桥接层均从 `specs/` 派生；改动跨领域参数时先更新 `specs/`，再同步下游实现。
3. **阶段门控（Phase Gate）**：
   - **Phase 0（双探针验证）**：实测 `PLCSIM Advanced V9.0 + OB30 PID_Compact + WinCC RT Advanced Simulator` 并发隔离（`Probe-A`）与 `SolidWorks 2026 R-S-S 配合 + cmotionsw.dll` 边界（`Probe-B`），固化为 `ADR-0001` 与 `ADR-0002`。
   - **Phase 1（L1 机电双闭环）**：冻结 `specs/` 契约；产出 `0 Error / 0 Warning` 的 S7-1500 `OB30` 双原生 `PID_Compact` 程序 + `KTP1200 Basic PN` 三画面工程，以及 11 零件 / 15 实例 / 5 极限位姿 `0` 干涉的 SolidWorks 装配体。
   - **Phase 2（L2 实时联调与 ADAMS 物理复验）**：打通 `200 Hz RK4 物理引擎 ↔ 50 Hz S7-PLCSIM Advanced (DB100 分区写) ↔ 异步 SolidWorks COM + 60 FPS Three.js Web HMI`，跑通 `TC-01 ~ TC-06` 真机闭环验收与 `TC-07A/B` ADAMS 短时标定/长时渲染。
   - **Phase 3（可选扩展）**：8 字李萨如轨迹、SolidWorks Simulation 关键件 FEA 或真机硬件在环扩展（按需演进，不破坏已冻结的 `DB100` 196 B 布局）。
4. **实测取证**：声称编译通过、0 干涉、闭环指标达标或离线回归全绿前，必须以工具的实时输出作为依据。

## 工业软件安全与 MCP 边界

本仓库为**纯项目仓库**，不内置外部 MCP Server 源码或大体积 IDE 解压目录。

| 领域 | 对应 MCP Server | 工程边界与安全规则 |
| --- | --- | --- |
| 西门子 PLC / WinCC | `tia-portal` | 仅处理 TIA Portal 工程；修改块代码、编译或保存前确认目标工程与备份状态；TIA 解压工程置于仓库外，入库仅保留 `plc/src/*.scl|*.db` 与精简 `plc/archive/*.zap21`。 |
| SolidWorks CAD / Motion | `solidworks` | 仅处理 `.SLDPRT` / `.SLDASM` 建模与 Motion 校验；覆盖已有模型前确认；所有球铰使用一等 `RefPoint` 与 90° 偏置角配合避免过零翻转。 |

- **单 IDE 互斥规则**：同一时间仅由一个 Agent 操作同一个工业桌面 IDE 实例；运行 `S7-PLCSIM Advanced` 闭环测试时避免同时让 TIA Portal 处于未保存编辑态。
- **`DB100` 分区写硬约束（`ADR-0001`）**：任何周期性 L2 轮询只写 `SimSensor`（字节 `72..103`），严禁整块回写 `Cmd`（`0..71`），以保障 `WinCC RT Advanced Simulator` 与 Web HMI 并发零冲突。

## 按需查阅指针

- **提交代码与二进制资产规则**：[`GIT.md`](./GIT.md)
- **机械尺寸、I/O 映射、状态机与验收门控**：[`specs/README.md`](./specs/README.md)
- **本机环境与 MCP 配置**：[`docs/environment.md`](./docs/environment.md)
- **架构决策记录**：[`docs/adr/README.md`](./docs/adr/README.md)
- **阶段实测验收报告**：[`docs/eval/README.md`](./docs/eval/README.md)
