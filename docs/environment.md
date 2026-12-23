# 运行环境与外部 MCP 工具链说明

本仓库为**纯项目仓库**，不包含任何外部 MCP Server 的源码、虚拟环境或 TIA 解压编译目录。若仅需体验 **60 FPS Web PBR 3D 数字孪生与离线全量回归（`32/32 pytest`）**，只需 **Python 3.11+**，无需安装任何工业软件。

## 1. 离线运行环境（零工业软件依赖）

- **操作系统**：Windows / Linux / macOS（离线模式跨平台可用）
- **Python**：推荐 CPython **3.11 / 3.12 x64**
  ```powershell
  python -m venv .venv
  .venv\Scripts\pip.exe install -r requirements.txt
  # 或使用 uv：
  uv venv --python 3.11 .venv
  uv pip install --python .venv\Scripts\python.exe -r requirements.txt
  ```
- 仓库已内置 11 个轻量 SolidWorks 导出 PBR 网格（`cad/exports/*.glb`，合计约 `810 KB`），执行 `python bridge/run_l2.py --backend mock` 即可在浏览器直接体验真实 3D 模型与实时示波器。

## 2. 真机 L2 联调桌面软件环境（Windows x64）

复现 `PLCSIM Advanced ↔ SolidWorks 2026 ↔ WinCC` 全真机闭环时，本机需满足：

- **操作系统**：Windows 10 / 11 x64，桌面保持解锁且无模态弹窗；操作桌面 IDE 时遵循单 IDE 互斥规则。
- **西门子 PLC 与 HMI（详见 [`ADR-0001`](./adr/0001-plc-pid-and-wincc-architecture.md)）**：
  - `TIA Portal V21.1`（`STEP 7 Professional` + `WinCC Basic ES V21.1`）
  - 目标控制器：`S7-1500` `CPU 1511-1 PN V2.5`（`6ES7 511-1AK01-0AB0/V2.5`），IP `192.168.0.1`
  - 在线 PLC 仿真器：**`S7-PLCSIM Advanced V9.0`**（`TCPIPSingleAdapter` 虚拟网卡，IP `192.168.0.1`，允许 S7 PUT/GET 与仿真支持）
  - 原生工业 HMI：`KTP1200 Basic PN`（`6AV2 123-2MB03-0AX0/17.0.0.0`, `1280×800`, `192.168.0.2`），运行于 **`WinCC Runtime Advanced Simulator V21.1`**
  - TIA 本地解压目录置于仓库外（如 `<WORKSPACE_DIR>\ball-plate-tia-workspace\`），从仓库 `plc/archive/BallPlate_S7_1500.zap21` 恢复即可。
- **三维 CAD 与 Motion（详见 [`ADR-0002`](./adr/0002-sw-linkage-and-adams-workflow.md)）**：
  - `SOLIDWORKS 2026 SP05.4`（国标模板 `gb_part.prtdot` / `gb_assembly.asmdot`）
  - `SOLIDWORKS Motion` 插件（`cmotionsw.dll`，用于 `TC-07A` 短时 2.5 s 3D 实体接触 ADAMS 标定）
  - 通过环境变量 `BALL_PLATE_SW_PROBE_DIR` 可自定义 Phase 0 探针输出目录（默认位于仓库上级目录 `../ball-plate-phase0-probes/probe-b`）。

## 3. 外部 MCP Server 接入（可选 AI 辅助开发）

参考根目录 [`.mcp.json.example`](../.mcp.json.example)，将占位符替换为本机绝对路径后注册为 `stdio` MCP Server：

| MCP 名称 | 职责范围 | 实战注意事项 |
| --- | --- | --- |
| `solidworks` | SolidWorks 参数化建图、装配、零干涉校验与 COM Python 执行 | 遵循 `cad/scripts/sw_common.py` 中沉淀的 `pywin32` 晚绑定规则（一等 `RefPoint`、`AddMate5` 15 参、`ActivateModelTab` 退出 Motion 锁定）。 |
| `tia-portal` | TIA Portal 工程读写、SCL/DB 块导入导出、网络组态与原生编译检查 | 原生 `PID_Compact` 工艺对象与 WinCC Basic 画面控件需按 `plc/wincc-setup-checklist.md` 在 GUI 中完成最小组态，其余 SCL/DB 与编译均全自动闭环。 |
