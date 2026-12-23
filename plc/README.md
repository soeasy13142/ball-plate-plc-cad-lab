# `plc/` — 西门子 S7-1500 双轴 `PID_Compact` 控制与 WinCC HMI 工程

本目录存放面向 **Siemens `S7-1500 CPU 1511-1 PN V2.5` (`6ES7 511-1AK01-0AB0/V2.5`)** 与 **`KTP1200 Basic PN` (`1280×800`)** 的完整纯文本 `SCL`/`DB` 源码（**7 份 / 1,211 行**）、TIA Portal V21.1 精简归档 `.zap21`、WinCC 三画面组态清单及 `S7-PLCSIM Advanced V9.0` 在环验收脚本。

## 目录结构

| 路径 | 说明 |
| --- | --- |
| [`src/`](./src/) | 7 份纯文本源码（`1,211` 行）：`BallPlateIO_DB.db`、`Main.scl`、`Cyclic_20ms.scl`、`FB_SafetyFSM.scl`、`FB_TrajectoryGen.scl`、`FB_Kinematics.scl`、`FB_InternalPlant.scl` |
| [`archive/BallPlate_S7_1500.zap21`](./archive/BallPlate_S7_1500.zap21) | TIA Portal V21.1 精简压缩归档（`~994 KB`），含 `PLC_1`（含 2 个原生 `PID_Compact` 工艺对象）与 `HMI_1 (KTP1200 Basic PN)` 三画面 |
| [`wincc-setup-checklist.md`](./wincc-setup-checklist.md) | `KTP1200 Basic PN` 28 个变量绑定与 3 画面（`Main_Board` / `PID_Curves_Tuning` / `Alarms_Diagnostics`）组态清单与实测避坑 |
| [`scripts/probe_a_plcsim_concurrent.py`](./scripts/probe_a_plcsim_concurrent.py) | Phase 0 `Probe-A`：`DB100` S7 RTT、20 ms `PID_Compact` 解算、运行态 `DWeighting` 与 WinCC Simulator 并发隔离探针 |
| [`scripts/verify_plcsim_standalone.py`](./scripts/verify_plcsim_standalone.py) | PLC 内置 `FB_InternalPlant` 独立在环验收脚本（`UseExternalSensor = FALSE`） |

## 源码模块与执行流水线（`OB30 = 20 ms / 50 Hz`）

| 源码文件 | TIA 块类型 | 访问模式 | 行数 | 核心职责 |
| --- | --- | --- | --- | --- |
| [`Main.scl`](./src/Main.scl) | `OB1` | Optimized | `9` | 非实时心跳回显（主控制全在 `OB30` 确定性执行） |
| [`Cyclic_20ms.scl`](./src/Cyclic_20ms.scl) | `OB30` | Optimized | `298` | 8 步定周期调度：显式锁定 `PID_Compact_X/Y` `20 ms` 周期与双极性限幅、叠加加速度前馈、故障斜坡归平（`≤30°/s`） |
| [`FB_SafetyFSM.scl`](./src/FB_SafetyFSM.scl) | `FB` | Optimized | `236` | 3 级故障锁存（`99 > 90 > 91`）、`±150 mm` 迟滞复位窗、`NaN/Inf` 有限值守卫、参数钳位与 6 位 `AlarmWord` |
| [`FB_TrajectoryGen.scl`](./src/FB_TrajectoryGen.scl) | `FB` | Optimized | `300` | `SETPOINT`/`CIRCLE`/`SQUARE` 发生器、双向原点过渡 `HOMING (10)` 零冲击切换 `DWeighting (0↔1)` 与解析前馈加速度 |
| [`FB_Kinematics.scl`](./src/FB_Kinematics.scl) | `FB` | Optimized | `146` | 与 `bridge/kinematics.py` 一致的精确正交 R-S-S 三维球铰逆运动学解算（`±15° → ±39.9°`） |
| [`FB_InternalPlant.scl`](./src/FB_InternalPlant.scl) | `FB` | Optimized | `120` | 内建 4 子步球板模型，仅在 `UseExternalSensor = FALSE` 时用于 PLC 独立自测 |
| [`BallPlateIO_DB.db`](./src/BallPlateIO_DB.db) | `DB100` | **Standard (非优化)** | `102` | `196 B` 固定绝对偏移共享区，支撑 `python-snap7` 分区写与 WinCC 变量直连 |

## 归档同步说明（重要）

> 终审加固阶段在 [`plc/src/`](./src/) 中更新了 4 份纯文本源码（`FB_SafetyFSM.scl`、`FB_TrajectoryGen.scl`、`FB_Kinematics.scl`、`Cyclic_20ms.scl`），补齐了 `CIRCLE/SQUARE → SETPOINT` 反向回零无扰切换、取消 `SimResetPulse` 越权清故障、全输入 `NaN/Inf` 拦截、严格 `Mode ∈ [1..3]` 限制与 `ModeActivate` 交替脉冲，并已在同构离线套件（`32/32 pytest`）中验证通过。
>
> 由于当时遵循单工业 IDE 互斥原则未重新打开 TIA Portal，[`archive/BallPlate_S7_1500.zap21`](./archive/BallPlate_S7_1500.zap21) 为真机 `TC-01 ~ TC-06` 全量通过时的编译归档。下次在 TIA Portal V21.1 恢复该 `.zap21` 时，直接将上述 4 份 `.scl` 文本块重新导入覆盖并编译即可使二进制归档与纯文本源码 100% 同步。

## 在环验证命令

```powershell
# Phase 0 并发与 S7 RTT 探针（PLCSIM Advanced + WinCC Simulator 同时在线）
.\.venv\Scripts\python.exe plc\scripts\probe_a_plcsim_concurrent.py --host 192.168.0.1

# PLC 独立自测（无需外部物理引擎）
.\.venv\Scripts\python.exe plc\scripts\verify_plcsim_standalone.py --host 192.168.0.1
```
