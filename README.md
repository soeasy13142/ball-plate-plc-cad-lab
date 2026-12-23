<div align="center">

# ball-plate-plc-cad-lab

**双自由度球板平衡数字孪生 · 西门子 S7-1500 双原生 `PID_Compact` × SOLIDWORKS 2026 1:1 R-S-S / ADAMS × 60 FPS WebGL 实时闭环工程**

**简体中文** | [English](./README.en.md)

[![Release: v1.0.0](https://img.shields.io/badge/Release-v1.0.0-2ea44f.svg)](./CHANGELOG.md)
[![PLC: Siemens S7-1500 Dual PID_Compact](https://img.shields.io/badge/PLC-Siemens%20TIA%20V21.1%20%7C%20S7--1500%20PID__Compact-009999.svg)](./plc/README.md)
[![CAD & Motion: SOLIDWORKS 2026](https://img.shields.io/badge/CAD%20%26%20Motion-SOLIDWORKS%202026%20%7C%20R--S--S%20%26%20ADAMS-E31837.svg)](./cad/README.md)
[![Co-Sim: PLCSIM Adv ↔ RK4 ↔ SW COM](https://img.shields.io/badge/Co--Sim-PLCSIM%20Adv%20V9%20%E2%86%94%20RK4%20%E2%86%94%20SW%20COM-0A66C2.svg)](./docs/eval/phase2-l2-cosim-and-adams-report.md)
[![Tests: 32/32 pytest](https://img.shields.io/badge/Offline%20Tests-32%2F32%20Passed-brightgreen.svg)](./tests/)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](./LICENSE)

<br />

<img src="./docs/assets/ball_plate_demo.gif" alt="SOLIDWORKS 2026 1:1 双自由度球板平衡装配体画圆与画方实时闭环运动演示" width="88%" />

<sub>SOLIDWORKS 2026 1:1 参数化 R-S-S 球板装配体（11 零件 / 15 实例 / 5 极限位姿 0 干涉）沿 <code>S7-PLCSIM Advanced V9.0</code> 实机录制的画圆（<code>R = 80 mm</code>）与画方（<code>140×140 mm</code>）闭环轨迹同步回放</sub>

</div>

---

## 项目简介

`ball-plate-plc-cad-lab` 是一个围绕**桌面级双自由度球板平衡系统（`400×400 mm` 铝合金平衡板 + 中央真十字万向节 + 双正交旋转舵机 R-S-S 球铰连杆 + `Ø25 mm` AISI 304 钢球）**打造的端到端机电一体化数字孪生在环（HIL）工程仓库。项目完整打通工业自动化从 **Phase 0 边界探针实测 → 机电控制契约冻结 → 西门子 S7-1500 `OB30` 双原生 `PID_Compact` 与 WinCC HMI 编程 → SOLIDWORKS 2026 1:1 参数化零干涉装配 → 200 Hz RK4 非线性物理内核 × PLCSIM Advanced × SW COM × 60 FPS WebGL 实时闭环 → SolidWorks Motion (ADAMS) 短时真物理标定** 的工程全链路。

本项目坚持 **契约驱动（Contract-First）+ 探针先行 ADR 决策 + 实机取证**：所有机械尺寸、R-S-S 连杆参数、非优化 `DB100 (196 B)` 偏移、安全状态机与 `TC-01 ~ TC-07B` 量化验收门控统一收敛至 [`specs/`](./specs/README.md) 唯一真源；同时随仓内置 **11 个轻量 SolidWorks PBR `.glb` 网格（`~810 KB`）** 与 1:1 SCL 同构离线 `MockPLC`，无需安装任何工业软件即可在 30 秒内跑通全套 32 项自动化回归与 60 FPS 浏览器 3D 示波体验。

### 核心实测指标速览（Engineering KPIs）

| 工程维度 | 实机验收指标 | 交付与证据 |
| --- | --- | --- |
| **PLC 双轴原生 `PID_Compact`** | **`1,211 行`** S7-1500 `SCL`/`DB`（7 份源码 + 2 枚原生 `PID_Compact` TO + `KTP1200 Basic PN` 3 画面），TIA Portal V21.1 编译 **`0 Error`**；`OB30 (20 ms / 50 Hz)` 定周期运行，`DB100 (196 B)` S7 RTT **`0.209 ms`**（WinCC 并发 **`0.422 ms`**，零冲突） | [`plc/src/`](./plc/src/) · [`BallPlate_S7_1500.zap21`](./plc/archive/BallPlate_S7_1500.zap21) |
| **1:1 参数化 R-S-S 装配体** | SOLIDWORKS 2026 **11 零件 / 15 实例 / 42 配合**，5 极限位姿 **`0` 干涉**、3D 曲柄角逆解误差 **`0.0000°`**；L2 异步 COM 实测累计 **`1,309` 帧**、均值 **`64.67 ms`（`15.46 FPS`）**、`0` 翻转 | [`cad/models/`](./cad/models/) · [`cad/scripts/`](./cad/scripts/) |
| **L2 真机闭环控制精度** | `PLCSIM Adv + 200 Hz RK4 + SW 2026` 真机闭环 **`TC-01 ~ TC-06` 6/6 全通**：定点超调 **`0.99% / 0.98%`**（`Ts = 1.62 s`）；画圆开前馈 `track_RMSE = 0.779 mm`（**-70%**）、`contour_RMSE = 0.420 mm`（**-83%**）；`+150 mm/s` 冲击外扰 **`1.08 s`** 恢复 | [`sim/verify_l2_cosim.py`](./sim/verify_l2_cosim.py) · [`Phase 2 验收总报告`](./docs/eval/phase2-l2-cosim-and-adams-report.md) |
| **双通道 HMI 与 ADAMS 复验** | 原生 `KTP1200 Basic PN`（`WinCC RT Advanced Simulator`）+ 60 FPS FastAPI / Three.js PBR Web 控制台；`TC-07A` `2.5 s` ADAMS 标定链路与双积分器 $t^2$ 漂移论证 + `TC-07B` 运动学回放 | [`bridge/`](./bridge/README.md) · [`sim/adams_export_and_compare.py`](./sim/adams_export_and_compare.py) |
| **自动化离线回归** | 零工业软件依赖 `pytest` 9 模块（契约、961 点 R-S-S 运动学、`196 B` 编解码、5 ms RK4 物理、同构 `TC-01~06`、终审安全回归、Web API 与 ADAMS 解析）**`32 / 32 PASSED`** | [`tests/`](./tests/) |

---

## 核心软件与工程能力矩阵（Software & Engineering Stack）

| 领域 | 使用软件 / 工具链 | 本项目实操深度与工程产出 | 验证入口 |
| --- | --- | --- | --- |
| **工业 PLC 闭环控制** | **Siemens TIA Portal V21.1**<br>(`S7-1500` `CPU 1511-1 PN`, `SCL`, 原生 `PID_Compact`) | 在 `OB30 (20 ms)` 内驱动两枚原生 `PID_Compact` 工艺对象，显式锁定 `20 ms` 算法周期规避 `1.0 s` 默认暗坑；实现双向原点 `HOMING` 零冲击 `DWeighting (0↔1)` 切换、解析加速度前馈、精确 R-S-S 逆解、3 级故障锁存与全输入 `NaN/Inf` 防护 | [`plc/`](./plc/README.md)<br>[`Cyclic_20ms.scl`](./plc/src/Cyclic_20ms.scl) |
| **PLC 在环实时仿真** | **S7-PLCSIM Advanced V9.0**<br>(Virtual Ethernet · S7 PUT/GET) | 配置 `TCPIPSingleAdapter`（`192.168.0.1`），实现 `SimSensor (72..103)` 严格分区写隔离防双写竞争；200 次 RTT 均值 **`0.209 ms`**，通过全部 `TC-01 ~ TC-06` 真机自动化验收 | [`verify_l2_cosim.py`](./sim/verify_l2_cosim.py)<br>[`probe_a_plcsim_concurrent.py`](./plc/scripts/probe_a_plcsim_concurrent.py) |
| **西门子原生工业 HMI** | **WinCC Basic / RT Advanced V21.1**<br>(`KTP1200 Basic PN` `1280×800`) | 在 TIA 工程中集成 `HMI_1` 三画面（`Main_Board`、`PID_Curves_Tuning`、`Alarms_Diagnostics`）绑定 28 个 `DB100` 变量；在 `WinCC RT Advanced Simulator` 与 `python-snap7` 并发浸泡零冲突（RTT `0.422 ms`） | [`wincc-setup-checklist.md`](./plc/wincc-setup-checklist.md)<br>[`ADR-0001`](./docs/adr/0001-plc-pid-and-wincc-architecture.md) |
| **三维 CAD 与 COM 驱动** | **SOLIDWORKS 2026 SP05.4**<br>(1:1 R-S-S 装配 / Python COM / PBR `.glb`) | 100% Python COM 参数化生成 11 零件 / 15 实例 / 42 配合，一等 `RefPoint` 球铰 + 90° 偏置角驱动彻底消除过零翻转；5 极限位姿 `0` 干涉、`0.0000°` 逆解一致；STA 异步 COM 线程实测 **`15.46 FPS`** | [`cad/`](./cad/README.md)<br>[`build_assembly.py`](./cad/scripts/build_assembly.py) |
| **多体物理复验（ADAMS）** | **SOLIDWORKS Motion (ADAMS)**<br>(`cmotionsw.dll` · 3D 实体接触) | 实测 `cmotionsw.dll` COM 边界并建立 `TC-07A` `2.5 s` 短时真物理接触标定链路（导出数据点马达 CSV + 滚动摩擦自动网格拟合）与双积分器开环 $t^2$ 发散定量论证 | [`adams_export_and_compare.py`](./sim/adams_export_and_compare.py)<br>[`ADR-0002`](./docs/adr/0002-sw-linkage-and-adams-workflow.md) |
| **物理内核与 60 FPS Web 孪生** | **Python 3.11** (`NumPy`, `FastAPI`, `python-snap7`, `pywin32`, `pytest`) + **Three.js PBR** | 自研 `5 ms (200 Hz)` RK4 耦合欧拉-拉格朗日物理内核（含二阶舵机、滚动摩擦、挡边碰撞、可开关噪声/零偏/外扰）+ 1:1 同构 `MockPLC` + 挂载 SW 原生 `.glb` 的 60 FPS Web 3D 示波与调参面板 | [`bridge/`](./bridge/README.md)<br>[`bridge/physics.py`](./bridge/physics.py) |

---

## 工程成果与实机验证展示

### 1. 西门子 S7-1500 `OB30` 双原生 `PID_Compact` 与 WinCC HMI 深度实现

本系统以 **`CPU 1511-1 PN` (`6ES7 511-1AK01-0AB0/V2.5`)** 为工业控制核心，在 TIA Portal V21.1 中编写 **7 份纯文本源码（`1,211 行` `SCL`/`DB`）** 并集成两枚原生 **`PID_Compact` 工艺对象（`PID_Compact_X`、`PID_Compact_Y`）** 及原生 **`KTP1200 Basic PN` HMI 站点**，全部真实控制逻辑在确定性 `20 ms (50 Hz)` 循环中断 `Cyclic_20ms (OB30)` 中单拍闭环完成。

#### 1.1 `OB30 (20 ms)` 确定性控制流水线与程序块清单

```mermaid
flowchart LR
    OB30["Cyclic_20ms (OB30 · 298 行)<br/>确定性 20 ms / 50 Hz 中断"] -->|"1. 传感切换"| PLANT["FB_InternalPlant (120 行)<br/>UseExternalSensor=FALSE 时自测"]
    PLANT -->|"2. 故障锁存 &amp; NaN 守卫"| FSM["FB_SafetyFSM (236 行)<br/>99>90>91 锁存 / 参数钳位 / AlarmWord"]
    FSM -->|"3. 无扰模式轨迹 &amp; 前馈"| TRAJ["FB_TrajectoryGen (300 行)<br/>定点/画圆/画方 + 原点 DWeighting 切换"]
    TRAJ -->|"4. 原生双轴闭环 (20 ms 锁定)"| PID["PID_Compact_X &amp; PID_Compact_Y<br/>TIA 原生工艺对象 (Mode=3, ±15°)"]
    PID -->|"5. + 加速度前馈 / 故障斜坡归平"| KIN["FB_Kinematics (146 行)<br/>精确 3D 正交 R-S-S 逆运动学"]
    KIN -->|"6. 发布执行与遥测"| DB100["BallPlateIO_DB (DB100 · 196 B)<br/>Standard 非优化分区共享区"]
```

| 源码文件 | TIA 块类型 | 访问模式 | 行数 | 核心控制职责与工程要点 |
| --- | --- | --- | --- | --- |
| [`Main.scl`](./plc/src/Main.scl) | `Main [OB1]` | Optimized | `9` | 非实时心跳回显；所有闭环控制严格置于 `OB30` 防扫描周期抖动 |
| [`Cyclic_20ms.scl`](./plc/src/Cyclic_20ms.scl) | `Cyclic_20ms [OB30]` | Optimized | `298` | 8 步定周期编排：强制锁定 `PID_Compact_X/Y` `20 ms` 周期与双极性限幅、交替 `ModeActivate` 脉冲、前馈融合及故障 `≤30°/s` 平滑归平 |
| [`FB_SafetyFSM.scl`](./plc/src/FB_SafetyFSM.scl) | `FB_SafetyFSM` | Optimized | `236` | 3 级故障锁存（`99 > 90 > 91`）、`±150 mm` 迟滞人工复位窗、严禁 `SimResetPulse` 越权清故障、全参数/传感器 `NaN/Inf` 守卫与 6 位 `AlarmWord` |
| [`FB_TrajectoryGen.scl`](./plc/src/FB_TrajectoryGen.scl) | `FB_TrajectoryGen` | Optimized | `300` | `SETPOINT`/`CIRCLE`/`SQUARE` 发生器、双向原点 `HOMING (10)` 实现 `DWeighting (0↔1)` 零冲击切换与解析前馈加速度 `(Ax_ff, Ay_ff)` |
| [`FB_Kinematics.scl`](./plc/src/FB_Kinematics.scl) | `FB_Kinematics` | Optimized | `146` | 精确三维正交 R-S-S 球铰逆运动学解算（与 `bridge/kinematics.py` 数学同构，`±15° → [-39.0°, +39.9°]`） |
| [`FB_InternalPlant.scl`](./plc/src/FB_InternalPlant.scl) | `FB_InternalPlant` | Optimized | `120` | 内建 4 子步球板模型，仅在 `UseExternalSensor = FALSE` 时供脱离外部物理引擎的纯 PLC 独立自测 |
| [`BallPlateIO_DB.db`](./plc/src/BallPlateIO_DB.db) | `BallPlateIO_DB [DB100]` | **Standard (非优化)** | `102` | `196 B` 严格 4 字节对齐共享接口块，支撑 `python-snap7` 分区写与 WinCC 变量直连 |

<table>
  <tr>
    <td width="56%" align="center">
      <img src="./docs/eval/tia_hmi_compile_0_errors.png" alt="TIA Portal V21.1 S7-1500 与 KTP1200 Basic PN 组态及 0 Error 编译实拍" width="100%" /><br />
      <sub><b>TIA Portal V21.1 实机编译闭环</b>：完整呈现 <code>PLC_1 [CPU 1511-1 PN]</code> 与 <code>HMI_1 [KTP1200 Basic PN]</code> 三画面/28 变量组态，底部原生编译实测 <code>错误: 0</code></sub>
    </td>
    <td width="44%" align="center">
      <img src="./docs/eval/wincc_simulator_verified.png" alt="WinCC RT Advanced Simulator KTP1200 Basic PN 与 PLCSIM Advanced 在线联机实拍" width="100%" /><br />
      <sub><b>WinCC RT Advanced Simulator 在线实拍</b>：<code>KTP1200 Basic PN</code> 在线连接 <code>192.168.0.1</code> 实时刷新 <code>CycleCounter (+331333)</code>，与 <code>python-snap7</code> 并发零冲突（RTT <code>0.422 ms</code>）</sub>
    </td>
  </tr>
</table>

---

#### 1.2 8 态安全联锁状态机与四大实战控制工程亮点

```mermaid
stateDiagram-v2
    [*] --> IDLE : 上电 / 人工复位归平 (0°, 0°)
    IDLE --> ACTIVE_SETPOINT : Enable=1 &amp; Mode=1 (DWeighting=0)
    IDLE --> HOMING : Enable=1 &amp; Mode=2/3 且离原点 >1 mm
    IDLE --> ACTIVE_CIRCLE : Enable=1 &amp; Mode=2 (原点起弧, DWeighting=1)
    IDLE --> ACTIVE_SQUARE : Enable=1 &amp; Mode=3 (原点起弧, DWeighting=1)

    ACTIVE_SETPOINT --> HOMING : 切至 CIRCLE / SQUARE (1.0 s 余弦回零)
    HOMING --> ACTIVE_CIRCLE : 抵原点无扰切 c=1 → 1.5 s C1 起弧
    HOMING --> ACTIVE_SQUARE : 抵原点无扰切 c=1 → 1.5 s C1 驶向起点角
    ACTIVE_CIRCLE --> HOMING : 切回 SETPOINT (反向回零无扰切 c=0)
    ACTIVE_SQUARE --> HOMING : 切回 SETPOINT (反向回零无扰切 c=0)
    HOMING --> ACTIVE_SETPOINT : 抵原点切 c=0 → 0.8 s 余弦平滑趋近手动目标

    state "3 级硬安全锁存态（单拍 <=20 ms 抢占，斜坡 <=30°/s 归平）" as FAULT {
        FAULT_ESTOP : 99 急停锁存（最高优先级）
        FAULT_BALL_OFF : 90 掉板越界（|x|>175 或 |y|>175 或 !BallDetected）
        FAULT_TILT_LIMIT : 91 舵机超限 / 传感器 NaN 或故障
    }
    FAULT --> IDLE : 全故障源消除且 |x|,|y|<=150 mm + FaultReset 上升沿
```

- **Phase 0 实机排雷沉淀的四大硬核控制设计**：
  1. **破解西门子 `PID_Compact` 默认 `1.0 s` 周期暗坑（`ADR-0001`）**：`Probe-A` 实测发现即便挂在 `OB30 (20 ms)` 下，`PID_Compact` 默认仍按 `Retain.CtrlParams.Cycle = 1.0 s` 每 50 拍才刷新一次输出；在 `OB30` 首段显式锁定 `CycleTime.EnEstimation := FALSE; CycleTime.Value := 0.02; Retain.CtrlParams.Cycle := 0.02;` 后实现确定性 `50 Hz` 逐拍平滑解算。
  2. **双向原点 `HOMING (10)` 彻底消除 `DWeighting (c = 0 ↔ 1)` 切换微分冲击**：定点阶跃用 `c = 0`（仅对测量值微分，杜绝设定值阶跃微分尖峰），画圆/画方切 `c = 1`（消除速度滞后拖尾）；无论 `SETPOINT → CIRCLE/SQUARE` 还是反向切换，均先以 `1.0 s` $C^1$ 余弦平滑归原点 `(0, 0)`，在 `SP = 0` 处令 $\Delta(c \cdot SP) = 0$ 完成零冲击切换（实测切换单拍跳变 **`0.000°`**）。
  3. **单套基准整定 + 解析加速度前馈**：基于线性化增益 $K_{\text{plant}} = \frac{5}{7}g\frac{\pi}{180} \approx 122.29\text{ mm/s}^2/\text{deg}$，用一套参数（`Kp=0.13, Ti=45 s, Td=0.48 s, a=0.10`）通吃 `TC-01 ~ TC-04`；开启 `FeedforwardEnable` 叠加 $\theta_{\text{ff}} = \text{FFGain} \cdot a_{\text{ref}} / K_{\text{plant}}$ 后，画圆跟踪 RMSE 骤降 **`70%`**（`2.635 → 0.779 mm`）、轮廓 RMSE 骤降 **`83%`**（`2.547 → 0.420 mm`）。
  4. **工业级防呆加固**：3 级故障锁存（`99 > 90 > 91`）严禁 `SimResetPulse` 越权绕过 `±150 mm` 迟滞窗，全部 `Real` 参数与传感器输入均经过 IEEE-754 有限值守卫防止 `NaN/Inf` 穿透至 `PID_Compact` 或逆运动学。

<details>
<summary>展开查看核心 SCL 源码片段 ①：<code>Cyclic_20ms.scl</code> 原生 <code>PID_Compact</code> 20 ms 周期锁定、前馈门控与故障斜坡归平（L137–L249）</summary>

```iecst
// 5. Enforce ADR-0001 20 ms sampling & bipolar limits on native PID_Compact_X/Y
"PID_Compact_X".CycleTime.EnEstimation := FALSE;
"PID_Compact_X".CycleTime.Value := #DT_S;
"PID_Compact_X".Retain.CtrlParams.Cycle := #DT_S;
"PID_Compact_X".Config.InputPerOn := FALSE;
"PID_Compact_X".Config.InputLowerLimit := -250.0;
"PID_Compact_X".Config.InputUpperLimit := 250.0;
"PID_Compact_X".Config.OutputLowerLimit := - #tTiltLim;
"PID_Compact_X".Config.OutputUpperLimit := #tTiltLim;
"PID_Compact_X".Config.InvertControl := FALSE;
"PID_Compact_X".Retain.CtrlParams.Gain := #tKpX;
"PID_Compact_X".Retain.CtrlParams.Ti := #tTiX;
"PID_Compact_X".Retain.CtrlParams.Td := #tTdX;
"PID_Compact_X".Retain.CtrlParams.TdFiltRatio := #tDerivA;
"PID_Compact_X".Retain.CtrlParams.PWeighting := #tPropB;
"PID_Compact_X".Retain.CtrlParams.DWeighting := #tDWeight;

// 6. Combine PID + optional Feedforward (gated on PidState=3 and no PID error) or smoothly ramp to level (<=30 deg/s)
IF (#tModeReq = 3) AND (#tPidStateX = 3) AND (NOT #tPidErrX) AND (#tPidStateY = 3) AND (NOT #tPidErrY) THEN
    IF "BallPlateIO_DB".Cmd.FeedforwardEnable THEN
        #tFfOutX := #tFFGain * #tAxFF / #K_PLANT;
        #tFfOutY := #tFFGain * #tAyFF / #K_PLANT;
    ELSE
        #tFfOutX := 0.0;
        #tFfOutY := 0.0;
    END_IF;
    #tTiltX := LIMIT(MN := - #tTiltLim, IN := #tPidOutX + #tFfOutX, MX := #tTiltLim);
    #tTiltY := LIMIT(MN := - #tTiltLim, IN := #tPidOutY + #tFfOutY, MX := #tTiltLim);
ELSE
    #tDiff := 0.0 - "BallPlateIO_DB".Actuator.PlateTiltCmdX_deg;
    IF ABS(#tDiff) <= #RAMP_STEP THEN
        #tTiltX := 0.0;
    ELSIF #tDiff > 0.0 THEN
        #tTiltX := "BallPlateIO_DB".Actuator.PlateTiltCmdX_deg + #RAMP_STEP;
    ELSE
        #tTiltX := "BallPlateIO_DB".Actuator.PlateTiltCmdX_deg - #RAMP_STEP;
    END_IF;
END_IF;
```
</details>

<details>
<summary>展开查看核心 SCL 源码片段 ②：<code>FB_TrajectoryGen.scl</code> 双向原点零冲击切换与圆轨迹 $C^1$ 起弧解析加速度前馈（L127–L249）</summary>

```iecst
// Bidirectional ADR-0001 zero-bump origin-entry rule for DWeighting 0 <-> 1
IF #Mode <> #sPrevMode THEN
    IF (#Mode = 2) OR (#Mode = 3) THEN
        IF SQRT(SQR(#sSpX) + SQR(#sSpY)) > 1.0 THEN
            #sHomingActive := TRUE;
            #sHomingTargetDW := 1.0;
            #sHomeStartX := #sSpX;
            #sHomeStartY := #sSpY;
        ELSE
            #sDWeight := 1.0;
        END_IF;
    ELSIF #Mode = 1 THEN
        IF (#sDWeight >= 0.5) AND (SQRT(SQR(#sSpX) + SQR(#sSpY)) > 1.0) THEN
            #sHomingActive := TRUE;
            #sHomingTargetDW := 0.0;
            #sSpRampActive := TRUE;
        ELSE
            #sDWeight := 0.0;
        END_IF;
    END_IF;
    #sPrevMode := #Mode;
END_IF;

// Mode 2: Circle with C1 cosine entry ramp + exact analytical acceleration feedforward
IF #sTrajTime <= #ENTRY_RAMP_S THEN
    #tTau := #sTrajTime / #ENTRY_RAMP_S;
    #tS := 0.5 * (1.0 - COS(#PI_VAL * #tTau));
    #tDs := 0.5 * (#PI_VAL / #ENTRY_RAMP_S) * SIN(#PI_VAL * #tTau);
    #tDds := 0.5 * SQR(#PI_VAL / #ENTRY_RAMP_S) * COS(#PI_VAL * #tTau);
    #tRt := #tRad * #tS;
    #tDrt := #tRad * #tDs;
    #tDdrt := #tRad * #tDds;
    #sSpX := #tRt * #tCa;
    #sSpY := #tRt * #tSa;
    #Ax_ff_mm_s2 := (#tDdrt - #tRt * SQR(#tOmega)) * #tCa - 2.0 * #tDrt * #tOmega * #tSa;
    #Ay_ff_mm_s2 := (#tDdrt - #tRt * SQR(#tOmega)) * #tSa + 2.0 * #tDrt * #tOmega * #tCa;
ELSE
    #sSpX := #tRad * #tCa;
    #sSpY := #tRad * #tSa;
    #Ax_ff_mm_s2 := - #tRad * SQR(#tOmega) * #tCa;
    #Ay_ff_mm_s2 := - #tRad * SQR(#tOmega) * #tSa;
END_IF;
```
</details>

---

#### 1.3 `BallPlateIO_DB (DB100, 196 B)` 非优化分区布局与并发写隔离规则

为实现 **`python-snap7` 50 Hz 周期物理注入**与 **`WinCC RT Advanced Simulator` 在线操作**零冲突并发，`BallPlateIO_DB` 采用固定编号 `DB100`、`{ S7_Optimized_Access := 'FALSE' }` 严格 4 字节对齐布局，并执行 **`ADR-0001` 分区写隔离**：

| 分区 | 字节偏移 | 长度 | 写入所有权 | 核心字段 |
| --- | --- | --- | --- | --- |
| **`Cmd`** | `0 .. 71` | `72 B` | 仅 HMI / 显式指令事件写（周期轮询严禁覆盖） | `Enable`, `EStop`, `FaultReset`, `FeedforwardEnable`, `UseExternalSensor`, `Mode (0..3)`, `ManualSpX/Y`, `Circle/Square` 参数, `Kp/Ti/Td` 双轴, `DerivFilterA`, `PropWeightB`, `TiltLimit_deg`, `FFGain` |
| **`SimSensor`** | **`72 .. 103`** | **`32 B`** | **`bridge/plc_client.py` 周期独占写** | `BallDetected`, `SensorStatus`, `BallX/Y_mm`, `BallVx/Vy_mm_s`, `ServoActualX/Y_deg`, `SimHeartbeat` |
| **`Actuator`** | `104 .. 135` | `32 B` | PLC 只写、上位机只读 | `PlateTiltCmdX/Y_deg`, `ServoCmdX/Y_deg`, `PidOutX/Y_deg`, `FfOutX/Y_deg` |
| **`Telemetry`** | `136 .. 195` | `60 B` | PLC 只写、上位机/WinCC 只读 | `SystemState`, `PidStateX/Y`, `ActiveDWeightMode`, `ActiveSpX/Y`, `ErrX/Y/Norm`, `SimTime_s`, `PidErrorBitsX/Y`, `CycleCounter`, `PlateTiltActualX/Y`, `AlarmWord (6 bits)`, `HeartbeatEcho` |

> 完整 7 份纯文本源码、归档同步说明与 WinCC 组态清单详见 [`plc/README.md`](./plc/README.md) 与 [`specs/io-map.md`](./specs/io-map.md)。

---

### 2. SOLIDWORKS 2026 1:1 参数化正交 R-S-S 球铰装配与 ADAMS 物理复验

- **全参数化零干涉建模**：由 [`build_parts.py`](./cad/scripts/build_parts.py) 与 [`build_assembly.py`](./cad/scripts/build_assembly.py) 直接读取 `specs/dimensions.yaml` 自动构建 **11 零件 / 15 实例 / 42 配合**（`420×420×15 mm` 底座、中央立柱与 `±18°` 真十字万向节、`400×400 mm` 严格平面滚球板 `4.1835 kg`、双正交舵机支架/曲柄 `r_c=55 mm`/球头拉杆 `L_rod=100 mm` 及 `Ø25 mm` `AISI 304` 钢球 `0.065450 kg`）。
- **杜绝过零翻转的配合架构（`ADR-0002`）**：全部球铰中心采用一等 `RefPoint` 特征，平板倾角配合使用 `90°` 偏置角（`[75°, 105°]` 永不过零），钢球定位采用 `250 mm` 偏置距离（`[62.5, 437.5] mm` 恒正）；全包络 961 点最小传动角 **`45.4°`**，5 极限位姿 `(0,0)` / `(±15°, ±15°)` **`InterferenceDetectionManager` 检出 `0` 干涉**，SolidWorks 3D 曲柄角与 `bridge/kinematics.py` 解析逆解误差 **`0.0000°`**。

<table>
  <tr>
    <td width="48%" align="center">
      <img src="./docs/eval/sw_assembly_preview.png" alt="SOLIDWORKS 2026 1:1 球板 R-S-S 装配体等轴测渲染" width="100%" /><br />
      <sub><b>1:1 参数化 R-S-S 装配体</b>：半透明平板清晰透视中央真十字万向节与双正交舵机/曲柄/球头拉杆（5 极姿 0 干涉）</sub>
    </td>
    <td width="52%" align="center">
      <img src="./docs/eval/l2_traces/sw_kinematic_storyboard.png" alt="TC-07B SOLIDWORKS 2026 16 秒画圆加画方运动学 8 帧关键帧拼图" width="100%" /><br />
      <sub><b>TC-07B 运动学 8 帧拼图</b>：沿真机录制的 16 s 画圆（8 s）+ 画方（8 s）轨迹自动驱动 SolidWorks 装配体渲染（耗时 <code>4.31 s</code>）</sub>
    </td>
  </tr>
</table>

- **`TC-07A` SolidWorks Motion (ADAMS) 短时真物理标定与双积分器漂移论证**：
  - 针对钢球临界不稳定双积分器特性 $\ddot{x} \approx \frac{5}{7}g\sin\theta_x$，无 PLC 反馈的开环回放误差随时间呈二次方发散（仅 **`0.05°`** 零偏在 `2.5 s` 漂移 `6.19 mm`，到 `6.0 s` 放大至 `17.39 mm`；`0.10°` 零偏在 `6.0 s` 达 `56.6 mm`）。因此采用 **短时 `0..2.5 s` ADAMS 真实接触物理标定滚动阻尼（`TC-07A`）+ 长时 `16 s` 全自动 SW COM 运动学回放（`TC-07B`）** 的严谨工程分工，并由 [`adams_export_and_compare.py`](./sim/adams_export_and_compare.py) 自动导出马达 CSV 与执行 `(viscous_damp, coulomb_mu_r)` 网格拟合标定。

<p align="center">
  <img src="./docs/eval/l2_traces/adams_drift_analysis.png" alt="TC-07A 自由滚落摩擦包络与双积分器开环二次方漂移论证曲线" width="84%" />
  <br />
  <sub><b>TC-07A 物理标定包络与开环漂移论证</b>：左侧为 <code>+3.0°</code> 自由滚落至 <code>+187.5 mm</code> 挡边碰撞反弹摩擦敏感性包络；右侧定量给出双积分器开环回放误差的 $t^2$ 增长边界</sub>
</p>

---

### 3. L2 真机闭环验收（`TC-01 ~ TC-06` 6/6 ALL PASS）与 60 FPS Web PBR 3D 控制台

自动化脚本 [`sim/verify_l2_cosim.py`](./sim/verify_l2_cosim.py) 在真实 **`S7-PLCSIM Advanced V9.0 (192.168.0.1) + 200 Hz RK4 物理内核 + SOLIDWORKS 2026 COM`** 闭环下跑通全部 6 大定量验收工况，完整原始记录归档于 [`l2_cosim_results.json`](./docs/eval/l2_traces/l2_cosim_results.json)：

| 用例编号 | 实测工况与激励 | 真机实测结果（`PLCSIM Adv + RK4 + SW 2026`） | 契约门控 | 判定 |
| --- | --- | --- | --- | --- |
| **TC-01** | 定点斜向阶跃 `(0,0)→(80,60) mm` | `Mp = 0.99% / 0.98%`，`Ts = 1.62 s`，`e_ss = (0.774, 0.577) mm`，`PID State = 3/3`, `Err = 0/0` | `Mp ≤ 10%`, `Ts ≤ 3.0 s`, `\|e_ss\| ≤ 1.0 mm` | **✅ PASS** |
| **TC-02** | 画圆 `R=80 mm, T=8 s`（纯 PID） | `track_RMSE = 2.635 mm`，`contour_RMSE = 2.547 mm`，`max_err = 3.028 mm` | `track ≤ 5.0 mm`, `contour ≤ 5.0 mm` | **✅ PASS** |
| **TC-02** | **画圆 `R=80 mm, T=8 s`（PID + 前馈）** | **`track_RMSE = 0.779 mm (-70%)`**，**`contour_RMSE = 0.420 mm (-83%)`** | `track ≤ 2.5 mm`, `contour ≤ 2.5 mm` | **✅ PASS** |
| **TC-03** | 画方 `140×140 mm, 3 s/边` | 拐角超调 **`7.216 mm`**；直边中段 `track = 0.837 mm`、`contour = 0.620 mm` | 拐角 `≤ 12.0 mm`, 中段 `≤ 3.5 / 3.0 mm` | **✅ PASS** |
| **TC-04** | 脉冲外扰 `+150 mm/s (X)` | 峰值偏移 **`24.635 mm`**（远小于 `175 mm` 掉板线），**`1.08 s`** 恢复稳态（`-0.204 mm`） | 不掉板，恢复 `≤ 3.0 s` | **✅ PASS** |
| **TC-05** | 在线三组 `PID_Compact` 热调参 | 实机超调单调递减：**`欠阻尼 32.30% > 标称 1.01% > 过阻尼 0.87%`**，热切跳变 **`0.000°`** | 明显区分、跳变 `≤ 3.0°`, `Err = 0` | **✅ PASS** |
| **TC-06** | 掉板越界与急停安全联锁 | 越界 `180 mm` 单拍锁存 `90`、提前复位被拒、回中复位返 `IDLE`；急停单拍锁存 `99`、斜坡归平 `0.0°` | 1 拍锁存、平稳归零、未消源拒复位 | **✅ PASS** |
| **性能** | S7 RTT（200 样） &amp; SW COM（1,309 帧） | S7 RTT 均值 **`0.209 ms`**（P95 `0.338 ms`）；SW COM 均值 **`64.67 ms`（`15.46 FPS`）**、`0` 翻转 | RTT `< 5 ms`, SW `≥ 4 FPS` | **✅ PASS** |

<p align="center">
  <img src="./docs/eval/l2_traces/web_hmi_live.png" alt="60 FPS FastAPI Three.js PBR Web 3D 控制台与实时 f(x)/f(t) 示波器实拍" width="96%" />
  <br />
  <sub><b>60 FPS Web PBR 3D 与实时示波控制台实拍</b>：左侧直接加载 11 个 SolidWorks 原生导出 <code>.glb</code> 网格；中部实时绘制 <code>f(x)</code> 二维轨迹与 <code>f(t)</code> 波形；顶部遥测显示 <code>CIRCLE (30)</code>、<code>S7 RTT = 0.23 ms</code>、<code>PID X/Y = S3/S3 (E:0|0)</code>；右侧集成在线 PID 调参、前馈开关、噪声/零偏/外扰注入与急停复位</sub>
</p>

<table>
  <tr>
    <td width="50%" align="center">
      <img src="./docs/eval/l2_traces/step_overshoot.png" alt="TC-01 定点斜向阶跃位置响应与倾角控制量实测曲线" width="100%" /><br />
      <sub><b>TC-01 定点阶跃</b>：<code>Mp = 0.99% / 0.98%</code>，<code>Ts = 1.62 s</code>，稳态误差 <code>(0.77, 0.58) mm</code></sub>
    </td>
    <td width="50%" align="center">
      <img src="./docs/eval/l2_traces/circle_ff_comparison.png" alt="TC-02 画圆轨迹纯 PID 与 PID 加前馈对比曲线" width="100%" /><br />
      <sub><b>TC-02 画圆前馈对比</b>：开启解析加速度前馈后 <code>track_RMSE</code> 降 <code>70%</code>、<code>contour_RMSE</code> 降 <code>83%</code></sub>
    </td>
  </tr>
  <tr>
    <td width="50%" align="center">
      <img src="./docs/eval/l2_traces/square_tracking.png" alt="TC-03 140x140 mm 画方轨迹跟踪实测曲线" width="100%" /><br />
      <sub><b>TC-03 画方跟踪</b>：拐角外扩 <code>7.22 mm</code>（门控 <code>≤12 mm</code>），直边中段轮廓误差仅 <code>0.62 mm</code></sub>
    </td>
    <td width="50%" align="center">
      <img src="./docs/eval/l2_traces/disturbance_and_tuning.png" alt="TC-04 脉冲外扰恢复与 TC-05 在线三组 PID 调参对比曲线" width="100%" /><br />
      <sub><b>TC-04 外扰恢复 &amp; TC-05 在线调参</b>：<code>+150 mm/s</code> 冲击 <code>1.08 s</code> 回稳；三组 PID 参数超调严格单调递减</sub>
    </td>
  </tr>
</table>

---

## 30 秒离线快速体验（无需安装任何工业软件）

本仓库内置与 S7-1500 `OB30` + 双 `PID_Compact` **1:1 逻辑同构**的离线 `MockPLC` 及 **11 个 SolidWorks 原生 PBR `.glb` 网格（`~810 KB`）**，任意安装 Python 3.11+ 的机器 30 秒即可跑通全部回归测试与 60 FPS 浏览器 3D 交互：

```powershell
# 1. 创建虚拟环境并安装依赖（推荐 Python 3.11 / 3.12）
python -m venv .venv
.venv\Scripts\pip.exe install -r requirements.txt

# 2. 运行全套 32 项离线自动化回归测试（契约 + 运动学 + DB100 + 物理 + 同构 TC-01~06 + 安全回归 + Web API）
.venv\Scripts\python.exe -m pytest -v tests/

# 3. 启动离线 60 FPS Web PBR 3D + 实时示波控制台（浏览器打开 http://127.0.0.1:8765/）
.venv\Scripts\python.exe bridge\run_l2.py --backend mock --port 8765
```

<details>
<summary>展开查看真机 L2 联调、CAD 重建与 ADAMS 复验命令（需本机安装 PLCSIM Advanced V9.0 / SOLIDWORKS 2026）</summary>

```powershell
# A. 真机完整 L2 实时闭环（S7-PLCSIM Advanced 192.168.0.1 + SOLIDWORKS 2026 COM + Web HMI）
.venv\Scripts\python.exe bridge\run_l2.py --backend plcsim --host 192.168.0.1 --sw --port 8765

# B. 一键复现真机 TC-01 ~ TC-06 自动化闭环验收（输出曲线与 JSON 至 docs/eval/l2_traces/）
.venv\Scripts\python.exe sim\verify_l2_cosim.py --host 192.168.0.1 --sw

# C. 复现 Phase 0 S7 RTT 与 WinCC 并发探针 / PLC 内置对象自测
.venv\Scripts\python.exe plc\scripts\probe_a_plcsim_concurrent.py --host 192.168.0.1
.venv\Scripts\python.exe plc\scripts\verify_plcsim_standalone.py --host 192.168.0.1

# D. 复现 1:1 CAD 参数化零件、零干涉装配、.glb 导出与 48 帧 Hero GIF 渲染
.venv\Scripts\python.exe cad\scripts\build_parts.py
.venv\Scripts\python.exe cad\scripts\build_assembly.py
.venv\Scripts\python.exe cad\scripts\export_meshes.py
.venv\Scripts\python.exe cad\scripts\render_long_trajectory.py --hero-gif --frames 48

# E. TC-07A ADAMS 2.5 s 马达 CSV 导出与实测滚动摩擦自动标定
.venv\Scripts\python.exe sim\adams_export_and_compare.py export
.venv\Scripts\python.exe sim\adams_export_and_compare.py compare --adams-csv <adams_csv> --scenario free_roll
```

详细桌面软件版本、TIA 外部工作目录约定与 MCP 配置见 [`docs/environment.md`](./docs/environment.md) 与 [`.mcp.json.example`](./.mcp.json.example)。
</details>

---

## 工程方法论：契约驱动 + 探针先行 ADR + 双引擎混合闭环

```mermaid
flowchart TD
    Specs["specs/ 唯一机电与控制契约 v1.0.0<br/>(dimensions / io-map 196B / state-machine / control-spec)"]
    Specs --> PLC["plc/ 西门子 S7-1500 (TIA V21.1)<br/>OB30 双原生 PID_Compact + KTP1200 WinCC"]
    Specs --> CAD["cad/ SOLIDWORKS 2026 1:1 R-S-S<br/>11 零件 / 15 实例 · 5 极姿 0 干涉 · PBR .glb"]
    PLC -->|"S7 分区写 DB100 (72..103)<br/>50 Hz · 0.209 ms RTT"| Bridge["bridge/ 实时数字孪生核心<br/>200 Hz RK4 拉格朗日物理 + FastAPI + 60 FPS Three.js"]
    CAD -->|"独立 STA COM 线程<br/>15.46 FPS · 零阻塞物理环"| Bridge
    Bridge -->|"2.5 s 舵机角 CSV"| ADAMS["sim/ &amp; SolidWorks Motion (ADAMS)<br/>TC-07A 3D 接触标定 + TC-07B 运动学渲染"]
    Bridge --> Tests["tests/ 离线全量回归<br/>32/32 pytest PASSED"]
```

- **Phase 0 探针先行消除隐藏风险**：在全量写代码前先用 `Probe-A` 与 `Probe-B` 实测抓出 `PID_Compact` `1.0 s` 默认周期、运行态 `DWeighting` 冲击、WinCC 许可边界与 `cmotionsw.dll` COM 能力极限，全部固化为可追溯的 [`ADR-0001`](./docs/adr/0001-plc-pid-and-wincc-architecture.md) 与 [`ADR-0002`](./docs/adr/0002-sw-linkage-and-adams-workflow.md)。
- **硬实时与渲染完全解耦**：`5 ms (200 Hz)` 物理积分与 `20 ms (50 Hz)` PLC 通信独立闭环，慢速 SolidWorks COM（`15.46 FPS`）通过 `latest-frame-wins` 独立 STA 线程消费最新位姿，永不拖慢控制周期；浏览器 3D 侧借助轻量 `.glb` 稳跑 60 FPS。
- **跨工具规范治理**：根目录提供 [`AGENTS.md`](./AGENTS.md)、[`GIT.md`](./GIT.md)、[`CONTRIBUTING.md`](./CONTRIBUTING.md) 与 [`.mcp.json.example`](./.mcp.json.example)，确保多人与多 AI Agent 协作可审计、可复现。

---

## 目录导航

| 目录 / 文件 | 职责与核心内容 |
| --- | --- |
| [`specs/`](./specs/README.md) | 冻结版 `v1.0.0` 唯一机电/控制契约（`dimensions.yaml`、`io-map.md`、`state-machine.md`、`control-spec.md`） |
| [`plc/`](./plc/README.md) | S7-1500 7 份纯文本源码（`1,211 行`）、`BallPlate_S7_1500.zap21` 归档、`KTP1200` 组态清单与 PLCSIM 探针/验收脚本 |
| [`cad/`](./cad/README.md) | SOLIDWORKS 2026 1:1 装配体（11 `.SLDPRT` + 1 `.SLDASM`）、11 个轻量 PBR `.glb`、参数化建模/零干涉/渲染脚本 |
| [`bridge/`](./bridge/README.md) | `5 ms` RK4 物理引擎、R-S-S 运动学、`196 B` 编解码、同构 `MockPLC`、分区写 S7 客户端、STA COM 驱动与 60 FPS Web 控制台 |
| [`sim/`](./sim/README.md) &amp; [`tests/`](./tests/) | `TC-01 ~ TC-06` 真机闭环验收脚本、`TC-07A` ADAMS 标定工具与 32 项离线 `pytest` 回归套件 |
| [`docs/`](./docs/environment.md) | [`系统设计规格`](./docs/2026-12-22-ball-plate-design.md)、[`运行环境`](./docs/environment.md)、[`ADR 决策`](./docs/adr/README.md)、[`实测报告与轨迹证据`](./docs/eval/README.md) 及 [`docs/assets/`](./docs/assets/) |

---

## 阶段进展与后续规划（Roadmap）

| 阶段 | 范围 | 状态与关键交付 |
| --- | --- | --- |
| **Phase 0** | 双平台边界探针与架构锁定 | ✅ 已完成 — `Probe-A`（`PID_Compact` + WinCC 并发）与 `Probe-B`（R-S-S 配合 + Motion COM），落地 `ADR-0001` / `ADR-0002` |
| **Phase 1** | **L1 契约冻结与双端成型** | ✅ 已完成 — `specs/` 冻结 + S7-1500 双原生 `PID_Compact` &amp; `KTP1200`（`0 Error`）+ 1:1 15 实例 0 干涉装配体与 PBR `.glb` |
| **Phase 2** | **L2 实时联调、Web 3D 与 ADAMS 复验** | ✅ 已完成 — `TC-01 ~ TC-06` 6/6 真机闭环通过（`15.46 FPS` SW / `0.209 ms` RTT）、60 FPS Web HMI、`TC-07A/B` 与 32/32 离线回归 |
| **Phase 3** | **进阶控制与硬件扩展（规划中）** | 🔜 后续规划 — 8 字李萨如轨迹、万向节/支架 SOLIDWORKS Simulation 静力学 FEA 及真实视觉+舵机硬件在环接入 |

---

## 系列关联项目（Related Projects）

本项目与同系列工业数字孪生开源仓库共享契约优先与 AI Agent / MCP 自动化工程范式：

- **[`elevator-plc-cad-lab`](https://github.com/soeasy13142/elevator-plc-cad-lab)** — 五层全集选客梯（800 kg / 1:1 比例）：西门子 S7-1500 `SCL`（1,410 行 / `TC-01~16`）× SOLIDWORKS 2026 21 实例装配 &amp; Simulation 静力学 FEA 优化 × 实时联合仿真。

---

## 许可证

本项目基于 [MIT License](./LICENSE) 开源，版本里程碑详见 [`CHANGELOG.md`](./CHANGELOG.md)。
