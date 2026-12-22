# ADR-0001：S7-1500 `PID_Compact` 定周期架构、`DWeighting` 无扰切换与 WinCC HMI 选型

- **状态**：已验证（待 Phase 0 Gate 用户确认）
- **日期**：2026-12-22
- **依据**：[`phase0-probe-a-plc-wincc.md`](../eval/phase0-probe-a-plc-wincc.md)

---

## 1. 背景与决策问题
Phase 0 `Probe-A` 需锁定以下三项直接决定 Phase 1 PLC 与 HMI 实现的事实：
1. 原生 `PID_Compact` 工艺对象的创建路径与 `20 ms` 逐周期实时解算配置；
2. 模式自适应微分权重 `DWeighting (c = 0 ↔ 1)` 在运行态的无扰切换机制；
3. 本机已安装 WinCC 工程版/运行时版下，原生西门子 HMI 的面板选型与 `f(x)`/`f(t)` 曲线分工。

---

## 2. 决策内容

### 决策 A：原生 `PID_Compact` GUI 创建 + `OB30 (20 ms)` 显式采样周期锁定
- 维持原生优先原则，在 TIA GUI 的 `PLC_1 -> 工艺对象` 中创建 `PID_Compact_X` 与 `PID_Compact_Y`（约 30 秒），其余全部 SCL（`OB1`、`OB30`、`FB_SafetyFSM`、`FB_TrajectoryGen`、`FB_Kinematics`、`FB_InternalPlant`、`DB100`）均通过 `tia-portal` MCP 全自动写入与编译。
- **`OB30` 强制配置**：每个周期显式锁定以下参数，彻底规避默认 `1.0 s` 采样周期与 `[0, 100]` 单极性限幅暗坑：
  - `CycleTime.EnEstimation := FALSE; CycleTime.Value := 0.02; Retain.CtrlParams.Cycle := 0.02;`
  - `Config.InputPerOn := FALSE; Config.InputLowerLimit := -250.0; Config.InputUpperLimit := 250.0;`
  - `Config.OutputLowerLimit := -TiltLimit_deg; Config.OutputUpperLimit := +TiltLimit_deg;`
  - `Config.InvertControl := FALSE;`（不使用不存在的 `Config.OutputPerOn` 成员）。

### 决策 B：`DWeighting (c = 0 ↔ 1)` 零冲击原点过渡策略
- Probe-A 证实 `PID_Compact` 在 `State = 3` 自动态支持实时写入 `Retain.CtrlParams.DWeighting` 且 `ErrorBits = 0`，但在 `SP ≠ 0` 处直接突变 `c` 会造成 `c·SP` 微分阶跃。
- 因此 `FB_TrajectoryGen` 采用**零冲击模式过渡状态**：
  - `SETPOINT` / `IDLE` / 扰动恢复模式保持 `DWeighting = 0.0`（彻底杜绝手动阶跃微分冲击）；
  - 切入 `CIRCLE` 或 `SQUARE` 时：若当前 `|SpX| > 1.0` 或 `|SpY| > 1.0`，先保持 `DWeighting = 0.0` 以 `1.0 s` $C^1$ 余弦平滑回中心 `(0, 0)`；到达 `(0, 0)` 瞬间无扰切换 `DWeighting := 1.0`（`Δ(c·SP) = 0.0`），再用 `1.5 s` $C^1$ 平滑包络起弧/驶向起点角，然后进入稳态画圆/画方循环（并叠加解析加速度前馈 `Ax_ff / K_plant`）；
  - 从 `CIRCLE` / `SQUARE` 切回 `SETPOINT` 时，先复位 `DWeighting := 0.0`（在目标回零或切手动目标瞬间仅按反馈微分，无设定值冲击）。

### 决策 C：原生 WinCC 面板锁定 **`KTP1200 Basic PN`**（配合 `WinCC RT Advanced Simulator`）+ Web 面板互补 `f(x)` 二维轨迹
- 实测本机仅装 `WinCC Basic ES V21.1` + `WinCC Unified ES V21.1` + `WinCC RT Advanced Simulator`（未装 `WinCC Comfort/Advanced ES` 与 `WinCC Unified PC Runtime`）。
- 因此 TIA 工程内原生 HMI 锁定 **`KTP1200 Basic PN`（`6AV2 123-2MB03-0AX0/17.0.0.0`，`1280×800` PROFINET）**，直接在本机 **`WinCC RT Advanced Simulator`** 中实机运行，与 `python-snap7` 并发实测 RTT **`0.422 ms`**、零冲突。
- **双通道画面分工**：
  - **`KTP1200 Basic PN`（WinCC RT Advanced Simulator 原生 3 画面）**：
    1. `Main_Board`：400×400 平板实时二维坐标图（用动态 XY 移动动画实时显示目标点与小球当前位置）+ 模式切换（`IDLE/SETPOINT/CIRCLE/SQUARE`）+ 前馈开关 + 急停/复位；
    2. `PID_Curves_Tuning`：原生 **`f(t)` 实时趋势视图**（叠加 `ActiveSpX/BallX`、`ActiveSpY/BallY` 超调与调节过程曲线 + `PlateTiltCmdX/Y`）+ `Kp/Ti/Td/TiltLimit` 在线调参 I/O 域；
    3. `Alarms_Diagnostics`：离散报警视图（绑定 `Telemetry.AlarmWord.0..5`）+ 循环计数/舵机遥测。
  - **配套 Web 示波与 3D 面板**：提供 `KTP Basic` 控件集不含的高刷 **`f(x)` 完整二维历史轨迹叠图（画圆/画方目标线 vs 实际滚球轨迹尾迹）**、60 FPS Three.js 3D 视图、噪声/零偏/外力脉冲扰动注入与自动化 KPI 报表。

### 决策 D：严格 `DB100` 字节分区隔离防双写竞争
- 任何周期性 L2 桥接轮询**严禁整块回写 `DB100`**，只允许对 `SimSensor`（字节 `72..103`，`32 B`）执行周期写入；`Cmd`（字节 `0..71`，`72 B`）仅在用户经 Web/脚本显式下发指令时写入，从而与 `WinCC RT Advanced Simulator` 并发零冲突。
