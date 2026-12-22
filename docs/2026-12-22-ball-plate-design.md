# 双自由度球板平衡系统（2-DOF Ball-and-Plate Balancing System）工程设计规格书

- **日期**：2026-12-22
- **子项目目录**：`projects/ball-plate/`（与既有五层电梯项目在同仓库并存，完全目录隔离）
- **状态**：已完成独立盲审修正，待用户评审批准（批准后进入 `writing-plans` 生成可执行任务清单）

---

## 1. 项目意图与工程定位

构建一套完整、可复现、可量化验收的**双自由度球板平衡数字孪生在环（HIL）工程系统**，覆盖机械参数化 CAD、ADAMS 真实多体接触物理验证、西门子 S7-1500 原生工艺块定周期控制、WinCC 工业上位监控与自动化闭环测试报告：

- **机械与物理真源（SolidWorks 2026 SP05.4 + SolidWorks Motion）**：构建 `400×400 mm` 桌面级球板平台（平板 + 中央真十字万向节 + 两套正交旋转舵机/伺服曲柄摇杆 R-S-S 球铰连杆 + `Ø25 mm` 钢球），既支持实时 COM 异步驱动与导出 `.glb` 供 60 FPS WebGL 渲染，又将 PLC 闭环采集的真实舵机角时序回灌 SolidWorks Motion（ADAMS）在真实重力、3D 实体接触、滚动摩擦与转动惯量场中完成交叉物理复验与渲染输出。
- **工业控制真源（TIA Portal V21.1 + S7-1500 + PLCSIM Advanced V9.0）**：在 `CPU 1511-1 PN V2.5` 的 `20 ms` 循环中断组织块 `OB30` 中调用西门子原生 `PID_Compact` 工艺对象实现 X/Y 双闭环位置镇定与轨迹跟踪（内建定点/画圆/画方轨迹发生器、可切换轨迹加速度前馈、精确 R-S-S 逆运动学与安全联锁状态机），实现 `0 Error / 0 Warning` 编译并实跑于 `S7-PLCSIM Advanced V9.0`。
- **双通道上位监控（WinCC RT Advanced V21.1 + 轻量 Web 示波与验收面板）**：在 TIA 工程中集成 `WinCC RT Advanced`（本机 Simulator 实跑）实时绘制 `f(x)` 二维目标/实测轨迹图与 `f(t)` 超调曲线并支持在线调参；配套高频 Web 面板提供 60 FPS Three.js 3D 视图、毫秒级曲线录波、外力扰动注入及一键自动化 KPI 验收报告生成。

---

## 2. 目标、非目标与反目标

### 目标（Goals）
1. **契约优先**：`projects/ball-plate/specs/` 作为机械尺寸、质量惯量、`DB100` 字节偏移、控制状态机与验收 KPI 的唯一真源。
2. **Phase 0 先行探针**：正式全量实施前，先用最小探针实测验证本机两项关键边界（`PLCSIM Advanced V9.0 + 原生 PID_Compact + WinCC RT Advanced Simulator` 并发连通性；`SolidWorks Motion` 3D 实体接触与数据点马达 COM 能力），结果沉淀至 ADR 后再冻结契约。
3. **机械零干涉与精度**：1:1 桌面级参数化 SolidWorks 装配体，在 `[-15°, +15°] × [-15°, +15°]` 工作包络关键角位下 `InterferenceDetectionManager` 检出 **0 干涉**，并直接提取真实质量与转动惯量回写 `specs/`。
4. **PLC 0-Error 原生控制**：S7-1500 `OB30 (20 ms)` 内运行两个原生 `PID_Compact` 工艺对象（模式自适应微分权重：`SETPOINT`/扰动 `c = 0`，平滑轨迹 `c = 1`）+ 可切换加速度前馈 + 内建轨迹发生器 + 安全状态机，编译 `0 Error / 0 Warning`。
5. **量化闭环验收达标**：在实时拉格朗日非线性物理引擎（`5 ms` RK4 子步进）与 `PLCSIM Advanced` 闭环下，全面通过定点、阶跃超调、画圆、画方、外力脉冲扰动、在线调参及安全保护自动化验收；并用 `2–3 s` 短时 ADAMS 真物理场标定滚动阻尼与验证误差，配合运动学配合渲染长时画圆/画方动画。

### 非目标（Non-Goals）
- 不对接真实物理硬件（无实机舵机控制器/工业相机/电阻屏硬件驱动，但 `DB100` 保留清晰 `SimSensor` / `Actuator` 边界）。
- 不做 8 字李萨如轨迹与 SolidWorks Simulation (FEA) 静力学分析（留作后续可选扩展）。
- 不修改现有五层电梯项目（根目录 `cad/`、`plc/`、`bridge/`、`specs/`、`sim/`、`tests/` 保持原样不破坏）。
- 不使用 MATLAB/Simulink（本机未安装）或 WinCC Unified PC Runtime（本机仅装 ES 组态版，无 Unified RT）。

### 反目标（Anti-Goals，出现即判定失败）
- 严禁将 TIA Portal 解压工程目录或大体积编译缓存提交进 Git 仓库（仅入库纯文本 `.scl`/`.db` 源码与压缩 `.zap21` 归档）。
- 严禁用自写假 PID 替代西门子原生 `PID_Compact` 工艺对象（除非经用户明确书面同意降级）。
- 严禁在平板滚动工作面上雕刻任何可能干扰 ADAMS 3D 接触连续性的凹槽；参考圆/方标线仅使用零厚度外观贴图或外框刻度。
- 严禁让慢速 SolidWorks COM 帧率（`5–10 FPS`）阻塞 `5 ms` 物理步进与 `20 ms` PLC 实时闭环线程。

---

## 3. 本机实测环境约束（不可违背前提）

| 维度 | 本机已核实事实 | 对设计的硬约束 |
| --- | --- | --- |
| **工作区与仓库** | `elevator-plc-cad-lab` 的 `ball_plate_balancing_system` worktree | 所有新文件统一置于 `projects/ball-plate/`；TIA 解压工程置于仓库外同级目录（如 `<PARENT_DIR>\ball-plate-tia-workspace\`）。 |
| **CAD / Motion** | `SOLIDWORKS 2026 SP05.4` + `cmotionsw.dll`；中文国标模板 `gb_part.prtdot` / `gb_assembly.asmdot` | SW Motion (ADAMS) 是离线整段求解器，不提供实时步进闭环 COM API；COM `EditRebuild3` 约 `70–220 ms/帧`，必须置于独立异步低频线程。遵循既沉淀的 10 条 `pywin32` 晚绑定避坑规则。 |
| **PLC / 仿真** | `TIA Portal V21.1` + `S7-PLCSIM Advanced V9.0`（`192.168.0.1`，实测 S7 RTT `~0.28 ms`） | CPU 锁定 `S7-1500 CPU 1511-1 PN V2.5`（`OrderNumber:6ES7 511-1AK01-0AB0/V2.5`）；操作桌面 IDE 期间遵循单 IDE 互斥原则。 |
| **WinCC HMI** | 已装 **`WinCC Runtime Advanced V21.1 + Simulator`**；WinCC Unified 无 PC Runtime | 原生 HMI 锁定 `WinCC RT Advanced`（支持 `f(x)` 与 `f(t)` 控件并可在本地 Simulator 实跑）。 |
| **MCP / COM 自动化边界** | `tia-portal` MCP 不支持建 WinCC Advanced 画面且原生 `PID_Compact` TO 可能需 GUI 创建；`cmotionsw.dll` 对 3D 接触与 CSV 马达的 COM 写入能力待 `Probe-B` 核验 | 统一采用**原生优先 + 极简引导协同**：先用 Phase 0 探测自动化极限，确需 GUI 点击之处（建 `PID_Compact` TO / 放 WinCC 趋势控件 / 导入 ADAMS CSV 与求解）给精确分步清单请用户操作，其余全自动。 |
| **网格导出与 Git 约束** | 根 `.gitignore` 忽略 `*.glb` / `*.stl` 可重建网格 | `cad/exports/` 仅本地通过脚本一键生成供 WebGL 3D 加载，不提交二进制网格入库，仅入库 `.SLDPRT` / `.SLDASM` 源模型。 |
| **Python 运行时** | `uv` + Python 3.11 `.venv`（与 `solidworks` MCP 运行时兼容 `pywin32` / `python-snap7`） | 球板子项目复用或自建 Python 3.11 虚拟环境，避免系统 Python 3.15 缺少预编译 wheel。 |

---

## 4. 方案比选与最终拍板（Approaches）

在三轮架构评审中，围绕核心瓶颈对以下方案做了取舍：

### 4.1 物理引擎与 SolidWorks Motion 联动方案
- **备选 1（弃用）—— 纯离线解耦**：SW Motion 仅跑预设倾角仿真，PLC 用内部数学对象自测。缺点：无法展示真实跨软件在环闭环。
- **备选 2（弃用）—— 实时阶段引入 MuJoCo/PyBullet 网格引擎**：虽然具备通用 3D 接触，但增加了重型外部物理依赖及网格导出/调参维护成本，且与 SolidWorks Motion (ADAMS) 存在两套重叠碰撞接触参数。
- **最终选定 —— 双引擎混合真物理闭环**：
  1. **L2 实时在环**：自研轻量高精度 `5 ms`（`200 Hz`）RK4 拉格朗日非线性球板物理内核（从 SW 提取真实钢球质量/惯量与连杆尺寸），经 `python-snap7` 与 `PLCSIM Advanced (OB30 20 ms)` 实时闭环；同时由独立异步线程驱动 SolidWorks 2026 COM（`5–10 FPS`）与 WebGL Three.js（`60 FPS`，加载 SW 原生导出 `.glb`）。
  2. **离线高保真物理复验与长时渲染**：以 `2–3 s` 短时窗（自由倾斜滚落 + 闭环阶跃起始段舵机角时序）导入 **SolidWorks Motion (ADAMS)** 在真实重力、3D 实体接触与滚动摩擦场中标定摩擦参数并做定量对比（`TC-07A`）；对 `12–16 s` 长时画圆/画方闭环录波则通过 SolidWorks 运动学配合输出完整演示动画（`TC-07B`）。

### 4.2 机械构型与控制结构方案
- **机械构型**：弃用直线推杆方案与紧凑 `300 mm` 方案，选定 **`400×400 mm` 标准桌面级 + 中央真十字万向节 + 两套正交旋转舵机曲柄摇杆（R-S-S 球铰连杆）+ `Ø25 mm` 钢球**，连杆几何运动最直观、机械增益匹配佳且避免直线副卡滞。
- **PLC 控制结构**：弃用 4-TO 串级控制（组态复杂度翻倍）与全局 `c = 0`（会在画圆/画方时引入约 `31 mm` 速度拖尾滞后），选定 **双轴单环原生 `PID_Compact`（X/Y 各 1 个 TO，`OB30 = 20 ms`）+ 模式自适应微分权重（`SETPOINT`/扰动用 `c = 0` 防阶跃冲击，`CIRCLE`/`SQUARE` 平滑轨迹切 `c = 1` 消除速度滞后）+ 一键可切换轨迹加速度前馈**，兼顾无冲击阶跃响应与高精度时间/轮廓双跟踪。
- **HMI 方案**：选定 **`WinCC RT Advanced` 本地仿真为主（`f(x)` + `f(t)` 曲线与在线调参）+ 配套轻量 Web 示波/3D/自动验收面板**，既满足原生西门子工业 HMI 要求，又具备 60 FPS 3D 与全自动 KPI 报告能力。

---

## 5. 机电系统详细设计

### 5.1 统一坐标系与符号约定（消除 CAD/PLC 极性错配）

- **SolidWorks 3D 坐标系**（遵循既定右手系，`+Y` 竖直向上，底座底面 `Y_sw = 0`）：
  - 中央十字万向节旋转中心位于 `(0, 180.0, 0) mm`；
  - 水平参考面为 `(X_sw, Z_sw)`。
- **平板 / PLC / WinCC 二维坐标系 `(x, y)`**（俯视平板，与 SolidWorks `Top Plane` 映射完全一致）：
  - `+x`（向右）对应 `+X_sw`；
  - `+y`（向上）对应 `-Z_sw`。
- **平板倾角正方向约定（保证双轴正增益）**：
  - `θ_x > 0`：平板 `+x` 侧下倾（绕 `+Z_sw` 旋转 `-θ_x`），重力沿 `+x` 方向加速小球（`a_x ≈ +(5/7) g sin(θ_x)`）；
  - `θ_y > 0`：平板 `+y` 侧（即 `-Z_sw` 侧）下倾（绕 `+X_sw` 旋转 `-θ_y`），重力沿 `+y` 方向加速小球（`a_y ≈ +(5/7) g sin(θ_y)`）；
  - 结果：`PID_Compact_X` 与 `PID_Compact_Y` 均为**正向控制逻辑（`InvertControlLogic = FALSE`）**。

### 5.2 机械关键尺寸与运动学参数（`specs/dimensions.yaml` 基准）

| 部件 / 参数 | 设计值 | 工程校验说明 |
| --- | --- | --- |
| 底座板 (`BasePlate`) | `420 × 420 × 15 mm`（阳极氧化深灰铝） | 底面 `Y_sw = 0`，顶面 `Y_sw = 15 mm` |
| 中央立柱与真十字万向节 | 十字轴中心 `Y_pivot = 180.0 mm`，紧凑十字轴销径 `Ø8 mm`、跨度 `32 mm`（下叉耳最高点 `+8 mm`） | 机械自由倾角 `±18°`，无绕 `Y_sw` 自转自由度；即便在 `±18°` 双轴复合极端倾角下，板底距下叉耳净空仍 `> 9.5 mm` |
| 平衡平板 (`BalancePlate`) | 有效滚球区 `400 × 400 mm`（`±200 mm`），板厚 `8 mm`，外缘防掉挡边宽 `8 mm`、高 `12 mm`（外廓 `416 × 416 mm`） | 板底 `Y = 204.0 mm`（距万向节中心 `+24.0 mm`），上表面 `Y_plate_top = 212.0 mm`（枢轴到滚面偏置 `h_p = 32.0 mm`，纳入动力学模型）；滚动面严格平面无凹槽；软件掉板保护区 `\|x\| > 175 mm` 或 `\|y\| > 175 mm`，物理内壁碰撞边界 `±187.5 mm` |
| 钢球 (`SteelBall`) | `Ø25.0 mm`（`R_b = 12.5 mm`），AISI 304/铬钢（`ρ = 7850 kg/m³`，`m_b ≈ 64.2 g`） | 实心球纯滚动惯量系数 `5/7 ≈ 0.7143`，建模后从 SW `GetMassProperties` 校验 |
| 正交旋转伺服/舵机安装 | X 轴舵机轴心 `(X_sw=80, Y_sw=80, Z_sw=0)`；Y 轴舵机轴心 `(X_sw=0, Y_sw=80, Z_sw=-80)` | 轴心距底座顶面 `65 mm`，最大下摆 `-39.9°` 时摇臂外缘仍距底座顶面 `> 23 mm`，全程零碰撞 |
| 曲柄摇杆 R-S-S 连杆 | 平板下球铰半径 `L_a = 135.0 mm`（悬置支架使球铰中心与万向节中心共面 `Y_joint = 180.0 mm`）；舵机摇臂长 `r_c = 55.0 mm`；球头拉杆中心距 `L_rod = 100.0 mm` | 全包络 `[-15°, +15°] × [-15°, +15°]` 961 点实算校验：双轴舵机转角 **`[-39.0°, +39.9°]`**（远小于 `±60°` 限幅）、最小曲柄-连杆传动角 **`45.4°`**（无死点奇异）、连杆最大竖向偏角仅 **`6.8°`** |

**精确 R-S-S 逆运动学（在 PLC `FB_Kinematics` 与 Python 物理内核双端一致实现）**：
给定目标平板倾角 `(θ_x, θ_y)`（欧拉旋转矩阵 $R_x(-\theta_y) R_z(-\theta_x)$），计算两处平板球铰在世界系中的坐标 $\mathbf{p}_{\text{joint},i} = \mathbf{p}_{\text{pivot}} + R(\theta_x, \theta_y)\,\mathbf{r}_{i,\text{local}}$，解析求解圆弧轨迹 $\mathbf{p}_{\text{crank},i}(\beta_i)$ 与球面 $\|\mathbf{p}_{\text{joint},i} - \mathbf{p}_{\text{crank},i}(\beta_i)\| = L_{\text{rod}}$ 的闭合交点，得到无奇异的舵机转角指令 `(β_x, β_y)`（软件限幅 `±60°`）。

### 5.3 实时非线性物理引擎与非理想项设计

- **核心动力学（`5 ms` 固定步长 RK4）**：
  - 采用完整耦合拉格朗日滚动球板方程（含纯滚动等效加速度 $\frac{5}{7}g\sin\theta$、向心/科氏耦合项 $-x\dot{\theta}_x^2 - y\dot{\theta}_x\dot{\theta}_y$、粘性滚动阻尼与光滑库仑滚动摩擦、板面挡边恢复系数碰撞 `e = 0.4`）；
  - **默认启用的工程写实非理想项**：
    1. 舵机二阶动态响应（`ω_n = 35 rad/s, ζ = 0.8`）与角速度限幅（`±300°/s`），经精确前向运动学反算实际平板倾角 `(θ_x_act, θ_y_act)`；
    2. 钢-铝滚动阻力与粘性阻尼（可与 ADAMS 摩擦参数标定对齐）；
  - **面板可一键开关的教学/抗扰非理想项**：
    1. 位置传感器测量噪声开关（高斯/均匀抖动 `±0.3 mm`，演示 `PID_Compact` 微分滤波系数 `a` 的抑噪价值）；
    2. 机械安装静态零偏开关（`±0.2°` 静态倾斜偏置，演示 `PID_Compact` 积分项 `Ti` 消除稳态误差的价值）；
    3. 外力脉冲扰动注入按钮（可选方向与幅值，默认向小球叠加 `+150 mm/s` 瞬时速度脉冲）。

### 5.4 S7-1500 PLC 程序架构与 `DB100` 通信契约

- **目标硬件**：`CPU 1511-1 PN` (`6ES7 511-1AK01-0AB0/V2.5`)，IP `192.168.0.1`。
- **统一非优化接口块 `BallPlateIO_DB`（`DB100`，`{ S7_Optimized_Access := 'FALSE' }`）**：
  - `Cmd` 区：运行模式（`0=IDLE, 1=SETPOINT, 2=CIRCLE, 3=SQUARE`）、启停使能、急停、故障复位、前馈开关、手动目标 `(ManualSpX_mm, ManualSpY_mm)`、圆轨迹参数（`CircleRadius_mm`, `CirclePeriod_s`）、方轨迹参数（`SquareSide_mm`, `SquareEdgeTime_s`）、在线调参参数（`Kp/Ti/Td` 双轴 + `TiltLimit_deg` + `TuningApplyPulse`）；
  - `SimSensor` 区：`BallX_mm`, `BallY_mm`, `BallVx_mm_s`, `BallVy_mm_s`, `BallDetected`, `ServoActualX_deg`, `ServoActualY_deg`, `SimHeartbeat`；
  - `Actuator` 区：`PlateTiltCmdX_deg`, `PlateTiltCmdY_deg`, `ServoCmdX_deg`, `ServoCmdY_deg`, `PidOutX_deg`, `PidOutY_deg`, `FfOutX_deg`, `FfOutY_deg`；
  - `Telemetry` 区：`SystemState`（`0=IDLE, 10=HOMING, 20=SETPOINT, 30=CIRCLE, 40=SQUARE, 90=FAULT_BALL_OFF, 91=FAULT_TILT_LIMIT, 99=FAULT_ESTOP`）、`ActiveSpX_mm`, `ActiveSpY_mm`, `ErrX_mm`, `ErrY_mm`, `ErrNorm_mm`, `PidStateX/Y`, `PidErrorBitsX/Y`, `CycleCounter`, `SimTime_s`。
- **块组织与 `OB30 (20 ms)` 执行链**：
  1. `OB1 (Main, SCL)`：上电初始化、非实时心跳/参数边界合法性钳位；
  2. `OB30 (Cyclic_20ms, SCL, CyclicInterrupt 20000 µs)` 严格按序执行：
     - `FB_SafetyFSM`：监测急停、掉板（`!BallDetected` 或 `|x|>175` 或 `|y|>175`）、倾角超限，异常时立即切入安全状态并以受控斜坡归平 `(0°, 0°)`；
     - `FB_TrajectoryGen`：按 `20 ms` 精确离散时间生成定点阶跃、圆轨迹（平滑起弧与连续加速度）、方轨迹（带角点平滑或分段匀速）的目标坐标 `(ActiveSpX, ActiveSpY)` 及解析前馈加速度 `(Ax_ff, Ay_ff)`；
     - 原生 **`PID_Compact_X`** 与 **`PID_Compact_Y`** 工艺对象：工作在自动模式（`Mode = 3`），输出量程 `[-15.0°, +15.0°]`，**模式自适应微分权重 `c`**（`SETPOINT` / 扰动模式 `DWeighting = 0.0` 防阶跃冲击，`CIRCLE` / `SQUARE` 平滑轨迹模式切至 `DWeighting = 1.0` 消除速度滞后；`Probe-A` 实测 `DWeighting` 运行态无扰切换，若 `PID_Compact` 限制自动态修改 `DWeighting`，则在模式切换周期通过受控过渡或自动降级为 `c=0` + 速度/加速度复合前馈兜底）；经 `20 ms` 离散仿真验证的基准整定值：**`Gain = 0.12 deg/mm`, `Ti = 35.0–40.0 s`, `Td = 0.50 s`, 微分滤波系数 `a = 0.10`, 比例加权 `b = 1.0`**；支持从 `DB100.Cmd` 安全写入并触发热更新；
     - `FB_Kinematics`：叠加 `PidOut + (FeedforwardEnable ? FfOut : 0)`，限幅至 `±TiltLimit_deg`，执行 R-S-S 逆运动学输出 `(ServoCmdX_deg, ServoCmdY_deg)`。

### 5.5 WinCC RT Advanced 与 Web 示波/3D 面板架构

- **WinCC RT Advanced（TIA 工程内原生站点，本机 Simulator 实跑）**：
  - 画面 1 `Main_Trajectory`：`f(x)` 函数趋势视图（实时叠加目标轨迹 `(ActiveSpX, ActiveSpY)` 与小球实测坐标 `(BallX, BallY)`）+ 运行模式切换 + 前馈开关 + 急停/复位；
  - 画面 2 `PID_Curves_Tuning`：`f(t)` 实时趋势视图（`ActiveSpX/BallX`、`ActiveSpY/BallY` 超调与调节过程曲线 + `PlateTiltCmdX/Y` 输出曲线）+ `Kp / Ti / Td / TiltLimit` 在线调参输入框与应用按钮；
  - 画面 3 `Alarms_Diagnostics`：工业报警视图（急停、掉板、倾角超限、`PID_Compact` 报错）与循环计数/舵机遥测。
- **配套轻量 Web 示波与自动化验收面板（FastAPI + WebSocket/SSE + Three.js + Canvas 示波器）**：
  - 直连 L2 桥接引擎，提供 60 FPS 3D 视图（加载 SW 导出 `.glb` 分件，实时同步平板倾角、曲柄摇杆与钢球滚动）、高速 `f(x)`/`f(t)` 实时曲线、传感器噪声/零偏/外力扰动一键注入、实时计算 `Mp / Ts / e_ss / RMSE` 与 CSV/报告导出。
- **异步 SolidWorks COM 线程**：
  - 独立低频队列消费最新 `(θ_x, θ_y, β_x, β_y, BallX, BallY)`，在模型页签调用 `EditRebuild3`（5–10 FPS）驱动 SolidWorks 2026 真实装配体视口，与 `5 ms` 物理线程完全解耦。

---

## 6. 量化验收 KPI 门控（`specs/control-spec.md` 基准）

| 验收工况 | 激励 / 参数 | 硬性达标门槛 |
| --- | --- | --- |
| **TC-01 定点镇定与单轴/斜向阶跃** | `(0, 0) → (80, 0) mm` 与 `(0, 0) → (80, 60) mm` | 超调量 `Mp ≤ 10%`；2% 调节时间 `Ts ≤ 3.0 s`；稳态误差 `\|e_ss\| ≤ 1.0 mm` |
| **TC-02 圆形轨迹跟踪** | `R = 80 mm`, `T = 8.0 s`（纯 PID vs PID+前馈双测，取第 2 圈稳态） | **时间跟踪误差 `ErrNorm` RMSE** 与 **几何径向轮廓误差 `\|\sqrt{x^2+y^2}-R\|` RMSE** 双达标：`≤ 5.0 mm`（纯 PID）；`≤ 2.5 mm`（开加速度前馈） |
| **TC-03 方形轨迹跟踪** | 边长 `140 mm`（`±70 mm`），每边 `3.0 s`（取稳态完整一圈） | 拐角最大外扩超调 `≤ 12.0 mm`；边中段**时间跟踪误差**与**垂直轮廓误差**均 `≤ 3.5 mm`（其中轮廓误差 `≤ 3.0 mm`） |
| **TC-04 外力脉冲扰动恢复** | 中心稳态下注入 `+150 mm/s` 瞬时速度扰动 | 小球不触发掉板保护（`\|x\|, \|y\| < 175 mm`），`≤ 3.0 s` 内恢复至 `±1.5 mm` 稳态 |
| **TC-05 在线 PID 调参验证** | 运行中经 HMI/DB100 切换欠阻尼 / 标准 / 过阻尼参数组 | 参数即时生效且无控制输出跳变/发散，超调量呈现预期单调变化 |
| **TC-06 安全联锁与故障复位** | 模拟急停、越界掉板（`>175 mm`）、倾角超限 | 1 个 `OB30` 周期内锁存故障态并归平，故障消除+人工复位后无冲击恢复 `IDLE` |
| **TC-07A ADAMS 短时真物理标定（2–3 s）** | 将 `2–3 s` 自由滚落与闭环阶跃起始段舵机角时序导入 SW Motion（真实重力 + 3D 实体接触 + 滚动摩擦） | 无穿透/报错完成求解，完成 Python 物理内核与 ADAMS 滚动阻尼参数标定，输出短时轨迹对比误差图并记录开环双积分器长时漂移特性（COM 受限时启用分步 GUI 协同清单） |
| **TC-07B 长时轨迹运动学动画渲染** | 对 `12–16 s` 全程画圆/画方闭环记录驱动 SolidWorks 装配体运动学配合 | 输出无干涉、高清完整的平板+连杆+钢球画圆/画方演示动画 |

---

## 7. 分阶段路线图与目录结构

### 子项目目录规划
```text
projects/ball-plate/
├── docs/
│   ├── 2026-12-22-ball-plate-design.md   # 本设计规格书
│   ├── adr/                               # Phase 0 探针结论与架构决策
│   └── eval/                              # Phase 0 探针报告、L2 闭环验收与 ADAMS 对比报告
├── specs/
│   ├── dimensions.yaml                    # 唯一机械尺寸/质量惯量/配合驱动名真源
│   ├── io-map.md                          # DB100 逐字节/位偏移契约
│   ├── state-machine.md                   # 安全/模式状态机与联锁真源
│   └── control-spec.md                    # OB30/PID_Compact 参数与 KPI 门控真源
├── cad/
│   ├── scripts/                           # SolidWorks 2026 参数化建模、装配、干涉与 Motion 回灌脚本
│   ├── models/                            # .SLDPRT / .SLDASM 零件与装配体
│   └── exports/                           # 原生导出 .glb / 分件 .STL（供 WebGL 3D）
├── plc/
│   ├── src/                               # TIA 导出的纯文本 .scl / .db 源码
│   ├── archive/                           # 精简压缩归档 .zap21
│   └── scripts/                           # PLCSIM Advanced 闭环回归验收脚本
├── bridge/
│   ├── physics.py                         # 5 ms RK4 拉格朗日非线性球板物理引擎 + 舵机模型
│   ├── kinematics.py                      # R-S-S 精确正/逆运动学
│   ├── protocol.py                        # DB100 严格字节编解码
│   ├── plc_client.py                      # python-snap7 / Mock 双后端
│   ├── sw_driver.py                       # 异步 SolidWorks COM 实时驱动
│   ├── engine.py                          # 主闭环调度与指标统计
│   └── web/                               # FastAPI + Three.js 60 FPS + 高速示波与验收面板
├── sim/                                   # 端到端自动验收脚本 & ADAMS 轨迹导入/对比脚本
└── tests/                                 # 离线 pytest 单元测试（物理/运动学/协议/Mock闭环/Web API）
```

### 阶段门控（遵循根 `AGENTS.md`）
- **Phase 0（快速双探针）**：
  - `Probe-A`（TIA/PLC/WinCC）：验证 `PLCSIM Advanced V9.0 + OB30 原生 PID_Compact` 实机解算、`DWeighting (c=0↔1)` 运行态切换行为、`WinCC RT Advanced Simulator` 与 `python-snap7` 并发访问 `DB100` 无冲突、以及 `PID_Compact` Openness/GUI 最小协同路径。
  - `Probe-B`（SolidWorks/Motion）：验证 R-S-S 球铰连杆配合求解稳定性与 `EditRebuild3` 帧率，以及 `SolidWorks Motion (cmotionsw.dll)` 3D 实体接触（钢球-平板）+ 数据点旋转马达导入与坐标导出的 COM 自动化边界。
- **Phase 1（L1 契约冻结与双端独立成型）**：
  - 冻结 `specs/` 全部 4 份契约；
  - 产出 1:1 参数化 SolidWorks 零件/装配体（0 干涉）+ `.glb` 导出；
  - 产出 S7-1500 `OB30 + 2×PID_Compact + 轨迹/安全/运动学` 完整工程（0 Error/0 Warning）与 `WinCC RT Advanced` 三画面组态。
- **Phase 2（L2 实时在环闭环 + ADAMS 复验 + 全量报告）**：
  - 完成 `bridge/`（`5 ms` 物理内核、S7 客户端、异步 SW COM、60 FPS Web 面板）与全量离线 `pytest`；
  - 运行 `PLCSIM Advanced + WinCC RT Advanced Simulator + SolidWorks + Web` 真机闭环验收 `TC-01 ~ TC-06`；
  - 运行 `TC-07A`（`2–3 s` 短时 ADAMS 真实重力/接触/滚动摩擦标定对比）与 `TC-07B`（`12–16 s` 长时画圆/画方运动学动画渲染），生成完整验收报告与演示素材。

---

## 8. 留给实施阶段决定的工程细节（Left to Builder）
- 零件具体视觉倒角、螺钉/安装孔美学细节与材质外观配色（须满足 0 干涉与平板滚动面绝对平面）；
- Web 前端 UI 视觉样式、图表配色与布局微调（须确保 `f(x)`/`f(t)` 曲线清晰无截断与实时 KPI 读数可读）；
- `PID_Compact` 精确细调增益值与方轨迹角点平滑过渡时间（须在 `TC-01 ~ TC-06` 门控范围内收敛）；
- `DB100` 具体内部字节对齐填充（须严格按 4 字节对齐并在 `specs/io-map.md` 与 `tests/test_protocol.py` 双端锁定）。
