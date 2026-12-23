# WinCC HMI (`KTP1200 Basic PN`) 组态清单（对应 `ADR-0001`）

目标设备：`HMI_1`（`KTP1200 Basic PN`, `6AV2 123-2MB03-0AX0/17.0.0.0`, `1280×800`, `192.168.0.2`），通过 `PN/IE_1` 连接 `PLC_1` (`192.168.0.1`)，在本地 **`WinCC RT Advanced Simulator`** 运行。

> 注：`KTP1200 Basic PN` 是本机已装 `WinCC Basic ES V21.1` 的最高分辨率面板，原生支持 `f(t)` 实时超调趋势视图、二维动态移球动画、在线 PID 调参与离散报警视图；完整持久化 `f(x)` 轨迹尾迹图由配套 60 Hz Web 示波面板互补呈现。

---

## 1. HMI 变量绑定（采集周期设 `100 ms`）

在 `HMI_1 -> HMI 变量 -> 默认变量表` 中绑定以下来自 `PLC_1 -> BallPlateIO_DB` 的变量：
- 控制指令：`Cmd.Enable`, `Cmd.EStop`, `Cmd.FaultReset`, `Cmd.FeedforwardEnable`, `Cmd.UseExternalSensor`, `Cmd.SimResetPulse`, `Cmd.Mode`, `Cmd.ManualSpX_mm`, `Cmd.ManualSpY_mm`
- 在线调参：`Cmd.Kp_X`, `Cmd.Ti_X`, `Cmd.Td_X`, `Cmd.Kp_Y`, `Cmd.Ti_Y`, `Cmd.Td_Y`, `Cmd.TiltLimit_deg`
- 曲线与遥测：`SimSensor.BallX_mm`, `SimSensor.BallY_mm`, `Telemetry.ActiveSpX_mm`, `Telemetry.ActiveSpY_mm`, `Telemetry.ErrNorm_mm`, `Telemetry.SystemState`, `Telemetry.CycleCounter`, `Telemetry.AlarmWord`, `Actuator.PlateTiltCmdX_deg`, `Actuator.PlateTiltCmdY_deg`

---

## 2. 三画面精简布局

### 画面 1：`Main_Board`（根画面 — 2D 实时球板与模式控制台）
1. **400×400 球板图形框**（左侧 `400×400 px` 矩形，`x∈[-200,200], y∈[-200,200]`）：
   - 放一个蓝色圆点表示目标点、一个红色实心圆（`Ø25 px`）表示钢球；
   - **实测避坑（`KTP1200 Basic PN` / WinCC Basic V21.1）**：Basic 面板的图形「移动动画」（`水平/垂直/直接移动`）仅接受整数类型变量（`Int` / `DInt`），直接绑定 `BallPlateIO_DB.SimSensor.BallX_mm` / `BallY_mm`（`Real`）会提示「变量的数据类型无效」。如需在 Basic 面板启用 2D 动画移球，可在不影响 `DB100` 196 B 契约的前提下另建只读辅助 DB（如 `DB101` 输出 `REAL_TO_INT` 像素坐标）或在 HMI 侧用整数镜像变量；当前 2D/3D 连续高精度球轨动画由配套 60 Hz Web 示波面板完整承担。
2. **模式与安全控制区**（右侧）：
   - 按钮组：`IDLE (Mode=0)`、`定点 (Mode=1)`、`画圆 (Mode=2)`、`画方 (Mode=3)`；
   - 开关/按钮：`使能 Enable`、`前馈 FeedforwardEnable`、`急停 EStop`（红）、`故障复位 FaultReset`（黄）；
   - I/O 域：`ManualSpX_mm`、`ManualSpY_mm`、`SystemState`、`ErrNorm_mm`；
   - 底部导航按钮切换 `Main_Board` / `PID_Curves_Tuning` / `Alarms_Diagnostics`。

### 画面 2：`PID_Curves_Tuning`（`f(t)` 超调曲线与在线 PID 调参）
1. **原生 `趋势视图`（`f(t)` 实时曲线，占上方 `1200×430 px`）**：
   - 添加 4 条实时循环趋势（`100 ms` 采样，Y 轴范围 `-150..+150`）：
     1. `ActiveSpX_mm`（虚线青）
     2. `BallX_mm`（实线红 — 直观观测阶跃超调与调节过程）
     3. `ActiveSpY_mm`（虚线灰）
     4. `BallY_mm`（实线橙）
2. **在线调参面板（下方）**：
   - 输入/输出域：`Kp_X`, `Ti_X`, `Td_X`, `Kp_Y`, `Ti_Y`, `Td_Y`, `TiltLimit_deg`；
   - 实时读数：`PlateTiltCmdX_deg`, `PlateTiltCmdY_deg`, `ErrNorm_mm`。

### 画面 3：`Alarms_Diagnostics`（工业离散报警与诊断）
1. 在 `HMI 报警 -> 离散量报警` 中绑定触发变量 `BallPlateIO_DB.Telemetry.AlarmWord`：
   - Bit 0：`急停触发 (FAULT_ESTOP 99)`
   - Bit 1：`小球掉板越界 (FAULT_BALL_OFF 90)`
   - Bit 2：`倾角/舵机超限 (FAULT_TILT_LIMIT 91)`
   - Bit 3：`PID_Compact_X 工艺块报错`
   - Bit 4：`PID_Compact_Y 工艺块报错`
   - Bit 5：`外部传感器异常`
2. 画面放置 **报警视图** + `CycleCounter`、`SystemState`、`ServoActualX_deg`、`ServoActualY_deg` 诊断 I/O 域。
