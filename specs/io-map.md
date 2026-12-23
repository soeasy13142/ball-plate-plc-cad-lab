# projects/ball-plate/specs/io-map.md — S7-1500 `BallPlateIO_DB` (`DB100`) 196 字节数据契约

- **状态**：`v1.0.0` 已冻结（`Probe-A` 在 TIA Portal V21.1 + `PLCSIM Advanced V9.0` 实测编译 `0 Error / 0 Warning` 并验证）
- **数据块**：`BallPlateIO_DB`（固定编号 **`DB100`**，`{ S7_Optimized_Access := 'FALSE' }`，`NON_RETAIN`，总长 **`196` 字节**）
- **大端字节序**：Siemens S7 Big-Endian；所有 `Real` / `DInt` / `DWord` 严格落在 4 字节对齐偏移，所有 `Int` / `Word` 落在 2 字节对齐偏移。
- **并发写入隔离规则（`ADR-0001`）**：
  - `bridge/plc_client.py` 周期性闭环步进 **只写 `SimSensor`（字节 `72..103`，`32 B`）**，严禁覆盖 `Cmd`（`0..71`）；
  - `Cmd`（字节 `0..71`，`72 B`）仅在用户经 WinCC / Web / 测试脚本下发显式指令时写入；
  - `Actuator`（`104..135`）与 `Telemetry`（`136..195`）为 PLC 只写、上位机只读区。

---

## 1. `Cmd` 区（字节 `0..71`，共 `72 B`，上位机 / HMI / 测试脚本写入）

| 偏移 | 符号路径 | 数据类型 | 默认值 | 合法范围 / 含义 |
| --- | --- | --- | --- | --- |
| `0.0` | `Cmd.Enable` | `Bool` | `FALSE` | `TRUE` 启动双轴 `PID_Compact` 自动闭环 |
| `0.1` | `Cmd.EStop` | `Bool` | `FALSE` | `TRUE` 立即锁存 `FAULT_ESTOP (99)` 并受控归平 |
| `0.2` | `Cmd.FaultReset` | `Bool` | `FALSE` | 上升沿在故障源消除后复位故障锁存回 `IDLE` |
| `0.3` | `Cmd.FeedforwardEnable` | `Bool` | `FALSE` | `TRUE` 叠加解析轨迹加速度前馈 `Ax_ff / K_plant` |
| `0.4` | `Cmd.TuningApplyPulse` | `Bool` | `FALSE` | 可选调参确认标志位（`Kp/Ti/Td/TiltLimit` 在每拍 `OB30` 经安全钳位后直接连续生效，以同时兼容 WinCC Basic I/O 域直接编辑与 Web 面板下发） |
| `0.5` | `Cmd.UseExternalSensor` | `Bool` | `FALSE` | `TRUE`=外部 `bridge/physics.py` 注入 `SimSensor`；`FALSE`=PLC 内置 `FB_InternalPlant` 自测 |
| `0.6` | `Cmd.SimResetPulse` | `Bool` | `FALSE` | 上升沿复位内置仿真器与轨迹时间至中心 `(0, 0)` |
| `0.7` | `Cmd.ResCmdBit7` | `Bool` | `FALSE` | 预留位 |
| `1` | `Cmd.ResCmdByte1` | `Byte` | `16#00` | 对齐填充字节 |
| `2` | `Cmd.Mode` | `Int` | `0` | `0=IDLE`, `1=SETPOINT`, `2=CIRCLE`, `3=SQUARE` |
| `4` | `Cmd.ManualSpX_mm` | `Real` | `0.0` | 手动目标 X 坐标（PLC 钳位 `[-140.0, +140.0]` mm） |
| `8` | `Cmd.ManualSpY_mm` | `Real` | `0.0` | 手动目标 Y 坐标（PLC 钳位 `[-140.0, +140.0]` mm） |
| `12` | `Cmd.CircleRadius_mm` | `Real` | `80.0` | 画圆半径（钳位 `[10.0, 140.0]` mm） |
| `16` | `Cmd.CirclePeriod_s` | `Real` | `8.0` | 画圆周期（钳位 `[3.0, 30.0]` s） |
| `20` | `Cmd.SquareSide_mm` | `Real` | `140.0` | 画方边长（钳位 `[20.0, 240.0]` mm） |
| `24` | `Cmd.SquareEdgeTime_s` | `Real` | `3.0` | 画方单边耗时（钳位 `[1.5, 15.0]` s） |
| `28` | `Cmd.Kp_X` | `Real` | `0.13` | X 轴 `PID_Compact` 比例增益（`deg/mm`，钳位 `[0.005, 1.0]`） |
| `32` | `Cmd.Ti_X` | `Real` | `45.0` | X 轴积分时间（`s`，`0.0` 或 `[1.0, 200.0]`） |
| `36` | `Cmd.Td_X` | `Real` | `0.48` | X 轴微分时间（`s`，钳位 `[0.0, 3.0]`） |
| `40` | `Cmd.Kp_Y` | `Real` | `0.13` | Y 轴 `PID_Compact` 比例增益（`deg/mm`，钳位 `[0.005, 1.0]`） |
| `44` | `Cmd.Ti_Y` | `Real` | `45.0` | Y 轴积分时间（`s`，`0.0` 或 `[1.0, 200.0]`） |
| `48` | `Cmd.Td_Y` | `Real` | `0.48` | Y 轴微分时间（`s`，钳位 `[0.0, 3.0]`） |
| `52` | `Cmd.DerivFilterA` | `Real` | `0.10` | 微分滤波系数 `TdFiltRatio`（钳位 `[0.05, 1.0]`） |
| `56` | `Cmd.PropWeightB` | `Real` | `1.00` | 比例设定值加权 `PWeighting`（钳位 `[0.0, 1.0]`） |
| `60` | `Cmd.TiltLimit_deg` | `Real` | `15.0` | 平板最大倾角限幅（钳位 `[1.0, 15.0]` deg） |
| `64` | `Cmd.FFGain` | `Real` | `1.00` | 前馈缩放系数（钳位 `[0.0, 1.5]`） |
| `68` | `Cmd.CmdReserved` | `DInt` | `0` | 预留 4 字节对齐 |

---

## 2. `SimSensor` 区（字节 `72..103`，共 `32 B`，物理引擎周期写入）

| 偏移 | 符号路径 | 数据类型 | 默认值 | 含义 |
| --- | --- | --- | --- | --- |
| `72.0` | `SimSensor.BallDetected` | `Bool` | `TRUE` | `FALSE` 触发掉板故障 `FAULT_BALL_OFF (90)` |
| `72.1` | `SimSensor.ResSensBit1` | `Bool` | `FALSE` | 预留位 |
| `72.2` | `SimSensor.ResSensBit2` | `Bool` | `FALSE` | 预留位 |
| `72.3` | `SimSensor.ResSensBit3` | `Bool` | `FALSE` | 预留位 |
| `72.4` | `SimSensor.ResSensBit4` | `Bool` | `FALSE` | 预留位 |
| `72.5` | `SimSensor.ResSensBit5` | `Bool` | `FALSE` | 预留位 |
| `72.6` | `SimSensor.ResSensBit6` | `Bool` | `FALSE` | 预留位 |
| `72.7` | `SimSensor.ResSensBit7` | `Bool` | `FALSE` | 预留位 |
| `73` | `SimSensor.ResSensByte1` | `Byte` | `16#00` | 对齐填充字节 |
| `74` | `SimSensor.SensorStatus` | `Int` | `0` | `0=OK`，非零表示传感器故障码 |
| `76` | `SimSensor.BallX_mm` | `Real` | `0.0` | 小球 X 坐标（`mm`，`[-200, +200]`） |
| `80` | `SimSensor.BallY_mm` | `Real` | `0.0` | 小球 Y 坐标（`mm`，`[-200, +200]`） |
| `84` | `SimSensor.BallVx_mm_s` | `Real` | `0.0` | 小球 X 速度（`mm/s`） |
| `88` | `SimSensor.BallVy_mm_s` | `Real` | `0.0` | 小球 Y 速度（`mm/s`） |
| `92` | `SimSensor.ServoActualX_deg` | `Real` | `0.0` | X 轴舵机实际转角反馈（`deg`） |
| `96` | `SimSensor.ServoActualY_deg` | `Real` | `0.0` | Y 轴舵机实际转角反馈（`deg`） |
| `100` | `SimSensor.SimHeartbeat` | `DInt` | `0` | 物理引擎递增心跳计数器 |

---

## 3. `Actuator` 区（字节 `104..135`，共 `32 B`，PLC 输出指令）

| 偏移 | 符号路径 | 数据类型 | 含义 |
| --- | --- | --- | --- |
| `104` | `Actuator.PlateTiltCmdX_deg` | `Real` | X 轴平板目标倾角指令（`[-15, +15]` deg） |
| `108` | `Actuator.PlateTiltCmdY_deg` | `Real` | Y 轴平板目标倾角指令（`[-15, +15]` deg） |
| `112` | `Actuator.ServoCmdX_deg` | `Real` | X 轴舵机曲柄逆解指令角（`[-60, +60]` deg） |
| `116` | `Actuator.ServoCmdY_deg` | `Real` | Y 轴舵机曲柄逆解指令角（`[-60, +60]` deg） |
| `120` | `Actuator.PidOutX_deg` | `Real` | `PID_Compact_X` 纯反馈输出分量（`deg`） |
| `124` | `Actuator.PidOutY_deg` | `Real` | `PID_Compact_Y` 纯反馈输出分量（`deg`） |
| `128` | `Actuator.FfOutX_deg` | `Real` | X 轴前馈分量（`deg`） |
| `132` | `Actuator.FfOutY_deg` | `Real` | Y 轴前馈分量（`deg`） |

---

## 4. `Telemetry` 区（字节 `136..195`，共 `60 B`，PLC 遥测与报警输出）

| 偏移 | 符号路径 | 数据类型 | 含义 |
| --- | --- | --- | --- |
| `136` | `Telemetry.SystemState` | `Int` | 状态机码：`0, 10, 20, 30, 40, 90, 91, 99` |
| `138` | `Telemetry.PidStateX` | `Int` | `PID_Compact_X.State`（`0=Inactive, 3=Automatic, 4=Manual`） |
| `140` | `Telemetry.PidStateY` | `Int` | `PID_Compact_Y.State` |
| `142` | `Telemetry.ActiveDWeightMode` | `Int` | `0` (`c=0.0`) / `1` (`c=1.0`) |
| `144` | `Telemetry.ActiveSpX_mm` | `Real` | 当前有效目标 X 坐标（`mm`） |
| `148` | `Telemetry.ActiveSpY_mm` | `Real` | 当前有效目标 Y 坐标（`mm`） |
| `152` | `Telemetry.ErrX_mm` | `Real` | `ActiveSpX_mm - BallX_mm`（`mm`） |
| `156` | `Telemetry.ErrY_mm` | `Real` | `ActiveSpY_mm - BallY_mm`（`mm`） |
| `160` | `Telemetry.ErrNorm_mm` | `Real` | $\sqrt{\text{ErrX}^2 + \text{ErrY}^2}$（`mm`） |
| `164` | `Telemetry.SimTime_s` | `Real` | `OB30` 累计运行时间（`s`） |
| `168` | `Telemetry.PidErrorBitsX` | `DWord` | `PID_Compact_X.ErrorBits` |
| `172` | `Telemetry.PidErrorBitsY` | `DWord` | `PID_Compact_Y.ErrorBits` |
| `176` | `Telemetry.CycleCounter` | `DInt` | `OB30` 执行拍数（`50 Hz` 递增） |
| `180` | `Telemetry.PlateTiltActualX_deg` | `Real` | 实际/回推平板 X 倾角（`deg`） |
| `184` | `Telemetry.PlateTiltActualY_deg` | `Real` | 实际/回推平板 Y 倾角（`deg`） |
| `188` | `Telemetry.AlarmWord` | `Word` | 离散报警字（供 WinCC 报警视图）：`bit0=EStop`, `bit1=BallOffPlate`, `bit2=TiltLimit`, `bit3=PidXErr`, `bit4=PidYErr`, `bit5=SensorFault` |
| `190` | `Telemetry.ResTelPad` | `Int` | 对齐填充字 |
| `192` | `Telemetry.HeartbeatEcho` | `DInt` | 回显 `SimSensor.SimHeartbeat` |
