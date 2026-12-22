# projects/ball-plate/specs/state-machine.md — 安全联锁与模式状态机契约

- **状态**：`v1.0.0` 已冻结
- **执行周期**：严格在 S7-1500 `OB30`（`20 ms`）内单拍评估，与 `bridge/mock_plc.py` 行为 1:1 对齐。

---

## 1. 状态编码（`Telemetry.SystemState`）

| 状态码 | 名称 | 行为与输出策略 |
| --- | --- | --- |
| `0` | `IDLE` | 双轴 `PID_Compact` 处于非激活态（`Mode = 0`），平板按 `<= 30°/s` 平滑归平 `(0°, 0°)` |
| `10` | `HOMING` | 模式切换前归零过渡（`DWeighting = 0.0`，`Sp` 以 `1.0 s` $C^1$ 余弦平滑归 `(0, 0)` 后无扰切 `c = 1.0` 进入 `CIRCLE`/`SQUARE`） |
| `20` | `ACTIVE_SETPOINT` | `PID_Compact` 自动态（`Mode = 3`），`DWeighting = 0.0`，追踪 `(ManualSpX_mm, ManualSpY_mm)` |
| `30` | `ACTIVE_CIRCLE` | `PID_Compact` 自动态（`Mode = 3`），原点切换 `DWeighting = 1.0`，`1.5 s` 平滑起弧进入 `R` / `T` 圆轨迹 + 可切换加速度前馈 |
| `40` | `ACTIVE_SQUARE` | `PID_Compact` 自动态（`Mode = 3`），原点切换 `DWeighting = 1.0`，`1.5 s` 平滑驶向起点角并沿 `SquareSide_mm` 方形匀速循环 |
| `90` | `FAULT_BALL_OFF` | **锁存故障**：`|BallX| > 175.0 mm` 或 `|BallY| > 175.0 mm` 或 `NOT BallDetected`（1 拍触发，关断自动闭环，以 `<= 30°/s` 斜坡归平至 `(0°, 0°)`） |
| `91` | `FAULT_TILT_LIMIT` | **锁存故障**：舵机反馈或指令超出物理包络保护（`|ServoActual| > 55°` 或 `SensorStatus <> 0`），1 拍触发并受控归平 |
| `99` | `FAULT_ESTOP` | **最高优先级锁存故障**：`Cmd.EStop = TRUE`，1 拍触发，立即退出 `PID_Compact` 自动态并以 `<= 30°/s` 斜坡归平 |

---

## 2. 优先级与硬安全不变量（Hard Invariants）

1. **故障抢占优先级**：`FAULT_ESTOP (99)` > `FAULT_BALL_OFF (90)` > `FAULT_TILT_LIMIT (91)` > 正常运行态。
2. **单拍响应保证**：急停、掉板或越界发生后，**必须在当拍（`<= 20 ms`）** 写入对应故障态与 `AlarmWord` 对应位，且当拍倾角命令立即向 `(0°, 0°)` 受控回落（最大回落斜率 `0.6°/拍 = 30°/s`，避免急停猛甩钢球）。
3. **故障锁存与人工复位**：
   - 进入 `90 / 91 / 99` 后，忽略 `Cmd.Enable` 与 `Cmd.Mode` 切换请求；
   - 仅当所有故障源均已消除（`EStop = FALSE`、`BallDetected = TRUE`、`|BallX| <= 150.0`、`|BallY| <= 150.0`、`SensorStatus = 0`）**且**检测到 `Cmd.FaultReset` **上升沿**（`FALSE -> TRUE`）时，清除故障锁存、置位 `PID_Compact.ErrorAck` 并返回 `IDLE (0)`。
4. **参数硬钳位**：所有外部写入的 `Kp/Ti/Td/DerivFilterA/PropWeightB/TiltLimit_deg/CircleRadius_mm/SquareSide_mm/ManualSp` 须经 `OB30` 与 `protocol.py` 双端钳位，严禁向 `PID_Compact` 或 `FB_Kinematics` 传入 `NaN/Inf` 或负增益。
5. **归平输出不变量**：在 `IDLE (0)` 及所有故障态（`90 / 91 / 99`）稳态保持期间，`|PlateTiltCmdX_deg| <= 0.01°` 且 `|PlateTiltCmdY_deg| <= 0.01°`。
