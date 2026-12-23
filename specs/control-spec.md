# projects/ball-plate/specs/control-spec.md — `OB30 PID_Compact` 控制律与 `TC-01 ~ TC-07B` 验收门控

- **状态**：`v1.0.0` 已冻结（经离散仿真与 `Probe-A` 实机核验）
- **关联决策**：[`ADR-0001`](../docs/adr/0001-plc-pid-and-wincc-architecture.md)、[`ADR-0002`](../docs/adr/0002-sw-linkage-and-adams-workflow.md)

---

## 1. 被控对象与 `OB30` 原生 `PID_Compact` 配置

- **线性化等效被控对象增益**：
  $$K_{\text{plant}} = \frac{5}{7} g \cdot \frac{\pi}{180} \approx \mathbf{122.29\text{ mm/s}^2/\text{deg}}$$
- **中断与算法周期锁定（`ADR-0001` 强制规则）**：
  - `OB30` 循环中断周期：`20 ms`（`50 Hz`）；
  - 双轴 `PID_Compact` 必须显式配置 `CycleTime.EnEstimation := FALSE; CycleTime.Value := 0.02; Retain.CtrlParams.Cycle := 0.02;`。
- **基准整定参数（单套参数同时满足 `TC-01 ~ TC-04`）**：
  - `Gain (Kp)` = `0.13 deg/mm`
  - `Ti` = `45.0 s`
  - `Td` = `0.48 s`
  - `TdFiltRatio (a)` = `0.10`（滤波时间常数 `T_f = 0.05 s = 2.5 × T_s`）
  - `PWeighting (b)` = `1.00`
  - `DWeighting (c)` = 模式自适应：`SETPOINT` / 扰动用 `0.0`，`CIRCLE` / `SQUARE` 经原点平滑切换至 `1.0`
  - 输出限幅：`[-15.0°, +15.0°]`，输入有效范围：`[-250.0, +250.0] mm`，`InvertControl = FALSE`。
- **加速度前馈（`Cmd.FeedforwardEnable = TRUE`）**：
  $$\theta_{\text{ff}, x} = \text{FFGain} \cdot \frac{a_{\text{ref}, x}}{K_{\text{plant}}},\quad \theta_{\text{ff}, y} = \text{FFGain} \cdot \frac{a_{\text{ref}, y}}{K_{\text{plant}}}$$

---

## 2. 实时物理引擎默认非理想参数（`bridge/physics.py`）

- 积分步长：`dt = 0.005 s`（`200 Hz` RK4，每拍 `OB30` 执行 4 个物理子步）；
- 钢球参数：`m_b = 0.06544985 kg`，`R_b = 12.5 mm`，`I_b = 4.090615 kg·mm²`，枢轴偏置 `h_p = 32.0 mm`（说明：200 Hz RK4 实时内核中忽略低角加速度下的二阶小量切向牵连项 $h_p \ddot{\theta}$，完整刚体偏置与 3D 接触动力学由 `TC-07A` SolidWorks Motion ADAMS 标定覆盖）；
- 默认启用的写实非理想项：
  - 舵机二阶动态：`ω_n = 35.0 rad/s`，`ζ = 0.80`，最大转速 `300.0°/s`，转角限幅 `±60.0°`（经精确前向运动学反推真实平板倾角）；
  - 钢-铝滚动粘性阻尼 `c_v = 0.05 1/s` + 光滑库仑滚动摩擦 `μ_r = 0.0015`（将在 `TC-07A` 按 ADAMS 实测标定微调）；
  - 挡边碰撞边界：`±187.5 mm`，恢复系数 `e = 0.40`；
- 面板可一键开关的进阶非理想项：
  - 测量噪声：`noise_enabled`（默认 `FALSE`，开启时叠加 `σ = 0.15 mm`、2σ ≈ `±0.3 mm` 高斯抖动）；
  - 安装静态零偏：`bias_enabled`（默认 `FALSE`，开启时叠加 `(+0.20°, -0.15°)` 静态倾角偏置）。

---

## 3. 自动化验收门控矩阵（`TC-01 ~ TC-07B`）

| 编号 | 测试工况 | 激励参数 | 必须通过的定量门控 |
| --- | --- | --- | --- |
| **TC-01** | 定点稳态与阶跃超调 | `(0, 0) → (80, 60) mm` 阶跃保持 `6.0 s` | 超调量 `Mp ≤ 10.0%`；2% 调节时间 `Ts ≤ 3.0 s`；稳态误差 `\|e_ss\| ≤ 1.0 mm` |
| **TC-02** | 圆形轨迹跟踪（纯 PID vs 前馈） | `R = 80 mm`, `T = 8.0 s`，取第 2 完整圈稳态 | **时间跟踪 `ErrNorm` RMSE** 与 **几何径向轮廓误差 RMSE** 双达标：纯 PID `≤ 5.0 mm`；开加速度前馈 `≤ 2.5 mm` |
| **TC-03** | 方形轨迹跟踪 | 边长 `140 mm`（`±70 mm`），每边 `3.0 s`，取稳态一圈 | 拐角最大外扩超调 `≤ 12.0 mm`；边中段（去掉拐角前后 `0.6 s`）时间跟踪误差 `≤ 3.5 mm` 且垂直轮廓误差 `≤ 3.0 mm` |
| **TC-04** | 外力脉冲扰动恢复 | `(0, 0)` 稳态注入 `dvx = +150 mm/s` 瞬时速度脉冲 | 不触掉板（`max(\|x\|) < 175 mm`），`≤ 3.0 s` 内恢复至 `±1.5 mm` |
| **TC-05** | 在线调参与无扰模式切换 | 运行中切换欠阻尼（`Kp=0.16, Td=0.22`）/ 轻阻尼（`Kp=0.15, Td=0.28`）/ 基准临界阻尼（`Kp=0.13, Td=0.48`）及 `SETPOINT ↔ CIRCLE ↔ SQUARE` | 无发散、零 `PID_Compact` 报错、切换瞬间单拍倾角跳变 `≤ 3.0°`，超调呈现预期单调递减 |
| **TC-06** | 安全联锁与故障复位 | 依次触发 `EStop=TRUE`、越界掉板 `BallX=180 mm`、`BallDetected=FALSE` | `1` 拍内锁存 `99/90` 并按 `≤ 30°/s` 归平，故障未清时拒绝重启，消除+`FaultReset` 上升沿无冲击回 `IDLE` |
| **TC-07A** | ADAMS 短时真物理标定（`2.5 s`） | `2.5 s` 固定 `3°` 自由滚落 + `2.5 s` 闭环阶跃起始段舵机角时序导入 SW Motion（重力 + 3D 实体接触 + 滚动摩擦） | ADAMS 零穿透求解成功；完成滚动摩擦标定与短时轨线定量对比图，并附长时双积分器开环发散分析 |
| **TC-07B** | 长时轨迹运动学动画渲染 | `12–16 s` 闭环画圆/画方录波驱动 `BallPlateAssembly.SLDASM` 运动学配合 | 输出无干涉、清晰的平板+双连杆+钢球关键帧拼图与演示视频 |
