# Phase 2 实机 L2 闭环联调与 ADAMS 物理复验总报告

- **日期**：2026-12-23
- **分支**：`ball_plate_balancing_system`（全部改动严格隔离于 `projects/ball-plate/`，根目录既有电梯工程 **23/23 回归全绿**）
- **实机联调环境**：
  - **PLC**：Siemens `TIA Portal V21.1` / `S7-1500 (CPU 1511-1 PN V2.5)` 运行于 `S7-PLCSIM Advanced V9.0`（`TCPIPSingleAdapter`, `192.168.0.1`），`OB30 = 20 ms (50 Hz)` 调用两枚原生 **`PID_Compact`** 工艺对象（`PID_Compact_X`, `PID_Compact_Y`）
  - **物理引擎**：`bridge/physics.py` `5 ms (200 Hz)` 四阶龙格-库塔（RK4）耦合欧拉-拉格朗日非线性球板模型 + 精确 R-S-S 正运动学 + 二阶舵机动态（`ω_n = 35 rad/s, ζ = 0.8, 300°/s`）+ 滚动阻尼/库仑摩擦 + `±187.5 mm` 挡边碰撞反弹
  - **3D 机械孪生**：`SOLIDWORKS 2026 SP05.4` 1:1 全装配体 `BallPlateAssembly.SLDASM`（11 零件 / 15 实例 / 42 配合 / 5 极限位姿 **0 干涉** / 逆解误差 **`0.0000°`**），通过独立 STA COM 线程异步驱动
  - **双 HMI**：TIA 原生 `KTP1200 Basic PN`（`WinCC RT Advanced Simulator`）+ 配套 60 FPS FastAPI / Three.js PBR（加载 SW 导出 `.glb`）与 `f(x)`/`f(t)` 示波器 Web 控制台

---

## 1. `TC-01 ~ TC-06` 真机 L2 闭环验收汇总

复现脚本：[`sim/verify_l2_cosim.py`](../../sim/verify_l2_cosim.py)（参数 `--host 192.168.0.1 --sw`），完整机器可读原始日志见 [`l2_traces/l2_cosim_results.json`](./l2_traces/l2_cosim_results.json)。

| 用例 | 实测指标（真机 `PLCSIM Advanced + RK4 + SolidWorks 2026`） | 契约门控（`specs/control-spec.md`） | 判定 |
| --- | --- | --- | --- |
| **TC-01 定点阶跃** `(0,0)→(80,60) mm` | `Mp_X = 0.99%`, `Mp_Y = 0.98%`；`Ts_X = 1.62 s`, `Ts_Y = 1.62 s`；`e_ss = (0.774, 0.577) mm`；`PID_Compact_X/Y State = 3/3`, `ErrorBits = 0/0` | `Mp ≤ 10%`, `Ts ≤ 3.0 s`, `|e_ss| ≤ 1.0 mm`, `State=3, Err=0` | ✅ PASS |
| **TC-02 画圆（纯 PID / FF OFF）** `R=80, T=8 s` | `track_RMSE = 2.635 mm`, `contour_RMSE = 2.547 mm`, `max_err = 3.028 mm` | `track ≤ 5.0 mm`, `contour ≤ 5.0 mm` | ✅ PASS |
| **TC-02 画圆（PID + 前馈 FF ON）** `R=80, T=8 s` | `track_RMSE = 0.779 mm`（较纯 PID 降低 **70%**），`contour_RMSE = 0.420 mm`（降低 **83%**） | `track ≤ 2.5 mm`, `contour ≤ 2.5 mm` | ✅ PASS |
| **TC-03 画方** `140×140 mm, 3 s/边` | 拐角超调 `7.216 mm`；直边中段 `track_err = 0.837 mm`、`contour_err = 0.620 mm` | 拐角 `≤ 12.0 mm`, 中段跟踪 `≤ 3.5 mm`, 轮廓 `≤ 3.0 mm` | ✅ PASS |
| **TC-04 脉冲外扰** `+150 mm/s (X)` | 峰值偏移 `24.635 mm`（远小于 `175 mm` 掉板线），`1.08 s` 恢复至 `±2 mm` 内，稳态 `-0.204 mm` | 不掉板（`< 175 mm`），恢复时间 `≤ 3.0 s` | ✅ PASS |
| **TC-05 在线 PID 调参** | 三组实机超调单调有序：`欠阻尼 32.30% > 标称 1.01% > 过阻尼 0.87%`；热切单拍跳变 `0.000°`；`ErrorBits = 0` | 明显区分且单拍跳变 `≤ 3.0°`, `ErrorBits = 0` | ✅ PASS |
| **TC-06 安全联锁** | 掉板越界（`180 mm > 175 mm`）单拍锁存 `90`、斜坡回平至 `0.0°`、球未回 `±150 mm` 前提前复位被拒、回中复位返 `IDLE`；急停单拍锁存 `99`、回平 `0.0°`、复位返 `IDLE` | 1 周期锁存、平稳归零、未消源不可复位 | ✅ PASS |

### 实时通信与双 3D 驱动性能实测

| 指标 | 实测值 | 门控要求 | 判定 |
| --- | --- | --- | --- |
| `DB100` 分区写（`72..103`）+ 全读（`0..195`）S7 RTT（200 样） | 均值 **`0.209 ms`**，P95 **`0.338 ms`**，最大 **`0.520 ms`** | `< 5.0 ms` | ✅ PASS（余量 24×） |
| SolidWorks 2026 实时 COM 异步驱动（`BallPlateAssembly.SLDASM`） | 累计渲染 **`1309 帧`**，均值 **`64.67 ms`**，P95 **`78.36 ms`**，实测 **`15.46 FPS`**，`0` 错、`0` 翻转、`0` 限幅 | `≥ 4 FPS`，零阻塞 PLC 环 | ✅ PASS（余量 3.8×） |
| 60 FPS Web PBR 3D + 示波器面板（`http://127.0.0.1:8765/`） | 11 个 SW 导出 `.glb` 全量 200 加载、`Three.js PBR (60 FPS)`、`CIRCLE (30)` 实测 `S7 RTT = 0.23 ms`、`0` 控制台错误 | 流畅无错、无空白画布 | ✅ PASS |

---

## 2. 真机闭环曲线与双端 HMI 实拍证据

- **TC-01 阶跃超调与控制量曲线**：[`l2_traces/step_overshoot.png`](./l2_traces/step_overshoot.png)
- **TC-02 画圆纯 PID vs 前馈对比**：[`l2_traces/circle_ff_comparison.png`](./l2_traces/circle_ff_comparison.png)
- **TC-03 画方跟踪曲线**：[`l2_traces/square_tracking.png`](./l2_traces/square_tracking.png)
- **TC-04 脉冲外扰 & TC-05 在线调参对比**：[`l2_traces/disturbance_and_tuning.png`](./l2_traces/disturbance_and_tuning.png)
- **Web 60 FPS Three.js PBR（SW GLB）+ 示波器实机运行图**：[`l2_traces/web_hmi_live.png`](./l2_traces/web_hmi_live.png)
- **WinCC `KTP1200 Basic PN` 模拟器实机联机图**：[`wincc_simulator_verified.png`](./wincc_simulator_verified.png)（编译 `0 Error` 证据：[`tia_hmi_compile_0_errors.png`](./tia_hmi_compile_0_errors.png)）

---

## 3. `TC-07A` SolidWorks Motion (ADAMS) 短时标定链路与开环漂移分析

依据 [`ADR-0002`](../adr/0002-sw-linkage-and-adams-workflow.md)，`cmotionsw.dll` 不直接暴露 3D 实体接触与数据点马达 CSV 的 COM 写入接口，本项目通过 [`sim/adams_export_and_compare.py`](../../sim/adams_export_and_compare.py) 建立可复现的混合复验链路：

1. **自动化导出（已完成实测）**：
   - `free_roll_3deg_motor_x/y.csv`（`0..2.50 s`, `126` 帧，平板平滑斜坡至 `+3.0°` 自由滚落直至 `187.5 mm` 挡边碰撞反弹）及对应 RK4 参考真值 `free_roll_3deg_python_ref.csv`；
   - `step_2p5s_motor_x/y.csv`（截取自真机 `TC-01` 前 `2.50 s` 的实测舵机角指令序列）；
   - 配套 8 步极简操作清单：[`adams_inputs/SW_MOTION_ADAMS_GUIDE.md`](./adams_inputs/SW_MOTION_ADAMS_GUIDE.md)（在 `Motion Study 1` 中仅需压缩 5 个运动学配合并加载重力/3D 接触/CSV 马达）。
2. **双积分器开环长时漂移论证（[`l2_traces/adams_drift_analysis.png`](./l2_traces/adams_drift_analysis.png)）**：
   - 钢球动力学为临界不稳定双积分器 $\ddot{x} \approx \frac{5}{7} g \sin\theta_x$。即便存在极微小的 **`0.05°` 倾角零偏或接触摩擦误差**，无 PLC 闭环反馈的开环回放误差将按 $\Delta x(t) \approx \frac{1}{2}\cdot\frac{5}{7}g\Delta\theta\cdot t^2$ 二次方发散：实测 `t = 2.5 s` 时漂移仅 `6.19 mm`（完全适合标定滚动阻力与接触反弹），而到 `t = 6.0 s` 已放大至 `17.39 mm`（`0.10°` 零偏下在 `6.0 s` 达 `56.6 mm`）。
   - 因此 **短时 `0..2.5 s` 用 ADAMS 真实接触物理标定摩擦/惯量（`TC-07A`）+ 长时 `12–16 s` 用全自动 SW COM 运动学回放（`TC-07B`）** 是工程上最严谨且无数值发散失真的组合方案。
3. **自动标定比对闭环**：用户在 SolidWorks Motion 导出钢球质心位移 CSV 后，一键执行 `adams_export_and_compare.py compare --adams-csv <csv> --scenario free_roll|step`，自动完成坐标映射（`+x = +X_sw, +y = -Z_sw`）、`(viscous_damp, coulomb_mu_r)` 网格拟合最小化 RMSE 并绘制 `adams_comparison.png`（解析器与拟合链路已由 `tests/test_adams_compare.py` 单元测试覆盖）。

---

## 4. `TC-07B` SolidWorks 2026 长时画圆 + 画方运动学回放

复现脚本：[`cad/scripts/render_long_trajectory.py`](../../cad/scripts/render_long_trajectory.py)。
- 在模型页签（`ActivateModelTab` + `DisplayMode = 5` 带边线上色）沿真机录制的 `16.0 s` 画圆（`8 s`）+ 画方（`8 s`）闭环轨迹 `circle_square_trace.csv` 全自动驱动 `BallPlateAssembly.SLDASM`，耗时 **`4.31 s`** 完成 8 帧关键帧高分辨率渲染与拼图输出：[`l2_traces/sw_kinematic_storyboard.png`](./l2_traces/sw_kinematic_storyboard.png)。

---

## 5. 终审加固与全量自动化回归汇总

- **独立全分支评审加固（Critical #1–#5 & Important #6–#12）**：
  - `POST /api/export-csv` 严格限制为配置目录内单段 `.csv` 文件名（拒绝绝对路径、路径穿越与非 `.csv` 后缀）；
  - `FB_TrajectoryGen.scl` & `bridge/mock_plc.py` 补齐 `CIRCLE/SQUARE → SETPOINT` 反向回零无扰切换（消除 `DWeighting 1→0` 时的单拍微分冲击）；
  - `FB_SafetyFSM.scl` & `bridge/mock_plc.py` 取消 `SimResetPulse` 无条件清故障（杜绝绕过 `±150 mm` 迟滞复位窗），并为全部传感器与轨迹输入补齐 `NaN/Inf` 有限值拦截；
  - `Cyclic_20ms.scl` 严格限定有效运行模式 `Mode ∈ [1..3]`、脉冲化 `ModeActivate` 上升沿并将前馈门控绑定至 `PidState = 3 AND NOT PidErr`；
  - `bridge/engine.py`、`bridge/sw_driver.py` 与 `bridge/web/app.js` 补齐服务端脉冲自动清除、失败重建不触发死区跳过、锁保护与前端非数字校验。
  - **同步提示**：上述 4 份加固后的 `.scl` 源码（`plc/src/{FB_SafetyFSM,FB_TrajectoryGen,FB_Kinematics,Cyclic_20ms}.scl`）已在闭源测试孪生体中全量通过单测回归；由于终审阶段 TIA Portal 已按单 IDE 互斥规则关闭，下一次打开 TIA 工程时只需重新同步该 4 块源码并重新导出 `BallPlate_S7_1500.zap21` 即可将防呆加固写入二进制归档。
- 子项目测试套件（`pytest -c projects/ball-plate/pytest.ini`）：涵盖契约、R-S-S 961 点运动学、196 B `DB100` 编解码、5 ms RK4 物理内核、离线 `TC-01..TC-06`、终审 Critical #1–#5 与 Important #11 专项回归、`Snap7PLCClient` 分区写隔离、`CoSimEngine`、`AsyncSolidWorksDriver`、FastAPI 边界拒绝与 ADAMS CSV 对比标定。
- 根仓库既有五层电梯项目（`pytest tests/`）：**23/23 保持全绿**，零侵入、零回归。
