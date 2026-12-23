# Changelog

本项目遵循 [Keep a Changelog](https://keepachangelog.com/zh-CN/1.1.0/) 风格记录阶段里程碑与工程变更。

## [Unreleased]

### Planned
- Phase 3 可选扩展：8 字李萨如（Lissajous）轨迹发生器、关键受力件（万向节十字轴/伺服支架）SOLIDWORKS Simulation 静力学 FEA，以及真机视觉/电阻屏 + 舵机控制器硬件在环对接。

---

## [1.0.0] - 2026-12-23

首个公开里程碑版本：完整落地 **Phase 0 双探针实测 → Phase 1 S7-1500 双原生 `PID_Compact` & SOLIDWORKS 2026 1:1 R-S-S 装配体 → Phase 2 L2 实时联合仿真、60 FPS Web 3D/示波 HMI 与 ADAMS 物理复验链路**，完成独立仓库化整理、双语对外展示页与 48 帧 SolidWorks Hero 动态演示制作。

### Added
- **共享机电契约（`specs/` `v1.0.0`）**：
  - 冻结 `dimensions.yaml`（`400×400 mm` 平衡板、中央十字万向节、正交 R-S-S 连杆 961 点包络与 `AISI 304` `Ø25 mm` 钢球实测质量惯量）、`io-map.md`（`196 B` 非优化 `DB100` 与分区写隔离规则）、`state-machine.md`（8 态编码与 3 级故障锁存）和 `control-spec.md`（`OB30` `20 ms` 控制律与 `TC-01 ~ TC-07B` 量化验收门控）。
- **Phase 0 边界探针与架构决策（`docs/eval/`、`docs/adr/`）**：
  - `Probe-A` 抓出 `PID_Compact` 默认 `1.0 s` 采样周期与 `DWeighting` 切换冲击暗坑，并实测 `KTP1200 Basic PN` + `python-snap7` 并发 RTT **`0.422 ms`** 零冲突（沉淀为 `ADR-0001`）。
  - `Probe-B` 实测一等 `RefPoint` + 90° 偏置角 R-S-S 驱动达 **`15.01 FPS / 0 翻转`**，并明确 `cmotionsw.dll` COM 自动化边界（沉淀为 `ADR-0002`）。
- **Phase 1 西门子 S7-1500 PLC 与 WinCC HMI 工程（`plc/`）**：
  - 实现 **7 份纯文本源码 / 1,211 行** `SCL`/`DB`（`OB1`、`OB30`、`FB_SafetyFSM`、`FB_TrajectoryGen`、`FB_Kinematics`、`FB_InternalPlant`、`DB100`）与两枚原生 **`PID_Compact_X/Y`** 工艺对象 + **`KTP1200 Basic PN`** 三画面，TIA Portal V21.1 编译 **`0 Error`** 并导出精简归档 `BallPlate_S7_1500.zap21`（`994 KB`）。
  - 附注：终审加固的 4 份 `.scl` 文本源码（反向无扰回零、严禁 `SimResetPulse` 越权清故障、`NaN/Inf` 防护、严格模式范围与 `ModeActivate` 交替脉冲）已通过离线全量回归，待下次打开 TIA 时一键同步回 `.zap21`。
- **Phase 1 SOLIDWORKS 2026 1:1 参数化装配体（`cad/`）**：
  - 通过 Python COM 全自动构建 **11 零件 / 15 实例 / 42 配合** 顶层装配体 `BallPlateAssembly.SLDASM`，5 极限位姿 `InterferenceDetectionManager` **`0` 干涉**、3D 曲柄角与解析逆解误差 **`0.0000°`**。
  - 随仓附带 11 个轻量 PBR `.glb` 网格（`~810 KB`），保障零工业软件访客开箱即享 60 FPS SolidWorks PBR 3D。
- **Phase 2 L2 实时闭环桥接、60 FPS Web HMI 与 ADAMS 复验（`bridge/`、`sim/`、`tests/`）**：
  - 实现 `5 ms (200 Hz)` RK4 拉格朗日物理内核、1:1 同构离线 `MockPLC`、`SimSensor (72..103)` 分区写 S7 客户端、独占 STA 异步 SolidWorks COM 驱动与 FastAPI + Three.js PBR + `f(x)`/`f(t)` 示波器 Web 控制台。
  - 真机 `S7-PLCSIM Advanced V9.0 ↔ RK4 ↔ SolidWorks 2026` 闭环 **`TC-01 ~ TC-06` 6/6 全量通过**：定点超调 `0.99% / 0.98%`、画圆前馈 `track_RMSE = 0.779 mm (-70%)` / `contour_RMSE = 0.420 mm (-83%)`、S7 RTT 均值 **`0.209 ms`**、SolidWorks 实时渲染 `1,309` 帧达 **`15.46 FPS`**（`0` 错、`0` 翻转）。
  - 完成 `TC-07A` ADAMS `2.5 s` 标定流水线与双积分器开环漂移定量论证，以及 `TC-07B` SolidWorks 长时运动学拼图与 48 帧 Hero 动态演示 GIF（`docs/assets/ball_plate_demo.gif`）。
  - 离线自动化 `pytest` 回归套件涵盖 9 个模块共计 **`32 / 32 PASSED`**。
- **独立开源仓库发布与双语展示**：
  - 保留 14 条完整开发历史独立抽离为 `ball-plate-plc-cad-lab`，补齐中英双语长文 README、各子目录 README、MIT 协议、贡献指南、`.github/` Issue/PR 模板、`AGENTS.md`/`GIT.md`、`docs/environment.md` 并彻底清理旧路径与本机绝对路径。
