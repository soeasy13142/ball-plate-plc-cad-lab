<div align="center">

# ball-plate-plc-cad-lab

**双自由度球板平衡数字孪生 · 西门子 S7-1500 双原生 `PID_Compact` × SOLIDWORKS 2026 1:1 R-S-S 装配 × 60 FPS WebGL 实时闭环**

**简体中文** | [English](./README.en.md)

[![PLC: Siemens S7-1500 Dual PID_Compact](https://img.shields.io/badge/PLC-Siemens%20TIA%20V21.1%20%7C%20S7--1500%20PID__Compact-009999.svg)](./plc/README.md)
[![CAD & Motion: SOLIDWORKS 2026](https://img.shields.io/badge/CAD%20%26%20Motion-SOLIDWORKS%202026%20%7C%20R--S--S%20%26%20ADAMS-E31837.svg)](./cad/README.md)
[![Co-Sim: PLCSIM Adv ↔ RK4 ↔ SW COM](https://img.shields.io/badge/Co--Sim-PLCSIM%20Adv%20V9%20%E2%86%94%20RK4%20%E2%86%94%20SW%20COM-0A66C2.svg)](./docs/eval/phase2-l2-cosim-and-adams-report.md)
[![Tests: 32/32 pytest](https://img.shields.io/badge/Offline%20Tests-32%2F32%20Passed-brightgreen.svg)](./tests/)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](./LICENSE)

<br />

<img src="./docs/assets/ball_plate_demo.gif" alt="SOLIDWORKS 2026 1:1 双自由度球板平衡装配体画圆与画方实时闭环运动演示" width="88%" />

<sub>SOLIDWORKS 2026 1:1 参数化 R-S-S 球板装配体（11 零件 / 15 实例 / 5 极姿 0 干涉），沿 <code>S7-PLCSIM Advanced V9.0</code> 实机闭环轨迹同步回放画圆（<code>R = 80 mm</code>）与画方（<code>140×140 mm</code>）</sub>

</div>

---

## 项目概览与核心工程亮点

围绕**桌面级双自由度球板平衡平台**（`400×400 mm` 铝合金平板 + 中央真十字万向节 + 双正交旋转舵机 R-S-S 球铰连杆 + `Ø25 mm` 钢球），构建端到端在环（HIL）数字孪生工程，打通 **西门子 S7-1500 双原生 `PID_Compact` & WinCC HMI → SOLIDWORKS 2026 零干涉 1:1 装配 → 200 Hz RK4 非线性物理内核 × PLCSIM Advanced × 异步 SW COM × 60 FPS WebGL 实时闭环 → ADAMS 短时真物理标定**。

- **双原生 `PID_Compact` 闭环与零冲击前馈控制**：在 `OB30 (20 ms / 50 Hz)` 中编写 `1,211 行` 模块化 `SCL`/`DB` 并集成 3 画面 `KTP1200 Basic PN`（TIA V21.1 编译 **`0 Error`**）；显式锁定 `20 ms` 周期规避原生 `PID_Compact` 默认 `1.0 s` 刷新暗坑，以双向原点 `HOMING` 实现 `DWeighting (0↔1)` **`0.000°` 零冲击切换**，叠加解析加速度前馈使画圆跟踪 RMSE 降 **`70%`**（`0.779 mm`）、轮廓 RMSE 降 **`83%`**（`0.420 mm`）。
- **SOLIDWORKS 2026 1:1 参数化 R-S-S 零干涉装配**：由统一尺寸契约通过 Python COM 自动生成 **11 零件 / 15 实例 / 42 配合**；采用一等 `RefPoint` 球铰与 `90°` 偏置角驱动彻底消除过零翻转，5 极限位姿检出 **`0` 干涉**、3D 曲柄角逆解误差 **`0.0000°`**，实机异步 COM 渲染稳定 **`15.46 FPS`**（累计 `1,309` 帧、`0` 翻转）。
- **硬实时解耦联调与 `DB100` 分区写并发隔离**：`200 Hz` RK4 耦合欧拉-拉格朗日物理内核与 `50 Hz` S7 通信独立运行，慢速 CAD 渲染置于 `latest-frame-wins` STA 线程永不阻塞控制环；非优化 `DB100 (196 B)` 仅周期独占写 `SimSensor (72..103)`，实现 `python-snap7`（RTT **`0.209 ms`**）与 `WinCC RT Simulator`（并发 **`0.422 ms`**）零冲突并跑。
- **ADAMS 真物理标定与 30 秒零依赖复现**：定量论证双积分器开环 `t²` 漂移，确立 `0..2.5 s` SolidWorks Motion (ADAMS) 滚动摩擦标定与长时运动学回放分工；内置 **11 个轻量 PBR `.glb`（`~810 KB`）** 与 1:1 SCL 同构 `MockPLC`，无需工业软件即可 30 秒跑通 `32/32 pytest` 与 60 FPS Web 3D 控制台。

---

## 系统架构

```mermaid
flowchart LR
    Specs["specs/ 机电与控制契约<br/>尺寸 · R-S-S · DB100(196B) · 门控"]
    Specs --> PLC["plc/ 西门子 S7-1500 (TIA V21.1)<br/>OB30 双 PID_Compact + KTP1200 WinCC"]
    Specs --> CAD["cad/ SOLIDWORKS 2026 1:1 装配<br/>11 零件 / 15 实例 · 0 干涉 · PBR .glb"]
    PLC <-->|"S7 分区写 DB100(72..103)<br/>50 Hz · 0.209 ms RTT"| Bridge["bridge/ 实时数字孪生核心<br/>200 Hz RK4 物理 + FastAPI + 60 FPS WebGL"]
    Bridge -->|"异步 STA COM<br/>15.46 FPS · 零阻塞"| CAD
    Bridge -->|"2.5 s 舵机 CSV"| ADAMS["sim/ &amp; ADAMS 物理复验<br/>TC-07A 接触标定 · 32/32 pytest"]
```

> 详细 `OB30` 控制流水线、8 态安全状态机、`DB100` 字节表与架构决策见 [`plc/README.md`](./plc/README.md)、[`specs/README.md`](./specs/README.md) 与 [`docs/adr/`](./docs/adr/README.md)。

---

## 实机演示与闭环验收

<p align="center">
  <img src="./docs/eval/l2_traces/web_hmi_live.png" alt="60 FPS FastAPI Three.js PBR Web 3D 控制台与实时 f(x)/f(t) 示波器实拍" width="96%" />
  <br />
  <sub><b>60 FPS Web PBR 3D 与实时示波控制台</b>：挂载 11 个 SolidWorks 原生 <code>.glb</code> 网格，实时绘制 <code>f(x)</code> 轨迹与 <code>f(t)</code> 波形，集成在线 <code>PID_Compact</code> 热调参、前馈开关、噪声/外扰注入与急停复位（顶部遥测实显 <code>S7 RTT = 0.23 ms</code>、<code>PID S3/S3</code>）</sub>
</p>

<table>
  <tr>
    <td width="55%" align="center">
      <img src="./docs/eval/tia_hmi_compile_0_errors.png" alt="TIA Portal V21.1 S7-1500 与 KTP1200 Basic PN 组态及 0 Error 编译实拍" width="100%" /><br />
      <sub><b>TIA Portal V21.1 实机编译（<code>0 Error</code>）</b>：<code>CPU 1511-1 PN</code> 双原生 <code>PID_Compact</code> 与 <code>KTP1200 Basic PN</code> 3 画面 / 28 变量组态</sub>
    </td>
    <td width="45%" align="center">
      <img src="./docs/eval/sw_assembly_preview.png" alt="SOLIDWORKS 2026 1:1 球板 R-S-S 装配体高对比等轴测渲染" width="100%" /><br />
      <sub><b>SOLIDWORKS 2026 1:1 参数化装配</b>：哑光银白铝合金平板、亮红 <code>Ø25 mm</code> 钢球与正交舵机 R-S-S 机构（5 极限位姿 <code>0</code> 干涉）</sub>
    </td>
  </tr>
  <tr>
    <td width="50%" align="center">
      <img src="./docs/eval/l2_traces/circle_ff_comparison.png" alt="TC-02 画圆轨迹纯 PID 与 PID 加前馈对比曲线" width="100%" /><br />
      <sub><b>TC-02 画圆前馈对比</b>：开启解析加速度前馈后 <code>track_RMSE</code> 降 <code>70%</code>（<code>0.78 mm</code>）、<code>contour_RMSE</code> 降 <code>83%</code>（<code>0.42 mm</code>）</sub>
    </td>
    <td width="50%" align="center">
      <img src="./docs/eval/l2_traces/disturbance_and_tuning.png" alt="TC-04 脉冲外扰恢复与 TC-05 在线三组 PID 调参对比曲线" width="100%" /><br />
      <sub><b>TC-04 外扰恢复 &amp; TC-05 在线热调参</b>：<code>+150 mm/s</code> 冲击 <code>1.08 s</code> 稳态恢复；欠/标称/过阻尼三组参数超调严格单调递减</sub>
    </td>
  </tr>
</table>

### L2 真机闭环量化验收（`PLCSIM Adv V9.0 + 200 Hz RK4 + SW 2026`）

完整测试脚本与原始数据归档于 [`sim/verify_l2_cosim.py`](./sim/verify_l2_cosim.py)、[`l2_cosim_results.json`](./docs/eval/l2_traces/l2_cosim_results.json) 与 [`Phase 2 验收总报告`](./docs/eval/phase2-l2-cosim-and-adams-report.md)：

| 用例 | 工况与激励 | 真机实测结果 | 门控要求 | 判定 |
| --- | --- | --- | --- | --- |
| **TC-01** | 定点斜向阶跃 `(0,0)→(80,60) mm` | `Mp = 0.99% / 0.98%`，`Ts = 1.62 s`，`e_ss = (0.77, 0.58) mm` | `Mp ≤ 10%`, `Ts ≤ 3.0 s`, `\|e_ss\| ≤ 1.0 mm` | **✅ PASS** |
| **TC-02** | 画圆 `R=80 mm, T=8 s`（纯 PID → **+前馈**） | `track`: `2.635 →` **`0.779 mm (-70%)`**；`contour`: `2.547 →` **`0.420 mm (-83%)`** | 纯 PID `≤ 5.0 mm`；+前馈 `≤ 2.5 mm` | **✅ PASS** |
| **TC-03** | 画方 `140×140 mm, 3 s/边` | 拐角超调 **`7.22 mm`**；直边中段 `track = 0.84 mm` / `contour = 0.62 mm` | 拐角 `≤ 12.0 mm`, 中段 `≤ 3.5 / 3.0 mm` | **✅ PASS** |
| **TC-04** | 脉冲外扰 `+150 mm/s (X)` | 峰值偏移 **`24.64 mm`**（远小于 `175 mm` 掉板线），**`1.08 s`** 恢复 | 不掉板，恢复 `≤ 3.0 s` | **✅ PASS** |
| **TC-05** | 在线三组 `PID_Compact` 热调参 | 超调 **`32.30% > 1.01% > 0.87%`**，热切跳变 **`0.000°`**，`Err = 0` | 明显区分，跳变 `≤ 3.0°` | **✅ PASS** |
| **TC-06** | 掉板越界与急停安全联锁 | 单拍锁存 `90 / 99`、斜坡归平 `0.0°`、`±150 mm` 迟滞外拒复位 | `≤ 20 ms` 锁存，未消源拒复位 | **✅ PASS** |
| **性能** | S7 RTT（200 样）&amp; SW COM（1,309 帧） | S7 RTT **`0.209 ms`**（P95 `0.338 ms`）；SW COM **`15.46 FPS`**、`0` 翻转 | RTT `< 5 ms`, SW `≥ 4 FPS` | **✅ PASS** |

<details>
<summary><b>展开更多实测图集</b>：TC-01 定点、TC-03 画方、TC-07A ADAMS 物理标定、TC-07B 8 帧分镜与 WinCC 模拟器在线实拍</summary>

<table>
  <tr>
    <td width="50%" align="center">
      <img src="./docs/eval/l2_traces/step_overshoot.png" alt="TC-01 定点斜向阶跃响应曲线" width="100%" /><br />
      <sub><b>TC-01 定点斜向阶跃</b>：<code>Mp = 0.99% / 0.98%</code>，<code>Ts = 1.62 s</code>，稳态误差 <code>(0.77, 0.58) mm</code></sub>
    </td>
    <td width="50%" align="center">
      <img src="./docs/eval/l2_traces/square_tracking.png" alt="TC-03 140x140 mm 画方轨迹跟踪曲线" width="100%" /><br />
      <sub><b>TC-03 画方轨迹跟踪</b>：拐角超调 <code>7.22 mm</code>，直边中段轮廓误差 <code>0.62 mm</code></sub>
    </td>
  </tr>
  <tr>
    <td width="50%" align="center">
      <img src="./docs/eval/l2_traces/adams_drift_analysis.png" alt="TC-07A ADAMS 自由滚落摩擦包络与双积分器开环漂移曲线" width="100%" /><br />
      <sub><b>TC-07A ADAMS 物理标定与 t<sup>2</sup> 漂移论证</b>：<code>+3.0°</code> 滚落摩擦敏感性包络与 <code>2.5 s</code> 标定窗口边界</sub>
    </td>
    <td width="50%" align="center">
      <img src="./docs/eval/l2_traces/sw_kinematic_storyboard.png" alt="TC-07B SOLIDWORKS 2026 16 秒画圆加画方 8 帧关键帧拼图" width="100%" /><br />
      <sub><b>TC-07B 运动学 8 帧分镜</b>：沿实机 16 s 画圆 + 画方轨迹自动驱动 SolidWorks 渲染（耗时 <code>4.31 s</code>）</sub>
    </td>
  </tr>
</table>

<p align="center">
  <img src="./docs/eval/wincc_simulator_verified.png" alt="WinCC RT Advanced Simulator 在线连接 PLCSIM Advanced 实拍" width="68%" />
  <br />
  <sub><b>WinCC RT Advanced Simulator 在线并发实拍</b>：<code>KTP1200 Basic PN</code> 在线连接 <code>192.168.0.1</code> 实时刷新 <code>CycleCounter (+331333)</code>，与 <code>python-snap7</code> 并发零冲突（RTT <code>0.422 ms</code>）</sub>
</p>

</details>

---

## 30 秒离线快速体验（无需安装工业软件）

内置与 S7-1500 `OB30` 同构的 `MockPLC` 及 11 个 SolidWorks `.glb` 网格，Python 3.11+ 环境 3 条命令即可完成全套回归与 60 FPS Web 3D 交互：

```powershell
python -m venv .venv
.venv\Scripts\pip.exe install -r requirements.txt
.venv\Scripts\python.exe -m pytest -v tests/                               # 32/32 离线自动化回归
.venv\Scripts\python.exe bridge\run_l2.py --backend mock --port 8765       # 打开 http://127.0.0.1:8765/
```

<details>
<summary>展开真机 L2 联调、CAD 参数化重建与 ADAMS 标定命令（需本机安装 PLCSIM Advanced V9.0 / SOLIDWORKS 2026）</summary>

```powershell
.venv\Scripts\python.exe bridge\run_l2.py --backend plcsim --host 192.168.0.1 --sw --port 8765  # 真机完整 L2 闭环
.venv\Scripts\python.exe sim\verify_l2_cosim.py --host 192.168.0.1 --sw                        # TC-01~06 真机验收
.venv\Scripts\python.exe cad\scripts\build_parts.py                                            # 重建 11 个参数化零件
.venv\Scripts\python.exe cad\scripts\build_assembly.py                                         # 重建零干涉装配体
.venv\Scripts\python.exe cad\scripts\export_meshes.py                                          # 导出 11 个 PBR .glb
.venv\Scripts\python.exe cad\scripts\render_long_trajectory.py --hero-gif --frames 48          # 渲染 48 帧 Hero 动图
.venv\Scripts\python.exe sim\adams_export_and_compare.py export                                # TC-07A ADAMS CSV 导出
```

环境依赖与版本说明见 [`docs/environment.md`](./docs/environment.md)。
</details>

---

## 仓库导航与关联项目

| 目录 | 核心内容与深挖入口 |
| --- | --- |
| [`specs/`](./specs/README.md) | 冻结版机电/控制契约：`dimensions.yaml`、`io-map.md`（`DB100 196 B`）、`state-machine.md`、`control-spec.md` |
| [`plc/`](./plc/README.md) | S7-1500 7 份纯文本源码（`1,211 行`）、`BallPlate_S7_1500.zap21` 归档、`KTP1200` 清单与 PLCSIM 探针 |
| [`cad/`](./cad/README.md) | SOLIDWORKS 2026 装配体（11 `.SLDPRT` + 1 `.SLDASM`）、11 个 PBR `.glb`、参数化建模与零干涉校验脚本 |
| [`bridge/`](./bridge/README.md) | `5 ms` RK4 物理内核、R-S-S 运动学、`196 B` 编解码、`MockPLC`、分区写 S7 客户端、STA COM 驱动与 Web 控制台 |
| [`sim/`](./sim/README.md) &amp; [`tests/`](./tests/) | `TC-01~06` 真机闭环验收脚本、`TC-07A` ADAMS 标定工具与 32 项离线 `pytest` 回归套件 |
| [`docs/`](./docs/eval/README.md) | [`系统设计规格`](./docs/2026-12-22-ball-plate-design.md) · [`ADR 架构决策`](./docs/adr/README.md) · [`实测验收总报告`](./docs/eval/phase2-l2-cosim-and-adams-report.md) · [`运行环境`](./docs/environment.md) |

**同系列工业数字孪生项目**：[**`elevator-plc-cad-lab`**](https://github.com/soeasy13142/elevator-plc-cad-lab) — 五层全集选客梯（800 kg / 1:1 比例）：西门子 S7-1500 `SCL`（1,410 行 / `TC-01~16`）× SOLIDWORKS 2026 21 实例装配 & Simulation 静力学 FEA 优化 × 实时联合仿真。

---

<sub>基于 [MIT License](./LICENSE) 开源 · 版本记录详见 [`CHANGELOG.md`](./CHANGELOG.md)</sub>
