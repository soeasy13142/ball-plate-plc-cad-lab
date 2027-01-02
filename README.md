# s7-1500-ball-plate-twin

![Siemens S7-1500](https://img.shields.io/badge/PLC-Siemens%20S7--1500%20%7C%20PID__Compact-334155?style=flat-square)
![SOLIDWORKS](https://img.shields.io/badge/CAD%20%26%20WebGL-SOLIDWORKS%202026%20%7C%2060%20FPS-0f766e?style=flat-square)
![License](https://img.shields.io/badge/License-MIT-475569?style=flat-square)

面向桌面级 **双自由度球板平衡平台**（400×400 mm 铝合金平板 + 双正交舵机 R-S-S 球铰机构 + 钢球）的在环数字孪生系统。联动 **西门子 S7-1500 双原生 `PID_Compact` & WinCC HMI**、**SOLIDWORKS 2026 零干涉装配**、**200 Hz RK4 非线性物理内核** 与 **60 FPS WebGL 3D 控制台**，并引入 ADAMS 短时接触标定验证物理模型边界。

![SOLIDWORKS 2026 1:1 双自由度球板平衡画圆画方实时演示](docs/assets/ball_plate_demo.gif)
<sub>SOLIDWORKS 2026 1:1 R-S-S 装配体（11 零件 / 15 实例 / 5 极姿 0 干涉），同步回放 PLCSIM Advanced 实机闭环画圆与画方轨迹</sub>

## 核心规格与实测收益

| 模块 | 方案与代表性验证结果 |
| :--- | :--- |
| **双原生 `PID_Compact` 控制** | TIA Portal V21.1 `OB30 (50 Hz)` 编译 **0 Error**，配套 KTP1200 WinCC 画面；解析加速度前馈将画圆跟踪误差降 **70%**、轮廓误差降 **83%** |
| **1:1 参数化 R-S-S 装配** | Python COM 自动构建球铰与正交连杆，5 极限位姿 **0 干涉**，异步 STA COM 实机驱动稳定 **15+ FPS** 且零翻转 |
| **解耦联调与 Web 3D 控制台** | 200 Hz RK4 物理内核 + 50 Hz 分区写 S7 通信（亚毫秒 RTT），挂载 11 个原生 PBR `.glb` 网格实现 60 FPS 浏览器示波与在线热调参 |
| **ADAMS 标定与离线回归** | 结合 SolidWorks Motion (ADAMS) 标定滚动摩擦边界，内置同构 `MockPLC` 支持 **32/32** 离线回归测试 |

## 闭环系统架构

```mermaid
flowchart LR
    Specs["specs/ 机电与控制契约\nR-S-S 几何 · DB100 · 控制门控"]
    Specs --> PLC["plc/ 西门子 S7-1500\nOB30 双 PID_Compact + KTP1200"]
    Specs --> CAD["cad/ SOLIDWORKS 2026\n1:1 R-S-S 装配 + PBR .glb"]
    PLC <-->|"S7 分区写 DB100 (50 Hz)"| Bridge["bridge/ 数字孪生核心\n200 Hz RK4 + FastAPI + WebGL"]
    Bridge -->|"异步 STA COM"| CAD
    Bridge -->|"2.5 s 舵机 CSV"| ADAMS["sim/ & ADAMS 物理标定"]
```

## 实机控制台与闭环验证

<table>
  <tr>
    <td width="50%" align="center">
      <img src="docs/eval/l2_traces/web_hmi_live.png" width="100%" alt="60 FPS Three.js Web 3D 控制台与实时示波器" /><br />
      <sub><b>60 FPS Web 3D 控制台</b> · 在线 PID 热调参、前馈开关、脉冲外扰注入与实时轨迹示波</sub>
    </td>
    <td width="50%" align="center">
      <img src="docs/eval/tia_hmi_compile_0_errors.png" width="100%" alt="TIA Portal V21.1 双 PID_Compact 与 WinCC 0 Error 编译" /><br />
      <sub><b>TIA Portal V21.1 实拍</b> · CPU 1511-1 PN 双原生 <code>PID_Compact</code> 与 KTP1200 零报错编译</sub>
    </td>
  </tr>
  <tr>
    <td width="50%" align="center">
      <img src="docs/eval/l2_traces/circle_ff_comparison.png" width="100%" alt="画圆轨迹纯 PID 与 PID 加前馈对比" /><br />
      <sub><b>画圆前馈对比</b> · 开启解析加速度前馈后跟踪 RMSE <b>-70%</b>、轮廓 RMSE <b>-83%</b></sub>
    </td>
    <td width="50%" align="center">
      <img src="docs/eval/l2_traces/disturbance_and_tuning.png" width="100%" alt="脉冲外扰恢复与三组在线热调参曲线" /><br />
      <sub><b>抗扰与热调参</b> · +150 mm/s 冲击 <b>1.08 s</b> 恢复，三组阻尼参数在线零冲击切换</sub>
    </td>
  </tr>
</table>

## 关键工程坑点与解法

| 工程难题 | 解决方案 |
| :--- | :--- |
| **`PID_Compact` 默认 1.0 s 采样暗坑** | 在 `OB30 (20 ms)` 中显式锁定采样周期，并以双向原点 `HOMING` 过渡，实现微分权重热切换 **0.000° 无冲击跳变** |
| **Snap7 与 WinCC 并发写冲突** | 非优化 `DB100` 严格分区，Python 桥仅周期独占写传感器段，实现与 WinCC RT Simulator 并发并跑零冲突 |
| **慢速 CAD 重建阻塞控制环** | 200 Hz RK4 与 50 Hz PLC 环独立运行，SOLIDWORKS COM 置于 `latest-frame-wins` 独占 STA 线程，永不拖慢控制节拍 |
| **双积分器开环仿真发散** | 定量论证开环 `t²` 漂移边界，确立 `0–2.5 s` ADAMS 滚动摩擦接触标定与长时运动学回放的合理分工 |

## 快速体验（无需安装工业软件）

```powershell
python -m venv .venv
.venv\Scripts\pip.exe install -r requirements.txt
.venv\Scripts\python.exe -m pytest -v tests/                            # 32/32 离线自动化回归
.venv\Scripts\python.exe bridge\run_l2.py --backend mock --port 8765   # 打开 http://127.0.0.1:8765/
```

<details>
<summary>展开查看真机 PLCSIM Advanced / SOLIDWORKS 2026 / ADAMS 联调命令</summary>

```powershell
.venv\Scripts\python.exe bridge\run_l2.py --backend plcsim --host 192.168.0.1 --sw --port 8765
.venv\Scripts\python.exe sim\verify_l2_cosim.py --host 192.168.0.1 --sw
.venv\Scripts\python.exe cad\scripts\build_assembly.py
.venv\Scripts\python.exe sim\adams_export_and_compare.py export
```
</details>

## 仓库导航与关联项目

| 目录 | 说明 |
| :--- | :--- |
| [`specs/`](specs/README.md) & [`plc/`](plc/README.md) | 冻结机电/控制契约、S7-1500 纯文本 SCL 源码、`.zap21` 归档与 KTP1200 清单 |
| [`cad/`](cad/README.md) & [`bridge/`](bridge/README.md) | SOLIDWORKS 装配体、11 个 PBR `.glb`、200 Hz RK4 物理内核、S7 客户端与 Web 控制台 |
| [`docs/eval/phase2-l2-cosim-and-adams-report.md`](docs/eval/phase2-l2-cosim-and-adams-report.md) | 完整 `TC-01~06` 量化验收详表、ADAMS 物理标定分析与 ADR 架构决策（[`docs/adr/`](docs/adr/README.md)） |

> 基于 [MIT License](LICENSE) 开源 · 同系列五层电梯数字孪生与 FEA 优化见 [`s7-1500-elevator-twin`](https://github.com/soeasy13142/s7-1500-elevator-twin)
