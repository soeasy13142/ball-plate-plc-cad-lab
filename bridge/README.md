# `bridge/` — 200 Hz RK4 物理内核、S7 分区通信与 60 FPS Web 3D 控制台

本目录是 L2 实时数字孪生联调的运行时核心，将 **200 Hz 非线性物理仿真**、**50 Hz S7-1500 闭环通信**、**异步 SolidWorks 2026 COM 驱动** 与 **60 FPS Three.js PBR + 示波器 Web HMI** 完全解耦运行，并内置 1:1 SCL 同构的离线 `MockPLC` 供零工业软件体验。

## 模块清单

| 文件 | 职责 |
| --- | --- |
| [`kinematics.py`](./kinematics.py) | 精确正交 R-S-S 球铰三维逆运动学与牛顿迭代前向运动学（961 点工作包络无奇异） |
| [`protocol.py`](./protocol.py) | 严格对齐 `specs/io-map.md` 的 `196 B` 大端 `DB100` 字节编解码与安全钳位 |
| [`physics.py`](./physics.py) | `5 ms (200 Hz)` 四阶龙格-库塔（RK4）耦合欧拉-拉格朗日球板动力学 + 二阶舵机（`ω_n=35, ζ=0.8, 300°/s`）+ 滚动阻尼/库仑摩擦 + `±187.5 mm` 碰撞反弹 + 可选测量噪声/静态零偏/脉冲扰动 |
| [`mock_plc.py`](./mock_plc.py) | 与 S7-1500 `OB30` + 双 `PID_Compact` + 轨迹/安全/逆解块 **1:1 逻辑同构**的离线软件 PLC |
| [`plc_client.py`](./plc_client.py) | `Snap7PLCClient`（仅周期写 `SimSensor 72..103` 实现与 WinCC 零冲突并发）与 `MockPLCClient` 统一抽象 |
| [`engine.py`](./engine.py) | `CoSimEngine` 主闭环引擎（每 `20 ms` PLC 拍驱动 4 步 `5 ms` RK4 物理积分 + 实时 KPI 统计 + 录波 CSV 安全导出） |
| [`sw_driver.py`](./sw_driver.py) | 独占 STA COM 线程的 `AsyncSolidWorksDriver`（`latest-frame-wins` 丢帧不阻塞物理环 + 静止死区 + 自动 `ActivateModelTab`） |
| [`web_server.py`](./web_server.py) & [`web/`](./web/) | FastAPI REST/WebSocket 服务 + 60 FPS Three.js PBR（加载 `cad/exports/*.glb`，离线无 CDN 自动降级 3D Canvas）+ `f(x)`/`f(t)` 实时示波与调参/故障注入面板 |
| [`run_l2.py`](./run_l2.py) | 一键 CLI 启动入口（支持 `--backend mock|plcsim` 与 `--sw` 开关） |

## 快速启动

```powershell
# 离线零工业软件模式（MockPLC + 60 FPS SolidWorks PBR .glb + 示波器）
.\.venv\Scripts\python.exe bridge\run_l2.py --backend mock --port 8765

# 真机 L2 完整闭环（S7-PLCSIM Advanced 192.168.0.1 + SolidWorks 2026 COM + Web HMI）
.\.venv\Scripts\python.exe bridge\run_l2.py --backend plcsim --host 192.168.0.1 --sw --port 8765
```

浏览器访问 `http://127.0.0.1:8765/` 即可实时交互。
