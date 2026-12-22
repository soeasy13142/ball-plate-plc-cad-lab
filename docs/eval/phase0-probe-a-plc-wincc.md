# Phase 0 Probe-A：TIA Portal V21.1 原生 `PID_Compact` + `OB30` + `PLCSIM Advanced` + `WinCC` 实测报告

- **实测日期**：2026-12-22
- **环境**：`TIA Portal V21.1`（已装 `STEP 7 Professional`、`WinCC Basic ES`、`WinCC Unified ES`）+ `S7-PLCSIM Advanced V9.0`（`192.168.0.1`）+ `WinCC Runtime Advanced Simulator V21.1` + `python-snap7 3.8.0`
- **复现脚本**：[`probe_a_plcsim_concurrent.py`](../../plc/scripts/probe_a_plcsim_concurrent.py)（临时探针工程位于仓库外 `C:\Users\V_qiz\Downloads\ball-plate-phase0-probes\ProbeA_BallPlate\`）
- **结论**：**✅ PASS（抓出 3 项关键实战暗坑并全部闭环验证，结论锁定至 `ADR-0001`）**

---

## 1. 本机 WinCC 许可与可仿真面板实测核查

经查核 Windows 注册表 `HKLM\SOFTWARE\Siemens\Automation\_InstalledSW\TIAP21.1` 及 `HMIRTM_V11_x64`：
- 已安装工程组态软件：`Step7_All`、`TIA_ES_BAS`（**WinCC Basic ES**）、`WinCCUnified_ES`（**WinCC Unified ES**）；**未安装** `WinCC Comfort / Advanced ES` 与 `WinCC Unified PC Runtime`；
- 已安装本地仿真运行时：`HMIRTM_V11_x64\RT_Adv_Sim_x64`（**WinCC Runtime Advanced Simulator**）；
- **实测验证**：通过 `network_write` 添加 `TP1200 Comfort` 时在无 Comfort ES 环境下会触发界面异常；改为 **`KTP1200 Basic PN`（`OrderNumber:6AV2 123-2MB03-0AX0/17.0.0.0`，`1280×800` PROFINET）** 后，TIA 组态、`0 Error` 编译与 `WinCC RT Advanced Simulator` 在线连接 `PLCSIM Advanced (192.168.0.1)` 一次畅通。

---

## 2. Openness 自动化边界实测

| 能力项 | 实测结果 | 说明 |
| --- | --- | --- |
| 添加 `CPU 1511-1 PN V2.5` + `KTP1200 Basic PN` + `PN/IE_1` 子网连接 | ✅ 全自动 | `network_write` 一次成功 |
| 创建 `DB100` (`BallPlateIO_DB`, `196 B` 非优化) + `Main (OB1)` + `Cyclic_20ms (OB30)` | ✅ 全自动 | 移除 `<MemoryReserve>` 后切 `Standard` 布局 `0 Error / 0 Warning` |
| XML 创建原生 `PID_Compact` 实例 DB | ❌ 被拒 | Openness 报 `Block 'PID_Compact' does not exist`，证实原生 `PID_Compact` 工艺对象须在 TIA GUI“工艺对象 → 新增对象”中创建 |
| SCL 调用原生 `PID_Compact_X/Y` 并设置配置/参数 | ✅ 全自动 | 确认 `Config.InputPerOn`、`Config.InputUpper/LowerLimit`、`Config.OutputUpper/LowerLimit`、`Config.InvertControl`、`CycleTime.EnEstimation/Value`、`Retain.CtrlParams.{Cycle,Gain,Ti,Td,TdFiltRatio,PWeighting,DWeighting}` 全部编译 `0 Error / 0 Warning`（注意：无 `Config.OutputPerOn` 成员，`Output` 实数始终生效） |

---

## 3. 实机 `PLCSIM Advanced V9.0 + WinCC Simulator` 关键发现与性能数据

### 发现 1（致命暗坑，已修复）：`PID_Compact` 默认算法周期为 `1.0 s`
- **首次运行现象**：`OB30` 实测按 `50.16 Hz`（`20 ms`）正常触发，`PID_Compact` 处于 `State = 3 (Automatic)` 且 `ErrorBits = 0`，但连续 25 个周期（`0.5 s`）输出完全冻结在 `4.9365°` 不更新；
- **根因**：西门子 `PID_Compact` 内部 `Retain.CtrlParams.Cycle` 默认为 `1.0 s`（即使 `OB30` 为 `20 ms`，也每 50 拍才重算一次 PID）；
- **修复与复测验证**：在 `OB30` 中显式设定 `CycleTime.EnEstimation := FALSE; CycleTime.Value := 0.02; Retain.CtrlParams.Cycle := 0.02;` 并重新下载后，实测输出逐拍平滑刷新（`u_before_tail = [-1.9496, -1.7427, -1.6247, -1.5660, -1.5467, -1.5539]`），实测 `OB30` 频率 **`49.81 Hz`**。

### 发现 2（控制理论暗坑，已明确规避）：`DWeighting` 运行态切换的 `c·SP` 微分冲击
- **实测验证**：`PID_Compact` 在 `State = 3` 自动运行期间接受 `Retain.CtrlParams.DWeighting` 实时改写且 **`ErrorBits = [0, 0]`**；
- **冲击根因**：当 `Setpoint ≠ 0`（如 `50 mm`）时瞬间将 `c` 从 `0.0` 跳至 `1.0`，`c·SP` 发生阶跃导致微分项瞬时打满至 `+15.0°`；
- **工程对策（写入 `ADR-0001`）**：`FB_TrajectoryGen` 进入 `CIRCLE` / `SQUARE` 时先在 `c = 0.0` 下平滑回归至原点 `(0, 0)`（或 `Sp = (0, 0)` 起弧），在 `Sp = (0, 0)` 瞬间无扰切换 `DWeighting := 1.0`（此时 `Δ(c·SP) = 0.000`），再用 `1.5 s` $C^1$ 余弦包络平滑起弧至目标半径/边角，彻底消除切换冲击。

### 发现 3：S7 通信延迟与 `WinCC RT Advanced Simulator` 并发隔离实测

| 指标 | 实测值（WinCC Simulator 同时在线） | 门控要求 | 判定 |
| --- | --- | --- | --- |
| `DB100` 分区写（`72..103`）+ 全读（`0..195`）RTT（200 样） | 均值 **`0.422 ms`**，P95 **`0.601 ms`**，最大 **`0.953 ms`** | `< 5.0 ms` | ✅ 强通过 |
| `OB30` 实测循环频率 | **`49.81 Hz`**（`20.08 ms`） | `50 Hz ± 2%` | ✅ 通过 |
| `PID_Compact_X / Y` 状态与错误字 | `State = 3 / 3`，`ErrorBits = 0x0 / 0x0` | `State = 3`, `0` 错 | ✅ 通过 |
| WinCC Simulator + `python-snap7` 3 s 并发浸泡（145 拍） | `0` 通信断连、`0` 覆盖 `Cmd` 区、WinCC 画面无 `###` | 零冲突 | ✅ 通过 |
