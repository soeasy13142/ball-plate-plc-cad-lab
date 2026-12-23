# 双自由度球板平衡系统（2-DOF Ball-and-Plate Digital Twin）

位于 `projects/ball-plate/` 的独立机电一体化数字孪生闭环实验平台，集成了：
- **SolidWorks 2026 1:1 参数化机械装配体**（`400×400 mm` 铝合金平板 + 中心万向节 + 双正交旋转舵机 R-S-S 球铰连杆 + `Ø25 mm` AISI 304 钢球，5 极限位姿 **0 干涉**，逆解误差 **`0.0000°`**）；
- **西门子 TIA Portal V21.1 / S7-1500 (`CPU 1511-1 PN V2.5`) 原生双轴 `PID_Compact`**（在 `OB30 = 20 ms` 定周期执行，支持定点/画圆/画方、加速度前馈、在线无扰调参与工业安全联锁）；
- **双 HMI 监控体系**：TIA 原生 `KTP1200 Basic PN`（`WinCC RT Advanced Simulator`）+ 配套 60 FPS FastAPI / Three.js PBR（加载 SW 导出 `.glb`）与 `f(x)`/`f(t)` 实时示波面板；
- **混合双引擎协同验证**：200 Hz RK4 非线性欧拉-拉格朗日物理内核负责 L2 实时闭环（`S7 RTT = 0.21 ms`，SolidWorks COM 实测 **`15.5 FPS`**），SolidWorks Motion (ADAMS) 负责 `0..2.5 s` 真实接触与滚动摩擦标定（`TC-07A`）。

---

## 目录结构

```text
projects/ball-plate/
├── specs/               # 唯一真源：dimensions.yaml, io-map.md (196 B DB100), state-machine.md, control-spec.md
├── cad/
│   ├── scripts/         # sw_common.py, build_parts.py, build_assembly.py, export_meshes.py, render_long_trajectory.py
│   ├── models/          # 11 个 .SLDPRT 零件 + BallPlateAssembly.SLDASM（0 干涉）
│   └── exports/         # 本地导出 .STL / PBR .glb 网格（gitignored，由 export_meshes.py 一键重建）
├── plc/
│   ├── src/             # BallPlateIO_DB.db + 6 个 SCL 块（OB1/OB30/SafetyFSM/TrajectoryGen/Kinematics/InternalPlant）
│   ├── scripts/         # probe_a_plcsim_concurrent.py, verify_plcsim_standalone.py
│   ├── archive/         # BallPlate_S7_1500.zap21 精简工程归档（含 PLC_1 + HMI_1）
│   └── wincc-setup-checklist.md
├── bridge/              # kinematics.py, protocol.py, physics.py, mock_plc.py, plc_client.py, engine.py, sw_driver.py, web_server.py, run_l2.py, web/
├── sim/                 # verify_l2_cosim.py (TC-01..TC-06), adams_export_and_compare.py (TC-07A)
├── tests/               # 全套单元测试与契约/KPI 离线回归测试
└── docs/                # 设计文档、实施计划、ADR-0001/0002、Phase 0/1/2 实测报告与示波图
```

---

## 快速复现指南

### 1. 运行全套离线单元测试（无需 TIA / SolidWorks）
```powershell
.\.venv\Scripts\python.exe -m pytest -c projects\ball-plate\pytest.ini -v projects\ball-plate\tests\
```

### 2. 启动离线 60 FPS Web 3D + 示波面板（Mock PLC）
```powershell
.\.venv\Scripts\python.exe projects\ball-plate\bridge\run_l2.py --backend mock --port 8765
# 浏览器打开 http://127.0.0.1:8765/
```

### 3. 启动真机 L2 实时闭环（`PLCSIM Advanced V9.0` + `SolidWorks 2026` + Web HMI）
1. 在 `S7-PLCSIM Advanced V9.0` 中确认 `PLC_1` 运行于 `TCPIPSingleAdapter`（`192.168.0.1`, `RUN`），并关闭 TIA Portal IDE（满足单工业 IDE 互斥规则）。
2. 如本地尚未生成 `cad/exports/*.glb`，先导出网格：
   ```powershell
   .\.venv\Scripts\python.exe projects\ball-plate\cad\scripts\export_meshes.py
   ```
3. 启动 L2 联调与 Web 面板：
   ```powershell
   .\.venv\Scripts\python.exe projects\ball-plate\bridge\run_l2.py --backend plcsim --host 192.168.0.1 --sw --port 8765
   ```
4. 一键跑全量真机 `TC-01 ~ TC-06` 自动化验收（输出曲线至 `docs/eval/l2_traces/`）：
   ```powershell
   .\.venv\Scripts\python.exe projects\ball-plate\sim\verify_l2_cosim.py --host 192.168.0.1 --sw
   ```

### 4. `TC-07A` ADAMS 短时标定与 `TC-07B` SolidWorks 长时动画渲染
```powershell
# 导出 2.5 s 数据点马达 CSV、漂移分析图与 SW Motion GUI 操作清单
.\.venv\Scripts\python.exe projects\ball-plate\sim\adams_export_and_compare.py export

# 在 SW Motion 导出钢球质心位移 CSV 后执行自动摩擦标定与误差绘表
.\.venv\Scripts\python.exe projects\ball-plate\sim\adams_export_and_compare.py compare --adams-csv <adams_csv> --scenario free_roll

# TC-07B：全自动渲染 16 s 画圆+画方 8 帧 SolidWorks 运动学拼图
.\.venv\Scripts\python.exe projects\ball-plate\cad\scripts\render_long_trajectory.py
```

---

## 关键文档索引
- 系统设计规格：[`docs/2026-12-22-ball-plate-design.md`](./docs/2026-12-22-ball-plate-design.md)
- 架构决策记录：[`ADR-0001`（PLC & WinCC）](./docs/adr/0001-plc-pid-and-wincc-architecture.md) · [`ADR-0002`（SW R-S-S & ADAMS）](./docs/adr/0002-sw-linkage-and-adams-workflow.md)
- 最终验收总报告：[`docs/eval/phase2-l2-cosim-and-adams-report.md`](./docs/eval/phase2-l2-cosim-and-adams-report.md)
