# `specs/` — 机电、控制与通信共享契约（唯一真源）

本目录是 `ball-plate-plc-cad-lab` 的**唯一规格真源（Single Source of Truth, `v1.0.0` Frozen）**。PLC 程序（`plc/`）、SolidWorks 装配体（`cad/`）、实时物理与通信桥接（`bridge/`）及自动化验收套件（`sim/`、`tests/`）全部严格从本目录派生，并由 [`tests/test_specs_contract.py`](../tests/test_specs_contract.py) 自动守护。

## 契约文件清单

| 文件 | 覆盖范围 | 关键冻结指标 |
| --- | --- | --- |
| [`dimensions.yaml`](./dimensions.yaml) | 机械尺寸、质量惯量、坐标系与 CAD 配合驱动名 | `400×400 mm` 有效工作区（`416×416` 外廓 + `12 mm` 挡边）；`Ø25 mm` AISI 304 钢球（`0.065450 kg`、`4.090615 kg·mm²`）；正交 R-S-S 连杆（`L_a=135`, `r_c=55`, `L_rod=100 mm`，最小传动角 `45.4°`）；90° 偏置不翻转配合驱动极性 |
| [`io-map.md`](./io-map.md) | S7-1500 `BallPlateIO_DB` (`DB100`) 逐字节内存契约 | 非优化 `196 B` 大端布局：`Cmd (0..71)` / `SimSensor (72..103)` / `Actuator (104..135)` / `Telemetry (136..195)`；严格分区写隔离防 WinCC 与 Snap7 双写竞争 |
| [`state-machine.md`](./state-machine.md) | 运行模式、故障锁存与硬安全不变量 | 8 态编码（`0/10/20/30/40/90/91/99`）；优先级 `99 > 90 > 91`；1 拍（`≤20 ms`）锁存并按 `≤30°/s` 平滑归平；`±150 mm` 迟滞窗 + 人工 `FaultReset` 上升沿复位 |
| [`control-spec.md`](./control-spec.md) | `OB30` 双原生 `PID_Compact` 整定律与 `TC-01 ~ TC-07B` 门控 | `K_plant = 122.29 mm/s²/deg`；锁定 `20 ms` 周期与 `Kp=0.13, Ti=45 s, Td=0.48 s, a=0.10`；模式自适应 `DWeighting (0↔1)` + 加速度前馈；完整 `TC-01 ~ TC-07B` 定量达标门槛 |

## 变更原则

修改任何跨领域参数时，必须先更新本目录对应文件并运行：

```powershell
pytest -v tests/test_specs_contract.py tests/test_protocol.py tests/test_kinematics.py
```
