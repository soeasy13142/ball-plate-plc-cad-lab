# `sim/` — 真机 L2 闭环自动化验收与 ADAMS 物理标定脚本

本目录存放面向真机联调与多体动力学交叉验证的端到端自动化验收脚本（对应 `specs/control-spec.md` 中的 `TC-01 ~ TC-07A`）。

## 脚本清单

| 脚本 | 对应验收用例 | 功能与输出产物 |
| --- | --- | --- |
| [`verify_l2_cosim.py`](./verify_l2_cosim.py) | **`TC-01 ~ TC-06`** | 直连 `S7-PLCSIM Advanced V9.0`（+ 可选 `--sw` 驱动 SolidWorks 2026 COM），自动执行定点阶跃、画圆（纯 PID vs 前馈）、画方、脉冲外扰、在线三组 PID 调参、掉板/急停安全联锁与 200 次 S7 RTT 压测；产出 [`docs/eval/l2_traces/`](../docs/eval/l2_traces/) 全部曲线图、原始轨迹 CSV 与机器可读 JSON 结论 |
| [`adams_export_and_compare.py`](./adams_export_and_compare.py) | **`TC-07A`** | `export` 子命令导出 `2.5 s` 自由滚落与闭环阶跃数据点马达 CSV、双积分器开环漂移分析图与 SW Motion GUI 操作清单；`compare` 子命令自动将 SolidWorks Motion (ADAMS) 导出的质心位移 CSV 与 RK4 物理内核网格拟合标定 `(viscous_damp, coulomb_mu_r)` 并绘制对比图 |

## 常用命令

```powershell
# 全量真机 TC-01 ~ TC-06 闭环验收（需 PLCSIM Advanced 运行于 192.168.0.1）
.\.venv\Scripts\python.exe sim\verify_l2_cosim.py --host 192.168.0.1 --sw

# TC-07A：导出 ADAMS 短时马达 CSV 与漂移分析图
.\.venv\Scripts\python.exe sim\adams_export_and_compare.py export

# TC-07A：比对 SolidWorks Motion 导出的钢球位移 CSV 并自动标定滚动摩擦
.\.venv\Scripts\python.exe sim\adams_export_and_compare.py compare --adams-csv docs\eval\adams_inputs\adams_ball_output.csv --scenario free_roll
```
