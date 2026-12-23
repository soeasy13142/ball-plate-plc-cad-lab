# `docs/eval/` — 阶段实测评估、真机验收报告与原始轨迹证据

本目录存放项目从 Phase 0 边界探针到 Phase 2 真机 L2 闭环及 ADAMS 复验的全部实测报告、高清截图、曲线图与机器可读数据。

## 报告与素材索引

| 报告 / 目录 | 阶段 | 核心实测结论 |
| --- | --- | --- |
| [`phase0-probe-a-plc-wincc.md`](./phase0-probe-a-plc-wincc.md) | Phase 0 | 实测抓出 `PID_Compact` 默认 `1.0 s` 周期暗坑与 `c·SP` 阶跃冲击；验证 `KTP1200 Basic PN` + `python-snap7` 并发 RTT `0.422 ms` 零冲突 |
| [`phase0-probe-b-sw-motion.md`](./phase0-probe-b-sw-motion.md) | Phase 0 | 实测 `RefPoint` 球铰 40 步扫掠 **`15.01 FPS` / 0 翻转**；探明 `cmotionsw.dll` 晚绑定边界并测得 `AISI 304` 钢球精确惯量 |
| [`phase2-l2-cosim-and-adams-report.md`](./phase2-l2-cosim-and-adams-report.md) | Phase 2 | 真机 `PLCSIM Advanced + RK4 + SolidWorks 2026` 闭环 **`TC-01 ~ TC-06` 6/6 全通**（S7 RTT `0.209 ms`、SW `15.46 FPS / 1309 帧`）、`TC-07A/B` 与终审安全加固总结 |
| [`l2_traces/`](./l2_traces/) | Phase 2 | 真机闭环 JSON 汇总（`l2_cosim_results.json`）、6 张高 DPI 验收曲线/拼图/Web HMI 实拍图及原始 `step_2s_trace.csv`、`circle_square_trace.csv` |
| [`adams_inputs/`](./adams_inputs/) | Phase 2 | `TC-07A` `2.5 s` 自由滚落与闭环阶跃数据点马达 CSV、参考真值与 [`SW_MOTION_ADAMS_GUIDE.md`](./adams_inputs/SW_MOTION_ADAMS_GUIDE.md) 操作清单 |
| [`sw_assembly_preview.png`](./sw_assembly_preview.png) · [`tia_hmi_compile_0_errors.png`](./tia_hmi_compile_0_errors.png) · [`wincc_simulator_verified.png`](./wincc_simulator_verified.png) | Phase 1 | 1:1 装配体零干涉渲染、TIA Portal V21.1 编译 0 Error 与 `WinCC RT Advanced Simulator` 在线实拍证据 |
