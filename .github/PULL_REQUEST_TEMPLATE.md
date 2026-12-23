## 变更摘要

- 本 PR 解决的问题 / 所属阶段（Phase 0 / 1 / 2 / 3）：
- 关联 Issue 或 ADR（如有）：

## 变更类型

- [ ] `spec`：机电共享契约更新（`specs/`）
- [ ] `eval`：阶段实测验收与标定报告（`docs/eval/`）
- [ ] `adr`：架构决策记录（`docs/adr/`）
- [ ] `plc`：S7-1500 SCL / `PID_Compact` / WinCC HMI 程序与验收脚本
- [ ] `cad`：SolidWorks 零件 / 装配体 / Motion / COM 脚本
- [ ] `bridge` / `sim`：RK4 物理引擎、L2 桥接、Web 3D HMI 或验收脚本
- [ ] `docs` / `repo`：文档与仓库配置

## 实测校验与二进制说明

> 若包含 `.SLDPRT` / `.SLDASM` / `.zap21` / `.glb` 等二进制改动，请必填修改内容、依据及校验结果。

- 校验方式与结果（如 `pytest -v tests/`、`0 Error / 0 Warning` 编译、5 极限位姿 0 干涉、实机 `TC-01 ~ TC-06` 指标）：

## 提交前自检

- [ ] 遵循 `GIT.md` 的原子提交格式与 `AGENTS.md` 规范
- [ ] 未包含 `.mcp.json`、`.env`、临时锁文件、`.STL`、录屏或个人绝对路径
- [ ] 涉及跨领域参数变更时，已优先更新 `specs/` 真源并同步下游与测试
