# 贡献与协作指南（Contributing）

感谢关注 `ball-plate-plc-cad-lab`！本项目是一个以**真实工业软件实测与可复现数字孪生闭环**为核心的开源机电工程仓库（Siemens S7-1500 `PID_Compact` × SOLIDWORKS 2026 R-S-S / ADAMS × 60 FPS WebGL），欢迎提交 Issue 讨论控制策略、反馈复现问题或贡献 PR。

## 协作前必读

1. **多 Agent 与工程规范**：先阅读 [`AGENTS.md`](./AGENTS.md)，了解契约优先（`specs/`）、`DB100` 分区写隔离与工业 IDE 互斥规则。
2. **原子提交与二进制规范**：提交前遵守 [`GIT.md`](./GIT.md) 的提交格式与资产入库边界。
3. **架构决策上下文**：关键技术取舍见 [`docs/adr/`](./docs/adr/README.md)。

## 改动流程建议

### 1. 跨领域参数变更（契约优先）
涉及机械连杆尺寸、坐标极性、`DB100` 字节偏移、安全阈值或 `TC-01 ~ TC-07B` 门控时：
- 先更新 `specs/` 下的唯一真源并单独提交；
- 再分别同步下游 `plc/`、`cad/`、`bridge/` 与 `tests/`，并确保 `pytest -v tests/` 全部通过。

### 2. 二进制 CAD / PLC 文件提交
- 严禁提交 `.STL`、录屏视频、TIA 解压编译缓存或本机锁文件（见 [`.gitignore`](./.gitignore)）；
- 修改 `.SLDPRT` / `.SLDASM` / `.zap21` 时，在 commit body 与 PR 中附上编译结果、零干涉校验与回归日志。

### 3. 本地敏感配置隔离
- 请勿提交 `.mcp.json`、`.env` 或任何含本机绝对用户路径的配置；新增 MCP 工具请更新 [`.mcp.json.example`](./.mcp.json.example) 与 [`docs/environment.md`](./docs/environment.md)。
