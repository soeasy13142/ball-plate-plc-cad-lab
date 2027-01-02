# GIT.md — 细粒度原子提交与二进制资产规范

本文件约束 `ball-plate-plc-cad-lab` 的 Git 提交方式与二进制资产入库规则。**核心原则：一个提交 = 一个可独立说明的逻辑变更。**

## 分支策略

本项目为公开展示与实验仓库，日常验证通过后直接提交到 `main`；高风险实验性重构可创建临时分支并在验证通过后合并。

## 提交信息格式

```text
<type>(<scope>): <subject>

<body>
```

### type
- `feat`：新增规格、PLC 功能块、CAD 零件/装配、物理/桥接模块或 Web 功能
- `fix`：修复控制逻辑、运动学/配合错误、通信问题或安全缺陷
- `ref`：重构代码或结构而不改变既有外部行为
- `docs`：文档、README、ADR、评估报告与演示素材更新
- `test`：离线单测、真机闭环验收脚本与实测数据
- `chore`：仓库配置（`.gitignore`、`requirements.txt`、`.github/`、目录整理）

### scope
`repo` | `spec` | `eval` | `adr` | `plc` | `cad` | `bridge` | `sim` | `docs`

### 二进制提交说明（必填 commit body）
凡涉及 `.SLDPRT`、`.SLDASM`、`.zap21` 或 `.glb` 的提交，应在 commit body 中写清：
1. 修改了哪些零件/配合/程序块；
2. 改动原因与对应契约或 ADR；
3. 修改后的校验结果（如 `0 Error / 0 Warning`、5 极限位姿 `0` 干涉、逆解误差）。

## 二进制资产入库策略

| 文件类型 | 入库策略 | 说明 |
| --- | --- | --- |
| `.SLDPRT` / `.SLDASM` | **允许入库** | 11 零件 + 1 顶层装配体（合计约 1.7 MB），附完整参数化生成脚本 |
| `cad/exports/*.glb` | **允许入库** | 11 个轻量 PBR 网格（合计约 810 KB），保障零工业软件访客开箱即享 60 FPS 3D |
| `plc/archive/*.zap21` | **允许入库** | 精简压缩工程归档（约 1.0 MB），与 `plc/src/` 纯文本源码配对 |
| `docs/assets/*.gif` & `docs/eval/**/*.png` | **允许入库** | README 演示动图与已验真实机证据图 |
| `.STL` / `.3MF` / `.OBJ` / `.mp4` / 求解与 IDE 缓存 | **禁止入库** | 可由源文件重建或体积过大，统一由 `.gitignore` 排除 |
| 外部 MCP Server 源码或本机绝对路径 | **禁止入库** | 统一通过 `.mcp.json.example` 与 `docs/environment.md` 说明接入 |
