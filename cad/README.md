# `cad/` — SOLIDWORKS 2026 1:1 参数化 R-S-S 装配体与运动学渲染

本目录包含 1:1 桌面级双自由度球板机械装配体的全部源文件（**11 零件 / 15 实例 / 42 配合**）、100% Python COM 参数化建模/装配/零干涉检验脚本、轻量 PBR `.glb` 导出网格与长时轨迹渲染工具。

## 目录结构

| 路径 | 说明 |
| --- | --- |
| [`models/`](./models/) | 11 份 `.SLDPRT` 源零件 + 顶层装配体 `BallPlateAssembly.SLDASM`（5 极限位姿 **0 干涉**，逆解匹配误差 **`0.0000°`**） |
| [`exports/`](./exports/) | 11 个轻量 SolidWorks 导出 PBR `.glb` 网格（合计约 `810 KB`，已随仓跟踪，确保零工业软件开箱即享 60 FPS Web 3D）；`.STL` 与渲染帧由 `.gitignore` 排除 |
| [`scripts/sw_common.py`](./scripts/sw_common.py) | SOLIDWORKS 2026 SP05.4 `pywin32` 晚绑定避坑公共库（国标模板、动态基准面、一等 `RefPoint`、`AddMate5` 15 参、`ActivateModelTab`） |
| [`scripts/build_parts.py`](./scripts/build_parts.py) | 从 `specs/dimensions.yaml` 批量生成全部 11 个参数化零件并核对包围盒与质量属性 |
| [`scripts/build_assembly.py`](./scripts/build_assembly.py) | 全自动装配 15 实例、锁定极性符号、执行 5 极限位姿 `InterferenceDetectionManager` 0 干涉检查与 3D 逆解比对 |
| [`scripts/export_meshes.py`](./scripts/export_meshes.py) | 从源 `.SLDPRT` 导出米制 `.STL` 并打包为带 PBR 材质色的 glTF 2.0 `.glb` 供 Three.js 加载 |
| [`scripts/render_long_trajectory.py`](./scripts/render_long_trajectory.py) | `TC-07B` 运动学回放渲染器：支持输出 4×2 关键帧拼图与 48 帧带实时 `f(x)` 侧栏的 README Hero GIF |
| [`scripts/probe_b_rss_and_motion.py`](./scripts/probe_b_rss_and_motion.py) | Phase 0 `Probe-B`：40 步 R-S-S 配合压测（`15.01 FPS / 0 翻转`）与 `cmotionsw.dll` COM 能力探测脚本 |

## 关键机械构型与实测验证

- **核心机构**：`420×420×15 mm` 底座 + 中央立柱与真十字万向节（`Y_pivot = 180 mm`，`±18°` 净空）+ `400×400 mm` 有效滚球区（`6061 Alloy`，实测 `4.1835 kg`，严格平面无凹槽 + `12 mm` 防掉挡边）+ 两套正交旋转舵机 R-S-S 球铰连杆（`L_a = 135 mm, r_c = 55 mm, L_rod = 100 mm`）+ `Ø25 mm` `AISI 304` 钢球（`0.065450 kg`，`I/(mR²) = 0.400000`）。
- **防过零翻转驱动配合**：`Plate_Tilt_X = 90° - θ_x`、`Plate_Tilt_Y = 90° + θ_y`（`[75°, 105°]` 恒正），`Ball_X_Dist = 250 + x`、`Ball_Z_Dist = 250 - y`（`[62.5, 437.5] mm` 恒正），双 R-S-S 曲柄摇杆由一等 `RefPoint` 球铰配合自动闭环随动。
- **L2 真机驱动性能**：`TC-01 ~ TC-06` 全程累计渲染 **`1,309` 帧**，均值 **`64.67 ms`（`15.46 FPS`）**，P95 **`78.36 ms`**，`0` 错、`0` 翻转、`0` 限幅。

## 复现命令（需本机安装 SOLIDWORKS 2026）

```powershell
# 1. 重建全部 11 个参数化零件与 1:1 装配体（含 5 极姿 0 干涉与逆解自检）
.\.venv\Scripts\python.exe cad\scripts\build_parts.py
.\.venv\Scripts\python.exe cad\scripts\build_assembly.py

# 2. 重新导出 11 个 WebGL PBR .glb 网格
.\.venv\Scripts\python.exe cad\scripts\export_meshes.py

# 3. 渲染 TC-07B 4×2 关键帧拼图 或 48 帧 README Hero GIF
.\.venv\Scripts\python.exe cad\scripts\render_long_trajectory.py
.\.venv\Scripts\python.exe cad\scripts\render_long_trajectory.py --hero-gif --frames 48
```
