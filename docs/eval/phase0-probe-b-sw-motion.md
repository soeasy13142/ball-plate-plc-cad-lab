# Phase 0 Probe-B：SolidWorks 2026 R-S-S 球铰配合性能与 Motion COM 能力实测报告

- **实测日期**：2026-12-22
- **环境**：`SOLIDWORKS 2026 SP05.4`（`34.5.4`）+ Python 3.11.15 (`pywin32 312`) + `cmotionsw.dll`
- **复现脚本**：[`probe_b_rss_and_motion.py`](../../cad/scripts/probe_b_rss_and_motion.py)（临时探针输出于仓库外 `C:\Users\V_qiz\Downloads\ball-plate-phase0-probes\probe-b\`）
- **结论**：**✅ PASS（全面超出 L2 门控，COM 避坑与 ADAMS 分工已明确锁定至 `ADR-0002`）**

---

## 1. 零件成型与真实质量属性校验

6 个最小探针零件均一次成型、`bodies = 1`、`save_err = 0`、包围盒误差 **`0.00 mm`**：

| 零件 | 实测包围盒 (mm) | 实体数 | 保存码 |
| --- | --- | --- | --- |
| `Base_P.SLDPRT` | `420.0 × 15.0 × 420.0` | `1` | `0` |
| `UJ_Cross_P.SLDPRT` | `32.0 × 8.0 × 32.0` | `1` | `0` |
| `Plate_P.SLDPRT` | `400.0 × 8.0 × 400.0` | `1` | `0` |
| `Crank_P.SLDPRT` | `67.0 × 12.0 × 8.0` | `1` | `0` |
| `TieRod_P.SLDPRT` | `6.0 × 100.0 × 6.0` | `1` | `0` |
| `Ball_P.SLDPRT`（`AISI 304`） | `25.0 × 25.0 × 25.0` | `1` | `0` |

**`Ball_P` 实测质量属性（`GetMassProperties`，`AISI 304` 密度 `8000 kg/m³`）**：
- 质量：`m_b = 0.065450 kg`（`65.45 g`）
- 体积：`8.18123 × 10⁻⁶ m³`
- 主转动惯量：`I1 = I2 = I3 = 4.090615 kg·mm²`
- 实心球纯滚动惯量系数验证：`I / (m_b R_b²) = 4.090615 / (0.0654498 × 12.5²) = 0.400000`（精确匹配 `2/5`，等效滚动加速度因子 `5/7 = 0.714286`）。

---

## 2. 闭环 R-S-S 球铰配合与 40 步 `EditRebuild3` 压测

### 2.1 配合策略与关键实测发现
1. **禁止直接用 `OriginProfileFeature`（`原点`）建配合**：`原点` 对 `RefPlane` 调 `AddMate5` 返回 `err = 0`（静默失败）；改用 **`RefPlane → InsertAxis2 → InsertReferencePoint(6)`** 生成一等 **`RefPoint`** 特征（`Pt_Pivot`、`Pt_JointX`、`Pt_CrankTip`、`Pt_RodBot`、`Pt_RodTop`）后，**全部 `15 / 15` 配合返回 `err = 1`（`swAddMateError_NoError`）**。
2. **90° 偏置角度配合防过零翻转**：`Plate_Tilt_X` / `Plate_Tilt_Y` 设为 `90° ± 15°`（`[75°, 105°]`），`Ball_X_Dist` / `Ball_Z_Dist` 相对 `-250 mm` 基准面设为 `250 ± 187.5 mm`（恒正），彻底消除过 `0°` / `0 mm` 翻转。
3. **角度极性实测校核**：当 `Plate_Tilt_X = 90° + 15° = 105°` 时，`Crank_X` 世界 Y 包围盒升至 `[71.55, 123.73] mm`（`+x` 端上抬）；当 `Plate_Tilt_X = 90° - 15° = 75°` 时，`Crank_X` 世界 Y 包围盒降至 **`[38.47, 88.40] mm`**（距 `15 mm` 底座顶面净空 **`23.47 mm`**，与解析预期 `38.7 mm` 吻合）。由此确认正增益驱动公式为 **`Plate_Tilt_X = 90° - θ_x`**。

### 2.2 40 步连续扫描性能（覆盖 `[-15°, +15°]²` 圆形扫掠 + 4 个极端对角）

| 指标 | 实测值 | 门控要求 | 判定 |
| --- | --- | --- | --- |
| 步数 / 配合错误 / 翻转 | `40 步 / 0 错 / 0 翻转` | `0 错 / 0 翻转` | ✅ PASS |
| 单步均值耗时 | **`66.61 ms`** | `≤ 250 ms` | ✅ 强通过（快 3.7×） |
| 中位 / P95 / 最大耗时 | `65.80 / 81.01 / 86.60 ms` | `≤ 250 ms` | ✅ PASS |
| 实测有效刷新率 | **`15.01 FPS`** | `≥ 4 FPS` | ✅ 强通过 |

---

## 3. SolidWorks Motion（`cmotionsw.dll`）COM 能力探测

| 探测项 | 实测结果 | 工程结论 |
| --- | --- | --- |
| `LoadAddIn(cmotionsw.dll)` | 返回 `0`（首次）/ `2`（已加载） | 插件可用 |
| `GetMotionStudyManager` + `StudyType = 4` | 成功获取 `运动算例 1` 并切换 `SolidWorksMotion (ADAMS)` | 注意：`ms.Activate` 须用 `com_get(ms, "Activate")`（属性式无参方法，直接 `()` 报 `bool not callable`） |
| `ITypeInfo` / 特征创建接口 | 无 `ITypeInfo`；`IMotionStudy` 仅暴露 `CreateDefinition (26)` / `CreateFeature (27)` / `Calculate (10)` / `Play (15)` / `SaveToAVI (19)` / `GetResults (5)`；无 `CreateContactFeature` / `CreateGravityFeature` / `CreateMotorFeature` | 晚绑定 Python COM 无法直接构建 3D 实体接触与导入 Data-Points CSV 马达；`TC-07A` 应采用“脚本导出马达 CSV + 极简 GUI 协同清单导入并求解导出 + 脚本解析对比”模式 |
| `ActivateModelTab` 切回模型页签 | 实测通过，切回后 `EditRebuild3` 立即恢复驱动 | L2 驱动附着时必须调用 `activate_model_tab(asm)` |
