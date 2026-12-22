# ADR-0002：SolidWorks 2026 R-S-S 球铰驱动策略与 ADAMS 物理复验工作流

- **状态**：已验证（待 Phase 0 Gate 用户确认）
- **日期**：2026-12-22
- **依据**：[`phase0-probe-b-sw-motion.md`](../eval/phase0-probe-b-sw-motion.md)

---

## 1. 背景与决策问题
需要确定两项影响 Phase 1 CAD 建模与 Phase 2 L2 联调/ADAMS 复验的架构决定：
1. L2 实时驱动装配体时，采用“直接驱动平板 `Plate_Tilt_X/Y` 让双 R-S-S 连杆随动”还是“驱动舵机 `Servo_Crank_X/Y` 反推平板”，以及如何彻底杜绝配合过零翻转；
2. `TC-07A`（`2–3 s` ADAMS 真实接触/重力/滚动摩擦标定）与 `TC-07B`（长时画圆/画方渲染）的自动化与 GUI 协同边界。

---

## 2. 决策内容

### 决策 A：全 `RefPoint` 球铰 + 90° 偏置平板角驱动（双 R-S-S 连杆由 SW 求解器自动随动）
- 所有万向节枢轴、球铰中心（`Pt_Pivot`、`Pt_JointX/Y`、`Pt_CrankTip`、`Pt_RodBot/Top`）统一通过 **`RefPlane → InsertAxis2 → InsertReferencePoint(6)`** 创建为一等 `RefPoint` 特征，禁止直接对 `OriginProfileFeature` 建配合。
- L2 实时驱动 4 个永不过零的配合尺寸：
  - `Plate_Tilt_X`：`90° - θ_x`（`[75°, 105°]`）；
  - `Plate_Tilt_Y`：`90° ± θ_y`（`[75°, 105°]`，正负号在 Task 6 构建时用世界包围盒二次确认）；
  - `Ball_X_Dist`：`250.0 + x_mm`（`[62.5, 437.5] mm`）；
  - `Ball_Z_Dist`：`250.0 - y_mm`（`[62.5, 437.5] mm`）。
- 两套正交 R-S-S 曲柄摇杆由 SolidWorks 球铰 `RefPoint` 配合自动闭环随动。Probe-B 实测 40 步覆盖 `[-15°, +15°]²` 达到 **`66.61 ms`（`15.01 FPS`）、`0` 错、`0` 翻转**；预计完整 11 零件双连杆装配体仍可稳定保持 `6–12 FPS`（远超 `≥ 4 FPS` 门控）。
- 注意：`com_get()` 必须排除带 `_oleobj_` 的 `CDispatch` 对象（避免误调 `DISPID_VALUE`），且 `ms.Activate` 须用 `com_get(ms, "Activate")` 调用。

### 决策 B：`TC-07A` 采用“脚本生成/分析 CSV + 极简 SW Motion GUI 清单”协同，`TC-07B` 全自动 COM 渲染
- Probe-B 证实 `cmotionsw.dll` 晚绑定无 `ITypeInfo` 且不直接暴露 3D Solid Contact 与 Data-Points CSV 马达写入 API。
- 因此 **`TC-07A`（2.5 s 短时真物理标定）** 采用与 WinCC 一致的混合协同模式：
  1. `sim/adams_export_and_compare.py export` 自动输出 `2.5 s` 自由滚落与闭环阶跃起始段舵机角 CSV（`time_s, angle_deg`）；
  2. 在 `BallPlateAssembly.SLDASM` 预置的 `Motion Study 1 (SolidWorks Motion)` 中按精简清单加载重力 (`-Y`)、钢球-平板 3D 实体接触（含滚动摩擦）与数据点旋转马达 CSV，点击计算并导出钢球质心位移 CSV（注意在 Motion Study 中临时抑制 `Ball_On_Plate / Ball_X_Dist / Ball_Z_Dist / Plate_Tilt_X / Plate_Tilt_Y` 运动学配合，使钢球仅受真实接触与重力、平板仅受双舵机马达驱动！）；
  3. `sim/adams_export_and_compare.py compare` 自动坐标转换、标定 Python 物理内核滚动阻尼、输出对比误差曲线与长时双积分器漂移分析。
- **`TC-07B`（12–16 s 全程画圆/画方演示）** 100% 由 `cad/scripts/render_long_trajectory.py` 在模型页签（`activate_model_tab` + `DisplayMode = 5`）自动驱动运动学配合输出关键帧拼图与演示视频。

---

## 3. 后果与风险缓解
- **正面影响**：消除 SW COM 配合翻转与 `ITypeInfo` 阻塞风险，同时保证 ADAMS 物理复验中钢球处于完全自由 6-DOF 真实接触状态（无运动学配合干涉）。
- **需注意**：Task 6 建模时须在 `BallPlateAssembly.SLDASM` 中将 `Ball_On_Plate / Ball_X_Dist / Ball_Z_Dist` 与 `Plate_Tilt_X/Y` 命名清晰分组，便于在 Motion Study 算例里一键抑制切换为真物理自由滚球模式。
