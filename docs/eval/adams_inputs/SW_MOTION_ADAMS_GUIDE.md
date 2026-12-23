# SolidWorks Motion (ADAMS) `TC-07A` 真物理复验操作清单（`ADR-0002`）

1. 在 SolidWorks 2026 中打开 `projects/ball-plate/cad/models/BallPlateAssembly.SLDASM`，切到底部 **`运动算例 1`** 页签，算例类型切换为 **`Motion 分析`**（确认已加载 `SOLIDWORKS Motion` 插件）。
2. 在运动算例特征树的「配合」下，**右键压缩（仅在运动算例中）** 以下 5 个运动学驱动配合，使钢球仅受真实重力与 3D 接触、平板仅受双舵机旋转马达驱动：
   - `Plate_Tilt_X`、`Plate_Tilt_Y`
   - `Ball_On_Plate`、`Ball_X_Dist`、`Ball_Z_Dist`
3. 添加 **引力**：方向 `-Y`（`9810 mm/s²`）。
4. 添加 **3D 实体接触**：选中 `SteelBall-1` 与 `BalancePlate-1`，材质组合选 `钢(干) - 铝(干)` 或启用滚动摩擦，弹性恢复系数设为 `0.40`。
5. 添加 **旋转马达（数据点 CSV）**：
   - 马达 X：作用于 `ServoCrank-1` 绕 Z 轴，运动类型选「数据点 -> 位移（角度）」，导入 `free_roll_3deg_motor_x.csv`（或 `step_2p5s_motor_x.csv`）；
   - 马达 Y：作用于 `ServoCrank-2` 绕 X 轴，导入 `free_roll_3deg_motor_y.csv`（或 `step_2p5s_motor_y.csv`）。
6. 打开「运动算例属性」：每秒帧数设 **`200`**，积分器选 `GSTIFF`（或 `WSTIFF`），勾选「使用精确接触」，时间键拖至 **`2.5 s`**，点击「计算」。
7. 点击「结果和图解」-> 位移 -> 线性位移 -> `X 分量` 与 `Z 分量`（选中 `SteelBall-1` 质心），右键图解「输出 CSV」至 `docs/eval/adams_inputs/adams_ball_output.csv`。
8. 运行标定与误差对比脚本：
   ```powershell
   .\.venv\Scripts\python.exe projects\ball-plate\sim\adams_export_and_compare.py compare --adams-csv projects\ball-plate\docs\eval\adams_inputs\adams_ball_output.csv --scenario free_roll
   ```
