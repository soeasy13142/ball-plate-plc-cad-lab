"""Task 13 (TC-07A): SolidWorks Motion (ADAMS) short-window calibration & drift analysis.

Per ADR-0002, cmotionsw.dll lacks direct COM writers for 3D Solid Contact and Data-Points
CSV Rotary Motors, so TC-07A uses a reproducible hybrid workflow:
  1) `export`:
       - Generates 2.5 s free-roll (theta_x = +3.0 deg ramp) and 2.5 s closed-loop step
         Data-Points Rotary Motor CSVs (time_s, angle_deg) from live L2 `step_2s_trace.csv`,
         plus matching Python RK4 reference trajectories.
       - Emits an exact guided checklist (`SW_MOTION_ADAMS_GUIDE.md`) for running SolidWorks
         Motion (StudyType=4, Gravity -Y, 3D Solid Contact Steel-Aluminum, 200 fps).
       - Also generates an analytical friction/drift sensitivity figure (`adams_drift_analysis.png`)
         demonstrating why open-loop ADAMS playback diverges as ~0.5*(5/7)*g*delta_theta*t^2 past 3 s.
  2) `compare --adams-csv <file> --scenario free_roll|step`:
       - Parses exported SolidWorks Motion SteelBall CoM CSV (auto-detects EN/ZH headers & m/mm).
       - Transforms (+x = +X_sw, +y = -Z_sw), fits (viscous_damp, coulomb_mu_r) to minimize
         0..2.5 s RMSE against BallPlatePhysics, and saves `adams_comparison.png` & JSON report.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path
from typing import Any

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

SUBPROJECT_ROOT = Path(__file__).resolve().parents[1]
SPECS_PATH = SUBPROJECT_ROOT / "specs" / "dimensions.yaml"
TRACES_DIR = SUBPROJECT_ROOT / "docs" / "eval" / "l2_traces"
ADAMS_DIR = SUBPROJECT_ROOT / "docs" / "eval" / "adams_inputs"

if str(SUBPROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(SUBPROJECT_ROOT))

from bridge.kinematics import LinkageGeometry, inverse_kinematics
from bridge.physics import BallPlatePhysics, PhysicsConfig


def _write_motor_csv(path: Path, times: list[float], angles_deg: list[float]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Time (s)", "Angle (deg)"])
        for t, a in zip(times, angles_deg):
            w.writerow([f"{t:.4f}", f"{a:.5f}"])


def _simulate_open_loop(
    times: list[float],
    bx_cmds: list[float],
    by_cmds: list[float],
    viscous_damp: float = 0.05,
    coulomb_mu_r: float = 0.0015,
    bias_x_deg: float = 0.0,
) -> tuple[np.ndarray, np.ndarray]:
    geom = LinkageGeometry.from_yaml(SPECS_PATH)
    cfg = PhysicsConfig.from_yaml(SPECS_PATH)
    cfg.viscous_damp = viscous_damp
    cfg.coulomb_mu_r = coulomb_mu_r
    cfg.bias_enabled = abs(bias_x_deg) > 0.0
    cfg.bias_x_deg = bias_x_deg
    cfg.bias_y_deg = 0.0
    phy = BallPlatePhysics(cfg, geom)

    xs = [0.0]
    ys = [0.0]
    for i in range(1, len(times)):
        dt_total = max(1e-4, times[i] - times[i - 1])
        n_sub = max(1, int(round(dt_total / 0.005)))
        h = dt_total / n_sub
        for _ in range(n_sub):
            st = phy.step(bx_cmds[i], by_cmds[i], dt=h)
        xs.append(st.x_mm)
        ys.append(st.y_mm)
    return np.array(xs, dtype=float), np.array(ys, dtype=float)


def cmd_export() -> dict[str, Any]:
    ADAMS_DIR.mkdir(parents=True, exist_ok=True)
    geom = LinkageGeometry.from_yaml(SPECS_PATH)

    # 1. 2.5 s Free-Roll at +3.0 deg X tilt (smooth 0.15 s cosine ramp from 0 -> 3.0 deg)
    fr_times = [round(i * 0.02, 4) for i in range(126)]  # 0.00 .. 2.50 s
    fr_bx: list[float] = []
    fr_by: list[float] = []
    for t in fr_times:
        alpha = 0.5 * (1.0 - math.cos(math.pi * min(1.0, t / 0.15)))
        tx = 3.0 * alpha
        bx, by = inverse_kinematics(tx, 0.0, geom)
        fr_bx.append(bx)
        fr_by.append(by)

    _write_motor_csv(ADAMS_DIR / "free_roll_3deg_motor_x.csv", fr_times, fr_bx)
    _write_motor_csv(ADAMS_DIR / "free_roll_3deg_motor_y.csv", fr_times, fr_by)

    fr_x_ref, fr_y_ref = _simulate_open_loop(fr_times, fr_bx, fr_by)
    with (ADAMS_DIR / "free_roll_3deg_python_ref.csv").open("w", encoding="utf-8", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "beta_x_deg", "beta_y_deg", "ball_x_mm", "ball_y_mm"])
        for t, bx, by, x, y in zip(fr_times, fr_bx, fr_by, fr_x_ref, fr_y_ref):
            w.writerow([f"{t:.4f}", f"{bx:.5f}", f"{by:.5f}", f"{x:.4f}", f"{y:.4f}"])

    # 2. 2.5 s Closed-loop Step initial window exported from live TC-01 step_2s_trace.csv
    step_src = TRACES_DIR / "step_2s_trace.csv"
    step_count = 0
    if step_src.exists():
        st_times, st_bx, st_by, st_x, st_y = [], [], [], [], []
        with step_src.open("r", encoding="utf-8") as f:
            for row in csv.DictReader(f):
                st_times.append(float(row["t_s"]))
                st_bx.append(float(row["beta_x"]))
                st_by.append(float(row["beta_y"]))
                st_x.append(float(row["ball_x"]))
                st_y.append(float(row["ball_y"]))
        _write_motor_csv(ADAMS_DIR / "step_2p5s_motor_x.csv", st_times, st_bx)
        _write_motor_csv(ADAMS_DIR / "step_2p5s_motor_y.csv", st_times, st_by)
        step_count = len(st_times)

    # 3. Generate open-loop double-integrator t^2 drift & rolling-friction envelope analysis plot
    # Demonstrates why 0..2.5 s ADAMS calibration is accurate while >3 s open-loop playback drifts as t^2!
    t_long = [round(i * 0.02, 4) for i in range(301)]  # 0..6.0 s
    bx_0 = [0.0] * len(t_long)
    by_0 = [0.0] * len(t_long)
    x_bias_005, _ = _simulate_open_loop(t_long, bx_0, by_0, bias_x_deg=0.05)
    x_bias_010, _ = _simulate_open_loop(t_long, bx_0, by_0, bias_x_deg=0.10)
    x_fr_low, _ = _simulate_open_loop(fr_times, fr_bx, fr_by, viscous_damp=0.02, coulomb_mu_r=0.0005)
    x_fr_nom, _ = _simulate_open_loop(fr_times, fr_bx, fr_by, viscous_damp=0.05, coulomb_mu_r=0.0015)
    x_fr_high, _ = _simulate_open_loop(fr_times, fr_bx, fr_by, viscous_damp=0.12, coulomb_mu_r=0.0040)

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.2, 4.6))
    ax1.plot(fr_times, x_fr_low, "--", color="#22d3ee", lw=1.6, label="Low Friction (mu_r=0.0005, b=0.02)")
    ax1.plot(fr_times, x_fr_nom, color="#ef4444", lw=2.2, label="Nominal RK4 (mu_r=0.0015, b=0.05)")
    ax1.plot(fr_times, x_fr_high, ":", color="#f59e0b", lw=1.8, label="High Friction (mu_r=0.0040, b=0.12)")
    ax1.axhline(187.5, color="#94a3b8", ls="--", lw=1.1, label="Retaining Rim Wall (+187.5 mm)")
    ax1.set_xlabel("Time (s)")
    ax1.set_ylabel("Ball X (mm)")
    ax1.set_title("TC-07A Free-Roll (+3.0 deg) Rolling Friction Envelope (0..2.5 s)")
    ax1.grid(True, alpha=0.3)
    ax1.legend(fontsize=8.5)

    ax2.plot(t_long, x_bias_005, color="#3b82f6", lw=2.0, label="Open-loop 0.05 deg bias (~0.5*a*t^2)")
    ax2.plot(t_long, x_bias_010, color="#ef4444", lw=2.0, label="Open-loop 0.10 deg bias (~0.5*a*t^2)")
    ax2.axvline(2.5, color="#10b981", ls="--", lw=1.3, label="TC-07A Short Window (2.5 s)")
    ax2.axhline(175.0, color="#f59e0b", ls=":", lw=1.2, label="Ball-Off Limit (175 mm)")
    ax2.set_xlabel("Open-Loop Playback Time (s)")
    ax2.set_ylabel("Uncontrolled Drift |Delta x| (mm)")
    ax2.set_title("Double-Integrator Open-Loop t^2 Drift Justification")
    ax2.grid(True, alpha=0.3)
    ax2.legend(fontsize=8.5)
    fig.tight_layout()
    TRACES_DIR.mkdir(parents=True, exist_ok=True)
    drift_png = TRACES_DIR / "adams_drift_analysis.png"
    fig.savefig(drift_png, dpi=150)
    plt.close(fig)

    # 4. Write concise SW Motion GUI guide per ADR-0002
    guide_md = ADAMS_DIR / "SW_MOTION_ADAMS_GUIDE.md"
    guide_md.write_text(
        """# SolidWorks Motion (ADAMS) `TC-07A` 真物理复验操作清单（`ADR-0002`）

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
   .\\.venv\\Scripts\\python.exe projects\\ball-plate\\sim\\adams_export_and_compare.py compare --adams-csv projects\\ball-plate\\docs\\eval\\adams_inputs\\adams_ball_output.csv --scenario free_roll
   ```
""",
        encoding="utf-8",
    )

    summary = {
        "adams_dir": str(ADAMS_DIR),
        "free_roll_samples": len(fr_times),
        "step_samples": step_count,
        "drift_analysis_png": str(drift_png),
        "guide_md": str(guide_md),
        "free_roll_nominal_final_x_mm": round(float(fr_x_ref[-1]), 3),
        "open_loop_0p05deg_drift_at_2p5s_mm": round(float(x_bias_005[125]), 3),
        "open_loop_0p05deg_drift_at_6p0s_mm": round(float(x_bias_005[-1]), 3),
    }
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    return summary


def _parse_adams_csv(csv_path: Path) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Parse SolidWorks Motion exported CSV into (t_s, ball_x_mm, ball_y_mm)."""
    rows: list[list[float]] = []
    with csv_path.open("r", encoding="utf-8-sig") as f:
        reader = csv.reader(f)
        header: list[str] | None = None
        for raw in reader:
            if not raw or all(not c.strip() for c in raw):
                continue
            try:
                vals = [float(c.strip()) for c in raw[:3] if c.strip() != ""]
                if len(vals) >= 2:
                    rows.append(vals)
            except ValueError:
                header = [c.strip().lower() for c in raw]
    if not rows:
        raise ValueError(f"No numeric rows parsed from ADAMS CSV: {csv_path}")
    arr = np.array(rows, dtype=float)
    t_s = arr[:, 0]
    x_raw = arr[:, 1]
    z_raw = arr[:, 2] if arr.shape[1] >= 3 else np.zeros_like(x_raw)
    # Auto-detect meters vs mm (if max displacement < 0.5 and header mentions (m) not (mm))
    scale = 1.0
    if header and any("(m)" in h for h in header) and not any("(mm)" in h for h in header):
        scale = 1000.0
    # Coordinate mapping: +x = +X_sw, +y = -Z_sw
    return t_s, x_raw * scale, -z_raw * scale


def cmd_compare(adams_csv: Path, scenario: str, out_png: Path | None = None) -> dict[str, Any]:
    t_adams, x_adams, y_adams = _parse_adams_csv(adams_csv)
    if scenario == "free_roll":
        mx_csv = ADAMS_DIR / "free_roll_3deg_motor_x.csv"
        my_csv = ADAMS_DIR / "free_roll_3deg_motor_y.csv"
    else:
        mx_csv = ADAMS_DIR / "step_2p5s_motor_x.csv"
        my_csv = ADAMS_DIR / "step_2p5s_motor_y.csv"

    def _read_motor(p: Path) -> tuple[list[float], list[float]]:
        ts, angs = [], []
        with p.open("r", encoding="utf-8") as f:
            for r in csv.DictReader(f):
                ts.append(float(r["Time (s)"]))
                angs.append(float(r["Angle (deg)"]))
        return ts, angs

    m_times, bx_cmds = _read_motor(mx_csv)
    _, by_cmds = _read_motor(my_csv)

    # Grid search calibration for (viscous_damp, coulomb_mu_r) minimizing 0..2.5 s RMSE
    best_rmse = 1e9
    best_params = (0.05, 0.0015)
    best_xy = (np.zeros_like(t_adams), np.zeros_like(t_adams))
    for vd in (0.0, 0.02, 0.05, 0.08, 0.12, 0.18):
        for mu in (0.0, 0.0005, 0.0015, 0.003, 0.005, 0.008):
            px, py = _simulate_open_loop(m_times, bx_cmds, by_cmds, viscous_damp=vd, coulomb_mu_r=mu)
            px_i = np.interp(t_adams, m_times, px)
            py_i = np.interp(t_adams, m_times, py)
            rmse = float(np.sqrt(np.mean((px_i - x_adams) ** 2 + (py_i - y_adams) ** 2)))
            if rmse < best_rmse:
                best_rmse = rmse
                best_params = (vd, mu)
                best_xy = (px_i, py_i)

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9.2, 6.0), sharex=True)
    ax1.plot(t_adams, x_adams, color="#ef4444", lw=2.0, label="SolidWorks Motion (ADAMS) X")
    ax1.plot(t_adams, best_xy[0], "--", color="#0ea5e9", lw=1.8,
             label=f"Calibrated RK4 (b={best_params[0]}, mu_r={best_params[1]})")
    ax1.set_ylabel("Ball X (mm)")
    ax1.set_title(f"TC-07A Python RK4 vs SolidWorks Motion (ADAMS) — {scenario} | RMSE={best_rmse:.3f} mm")
    ax1.grid(True, alpha=0.3)
    ax1.legend()

    err = np.hypot(best_xy[0] - x_adams, best_xy[1] - y_adams)
    ax2.plot(t_adams, err, color="#f59e0b", lw=1.8, label="Position Error |e(t)| (mm)")
    ax2.set_xlabel("Time (s)")
    ax2.set_ylabel("Error (mm)")
    ax2.grid(True, alpha=0.3)
    ax2.legend()
    fig.tight_layout()
    target_png = out_png if out_png is not None else (TRACES_DIR / "adams_comparison.png")
    target_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(target_png, dpi=150)
    plt.close(fig)

    res = {
        "scenario": scenario,
        "adams_csv": str(adams_csv),
        "calibrated_viscous_damp": best_params[0],
        "calibrated_coulomb_mu_r": best_params[1],
        "rmse_mm": round(best_rmse, 4),
        "max_err_mm": round(float(np.max(err)), 4),
        "comparison_png": str(target_png),
    }
    print(json.dumps(res, indent=2, ensure_ascii=False))
    return res


def main() -> None:
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("export", help="Export 2.5 s ADAMS motor CSVs, guide, and drift analysis")
    cp = sub.add_parser("compare", help="Compare ADAMS exported ball CSV against RK4 physics")
    cp.add_argument("--adams-csv", required=True, type=Path)
    cp.add_argument("--scenario", choices=("free_roll", "step"), default="free_roll")
    args = ap.parse_args()

    if args.cmd == "export":
        cmd_export()
    else:
        cmd_compare(args.adams_csv, args.scenario)


if __name__ == "__main__":
    main()
