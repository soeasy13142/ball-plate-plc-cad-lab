"""Task 12: Live end-to-end L2 Co-Simulation Acceptance Suite (TC-01 .. TC-06).

Runs live against:
  - S7-PLCSIM Advanced V9.0 (192.168.0.1, OB30 = 20 ms, dual native PID_Compact_X/Y)
  - 200 Hz (5 ms) RK4 coupled Euler-Lagrange Python physics engine (UseExternalSensor = TRUE)
  - Optional live SolidWorks 2026 COM driver (--sw -> BallPlateAssembly.SLDASM)

Generates high-DPI Matplotlib evidence plots & CSV traces under:
  projects/ball-plate/docs/eval/l2_traces/
    - l2_cosim_results.json
    - step_overshoot.png
    - circle_ff_comparison.png
    - square_tracking.png
    - disturbance_and_tuning.png
    - step_2s_trace.csv          (for Task 13 TC-07A ADAMS calibration)
    - circle_square_trace.csv    (for Task 13 TC-07B SW kinematic render)

Usage:
  .venv/Scripts/python.exe projects/ball-plate/sim/verify_l2_cosim.py --host 192.168.0.1 --sw
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
import time
from pathlib import Path
from typing import Any

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

SUBPROJECT_ROOT = Path(__file__).resolve().parents[1]
SPECS_PATH = SUBPROJECT_ROOT / "specs" / "dimensions.yaml"
OUT_DIR = SUBPROJECT_ROOT / "docs" / "eval" / "l2_traces"

if str(SUBPROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(SUBPROJECT_ROOT))

from bridge.engine import (
    CoSimEngine,
    TraceSample,
    compute_circle_metrics,
    compute_square_metrics,
    compute_step_metrics,
)
from bridge.kinematics import LinkageGeometry
from bridge.physics import BallPlatePhysics, PhysicsConfig
from bridge.plc_client import MockPLCClient, Snap7PLCClient
from bridge.protocol import (
    STATE_FAULT_BALL_OFF,
    STATE_FAULT_ESTOP,
    STATE_IDLE,
)
from bridge.sw_driver import AsyncSolidWorksDriver


def _save_csv(path: Path, samples: list[TraceSample]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    t0 = samples[0].t_s if samples else 0.0
    with path.open("w", encoding="utf-8", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "sp_x", "sp_y", "ball_x", "ball_y", "theta_x", "theta_y", "beta_x", "beta_y", "state"])
        for s in samples:
            w.writerow([
                f"{s.t_s - t0:.4f}", f"{s.sp_x:.4f}", f"{s.sp_y:.4f}",
                f"{s.ball_x:.4f}", f"{s.ball_y:.4f}",
                f"{s.theta_x:.4f}", f"{s.theta_y:.4f}",
                f"{s.beta_x:.4f}", f"{s.beta_y:.4f}",
                int(s.state),
            ])


def _run_realtime_steps(engine: CoSimEngine, duration_s: float, realtime: bool) -> list[TraceSample]:
    n = int(round(duration_s / engine.dt_plc_s))
    out: list[TraceSample] = []
    next_t = time.perf_counter()
    for _ in range(n):
        engine.step_once()
        out.append(engine.get_trace()[-1])
        if realtime:
            next_t += engine.dt_plc_s
            rem = next_t - time.perf_counter()
            if rem > 0.0:
                time.sleep(rem)
            elif rem < -0.1:
                next_t = time.perf_counter()
    return out


def _reset_to_idle(engine: CoSimEngine, realtime: bool) -> None:
    engine.physics.reset(0.0, 0.0)
    engine.send_cmd({
        "enable": False,
        "estop": False,
        "fault_reset": True,
        "feedforward_enable": False,
        "use_external_sensor": True,
        "sim_reset_pulse": True,
        "mode": 0,
        "manual_sp_x_mm": 0.0,
        "manual_sp_y_mm": 0.0,
        "kp_x": 0.13, "ti_x": 45.0, "td_x": 0.48,
        "kp_y": 0.13, "ti_y": 45.0, "td_y": 0.48,
        "tilt_limit_deg": 15.0,
        "ff_gain": 1.0,
        "tuning_apply_pulse": True,
    })
    _run_realtime_steps(engine, 0.16, realtime)
    engine.physics.reset(0.0, 0.0)
    engine.send_cmd({"fault_reset": False, "sim_reset_pulse": False, "tuning_apply_pulse": False})
    _run_realtime_steps(engine, 0.20, realtime)


def _plot_step(samples: list[TraceSample], kpi: dict[str, float], out_png: Path) -> None:
    t0 = samples[0].t_s
    t = [s.t_s - t0 for s in samples]
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9.5, 6.2), sharex=True)
    ax1.plot(t, [s.sp_x for s in samples], "--", color="#0ea5e9", label="SP X (80 mm)")
    ax1.plot(t, [s.ball_x for s in samples], color="#ef4444", lw=2.0, label="Ball X (mm)")
    ax1.plot(t, [s.sp_y for s in samples], "--", color="#64748b", label="SP Y (60 mm)")
    ax1.plot(t, [s.ball_y for s in samples], color="#f59e0b", lw=1.8, label="Ball Y (mm)")
    ax1.set_ylabel("Position (mm)")
    ax1.set_title(
        f"TC-01 Live S7-1500 PID_Compact Step (0,0)->(80,60) mm\n"
        f"Mp_X={kpi['mp_x_pct']:.2f}%, Ts_X={kpi['ts_x_s']:.2f}s, e_ss=({kpi['ess_x_mm']:.2f}, {kpi['ess_y_mm']:.2f}) mm",
        fontsize=10.5,
    )
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="lower right", ncol=2)

    ax2.plot(t, [s.theta_x for s in samples], color="#10b981", lw=1.6, label="Plate Tilt X (deg)")
    ax2.plot(t, [s.theta_y for s in samples], color="#8b5cf6", lw=1.6, label="Plate Tilt Y (deg)")
    ax2.set_xlabel("Time (s)")
    ax2.set_ylabel("Plate Tilt (deg)")
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc="upper right")
    fig.tight_layout()
    fig.savefig(out_png, dpi=150)
    plt.close(fig)


def _plot_circle_compare(
    lap_off: list[TraceSample],
    lap_on: list[TraceSample],
    kpi_off: dict[str, float],
    kpi_on: dict[str, float],
    out_png: Path,
) -> None:
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 5.2))
    ang = np.linspace(0, 2 * np.pi, 200)
    ax1.plot(80 * np.cos(ang), 80 * np.sin(ang), "--", color="#0ea5e9", lw=1.4, label="Target R=80 mm")
    ax1.plot([s.ball_x for s in lap_off], [s.ball_y for s in lap_off], color="#f59e0b", lw=1.8,
             label=f"Pure PID (Track={kpi_off['track_rmse_mm']:.2f}, Cont={kpi_off['contour_rmse_mm']:.2f} mm)")
    ax1.plot([s.ball_x for s in lap_on], [s.ball_y for s in lap_on], color="#ef4444", lw=2.0,
             label=f"PID + FF (Track={kpi_on['track_rmse_mm']:.2f}, Cont={kpi_on['contour_rmse_mm']:.2f} mm)")
    ax1.set_aspect("equal", "box")
    ax1.set_xlim(-110, 110)
    ax1.set_ylim(-110, 110)
    ax1.set_xlabel("X (mm)")
    ax1.set_ylabel("Y (mm)")
    ax1.set_title("TC-02 Circle Tracking f(x) — Pure PID vs Feedforward")
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="lower center", fontsize=8.5)

    t_off = [s.t_s - lap_off[0].t_s for s in lap_off]
    t_on = [s.t_s - lap_on[0].t_s for s in lap_on]
    e_off = [math.hypot(s.ball_x - s.sp_x, s.ball_y - s.sp_y) for s in lap_off]
    e_on = [math.hypot(s.ball_x - s.sp_x, s.ball_y - s.sp_y) for s in lap_on]
    ax2.plot(t_off, e_off, color="#f59e0b", lw=1.8, label="Pure PID |Err| (mm)")
    ax2.plot(t_on, e_on, color="#ef4444", lw=2.0, label="PID + FF |Err| (mm)")
    ax2.axhline(2.5, color="#10b981", ls="--", lw=1.2, label="FF Gate (2.5 mm)")
    ax2.set_xlabel("Lap Time (s)")
    ax2.set_ylabel("Tracking Error |e| (mm)")
    ax2.set_title("Tracking Error Comparison over Full 8 s Lap")
    ax2.grid(True, alpha=0.3)
    ax2.legend()
    fig.tight_layout()
    fig.savefig(out_png, dpi=150)
    plt.close(fig)


def _plot_square(lap_sq: list[TraceSample], kpi_sq: dict[str, float], out_png: Path) -> None:
    fig, ax = plt.subplots(figsize=(6.4, 6.2))
    sq = [(-70, -70), (70, -70), (70, 70), (-70, 70), (-70, -70)]
    ax.plot([p[0] for p in sq], [p[1] for p in sq], "--", color="#0ea5e9", lw=1.5, label="Target 140x140 mm")
    ax.plot([s.ball_x for s in lap_sq], [s.ball_y for s in lap_sq], color="#ef4444", lw=2.0, label="Actual Ball Path")
    ax.set_aspect("equal", "box")
    ax.set_xlim(-105, 105)
    ax.set_ylim(-105, 105)
    ax.set_xlabel("X (mm)")
    ax.set_ylabel("Y (mm)")
    ax.set_title(
        f"TC-03 Square 140 mm (3 s/edge)\n"
        f"CornerOver={kpi_sq['corner_overshoot_mm']:.2f} mm, "
        f"MidTrack={kpi_sq['mid_edge_track_err_mm']:.2f} mm, MidCont={kpi_sq['mid_edge_contour_err_mm']:.2f} mm",
        fontsize=10.5,
    )
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(out_png, dpi=150)
    plt.close(fig)


def _plot_disturbance_and_tuning(
    imp_samples: list[TraceSample],
    imp_kpi: dict[str, float],
    tune_traces: dict[str, list[TraceSample]],
    out_png: Path,
) -> None:
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.5, 4.8))
    t0 = imp_samples[0].t_s
    ax1.plot([s.t_s - t0 for s in imp_samples], [s.ball_x for s in imp_samples], color="#ef4444", lw=2.0, label="Ball X (mm)")
    ax1.axhline(1.5, color="#10b981", ls="--", lw=1.0, label="±1.5 mm recovery band")
    ax1.axhline(-1.5, color="#10b981", ls="--", lw=1.0)
    ax1.set_xlabel("Time since +150 mm/s impulse (s)")
    ax1.set_ylabel("Ball X (mm)")
    ax1.set_title(f"TC-04 Impulse Recovery | Peak={imp_kpi['peak_x_mm']:.1f} mm, Rec={imp_kpi['recovery_s']:.2f} s")
    ax1.grid(True, alpha=0.3)
    ax1.legend()

    colors = {"underdamped": "#f59e0b", "lightly_damped": "#3b82f6", "nominal": "#10b981"}
    for label, tr in tune_traces.items():
        tt0 = tr[0].t_s
        ax2.plot([s.t_s - tt0 for s in tr], [s.ball_x for s in tr], color=colors[label], lw=1.9, label=label)
    ax2.axhline(60.0, color="#94a3b8", ls="--", lw=1.2, label="Target 60 mm")
    ax2.set_xlabel("Step Time (s)")
    ax2.set_ylabel("Ball X (mm)")
    ax2.set_title("TC-05 Online PID_Compact Tuning Comparison")
    ax2.grid(True, alpha=0.3)
    ax2.legend()
    fig.tight_layout()
    fig.savefig(out_png, dpi=150)
    plt.close(fig)


def run_acceptance(host: str, use_sw: bool, backend: str = "plcsim") -> dict[str, Any]:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    realtime = backend == "plcsim"
    plc = Snap7PLCClient(host, 0, 1) if backend == "plcsim" else MockPLCClient()
    plc.connect()

    sw_drv = AsyncSolidWorksDriver(specs_path=SPECS_PATH) if use_sw else None
    if sw_drv is not None:
        sw_drv.start()
        # Wait up to 15 s for SW COM attachment
        t_w0 = time.perf_counter()
        while time.perf_counter() - t_w0 < 15.0:
            st_sw = sw_drv.get_stats()
            if st_sw["attached"] or st_sw["last_error"]:
                break
            time.sleep(0.2)

    physics = BallPlatePhysics(PhysicsConfig.from_yaml(SPECS_PATH), LinkageGeometry.from_yaml(SPECS_PATH))
    engine = CoSimEngine(plc=plc, physics=physics, sw_driver=sw_drv)
    results: dict[str, Any] = {"backend": backend, "host": host, "sw_enabled": use_sw}

    try:
        # ------------------------------------------------------------------
        # TC-01: Step (0,0) -> (80, 60) mm
        # ------------------------------------------------------------------
        print("[TC-01] Running live step (0,0) -> (80,60) mm ...", flush=True)
        _reset_to_idle(engine, realtime)
        engine.send_cmd({"enable": True, "mode": 1, "manual_sp_x_mm": 80.0, "manual_sp_y_mm": 60.0})
        tc01_trace = _run_realtime_steps(engine, 6.0, realtime)
        snap01 = engine.get_state()["telemetry"]
        tc01_kpi = compute_step_metrics(tc01_trace, 80.0, 60.0)
        tc01_kpi["pid_state_x"] = snap01["pid_state_x"]
        tc01_kpi["pid_state_y"] = snap01["pid_state_y"]
        tc01_kpi["pid_error_bits_x"] = snap01["pid_error_bits_x"]
        tc01_kpi["pid_error_bits_y"] = snap01["pid_error_bits_y"]
        _save_csv(OUT_DIR / "step_2s_trace.csv", tc01_trace[:126])  # 0.00..2.50 s for TC-07A ADAMS
        _plot_step(tc01_trace, tc01_kpi, OUT_DIR / "step_overshoot.png")
        results["TC-01"] = tc01_kpi
        print(f"[TC-01] {tc01_kpi}", flush=True)

        # ------------------------------------------------------------------
        # TC-02: Circle R=80 mm, T=8 s (Pure PID OFF vs Feedforward ON)
        # ------------------------------------------------------------------
        print("[TC-02] Running Circle R=80, T=8s (FF OFF then FF ON) ...", flush=True)
        _reset_to_idle(engine, realtime)
        engine.send_cmd({
            "enable": True, "mode": 2, "feedforward_enable": False,
            "circle_radius_mm": 80.0, "circle_period_s": 8.0,
        })
        c_off_all = _run_realtime_steps(engine, 16.5, realtime)
        lap_off = c_off_all[-400:]  # last full 8.0 s lap
        kpi_off = compute_circle_metrics(lap_off, 80.0)

        engine.send_cmd({"feedforward_enable": True})
        c_on_all = _run_realtime_steps(engine, 11.0, realtime)
        lap_on = c_on_all[-400:]  # full 8.0 s lap with FF ON
        kpi_on = compute_circle_metrics(lap_on, 80.0)
        _plot_circle_compare(lap_off, lap_on, kpi_off, kpi_on, OUT_DIR / "circle_ff_comparison.png")
        results["TC-02"] = {"ff_off": kpi_off, "ff_on": kpi_on}
        print(f"[TC-02] {results['TC-02']}", flush=True)

        # ------------------------------------------------------------------
        # TC-03: Square 140 mm, 3 s/edge (FF ON)
        # ------------------------------------------------------------------
        print("[TC-03] Running Square 140 mm (3 s/edge) ...", flush=True)
        engine.send_cmd({
            "enable": True, "mode": 3, "feedforward_enable": True,
            "square_side_mm": 140.0, "square_edge_time_s": 3.0,
        })
        sq_all = _run_realtime_steps(engine, 17.0, realtime)
        lap_sq = sq_all[-600:]  # full 12.0 s lap
        kpi_sq = compute_square_metrics(lap_sq, 140.0)
        _plot_square(lap_sq, kpi_sq, OUT_DIR / "square_tracking.png")
        # Save combined 16 s circle (8s) + square (8s) trace for TC-07B SW kinematic render
        _save_csv(OUT_DIR / "circle_square_trace.csv", lap_on + lap_sq[:400])
        results["TC-03"] = kpi_sq
        print(f"[TC-03] {kpi_sq}", flush=True)

        # ------------------------------------------------------------------
        # TC-04: Impulse Disturbance +150 mm/s at (0,0)
        # ------------------------------------------------------------------
        print("[TC-04] Running Impulse Disturbance +150 mm/s ...", flush=True)
        _reset_to_idle(engine, realtime)
        engine.send_cmd({"enable": True, "mode": 1, "manual_sp_x_mm": 0.0, "manual_sp_y_mm": 0.0})
        _run_realtime_steps(engine, 0.5, realtime)
        engine.inject_disturbance(150.0, 0.0)
        imp_tr = _run_realtime_steps(engine, 5.0, realtime)
        t0_i = imp_tr[0].t_s
        peak_x = max(abs(s.ball_x) for s in imp_tr)
        outside = [s.t_s - t0_i for s in imp_tr if abs(s.ball_x) > 1.5]
        rec_s = outside[-1] if outside else 0.0
        tc04_kpi = {
            "peak_x_mm": round(peak_x, 3),
            "recovery_s": round(rec_s, 3),
            "final_x_mm": round(imp_tr[-1].ball_x, 3),
            "no_ball_off": peak_x < 175.0,
        }
        results["TC-04"] = tc04_kpi
        print(f"[TC-04] {tc04_kpi}", flush=True)

        # ------------------------------------------------------------------
        # TC-05: Online PID Tuning Switch & Bumplessness (Review Focus #2)
        # ------------------------------------------------------------------
        print("[TC-05] Running Online PID_Compact Tuning Comparison ...", flush=True)
        presets = [
            ("underdamped", 0.16, 45.0, 0.22),
            ("lightly_damped", 0.15, 45.0, 0.28),
            ("nominal", 0.13, 45.0, 0.48),
        ]
        tune_traces: dict[str, list[TraceSample]] = {}
        tune_mp: dict[str, float] = {}
        max_tune_bump = 0.0
        tune_err_bits = 0
        for label, kp, ti, td in presets:
            _reset_to_idle(engine, realtime)
            engine.send_cmd({"enable": True, "mode": 1, "manual_sp_x_mm": 0.0, "manual_sp_y_mm": 0.0})
            _run_realtime_steps(engine, 0.3, realtime)
            u_pre = engine.get_state()["actuator"]["plate_tilt_cmd_x_deg"]
            engine.send_cmd({
                "kp_x": kp, "ti_x": ti, "td_x": td,
                "kp_y": kp, "ti_y": ti, "td_y": td,
                "tuning_apply_pulse": True,
            })
            _run_realtime_steps(engine, 0.04, realtime)
            u_post = engine.get_state()["actuator"]["plate_tilt_cmd_x_deg"]
            max_tune_bump = max(max_tune_bump, abs(u_post - u_pre))
            engine.send_cmd({"tuning_apply_pulse": False, "manual_sp_x_mm": 60.0, "manual_sp_y_mm": 0.0})
            tr = _run_realtime_steps(engine, 4.5, realtime)
            tune_traces[label] = tr
            tune_mp[label] = compute_step_metrics(tr, 60.0, 0.0)["mp_x_pct"]
            tel_t = engine.get_state()["telemetry"]
            tune_err_bits |= int(tel_t["pid_error_bits_x"]) | int(tel_t["pid_error_bits_y"])

        _plot_disturbance_and_tuning(imp_tr, tc04_kpi, tune_traces, OUT_DIR / "disturbance_and_tuning.png")
        results["TC-05"] = {
            "mp_pct_by_preset": tune_mp,
            "max_switch_bump_deg": round(max_tune_bump, 4),
            "pid_error_bits_or": tune_err_bits,
        }
        print(f"[TC-05] {results['TC-05']}", flush=True)

        # ------------------------------------------------------------------
        # TC-06: Safety Interlocks (BallOffPlate 90 & EStop 99, Review Focus #3)
        # ------------------------------------------------------------------
        print("[TC-06] Running Safety Interlock Verification (90 & 99) ...", flush=True)
        _reset_to_idle(engine, realtime)
        engine.send_cmd({"enable": True, "mode": 1, "manual_sp_x_mm": 80.0, "manual_sp_y_mm": 0.0})
        _run_realtime_steps(engine, 0.4, realtime)
        # Force ball off plate (> 175 mm)
        engine.physics.state.x_mm = 180.0
        _run_realtime_steps(engine, 0.08, realtime)
        st_ball_off = engine.get_state()["telemetry"]["system_state"]
        _run_realtime_steps(engine, 0.60, realtime)
        tilt_after_off = max(
            abs(engine.get_state()["actuator"]["plate_tilt_cmd_x_deg"]),
            abs(engine.get_state()["actuator"]["plate_tilt_cmd_y_deg"]),
        )
        # Premature reset while ball is genuinely still outside +/-150 mm (at 180 mm, stationary) must remain latched!
        engine.physics.state.x_mm = 180.0
        engine.physics.state.vx_mm_s = 0.0
        engine.send_cmd({"fault_reset": True})
        _run_realtime_steps(engine, 0.08, realtime)
        st_still_latched = engine.get_state()["telemetry"]["system_state"]
        engine.send_cmd({"fault_reset": False})
        _run_realtime_steps(engine, 0.06, realtime)

        # Return ball inside +/-150 mm + FaultReset -> IDLE
        engine.physics.reset(0.0, 0.0)
        engine.send_cmd({"enable": False, "mode": 0, "fault_reset": True})
        _run_realtime_steps(engine, 0.10, realtime)
        st_recovered_off = engine.get_state()["telemetry"]["system_state"]
        engine.send_cmd({"fault_reset": False})
        _run_realtime_steps(engine, 0.08, realtime)

        # E-Stop test
        engine.send_cmd({"enable": True, "mode": 1, "manual_sp_x_mm": 80.0})
        _run_realtime_steps(engine, 0.3, realtime)
        engine.send_cmd({"estop": True})
        _run_realtime_steps(engine, 0.08, realtime)
        st_estop = engine.get_state()["telemetry"]["system_state"]
        _run_realtime_steps(engine, 0.60, realtime)
        tilt_after_estop = max(
            abs(engine.get_state()["actuator"]["plate_tilt_cmd_x_deg"]),
            abs(engine.get_state()["actuator"]["plate_tilt_cmd_y_deg"]),
        )
        engine.physics.reset(0.0, 0.0)
        engine.send_cmd({"estop": False, "enable": False, "mode": 0, "fault_reset": True})
        _run_realtime_steps(engine, 0.10, realtime)
        st_recovered_estop = engine.get_state()["telemetry"]["system_state"]
        engine.send_cmd({"fault_reset": False})
        _run_realtime_steps(engine, 0.08, realtime)

        results["TC-06"] = {
            "ball_off_latched_90": st_ball_off == STATE_FAULT_BALL_OFF,
            "ball_off_leveled_deg": round(tilt_after_off, 4),
            "premature_reset_blocked": st_still_latched == STATE_FAULT_BALL_OFF,
            "ball_off_recovered_idle": st_recovered_off == STATE_IDLE,
            "estop_latched_99": st_estop == STATE_FAULT_ESTOP,
            "estop_leveled_deg": round(tilt_after_estop, 4),
            "estop_recovered_idle": st_recovered_estop == STATE_IDLE,
        }
        print(f"[TC-06] {results['TC-06']}", flush=True)

        # Collect communication & SW COM benchmarks
        results["s7_rtt"] = plc.get_rtt_stats()
        results["sw_driver"] = sw_drv.get_stats() if sw_drv is not None else {"enabled": False}

        # Write JSON before assertions so evidence is always preserved
        (OUT_DIR / "l2_cosim_results.json").write_text(
            json.dumps(results, indent=2, ensure_ascii=False), encoding="utf-8"
        )
        print(json.dumps(results, indent=2, ensure_ascii=False))

        # Hard KPI Gates per specs/control-spec.md
        assert tc01_kpi["mp_x_pct"] <= 10.0 and tc01_kpi["ts_x_s"] <= 3.0, f"TC-01 fail: {tc01_kpi}"
        assert tc01_kpi["ess_x_mm"] <= 1.0 and tc01_kpi["ess_y_mm"] <= 1.0, f"TC-01 ess fail: {tc01_kpi}"
        assert tc01_kpi["pid_state_x"] == 3 and tc01_kpi["pid_error_bits_x"] == 0, f"TC-01 PID fail: {tc01_kpi}"
        assert kpi_off["track_rmse_mm"] <= 5.0 and kpi_off["contour_rmse_mm"] <= 5.0, f"TC-02 FF OFF fail: {kpi_off}"
        assert kpi_on["track_rmse_mm"] <= 2.5 and kpi_on["contour_rmse_mm"] <= 2.5, f"TC-02 FF ON fail: {kpi_on}"
        assert kpi_sq["corner_overshoot_mm"] <= 12.0 and kpi_sq["mid_edge_track_err_mm"] <= 3.5 and kpi_sq["mid_edge_contour_err_mm"] <= 3.0, f"TC-03 fail: {kpi_sq}"
        assert tc04_kpi["no_ball_off"] and tc04_kpi["recovery_s"] <= 3.0, f"TC-04 fail: {tc04_kpi}"
        assert (
            tune_mp["underdamped"] > tune_mp["lightly_damped"] > tune_mp["nominal"]
            and max_tune_bump <= 3.0
            and tune_err_bits == 0
        ), f"TC-05 fail: {results['TC-05']}"
        assert all(v if isinstance(v, bool) else v <= 0.05 for v in results["TC-06"].values()), f"TC-06 fail: {results['TC-06']}"
        assert results["s7_rtt"]["rtt_mean_ms"] < 5.0, f"S7 RTT gate fail: {results['s7_rtt']}"
        if use_sw:
            sw_s = results["sw_driver"]
            assert sw_s["frames_rendered"] > 20 and sw_s["fps"] >= 4.0 and sw_s["last_error"] is None, f"SW COM gate fail: {sw_s}"

        return results
    finally:
        if sw_drv is not None:
            sw_drv.stop()
        plc.disconnect()


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--backend", choices=("plcsim", "mock"), default="plcsim")
    ap.add_argument("--host", default="192.168.0.1")
    ap.add_argument("--sw", action="store_true", help="Enable live SolidWorks 2026 COM driver")
    args = ap.parse_args()
    run_acceptance(host=args.host, use_sw=args.sw, backend=args.backend)


if __name__ == "__main__":
    main()
