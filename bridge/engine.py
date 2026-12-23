"""Task 9: CoSimEngine — 200 Hz (5 ms) physics + 50 Hz (20 ms) PLC scheduler & KPI analytics.

Coordinates:
  - BallPlatePhysics (4 x 5 ms RK4 substeps per 20 ms OB30 cycle)
  - Zone-isolated PLCClientProtocol (Snap7PLCClient or MockPLCClient)
  - Optional decoupled AsyncSolidWorksDriver (non-blocking latest-wins pose submit)
  - Trace ring buffer, CSV export, live KPI metrics, and SSE subscriber callbacks
"""

from __future__ import annotations

import csv
import math
import threading
import time
from collections import deque
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Callable

import numpy as np

from .kinematics import LinkageGeometry
from .physics import BallPlatePhysics, PhysicsConfig
from .plc_client import PLCClientProtocol
from .protocol import (
    ActuatorData,
    BallPlateSnapshot,
    CmdData,
    SimSensorData,
    TelemetryData,
)


@dataclass
class TraceSample:
    t_s: float
    sp_x: float
    sp_y: float
    ball_x: float
    ball_y: float
    theta_x: float
    theta_y: float
    beta_x: float
    beta_y: float
    state: int


@dataclass
class LiveMetrics:
    rtt_mean_ms: float = 0.0
    rtt_p95_ms: float = 0.0
    sw_fps: float = 0.0
    sw_mean_ms: float = 0.0
    err_norm_mm: float = 0.0
    step_mp_pct: float = 0.0
    step_ts_s: float = 0.0
    step_ess_mm: float = 0.0
    circle_track_rmse_mm: float = 0.0
    circle_contour_rmse_mm: float = 0.0


def compute_step_metrics(
    trace: list[TraceSample],
    target_x: float,
    target_y: float,
    band_pct: float = 0.02,
) -> dict[str, float]:
    """Compute step overshoot Mp (%), +/-2% settling time Ts (s), and steady-state error (mm)."""
    if not trace:
        return {
            "mp_x_pct": 0.0,
            "mp_y_pct": 0.0,
            "ts_x_s": 0.0,
            "ts_y_s": 0.0,
            "ess_x_mm": 0.0,
            "ess_y_mm": 0.0,
        }
    t0 = trace[0].t_s
    ts = np.array([s.t_s - t0 for s in trace], dtype=float)
    xs = np.array([s.ball_x for s in trace], dtype=float)
    ys = np.array([s.ball_y for s in trace], dtype=float)
    x0, y0 = xs[0], ys[0]

    def _axis_kpi(vals: np.ndarray, v0: float, target: float) -> tuple[float, float, float]:
        amp = target - v0
        ess = abs(float(vals[-1]) - target)
        if abs(amp) < 1e-6:
            return 0.0, 0.0, ess
        signed_progress = (vals - v0) * math.copysign(1.0, amp)
        peak = float(np.max(signed_progress))
        mp_pct = max(0.0, (peak - abs(amp)) / abs(amp) * 100.0)
        tol = max(abs(amp) * band_pct, 0.5)
        outside = np.where(np.abs(vals - target) > tol)[0]
        if len(outside) == 0:
            t_settle = 0.0
        elif outside[-1] == len(vals) - 1:
            t_settle = float(ts[-1])
        else:
            t_settle = float(ts[outside[-1]])
        return mp_pct, t_settle, ess

    mp_x, ts_x, ess_x = _axis_kpi(xs, x0, target_x)
    mp_y, ts_y, ess_y = _axis_kpi(ys, y0, target_y)
    return {
        "mp_x_pct": round(mp_x, 3),
        "mp_y_pct": round(mp_y, 3),
        "ts_x_s": round(ts_x, 3),
        "ts_y_s": round(ts_y, 3),
        "ess_x_mm": round(ess_x, 4),
        "ess_y_mm": round(ess_y, 4),
    }


def compute_circle_metrics(trace: list[TraceSample], radius_mm: float) -> dict[str, float]:
    """Compute circle tracking RMSE and geometric contour RMSE (mm)."""
    if not trace:
        return {"track_rmse_mm": 0.0, "contour_rmse_mm": 0.0, "max_err_mm": 0.0}
    bx = np.array([s.ball_x for s in trace], dtype=float)
    by = np.array([s.ball_y for s in trace], dtype=float)
    spx = np.array([s.sp_x for s in trace], dtype=float)
    spy = np.array([s.sp_y for s in trace], dtype=float)
    err = np.hypot(bx - spx, by - spy)
    contour = np.abs(np.hypot(bx, by) - float(radius_mm))
    return {
        "track_rmse_mm": round(float(np.sqrt(np.mean(err ** 2))), 4),
        "contour_rmse_mm": round(float(np.sqrt(np.mean(contour ** 2))), 4),
        "max_err_mm": round(float(np.max(err)), 4),
    }


def compute_square_metrics(trace: list[TraceSample], side_mm: float) -> dict[str, float]:
    """Compute square corner overshoot, mid-edge tracking error, and mid-edge contour error (mm)."""
    if not trace:
        return {
            "corner_overshoot_mm": 0.0,
            "mid_edge_track_err_mm": 0.0,
            "mid_edge_contour_err_mm": 0.0,
        }
    half = float(side_mm) / 2.0
    bx = np.array([s.ball_x for s in trace], dtype=float)
    by = np.array([s.ball_y for s in trace], dtype=float)
    spx = np.array([s.sp_x for s in trace], dtype=float)
    spy = np.array([s.sp_y for s in trace], dtype=float)

    # Corner overshoot = max excursion beyond square half-side envelope [-half, +half]^2
    over_x = np.maximum(0.0, np.abs(bx) - half)
    over_y = np.maximum(0.0, np.abs(by) - half)
    corner_over = float(np.max(np.hypot(over_x, over_y)))

    # Mid-edge points: setpoint well inside the middle 50% of any edge
    mid_mask = (np.abs(spx) <= 0.5 * half) | (np.abs(spy) <= 0.5 * half)
    if np.any(mid_mask):
        track_mid = float(np.sqrt(np.mean((bx[mid_mask] - spx[mid_mask]) ** 2 + (by[mid_mask] - spy[mid_mask]) ** 2)))
        # Distance to nearest square boundary segment
        contour_vals = np.minimum(np.abs(np.abs(bx[mid_mask]) - half), np.abs(np.abs(by[mid_mask]) - half))
        contour_mid = float(np.sqrt(np.mean(contour_vals ** 2)))
    else:
        track_mid = float(np.sqrt(np.mean((bx - spx) ** 2 + (by - spy) ** 2)))
        contour_mid = float(np.sqrt(np.mean(np.minimum(np.abs(np.abs(bx) - half), np.abs(np.abs(by) - half)) ** 2)))

    return {
        "corner_overshoot_mm": round(corner_over, 4),
        "mid_edge_track_err_mm": round(track_mid, 4),
        "mid_edge_contour_err_mm": round(contour_mid, 4),
    }


_CMD_FIELDS = set(CmdData.__dataclass_fields__.keys())


class CoSimEngine:
    """Real-time / deterministic closed-loop coordinator for 200 Hz plant + 50 Hz PLC."""

    def __init__(
        self,
        plc: PLCClientProtocol,
        physics: BallPlatePhysics | None = None,
        sw_driver: Any | None = None,
        dt_plc_s: float = 0.020,
        physics_substeps: int = 4,
        max_trace_samples: int = 6000,
    ) -> None:
        self.plc = plc
        self.physics = physics or BallPlatePhysics(PhysicsConfig(), LinkageGeometry())
        self.sw_driver = sw_driver
        self.dt_plc_s = float(dt_plc_s)
        self.physics_substeps = max(1, int(physics_substeps))

        self._lock = threading.RLock()
        self._heartbeat = 0
        self._prev_sim_reset = False
        self._last_snapshot = BallPlateSnapshot(
            cmd=CmdData(),
            sensor=SimSensorData(),
            actuator=ActuatorData(),
            telemetry=TelemetryData(),
        )
        self._trace: deque[TraceSample] = deque(maxlen=max_trace_samples)
        self._metrics = LiveMetrics()
        self._listeners: list[Callable[[dict[str, Any]], None]] = []

        self._stop_evt = threading.Event()
        self._thread: threading.Thread | None = None
        self._last_error: str | None = None
        self._pulse_clears: dict[str, int] = {}

    def add_listener(self, cb: Callable[[dict[str, Any]], None]) -> None:
        with self._lock:
            self._listeners.append(cb)

    def remove_listener(self, cb: Callable[[dict[str, Any]], None]) -> None:
        with self._lock:
            if cb in self._listeners:
                self._listeners.remove(cb)

    def clear_trace(self) -> None:
        with self._lock:
            self._trace.clear()

    def get_trace(self) -> list[TraceSample]:
        with self._lock:
            return list(self._trace)

    def send_cmd(self, patch: dict[str, Any], auto_clear_ticks: int = 0) -> CmdData:
        """Merge validated patch into current PLC Cmd and write ONLY bytes 0..71.

        If auto_clear_ticks > 0, pulse bits set True in patch (fault_reset, sim_reset_pulse,
        tuning_apply_pulse) are automatically cleared server-side after that many OB30 ticks.
        """
        unknown = set(patch.keys()) - _CMD_FIELDS
        if unknown:
            raise ValueError(f"Unknown Cmd fields: {sorted(unknown)}")
        with self._lock:
            try:
                cur = self.plc.read_snapshot().cmd
            except Exception:
                cur = self._last_snapshot.cmd
            updated_dict = asdict(cur)
            for k, v in patch.items():
                if isinstance(v, float) and not math.isfinite(v):
                    raise ValueError(f"Field '{k}' must be finite, got {v!r}")
                updated_dict[k] = v
            cmd = CmdData(**updated_dict)
            sim_reset_rising = cmd.sim_reset_pulse and not cur.sim_reset_pulse
            self.plc.write_cmd(cmd)
            self._last_snapshot.cmd = cmd
            if sim_reset_rising:
                self.physics.reset()
            if auto_clear_ticks > 0:
                for pulse_key in ("fault_reset", "sim_reset_pulse", "tuning_apply_pulse"):
                    if patch.get(pulse_key) is True:
                        self._pulse_clears[pulse_key] = int(auto_clear_ticks)
            return cmd

    def set_non_idealities(
        self, noise_enabled: bool | None = None, bias_enabled: bool | None = None
    ) -> None:
        with self._lock:
            if noise_enabled is not None:
                self.physics.config.noise_enabled = bool(noise_enabled)
            if bias_enabled is not None:
                self.physics.config.bias_enabled = bool(bias_enabled)

    def inject_disturbance(self, dvx_mm_s: float, dvy_mm_s: float) -> None:
        if not (math.isfinite(dvx_mm_s) and math.isfinite(dvy_mm_s)):
            raise ValueError("Disturbance impulse must be finite")
        with self._lock:
            self.physics.inject_impulse(float(dvx_mm_s), float(dvy_mm_s))

    def step_once(self) -> BallPlateSnapshot:
        """Execute one deterministic 20 ms co-sim tick (4 x 5 ms RK4 + 1 PLC exchange)."""
        with self._lock:
            act = self._last_snapshot.actuator
            dt_sub = self.dt_plc_s / self.physics_substeps
            for _ in range(self.physics_substeps):
                st = self.physics.step(act.servo_cmd_x_deg, act.servo_cmd_y_deg, dt=dt_sub)

            self._heartbeat += 1
            sensor = self.physics.read_sensor(self._heartbeat)
            self.plc.write_sim_sensor(sensor)
            snap = self.plc.read_snapshot()

            # Honor external WinCC/PLC SimResetPulse rising edge
            if snap.cmd.sim_reset_pulse and not self._prev_sim_reset:
                self.physics.reset()
            self._prev_sim_reset = snap.cmd.sim_reset_pulse
            self._last_snapshot = snap

            # Server-side auto-clear for one-shot web pulses (eliminates fragile browser setTimeout)
            if self._pulse_clears:
                to_clear: dict[str, bool] = {}
                for k in list(self._pulse_clears.keys()):
                    self._pulse_clears[k] -= 1
                    if self._pulse_clears[k] <= 0:
                        del self._pulse_clears[k]
                        to_clear[k] = False
                if to_clear:
                    self.send_cmd(to_clear)

            sample = TraceSample(
                t_s=round(st.sim_time_s, 4),
                sp_x=snap.telemetry.active_sp_x_mm,
                sp_y=snap.telemetry.active_sp_y_mm,
                ball_x=st.x_mm,
                ball_y=st.y_mm,
                theta_x=st.theta_x_deg,
                theta_y=st.theta_y_deg,
                beta_x=st.beta_x_deg,
                beta_y=st.beta_y_deg,
                state=snap.telemetry.system_state,
            )
            self._trace.append(sample)

            # Update live metrics
            rtt = self.plc.get_rtt_stats()
            self._metrics.rtt_mean_ms = rtt["rtt_mean_ms"]
            self._metrics.rtt_p95_ms = rtt["rtt_p95_ms"]
            self._metrics.err_norm_mm = round(snap.telemetry.err_norm_mm, 3)

            sw_ref = self.sw_driver
            listeners = list(self._listeners)

        # Decoupled non-blocking SW pose submission & listener dispatch outside core lock
        if sw_ref is not None:
            try:
                from .sw_driver import SWPose

                sw_ref.submit_pose(
                    SWPose(
                        theta_x_deg=sample.theta_x,
                        theta_y_deg=sample.theta_y,
                        beta_x_deg=sample.beta_x,
                        beta_y_deg=sample.beta_y,
                        ball_x_mm=sample.ball_x,
                        ball_y_mm=sample.ball_y,
                    )
                )
                sw_stats = sw_ref.get_stats()
                with self._lock:
                    self._metrics.sw_fps = float(sw_stats.get("fps", 0.0))
                    self._metrics.sw_mean_ms = float(sw_stats.get("mean_ms", 0.0))
            except Exception:
                pass

        if listeners:
            payload = self.get_state()
            for cb in listeners:
                try:
                    cb(payload)
                except Exception:
                    pass
        return snap

    def _run_loop(self) -> None:
        next_t = time.perf_counter()
        while not self._stop_evt.is_set():
            try:
                self.step_once()
                self._last_error = None
            except Exception as exc:
                self._last_error = repr(exc)
            next_t += self.dt_plc_s
            now = time.perf_counter()
            sleep_s = next_t - now
            if sleep_s > 0.0:
                self._stop_evt.wait(sleep_s)
            elif sleep_s < -0.2:
                next_t = now

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_evt.clear()
        self._thread = threading.Thread(target=self._run_loop, name="ball-plate-cosim", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_evt.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None

    def get_state(self) -> dict[str, Any]:
        with self._lock:
            snap = self._last_snapshot
            st = self.physics.state
            cfg = self.physics.config
            sw_stats = self.sw_driver.get_stats() if self.sw_driver is not None else {"enabled": False, "fps": 0.0, "mean_ms": 0.0}
            return {
                "cmd": asdict(snap.cmd),
                "sensor": asdict(snap.sensor),
                "actuator": asdict(snap.actuator),
                "telemetry": asdict(snap.telemetry),
                "physics": asdict(st),
                "non_idealities": {
                    "noise_enabled": cfg.noise_enabled,
                    "bias_enabled": cfg.bias_enabled,
                    "noise_sigma_mm": cfg.noise_sigma_mm,
                    "bias_x_deg": cfg.bias_x_deg,
                    "bias_y_deg": cfg.bias_y_deg,
                },
                "metrics": asdict(self._metrics),
                "sw_driver": sw_stats,
                "trace_len": len(self._trace),
                "last_error": self._last_error,
            }

    def export_trace_csv(self, path: Path) -> Path:
        out_path = Path(path)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        samples = self.get_trace()
        with out_path.open("w", encoding="utf-8", newline="") as f:
            writer = csv.writer(f)
            writer.writerow([
                "t_s", "sp_x", "sp_y", "ball_x", "ball_y",
                "theta_x", "theta_y", "beta_x", "beta_y", "state",
            ])
            for s in samples:
                writer.writerow([
                    f"{s.t_s:.4f}",
                    f"{s.sp_x:.4f}",
                    f"{s.sp_y:.4f}",
                    f"{s.ball_x:.4f}",
                    f"{s.ball_y:.4f}",
                    f"{s.theta_x:.4f}",
                    f"{s.theta_y:.4f}",
                    f"{s.beta_x:.4f}",
                    f"{s.beta_y:.4f}",
                    int(s.state),
                ])
        return out_path
