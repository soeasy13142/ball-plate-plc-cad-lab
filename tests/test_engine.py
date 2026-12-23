"""Task 9 TDD: CoSimEngine 200 Hz / 50 Hz scheduler, KPI math, and CSV trace export."""

from __future__ import annotations

import csv
import math
from pathlib import Path

import pytest

from bridge.engine import (
    CoSimEngine,
    TraceSample,
    compute_circle_metrics,
    compute_square_metrics,
    compute_step_metrics,
)
from bridge.plc_client import MockPLCClient


def test_engine_step_once_runs_4x5ms_physics_per_20ms_ob30_and_exports_csv(tmp_path: Path) -> None:
    plc = MockPLCClient()
    engine = CoSimEngine(plc=plc)
    plc.connect()
    try:
        engine.send_cmd({"enable": True, "mode": 1, "manual_sp_x_mm": 80.0, "manual_sp_y_mm": 60.0})
        # Run 200 OB30 ticks (4.0 s simulated time, 800 physics substeps)
        for _ in range(200):
            engine.step_once()

        st = engine.get_state()
        assert st["telemetry"]["cycle_counter"] == 200
        assert st["physics"]["sim_time_s"] == pytest.approx(4.0, abs=1e-4)
        assert abs(st["physics"]["x_mm"] - 80.0) <= 1.2
        assert abs(st["physics"]["y_mm"] - 60.0) <= 1.2

        # Disturbance injection & non-ideality toggle
        engine.set_non_idealities(noise_enabled=True, bias_enabled=True)
        st_ni = engine.get_state()
        assert st_ni["non_idealities"]["noise_enabled"] is True
        assert st_ni["non_idealities"]["bias_enabled"] is True

        vx_before = engine.physics.state.vx_mm_s
        engine.inject_disturbance(120.0, -50.0)
        assert engine.physics.state.vx_mm_s == pytest.approx(vx_before + 120.0, abs=1e-6)

        csv_path = tmp_path / "trace.csv"
        out = engine.export_trace_csv(csv_path)
        assert out.exists()
        with out.open("r", encoding="utf-8", newline="") as f:
            rows = list(csv.reader(f))
        assert rows[0] == [
            "t_s", "sp_x", "sp_y", "ball_x", "ball_y",
            "theta_x", "theta_y", "beta_x", "beta_y", "state",
        ]
        assert len(rows) == 201  # header + 200 OB30 samples
    finally:
        plc.disconnect()


def test_kpi_calculators_step_circle_and_square() -> None:
    # Step synthetic trace: 0 -> 80 mm with 5% overshoot (84 mm) settling at t=1.5 s to 79.6 mm
    step_trace = [
        TraceSample(t_s=0.0, sp_x=80.0, sp_y=60.0, ball_x=0.0, ball_y=0.0, theta_x=0, theta_y=0, beta_x=0, beta_y=0, state=20),
        TraceSample(t_s=0.8, sp_x=80.0, sp_y=60.0, ball_x=84.0, ball_y=61.0, theta_x=0, theta_y=0, beta_x=0, beta_y=0, state=20),
        TraceSample(t_s=1.5, sp_x=80.0, sp_y=60.0, ball_x=81.0, ball_y=59.8, theta_x=0, theta_y=0, beta_x=0, beta_y=0, state=20),
        TraceSample(t_s=3.0, sp_x=80.0, sp_y=60.0, ball_x=79.6, ball_y=60.2, theta_x=0, theta_y=0, beta_x=0, beta_y=0, state=20),
    ]
    sm = compute_step_metrics(step_trace, target_x=80.0, target_y=60.0)
    assert sm["mp_x_pct"] == pytest.approx(5.0, abs=1e-3)
    assert sm["ts_x_s"] == pytest.approx(0.8, abs=1e-3)  # last sample outside +/-2% (1.6 mm) is t=0.8 s
    assert sm["ess_x_mm"] == pytest.approx(0.4, abs=1e-3)
    assert sm["ess_y_mm"] == pytest.approx(0.2, abs=1e-3)

    # Circle synthetic trace: R=80 mm with +1.0 mm radial offset
    circ_trace = []
    for i in range(40):
        ang = 2.0 * math.pi * i / 40.0
        circ_trace.append(
            TraceSample(
                t_s=i * 0.2,
                sp_x=80.0 * math.cos(ang),
                sp_y=80.0 * math.sin(ang),
                ball_x=81.0 * math.cos(ang),
                ball_y=81.0 * math.sin(ang),
                theta_x=0, theta_y=0, beta_x=0, beta_y=0, state=30,
            )
        )
    cm = compute_circle_metrics(circ_trace, radius_mm=80.0)
    assert cm["track_rmse_mm"] == pytest.approx(1.0, abs=1e-3)
    assert cm["contour_rmse_mm"] == pytest.approx(1.0, abs=1e-3)

    # Square synthetic trace: side=140 mm (half=70 mm)
    sq_trace = [
        TraceSample(t_s=0.0, sp_x=70.0, sp_y=70.0, ball_x=73.0, ball_y=70.0, theta_x=0, theta_y=0, beta_x=0, beta_y=0, state=40),
        TraceSample(t_s=1.0, sp_x=0.0, sp_y=70.0, ball_x=0.5, ball_y=71.0, theta_x=0, theta_y=0, beta_x=0, beta_y=0, state=40),
    ]
    qm = compute_square_metrics(sq_trace, side_mm=140.0)
    assert qm["corner_overshoot_mm"] == pytest.approx(3.0, abs=1e-3)
    assert qm["mid_edge_contour_err_mm"] == pytest.approx(1.0, abs=1e-3)
