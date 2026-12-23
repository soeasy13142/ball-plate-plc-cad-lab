"""Task 13 TDD: Unit tests for ADAMS CSV parser, coordinate mapping, and friction calibration."""

from __future__ import annotations

import csv
from pathlib import Path

import pytest

from sim.adams_export_and_compare import (
    ADAMS_DIR,
    _parse_adams_csv,
    _simulate_open_loop,
    cmd_compare,
    cmd_export,
)


def test_adams_csv_parser_handles_meters_and_sw_coordinate_flip(tmp_path: Path) -> None:
    p = tmp_path / "sw_motion_m.csv"
    p.write_text(
        "Time (s),Center of Mass X (m),Center of Mass Z (m)\n"
        "0.0,0.000,0.000\n"
        "0.5,0.045,-0.020\n",
        encoding="utf-8",
    )
    t, bx, by = _parse_adams_csv(p)
    assert len(t) == 2
    assert bx[1] == pytest.approx(45.0, abs=1e-4)
    # +y_board = -Z_sw -> -(-20 mm) = +20 mm
    assert by[1] == pytest.approx(20.0, abs=1e-4)


def test_adams_export_and_compare_recovers_rolling_friction(tmp_path: Path) -> None:
    res_exp = cmd_export()
    assert res_exp["free_roll_samples"] == 126
    assert (ADAMS_DIR / "free_roll_3deg_motor_x.csv").exists()

    # Synthesize an ADAMS CSV generated with known friction (viscous_damp=0.08, coulomb_mu_r=0.003)
    ts, bx_c, by_c = [], [], []
    with (ADAMS_DIR / "free_roll_3deg_motor_x.csv").open("r", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            ts.append(float(r["Time (s)"]))
            bx_c.append(float(r["Angle (deg)"]))
    with (ADAMS_DIR / "free_roll_3deg_motor_y.csv").open("r", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            by_c.append(float(r["Angle (deg)"]))

    xs, ys = _simulate_open_loop(ts, bx_c, by_c, viscous_damp=0.08, coulomb_mu_r=0.003)
    syn_csv = tmp_path / "synthetic_adams_mm.csv"
    with syn_csv.open("w", encoding="utf-8", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Time (s)", "Ball X (mm)", "Ball Z (mm)"])
        for t_i, x_i, y_i in zip(ts, xs, ys):
            w.writerow([f"{t_i:.4f}", f"{x_i:.4f}", f"{-y_i:.4f}"])

    res_cmp = cmd_compare(syn_csv, scenario="free_roll", out_png=tmp_path / "adams_comparison.png")
    assert res_cmp["calibrated_viscous_damp"] == pytest.approx(0.08, abs=1e-6)
    assert res_cmp["calibrated_coulomb_mu_r"] == pytest.approx(0.003, abs=1e-6)
    assert res_cmp["rmse_mm"] < 0.01
    assert Path(res_cmp["comparison_png"]).exists()
