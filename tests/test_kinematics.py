"""Unit tests for R-S-S spatial linkage inverse/forward kinematics (Task 4)."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest

from bridge.kinematics import (
    LinkageGeometry,
    forward_kinematics,
    inverse_kinematics,
    transmission_angle_deg,
)

DIMS_PATH = Path(__file__).resolve().parents[1] / "specs" / "dimensions.yaml"


def test_neutral_pose_returns_zero_crank_angles() -> None:
    geom = LinkageGeometry.from_yaml(DIMS_PATH)
    bx, by = inverse_kinematics(0.0, 0.0, geom)
    assert math.isclose(bx, 0.0, abs_tol=1e-6)
    assert math.isclose(by, 0.0, abs_tol=1e-6)


def test_positive_tilt_sign_polarity_drops_positive_edge_and_crank() -> None:
    geom = LinkageGeometry.from_yaml(DIMS_PATH)
    bx_pos, by_zero = inverse_kinematics(10.0, 0.0, geom)
    assert bx_pos < -20.0
    assert math.isclose(by_zero, 0.0, abs_tol=1e-5)

    bx_zero, by_pos = inverse_kinematics(0.0, 10.0, geom)
    assert math.isclose(bx_zero, 0.0, abs_tol=1e-5)
    assert by_pos < -20.0


def test_full_961_point_envelope_roundtrip_and_transmission_angles() -> None:
    geom = LinkageGeometry.from_yaml(DIMS_PATH)
    grid = np.linspace(-15.0, 15.0, 31)
    min_trans = 180.0
    max_beta = 0.0
    for tx in grid:
        for ty in grid:
            bx, by = inverse_kinematics(float(tx), float(ty), geom)
            max_beta = max(max_beta, abs(bx), abs(by))
            t_x, t_y = transmission_angle_deg(float(tx), float(ty), geom)
            min_trans = min(min_trans, t_x, t_y)
            # Spot-check FK recovery on stride-5 grid (49 poses) for speed
            if abs(tx % 5.0) < 1e-6 and abs(ty % 5.0) < 1e-6:
                tx_rec, ty_rec = forward_kinematics(bx, by, geom)
                assert math.isclose(tx_rec, float(tx), abs_tol=1e-5)
                assert math.isclose(ty_rec, float(ty), abs_tol=1e-5)
    assert max_beta <= 41.0, f"Unexpected crank angle {max_beta:.2f} deg"
    assert min_trans >= 45.0, f"Transmission angle too low: {min_trans:.2f} deg"


def test_nan_inf_rejected_and_extreme_tilt_clamped() -> None:
    """Review Focus #1: Reject NaN/Inf and clamp out-of-range tilts safely."""
    geom = LinkageGeometry.from_yaml(DIMS_PATH)
    for bad in (float("nan"), float("inf"), float("-inf")):
        with pytest.raises(ValueError):
            inverse_kinematics(bad, 0.0, geom)
        with pytest.raises(ValueError):
            inverse_kinematics(0.0, bad, geom)
        with pytest.raises(ValueError):
            forward_kinematics(bad, 0.0, geom)

    bx_25, by_m25 = inverse_kinematics(25.0, -25.0, geom)
    bx_15, by_m15 = inverse_kinematics(15.0, -15.0, geom)
    assert math.isclose(bx_25, bx_15, abs_tol=1e-6)
    assert math.isclose(by_m25, by_m15, abs_tol=1e-6)
