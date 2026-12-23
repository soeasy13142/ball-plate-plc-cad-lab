"""Task 10 TDD: Decoupled AsyncSolidWorksDriver tests (Review Focus #4)."""

from __future__ import annotations

import math
import time
from typing import Any

import pytest

from bridge.sw_driver import AsyncSolidWorksDriver, SWPose


class _FakeSWBackend:
    """In-memory spy for SolidWorks COM backend (tracks call order, sleeps on rebuild)."""

    def __init__(self, rebuild_sleep_s: float = 0.0) -> None:
        self.rebuild_sleep_s = rebuild_sleep_s
        self.call_order: list[str] = []
        self.written_poses: list[tuple[float, float, float, float]] = []
        self.closed = False

    def attach(self) -> None:
        self.call_order.append("attach")

    def activate_model_tab(self) -> None:
        self.call_order.append("activate_model_tab")

    def apply_pose_and_rebuild(
        self, tilt_x_rad: float, tilt_y_rad: float, ball_x_m: float, ball_z_m: float
    ) -> bool:
        self.call_order.append("apply_pose_and_rebuild")
        self.written_poses.append((tilt_x_rad, tilt_y_rad, ball_x_m, ball_z_m))
        if self.rebuild_sleep_s > 0.0:
            time.sleep(self.rebuild_sleep_s)
        return True

    def detach(self) -> None:
        self.call_order.append("detach")
        self.closed = True


def _wait_until(pred, timeout_s: float = 2.0) -> None:
    t0 = time.perf_counter()
    while time.perf_counter() - t0 < timeout_s:
        if pred():
            return
        time.sleep(0.005)
    raise AssertionError("Timed out waiting for condition")


def test_sw_driver_activates_model_tab_before_any_mate_write() -> None:
    backend = _FakeSWBackend()
    drv = AsyncSolidWorksDriver(backend=backend)
    drv.start()
    try:
        drv.submit_pose(SWPose(theta_x_deg=5.0, theta_y_deg=-3.0, beta_x_deg=0.0, beta_y_deg=0.0, ball_x_mm=20.0, ball_y_mm=-10.0))
        _wait_until(lambda: drv.get_stats()["frames_rendered"] >= 1)
    finally:
        drv.stop()

    assert backend.call_order[0] == "attach"
    assert backend.call_order[1] == "activate_model_tab"
    assert backend.call_order[2] == "apply_pose_and_rebuild"


def test_sw_driver_latest_wins_drops_stale_frames_without_stalling_caller() -> None:
    backend = _FakeSWBackend(rebuild_sleep_s=0.05)
    drv = AsyncSolidWorksDriver(backend=backend)
    drv.start()
    try:
        # Ensure thread attached first
        _wait_until(lambda: "activate_model_tab" in backend.call_order)
        t0 = time.perf_counter()
        for i in range(20):
            drv.submit_pose(
                SWPose(
                    theta_x_deg=float(i) * 0.5,
                    theta_y_deg=0.0,
                    beta_x_deg=0.0,
                    beta_y_deg=0.0,
                    ball_x_mm=float(i) * 4.0,
                    ball_y_mm=0.0,
                )
            )
        submit_elapsed_ms = (time.perf_counter() - t0) * 1000.0
        assert submit_elapsed_ms < 15.0  # non-blocking!

        # Wait until final pose (ball_x = 76 mm -> 0.250 + 0.076 = 0.326 m) is rendered
        _wait_until(
            lambda: bool(backend.written_poses) and abs(backend.written_poses[-1][2] - 0.326) < 1e-4,
            timeout_s=2.0,
        )
        stats = drv.get_stats()
        assert stats["frames_dropped"] >= 15
        assert stats["frames_rendered"] <= 5
    finally:
        drv.stop()


def test_sw_driver_deadband_skips_idle_and_clamps_out_of_range() -> None:
    backend = _FakeSWBackend()
    drv = AsyncSolidWorksDriver(backend=backend, tilt_x_sign=-1, tilt_y_sign=1, ball_ref_offset_mm=250.0)
    drv.start()
    try:
        _wait_until(lambda: "activate_model_tab" in backend.call_order)
        p1 = SWPose(theta_x_deg=4.0, theta_y_deg=2.0, beta_x_deg=0.0, beta_y_deg=0.0, ball_x_mm=10.0, ball_y_mm=5.0)
        drv.submit_pose(p1)
        _wait_until(lambda: drv.get_stats()["frames_rendered"] == 1)

        # Within deadband (< 0.05 deg, < 0.2 mm) -> skipped without EditRebuild3
        drv.submit_pose(SWPose(theta_x_deg=4.01, theta_y_deg=2.01, beta_x_deg=0.0, beta_y_deg=0.0, ball_x_mm=10.05, ball_y_mm=5.05))
        _wait_until(lambda: drv.get_stats()["idle_skipped"] >= 1)
        assert drv.get_stats()["frames_rendered"] == 1

        # Out-of-range pose (theta_x=25 -> clamp 15; ball_x=250 -> clamp 187.5)
        drv.submit_pose(SWPose(theta_x_deg=25.0, theta_y_deg=-22.0, beta_x_deg=0.0, beta_y_deg=0.0, ball_x_mm=250.0, ball_y_mm=-220.0))
        _wait_until(lambda: drv.get_stats()["frames_rendered"] == 2)
        stats = drv.get_stats()
        assert stats["clamped_count"] >= 1

        # Verify clamped values written to backend:
        # tilt_x = 90 + (-1)*15 = 75 deg; tilt_y = 90 + (+1)*(-15) = 75 deg
        # ball_x = 0.250 + 0.1875 = 0.4375 m; ball_z = 0.250 - (-0.1875) = 0.4375 m
        tx_r, ty_r, bx_m, bz_m = backend.written_poses[-1]
        assert math.degrees(tx_r) == pytest.approx(75.0, abs=1e-4)
        assert math.degrees(ty_r) == pytest.approx(75.0, abs=1e-4)
        assert bx_m == pytest.approx(0.4375, abs=1e-4)
        assert bz_m == pytest.approx(0.4375, abs=1e-4)
    finally:
        drv.stop()


def test_sw_driver_does_not_skip_retry_after_failed_rebuild() -> None:
    """Important #11: failed rebuild must NOT update _last_rendered_pose."""

    class _FlakyBackend(_FakeSWBackend):
        def __init__(self) -> None:
            super().__init__()
            self.attempts = 0

        def apply_pose_and_rebuild(self, tx, ty, bx, bz) -> bool:
            self.attempts += 1
            super().apply_pose_and_rebuild(tx, ty, bx, bz)
            return self.attempts >= 2  # Fail first, succeed second

    backend = _FlakyBackend()
    drv = AsyncSolidWorksDriver(backend=backend)
    drv.start()
    try:
        _wait_until(lambda: "activate_model_tab" in backend.call_order)
        p = SWPose(theta_x_deg=5.0, theta_y_deg=0.0, beta_x_deg=0.0, beta_y_deg=0.0, ball_x_mm=20.0, ball_y_mm=0.0)
        drv.submit_pose(p)
        _wait_until(lambda: backend.attempts == 1)
        # Re-submitting identical pose must retry (NOT deadband-skipped) because attempt 1 returned False
        drv.submit_pose(p)
        _wait_until(lambda: backend.attempts == 2)
        assert drv.get_stats()["idle_skipped"] == 0
        assert drv.get_stats()["last_error"] is None
    finally:
        drv.stop()
