"""Unit tests for 196-byte DB100 S7 protocol codec (Task 4)."""

from __future__ import annotations

import math
import struct

import pytest

from bridge.protocol import (
    ACTUATOR_OFFSET,
    ACTUATOR_SIZE,
    CMD_OFFSET,
    CMD_SIZE,
    DB100_SIZE,
    SENSOR_OFFSET,
    SENSOR_SIZE,
    TELEMETRY_OFFSET,
    TELEMETRY_SIZE,
    ActuatorData,
    CmdData,
    SimSensorData,
    TelemetryData,
    pack_actuator,
    pack_cmd,
    pack_sim_sensor,
    pack_telemetry,
    unpack_actuator,
    unpack_cmd,
    unpack_sim_sensor,
    unpack_snapshot,
    unpack_telemetry,
)


def test_zone_constants_and_full_196_byte_roundtrip() -> None:
    assert (CMD_OFFSET, CMD_SIZE) == (0, 72)
    assert (SENSOR_OFFSET, SENSOR_SIZE) == (72, 32)
    assert (ACTUATOR_OFFSET, ACTUATOR_SIZE) == (104, 32)
    assert (TELEMETRY_OFFSET, TELEMETRY_SIZE) == (136, 60)
    assert DB100_SIZE == 196

    cmd = CmdData(
        enable=True,
        estop=False,
        fault_reset=True,
        feedforward_enable=True,
        tuning_apply_pulse=False,
        use_external_sensor=True,
        sim_reset_pulse=False,
        mode=2,
        manual_sp_x_mm=45.5,
        manual_sp_y_mm=-32.25,
        circle_radius_mm=80.0,
        circle_period_s=8.0,
        square_side_mm=140.0,
        square_edge_time_s=3.0,
        kp_x=0.12,
        ti_x=35.0,
        td_x=0.50,
        kp_y=0.11,
        ti_y=40.0,
        td_y=0.48,
        deriv_filter_a=0.10,
        prop_weight_b=1.0,
        tilt_limit_deg=14.5,
        ff_gain=1.0,
    )
    sensor = SimSensorData(
        ball_detected=True,
        sensor_status=0,
        ball_x_mm=12.34,
        ball_y_mm=-56.78,
        ball_vx_mm_s=21.5,
        ball_vy_mm_s=-13.25,
        servo_actual_x_deg=-10.2,
        servo_actual_y_deg=8.7,
        sim_heartbeat=4242,
    )
    act = ActuatorData(
        plate_tilt_cmd_x_deg=3.5,
        plate_tilt_cmd_y_deg=-2.25,
        servo_cmd_x_deg=-9.1,
        servo_cmd_y_deg=5.9,
        pid_out_x_deg=3.1,
        pid_out_y_deg=-2.0,
        ff_out_x_deg=0.4,
        ff_out_y_deg=-0.25,
    )
    tel = TelemetryData(
        system_state=30,
        pid_state_x=3,
        pid_state_y=3,
        active_dweight_mode=1,
        active_sp_x_mm=80.0,
        active_sp_y_mm=0.0,
        err_x_mm=67.66,
        err_y_mm=56.78,
        err_norm_mm=88.33,
        sim_time_s=12.4,
        pid_error_bits_x=0,
        pid_error_bits_y=0,
        cycle_counter=620,
        plate_tilt_actual_x_deg=3.4,
        plate_tilt_actual_y_deg=-2.1,
        alarm_word=0x0003,
        heartbeat_echo=4242,
    )

    b_cmd = pack_cmd(cmd)
    b_sens = pack_sim_sensor(sensor)
    b_act = pack_actuator(act)
    b_tel = pack_telemetry(tel)
    assert len(b_cmd) == 72
    assert len(b_sens) == 32
    assert len(b_act) == 32
    assert len(b_tel) == 60

    # Verify exact Siemens S7 big-endian offsets against specs/io-map.md
    full = b_cmd + b_sens + b_act + b_tel
    assert len(full) == 196
    assert full[0] == ((1 << 0) | (1 << 2) | (1 << 3) | (1 << 5))
    assert struct.unpack_from(">h", full, 2)[0] == 2
    assert math.isclose(struct.unpack_from(">f", full, 4)[0], 45.5, abs_tol=1e-5)
    assert math.isclose(struct.unpack_from(">f", full, 28)[0], 0.12, abs_tol=1e-5)
    assert math.isclose(struct.unpack_from(">f", full, 60)[0], 14.5, abs_tol=1e-5)
    assert (full[72] & 0x01) == 1
    assert math.isclose(struct.unpack_from(">f", full, 76)[0], 12.34, abs_tol=1e-4)
    assert math.isclose(struct.unpack_from(">f", full, 104)[0], 3.5, abs_tol=1e-5)
    assert struct.unpack_from(">h", full, 136)[0] == 30
    assert math.isclose(struct.unpack_from(">f", full, 144)[0], 80.0, abs_tol=1e-5)
    assert struct.unpack_from(">i", full, 176)[0] == 620
    assert struct.unpack_from(">H", full, 188)[0] == 0x0003
    assert struct.unpack_from(">i", full, 192)[0] == 4242

    snap = unpack_snapshot(full)
    assert unpack_cmd(b_cmd).mode == 2
    assert math.isclose(unpack_sim_sensor(b_sens).ball_x_mm, 12.34, abs_tol=1e-4)
    assert math.isclose(unpack_actuator(b_act).servo_cmd_x_deg, -9.1, abs_tol=1e-4)
    assert unpack_telemetry(b_tel).alarm_word == 0x0003
    assert snap.telemetry.heartbeat_echo == 4242


def test_protocol_rejects_nan_inf_and_clamps_dangerous_cmd_ranges() -> None:
    """Review Focus #1: NaN/Inf raises ValueError and dangerous limits clamp safely."""
    with pytest.raises(ValueError):
        pack_cmd(CmdData(kp_x=float("nan")))
    with pytest.raises(ValueError):
        pack_cmd(CmdData(tilt_limit_deg=float("inf")))
    with pytest.raises(ValueError):
        pack_sim_sensor(SimSensorData(ball_x_mm=float("nan")))

    clamped = unpack_cmd(
        pack_cmd(
            CmdData(
                kp_x=-5.0,
                kp_y=99.0,
                ti_x=-10.0,
                td_x=20.0,
                tilt_limit_deg=45.0,
                circle_radius_mm=300.0,
                manual_sp_x_mm=500.0,
            )
        )
    )
    assert math.isclose(clamped.kp_x, 0.005, abs_tol=1e-5)
    assert math.isclose(clamped.kp_y, 1.0, abs_tol=1e-5)
    assert math.isclose(clamped.ti_x, 0.0, abs_tol=1e-5)
    assert math.isclose(clamped.td_x, 3.0, abs_tol=1e-5)
    assert math.isclose(clamped.tilt_limit_deg, 15.0, abs_tol=1e-5)
    assert math.isclose(clamped.circle_radius_mm, 140.0, abs_tol=1e-5)
    assert math.isclose(clamped.manual_sp_x_mm, 140.0, abs_tol=1e-5)
