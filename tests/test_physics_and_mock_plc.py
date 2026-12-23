"""Unit & offline closed-loop KPI tests for 5ms Lagrangian physics and MockBallPlatePLC (Task 5)."""

from __future__ import annotations

import math

import numpy as np

from bridge.kinematics import inverse_kinematics
from bridge.mock_plc import MockBallPlatePLC
from bridge.physics import BallPlatePhysics, PhysicsConfig
from bridge.protocol import (
    ALARM_BALL_OFF,
    ALARM_ESTOP,
    STATE_CIRCLE,
    STATE_FAULT_BALL_OFF,
    STATE_FAULT_ESTOP,
    STATE_IDLE,
    STATE_SETPOINT,
    STATE_SQUARE,
    CmdData,
)


def _run_closed_loop(
    physics: BallPlatePhysics,
    plc: MockBallPlatePLC,
    cmd: CmdData,
    duration_s: float,
    impulse_at_s: float | None = None,
    impulse_dvx: float = 0.0,
) -> list[dict[str, float]]:
    dt_ob30 = 0.020
    dt_phys = 0.005
    n_steps = int(round(duration_s / dt_ob30))
    records: list[dict[str, float]] = []
    impulse_done = False
    hb = 1
    for k in range(n_steps):
        t = k * dt_ob30
        if impulse_at_s is not None and not impulse_done and t >= impulse_at_s:
            physics.inject_impulse(impulse_dvx, 0.0)
            impulse_done = True
        sensor = physics.read_sensor(heartbeat=hb)
        hb += 1
        act, tel = plc.step_ob30(cmd, sensor, dt=dt_ob30)
        for _ in range(4):
            st = physics.step(act.servo_cmd_x_deg, act.servo_cmd_y_deg, dt=dt_phys)
        records.append(
            {
                "t": t,
                "x": st.x_mm,
                "y": st.y_mm,
                "spx": tel.active_sp_x_mm,
                "spy": tel.active_sp_y_mm,
                "tx_cmd": act.plate_tilt_cmd_x_deg,
                "ty_cmd": act.plate_tilt_cmd_y_deg,
                "state": float(tel.system_state),
                "err_bits_x": float(tel.pid_error_bits_x),
                "err_bits_y": float(tel.pid_error_bits_y),
                "alarm": float(tel.alarm_word),
            }
        )
    return records


def test_free_roll_acceleration_matches_five_sevenths_g() -> None:
    cfg = PhysicsConfig(viscous_damp=0.0, coulomb_mu_r=0.0, servo_wn=500.0, servo_max_rate_deg_s=10000.0)
    phys = BallPlatePhysics(cfg)
    bx, by = inverse_kinematics(5.0, 0.0, phys.geom)
    # Pre-set servo to exact steady angle
    phys.state.beta_x_deg = bx
    phys.state.theta_x_deg = 5.0
    for _ in range(100):  # 0.5 s
        st = phys.step(bx, by, dt=0.005)
    expected_acc = (5.0 / 7.0) * 9810.0 * math.sin(math.radians(5.0))
    measured_acc = st.vx_mm_s / 0.5
    assert math.isclose(measured_acc, expected_acc, rel_tol=0.01)


def test_wall_bounce_restitution_and_containment() -> None:
    phys = BallPlatePhysics(PhysicsConfig(viscous_damp=0.0, coulomb_mu_r=0.0))
    phys.reset(x_mm=180.0, y_mm=0.0)
    phys.inject_impulse(200.0, 0.0)
    max_x = 0.0
    rebounded = False
    for _ in range(40):  # 0.2 s
        st = phys.step(0.0, 0.0, dt=0.005)
        max_x = max(max_x, st.x_mm)
        if st.vx_mm_s < -50.0:
            rebounded = True
    assert max_x <= 187.6
    assert rebounded


def test_non_ideality_bias_rejection_and_noise_stability() -> None:
    # Bias rejection: +0.2 deg tilt bias eliminated by integral term
    phys = BallPlatePhysics(PhysicsConfig(bias_enabled=True, bias_x_deg=0.20, bias_y_deg=-0.15))
    plc = MockBallPlatePLC()
    cmd = CmdData(enable=True, mode=1, manual_sp_x_mm=0.0, manual_sp_y_mm=0.0, ti_x=15.0, ti_y=15.0)
    rec = _run_closed_loop(phys, plc, cmd, duration_s=12.0)
    assert abs(rec[-1]["x"]) <= 1.2
    assert abs(rec[-1]["y"]) <= 1.2

    # Sensor noise stability: +/-0.3 mm (sigma=0.15 mm) jitter stays stably bounded
    phys_n = BallPlatePhysics(PhysicsConfig(noise_enabled=True, noise_sigma_mm=0.15), seed=42)
    plc_n = MockBallPlatePLC()
    cmd_n = CmdData(enable=True, mode=1, manual_sp_x_mm=40.0, manual_sp_y_mm=-30.0)
    rec_n = _run_closed_loop(phys_n, plc_n, cmd_n, duration_s=8.0)
    tail_err = [math.hypot(r["x"] - 40.0, r["y"] + 30.0) for r in rec_n[-100:]]
    assert max(tail_err) <= 4.0


def test_offline_tc01_step_overshoot_and_settling() -> None:
    phys = BallPlatePhysics()
    plc = MockBallPlatePLC()
    cmd = CmdData(enable=True, mode=1, manual_sp_x_mm=80.0, manual_sp_y_mm=60.0)
    rec = _run_closed_loop(phys, plc, cmd, duration_s=6.0)
    xs = np.array([r["x"] for r in rec])
    ys = np.array([r["y"] for r in rec])
    ts = np.array([r["t"] for r in rec])

    mp_x = (xs.max() - 80.0) / 80.0 * 100.0
    mp_y = (ys.max() - 60.0) / 60.0 * 100.0
    out_x = np.where(np.abs(xs - 80.0) > 1.6)[0]
    ts_x = float(ts[out_x[-1]]) if len(out_x) else 0.0
    ess_x = abs(float(xs[-1]) - 80.0)
    ess_y = abs(float(ys[-1]) - 60.0)

    assert mp_x <= 10.0, f"Mp_x={mp_x:.2f}%"
    assert mp_y <= 10.0, f"Mp_y={mp_y:.2f}%"
    assert ts_x <= 3.0, f"Ts_x={ts_x:.2f}s"
    assert ess_x <= 1.0 and ess_y <= 1.0, f"ess=({ess_x:.2f}, {ess_y:.2f})"


def test_offline_tc02_circle_pure_pid_and_feedforward() -> None:
    for ff_on, limit_mm in ((False, 5.0), (True, 2.5)):
        phys = BallPlatePhysics()
        plc = MockBallPlatePLC()
        cmd = CmdData(
            enable=True,
            mode=2,
            feedforward_enable=ff_on,
            circle_radius_mm=80.0,
            circle_period_s=8.0,
        )
        # 1.5s ramp + 2 full 8s cycles = 18.0s; evaluate cycle 2 (t >= 10.0s)
        rec = _run_closed_loop(phys, plc, cmd, duration_s=18.0)
        steady = [r for r in rec if r["t"] >= 10.0]
        xs = np.array([r["x"] for r in steady])
        ys = np.array([r["y"] for r in steady])
        spx = np.array([r["spx"] for r in steady])
        spy = np.array([r["spy"] for r in steady])
        track_rmse = float(np.sqrt(np.mean((xs - spx) ** 2 + (ys - spy) ** 2)))
        contour_rmse = float(np.sqrt(np.mean((np.hypot(xs, ys) - 80.0) ** 2)))
        assert track_rmse <= limit_mm, f"FF={ff_on} track_RMSE={track_rmse:.2f} > {limit_mm}"
        assert contour_rmse <= limit_mm, f"FF={ff_on} contour_RMSE={contour_rmse:.2f} > {limit_mm}"


def test_offline_tc03_square_corner_and_mid_edge() -> None:
    phys = BallPlatePhysics()
    plc = MockBallPlatePLC()
    cmd = CmdData(enable=True, mode=3, feedforward_enable=True, square_side_mm=140.0, square_edge_time_s=3.0)
    # 1.5s entry + 2 full 12s laps = 26s; evaluate 2nd lap t in [13.5, 25.5]
    rec = _run_closed_loop(phys, plc, cmd, duration_s=26.0)
    lap = [r for r in rec if 13.5 <= r["t"] <= 25.5]
    half = 70.0
    xs = np.array([r["x"] for r in lap])
    ys = np.array([r["y"] for r in lap])
    spx = np.array([r["spx"] for r in lap])
    spy = np.array([r["spy"] for r in lap])
    corner_overshoot = float(max(0.0, np.maximum(np.abs(xs) - half, np.abs(ys) - half).max()))
    assert corner_overshoot <= 12.0, f"corner_overshoot={corner_overshoot:.2f} mm"

    # Mid-edge samples (excluding +/-0.6s around every 3s corner)
    mid_track = []
    mid_contour = []
    for r in lap:
        t_in_edge = (r["t"] - 1.5) % 3.0
        if 0.6 <= t_in_edge <= 2.4:
            mid_track.append(math.hypot(r["x"] - r["spx"], r["y"] - r["spy"]))
            # Distance to active edge line (either |x|=70 or |y|=70)
            if abs(abs(r["spx"]) - half) < 1e-3:
                mid_contour.append(abs(abs(r["x"]) - half))
            else:
                mid_contour.append(abs(abs(r["y"]) - half))
    assert float(np.sqrt(np.mean(np.square(mid_track)))) <= 3.5
    assert float(np.sqrt(np.mean(np.square(mid_contour)))) <= 3.0


def test_offline_tc04_impulse_disturbance_recovery() -> None:
    phys = BallPlatePhysics()
    plc = MockBallPlatePLC()
    cmd = CmdData(enable=True, mode=1, manual_sp_x_mm=0.0, manual_sp_y_mm=0.0)
    rec = _run_closed_loop(phys, plc, cmd, duration_s=5.0, impulse_at_s=0.5, impulse_dvx=150.0)
    peak_x = max(abs(r["x"]) for r in rec)
    assert peak_x < 175.0
    after = [r for r in rec if r["t"] > 0.5 and abs(r["x"]) > 1.5]
    rec_time = (after[-1]["t"] - 0.5) if after else 0.0
    assert rec_time <= 3.0, f"Recovery time={rec_time:.2f}s"


def test_offline_tc05_online_tuning_and_bumpless_mode_switches() -> None:
    """Review Focus #2: Online Kp/Td update and SETPOINT->CIRCLE->SQUARE switch are bumpless."""
    phys = BallPlatePhysics()
    plc = MockBallPlatePLC()
    # 1. Compare under-damped vs lightly-damped vs critically-damped step overshoot monotonicity
    overshoots = []
    for kp, td in ((0.16, 0.22), (0.15, 0.28), (0.13, 0.48)):
        p_i = BallPlatePhysics()
        c_i = MockBallPlatePLC()
        r_i = _run_closed_loop(
            p_i, c_i, CmdData(enable=True, mode=1, manual_sp_x_mm=80.0, kp_x=kp, ti_x=45.0, td_x=td), duration_s=5.0
        )
        overshoots.append(max(r["x"] for r in r_i) - 80.0)
    assert overshoots[0] > overshoots[1] > overshoots[2]

    # 2. Bumpless mid-motion mode switch SETPOINT(60,40) -> CIRCLE -> SQUARE
    cmd = CmdData(enable=True, mode=1, manual_sp_x_mm=60.0, manual_sp_y_mm=40.0)
    r1 = _run_closed_loop(phys, plc, cmd, duration_s=3.0)
    prev_tx, prev_ty = r1[-1]["tx_cmd"], r1[-1]["ty_cmd"]

    cmd.mode = 2
    cmd.feedforward_enable = True
    r2 = _run_closed_loop(phys, plc, cmd, duration_s=5.0)
    assert abs(r2[0]["tx_cmd"] - prev_tx) <= 3.0
    assert abs(r2[0]["ty_cmd"] - prev_ty) <= 3.0
    assert any(r["state"] == STATE_CIRCLE for r in r2)
    assert all(r["err_bits_x"] == 0 and r["err_bits_y"] == 0 for r in r2)

    prev_tx2, prev_ty2 = r2[-1]["tx_cmd"], r2[-1]["ty_cmd"]
    cmd.mode = 3
    r3 = _run_closed_loop(phys, plc, cmd, duration_s=5.0)
    assert abs(r3[0]["tx_cmd"] - prev_tx2) <= 3.0
    assert abs(r3[0]["ty_cmd"] - prev_ty2) <= 3.0
    assert any(r["state"] == STATE_SQUARE for r in r3)


def test_offline_tc06_safety_latches_smooth_ramp_and_reset() -> None:
    """Review Focus #3: EStop & BallOffPlate latch in 1 cycle, ramp <=30 deg/s, require safe reset."""
    phys = BallPlatePhysics()
    plc = MockBallPlatePLC()
    cmd = CmdData(enable=True, mode=1, manual_sp_x_mm=100.0, manual_sp_y_mm=0.0)
    # Run briefly so plate has non-zero tilt
    rec = _run_closed_loop(phys, plc, cmd, duration_s=0.3)
    assert rec[-1]["state"] == STATE_SETPOINT
    tilt_before = rec[-1]["tx_cmd"]
    assert abs(tilt_before) > 1.0

    # Trigger E-Stop -> must latch in 1 OB30 cycle and ramp smoothly (<= 0.65 deg/cycle)
    cmd.estop = True
    s = phys.read_sensor(heartbeat=100)
    act1, tel1 = plc.step_ob30(cmd, s, dt=0.020)
    assert tel1.system_state == STATE_FAULT_ESTOP
    assert (tel1.alarm_word & ALARM_ESTOP) != 0
    assert abs(act1.plate_tilt_cmd_x_deg - tilt_before) <= 0.65

    # Continue stepping until leveled to 0 deg
    for _ in range(30):
        act_k, tel_k = plc.step_ob30(cmd, s, dt=0.020)
    assert abs(act_k.plate_tilt_cmd_x_deg) <= 0.01

    # FaultReset while EStop still active must NOT clear latch
    cmd.fault_reset = True
    _, tel_still = plc.step_ob30(cmd, s, dt=0.020)
    assert tel_still.system_state == STATE_FAULT_ESTOP

    # Clear EStop + fresh FaultReset rising edge -> returns to IDLE
    cmd.estop = False
    cmd.fault_reset = False
    plc.step_ob30(cmd, s, dt=0.020)
    cmd.fault_reset = True
    _, tel_ok = plc.step_ob30(cmd, s, dt=0.020)
    assert tel_ok.system_state == STATE_IDLE

    # Trigger Ball-Off-Plate (>175 mm) -> latches FAULT_BALL_OFF in 1 cycle
    cmd.fault_reset = False
    phys.reset(x_mm=180.0, y_mm=0.0)
    s_off = phys.read_sensor(heartbeat=200)
    _, tel_off = plc.step_ob30(cmd, s_off, dt=0.020)
    assert tel_off.system_state == STATE_FAULT_BALL_OFF
    assert (tel_off.alarm_word & ALARM_BALL_OFF) != 0

    # Reset refused while ball still > 150 mm; accepted once back at (0, 0)
    cmd.fault_reset = True
    _, tel_refused = plc.step_ob30(cmd, s_off, dt=0.020)
    assert tel_refused.system_state == STATE_FAULT_BALL_OFF

    cmd.fault_reset = False
    phys.reset(x_mm=0.0, y_mm=0.0)
    s_safe = phys.read_sensor(heartbeat=201)
    plc.step_ob30(cmd, s_safe, dt=0.020)
    cmd.fault_reset = True
    _, tel_restored = plc.step_ob30(cmd, s_safe, dt=0.020)
    assert tel_restored.system_state == STATE_IDLE


def test_review_critical_fixes_bumpless_exit_sim_reset_hysteresis_nan_and_mode9() -> None:
    """Regression tests for Pro Code Review Critical #2, #3, #4, #5."""
    import pytest
    from bridge.kinematics import LinkageGeometry
    from bridge.protocol import ALARM_SENSOR_FAULT, STATE_FAULT_TILT_LIMIT, SimSensorData

    # Critical #2: CIRCLE -> SETPOINT must NOT produce a full-scale DWeighting derivative kick (> 3.0 deg)
    phy = BallPlatePhysics(PhysicsConfig(), LinkageGeometry())
    plc = MockBallPlatePLC()
    cmd = CmdData(enable=True, mode=2, feedforward_enable=True, circle_radius_mm=80.0, circle_period_s=8.0)
    prev_ux, prev_uy = 0.0, 0.0
    for k in range(250):  # 5.0 s -> well onto circle at nonzero SP
        act, tel = plc.step_ob30(cmd, phy.read_sensor(k), dt=0.020)
        for _ in range(4):
            phy.step(act.servo_cmd_x_deg, act.servo_cmd_y_deg, dt=0.005)
        prev_ux, prev_uy = act.plate_tilt_cmd_x_deg, act.plate_tilt_cmd_y_deg
    assert math.hypot(tel.active_sp_x_mm, tel.active_sp_y_mm) > 50.0

    cmd.mode = 1
    cmd.manual_sp_x_mm = tel.active_sp_x_mm
    cmd.manual_sp_y_mm = tel.active_sp_y_mm
    max_jump = 0.0
    for k in range(250, 380):  # watch full reverse-homing + DWeighting transition
        act, _ = plc.step_ob30(cmd, phy.read_sensor(k), dt=0.020)
        max_jump = max(
            max_jump,
            abs(act.plate_tilt_cmd_x_deg - prev_ux),
            abs(act.plate_tilt_cmd_y_deg - prev_uy),
        )
        prev_ux, prev_uy = act.plate_tilt_cmd_x_deg, act.plate_tilt_cmd_y_deg
        for _ in range(4):
            phy.step(act.servo_cmd_x_deg, act.servo_cmd_y_deg, dt=0.005)
    assert max_jump <= 3.0, f"CIRCLE -> SETPOINT single-cycle kick too large: {max_jump:.3f} deg"

    # Critical #3: SimResetPulse MUST NOT bypass FAULT_BALL_OFF hysteresis band (150 < 160 <= 175 mm)
    plc3 = MockBallPlatePLC()
    cmd3 = CmdData(enable=True, mode=1, manual_sp_x_mm=0.0, manual_sp_y_mm=0.0)
    _, tel_trip = plc3.step_ob30(cmd3, SimSensorData(ball_detected=True, ball_x_mm=180.0), dt=0.020)
    assert tel_trip.system_state == STATE_FAULT_BALL_OFF
    cmd3.sim_reset_pulse = True
    _, tel_bypass = plc3.step_ob30(cmd3, SimSensorData(ball_detected=True, ball_x_mm=160.0), dt=0.020)
    assert tel_bypass.system_state == STATE_FAULT_BALL_OFF

    # Critical #4: NaN sensor input MUST trip fault + ALARM_SENSOR_FAULT and level safely
    plc4 = MockBallPlatePLC()
    cmd4 = CmdData(enable=True, mode=1, manual_sp_x_mm=50.0, manual_sp_y_mm=0.0)
    act_nan, tel_nan = plc4.step_ob30(cmd4, SimSensorData(ball_detected=True, ball_x_mm=float("nan")), dt=0.020)
    assert tel_nan.system_state == STATE_FAULT_TILT_LIMIT
    assert (tel_nan.alarm_word & ALARM_SENSOR_FAULT) != 0
    assert abs(act_nan.plate_tilt_cmd_x_deg) <= 0.65

    with pytest.raises(ValueError):
        phy.step(float("nan"), 0.0, dt=0.005)
    with pytest.raises(ValueError):
        phy.inject_impulse(float("inf"), 0.0)

    # Critical #5: Out-of-range Cmd.Mode = 9 stays IDLE with PID inactive
    plc5 = MockBallPlatePLC()
    cmd5 = CmdData(enable=True, mode=9, manual_sp_x_mm=80.0)
    act5, tel5 = plc5.step_ob30(cmd5, SimSensorData(ball_detected=True, ball_x_mm=0.0), dt=0.020)
    assert tel5.system_state == STATE_IDLE
    assert tel5.pid_state_x == 0
    assert act5.plate_tilt_cmd_x_deg == 0.0
