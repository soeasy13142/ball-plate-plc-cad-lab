"""Pure-Python reference twin of S7-1500 OB30 (20 ms) dual PID_Compact + FSM + Kinematics.

Implements the exact state machine (specs/state-machine.md), zero-bump origin-entry
DWeighting transition (ADR-0001), discrete PID_Compact law, and R-S-S inverse kinematics
for offline TDD and `--backend mock` execution.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from .kinematics import LinkageGeometry, forward_kinematics, inverse_kinematics
from .protocol import (
    ALARM_BALL_OFF,
    ALARM_ESTOP,
    ALARM_SENSOR_FAULT,
    ALARM_TILT_LIMIT,
    STATE_CIRCLE,
    STATE_FAULT_BALL_OFF,
    STATE_FAULT_ESTOP,
    STATE_FAULT_TILT_LIMIT,
    STATE_HOMING,
    STATE_IDLE,
    STATE_SETPOINT,
    STATE_SQUARE,
    ActuatorData,
    CmdData,
    SimSensorData,
    TelemetryData,
)

K_PLANT_MM_S2_PER_DEG = (5.0 / 7.0) * 9810.0 * math.pi / 180.0  # 122.2903
MAX_RAMP_DEG_PER_S = 30.0
BALL_OFF_TRIP_MM = 175.0
BALL_SAFE_RESET_MM = 150.0
SERVO_FAULT_TRIP_DEG = 55.0
HOME_BLEND_S = 1.0
ENTRY_RAMP_S = 1.5


def _clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def _safe_finite(v: float, default: float, lo: float, hi: float) -> float:
    if not math.isfinite(v):
        return default
    return _clamp(v, lo, hi)


def _slew_toward(cur: float, target: float, max_step: float) -> float:
    diff = target - cur
    if abs(diff) <= max_step:
        return target
    return cur + math.copysign(max_step, diff)


@dataclass
class _PIDAxisState:
    integral: float = 0.0
    d_filt: float = 0.0
    prev_d_in: float = 0.0
    initialized: bool = False

    def reset(self) -> None:
        self.integral = 0.0
        self.d_filt = 0.0
        self.prev_d_in = 0.0
        self.initialized = False

    def step(
        self,
        sp: float,
        pv: float,
        kp: float,
        ti: float,
        td: float,
        a: float,
        b: float,
        c: float,
        out_lim: float,
        dt: float,
    ) -> float:
        err = sp - pv
        p_term = kp * (b * sp - pv)

        d_in = c * sp - pv
        if not self.initialized:
            self.prev_d_in = d_in
            self.d_filt = 0.0
            self.initialized = True
        tf = max(a * td, 1e-4)
        self.d_filt = (tf * self.d_filt + kp * td * (d_in - self.prev_d_in)) / (tf + dt)
        self.prev_d_in = d_in

        u_unsat = p_term + self.integral + self.d_filt
        if ti > 0.0:
            # Conditional anti-windup: integrate unless saturated in same direction
            if not ((u_unsat >= out_lim and err > 0.0) or (u_unsat <= -out_lim and err < 0.0)):
                self.integral = _clamp(
                    self.integral + kp * (dt / ti) * err, -0.5 * out_lim, 0.5 * out_lim
                )
        else:
            self.integral = 0.0

        return _clamp(p_term + self.integral + self.d_filt, -out_lim, out_lim)


class MockBallPlatePLC:
    """Exact discrete Python twin of the S7-1500 OB30 ball-and-plate PLC."""

    def __init__(self, geom: LinkageGeometry | None = None) -> None:
        self.geom = geom or LinkageGeometry()
        self._pid_x = _PIDAxisState()
        self._pid_y = _PIDAxisState()
        self._fault_code: int = 0
        self._prev_fault_reset: bool = False
        self._prev_sim_reset: bool = False
        self._prev_mode: int = 0
        self._cycle_counter: int = 0
        self._sim_time_s: float = 0.0

        # Active outputs (for smooth ramp-to-level in IDLE / FAULT)
        self._tilt_cmd_x: float = 0.0
        self._tilt_cmd_y: float = 0.0

        # Trajectory & zero-bump DWeighting transition state
        self._sp_x: float = 0.0
        self._sp_y: float = 0.0
        self._dweight: float = 0.0
        self._homing_active: bool = False
        self._homing_target_dweight: float = 1.0
        self._sp_ramp_active: bool = False
        self._sp_ramp_t: float = 0.0
        self._home_t: float = 0.0
        self._home_start_x: float = 0.0
        self._home_start_y: float = 0.0
        self._traj_t: float = 0.0

    def reset_internal(self) -> None:
        self._pid_x.reset()
        self._pid_y.reset()
        self._prev_mode = 0
        self._sp_x = 0.0
        self._sp_y = 0.0
        self._dweight = 0.0
        self._homing_active = False
        self._homing_target_dweight = 1.0
        self._sp_ramp_active = False
        self._sp_ramp_t = 0.0
        self._home_t = 0.0
        self._traj_t = 0.0

    def _compute_trajectory(
        self, mode: int, cmd: CmdData, dt: float
    ) -> tuple[int, float, float, float, float, float]:
        """Return (system_state, sp_x, sp_y, ax_ff_mm_s2, ay_ff_mm_s2, dweight)."""
        man_x = _safe_finite(cmd.manual_sp_x_mm, 0.0, -140.0, 140.0)
        man_y = _safe_finite(cmd.manual_sp_y_mm, 0.0, -140.0, 140.0)
        rad = _safe_finite(cmd.circle_radius_mm, 80.0, 10.0, 140.0)
        c_per = _safe_finite(cmd.circle_period_s, 8.0, 3.0, 30.0)
        side = _safe_finite(cmd.square_side_mm, 140.0, 20.0, 240.0)
        s_edge = _safe_finite(cmd.square_edge_time_s, 3.0, 1.5, 15.0)

        # Detect mode transition (bidirectional zero-bump origin-entry rule for DWeighting 0 <-> 1!)
        if mode != self._prev_mode:
            if mode in (2, 3):
                self._sp_ramp_active = False
                if math.hypot(self._sp_x, self._sp_y) > 1.0:
                    self._homing_active = True
                    self._homing_target_dweight = 1.0
                    self._home_t = 0.0
                    self._home_start_x = self._sp_x
                    self._home_start_y = self._sp_y
                else:
                    self._homing_active = False
                    self._dweight = 1.0
                self._traj_t = 0.0
            elif mode == 1:
                if self._dweight >= 0.5 and math.hypot(self._sp_x, self._sp_y) > 1.0:
                    # Smoothly blend SP -> (0,0) while keeping c=1.0, flip c->0.0 at (0,0), then ramp to ManualSp
                    self._homing_active = True
                    self._homing_target_dweight = 0.0
                    self._sp_ramp_active = True
                    self._sp_ramp_t = 0.0
                    self._home_t = 0.0
                    self._home_start_x = self._sp_x
                    self._home_start_y = self._sp_y
                else:
                    self._homing_active = False
                    self._sp_ramp_active = False
                    self._dweight = 0.0
                self._traj_t = 0.0
            else:
                self._homing_active = False
                self._sp_ramp_active = False
                self._dweight = 0.0
                self._traj_t = 0.0
            self._prev_mode = mode

        # Handle smooth return to origin before switching DWeighting at SP = (0, 0)
        if self._homing_active:
            self._home_t += dt
            u = min(1.0, self._home_t / HOME_BLEND_S)
            # C1 smoothstep cosine: 0.5 * (1 + cos(pi * u))
            w = 0.5 * (1.0 + math.cos(math.pi * u))
            spx = self._home_start_x * w
            spy = self._home_start_y * w
            if u >= 1.0:
                self._homing_active = False
                self._dweight = self._homing_target_dweight
                self._traj_t = 0.0
                self._sp_ramp_t = 0.0
                return STATE_HOMING, 0.0, 0.0, 0.0, 0.0, self._dweight
            return STATE_HOMING, spx, spy, 0.0, 0.0, self._dweight

        if mode == 1:
            self._dweight = 0.0
            if self._sp_ramp_active:
                self._sp_ramp_t += dt
                u = min(1.0, self._sp_ramp_t / 0.8)
                s = 0.5 * (1.0 - math.cos(math.pi * u))
                if u >= 1.0:
                    self._sp_ramp_active = False
                return STATE_SETPOINT, man_x * s, man_y * s, 0.0, 0.0, 0.0
            return STATE_SETPOINT, man_x, man_y, 0.0, 0.0, 0.0

        self._dweight = 1.0
        self._traj_t += dt

        if mode == 2:
            omega = 2.0 * math.pi / c_per
            if self._traj_t <= ENTRY_RAMP_S:
                # C1 cosine ramp of radius from 0 -> R at angle = 0 -> smooth entry!
                tau = self._traj_t / ENTRY_RAMP_S
                s = 0.5 * (1.0 - math.cos(math.pi * tau))
                ds = 0.5 * (math.pi / ENTRY_RAMP_S) * math.sin(math.pi * tau)
                dds = 0.5 * ((math.pi / ENTRY_RAMP_S) ** 2) * math.cos(math.pi * tau)
                r_t = rad * s
                dr_t = rad * ds
                ddr_t = rad * dds
                ang = omega * self._traj_t
                ca, sa = math.cos(ang), math.sin(ang)
                spx = r_t * ca
                spy = r_t * sa
                ax = (ddr_t - r_t * omega * omega) * ca - 2.0 * dr_t * omega * sa
                ay = (ddr_t - r_t * omega * omega) * sa + 2.0 * dr_t * omega * ca
                return STATE_CIRCLE, spx, spy, ax, ay, 1.0
            ang = omega * self._traj_t
            spx = rad * math.cos(ang)
            spy = rad * math.sin(ang)
            ax = -rad * omega * omega * math.cos(ang)
            ay = -rad * omega * omega * math.sin(ang)
            return STATE_CIRCLE, spx, spy, ax, ay, 1.0

        if mode == 3:
            half = 0.5 * side
            if self._traj_t <= ENTRY_RAMP_S:
                tau = self._traj_t / ENTRY_RAMP_S
                s = 0.5 * (1.0 - math.cos(math.pi * tau))
                dds = 0.5 * ((math.pi / ENTRY_RAMP_S) ** 2) * math.cos(math.pi * tau)
                return STATE_SQUARE, -half * s, -half * s, -half * dds, -half * dds, 1.0
            t_sq = (self._traj_t - ENTRY_RAMP_S) % (4.0 * s_edge)
            v = side / s_edge
            if t_sq < s_edge:
                return STATE_SQUARE, -half + v * t_sq, -half, 0.0, 0.0, 1.0
            if t_sq < 2.0 * s_edge:
                return STATE_SQUARE, half, -half + v * (t_sq - s_edge), 0.0, 0.0, 1.0
            if t_sq < 3.0 * s_edge:
                return STATE_SQUARE, half - v * (t_sq - 2.0 * s_edge), half, 0.0, 0.0, 1.0
            return STATE_SQUARE, -half, half - v * (t_sq - 3.0 * s_edge), 0.0, 0.0, 1.0

        self._dweight = 0.0
        return STATE_IDLE, 0.0, 0.0, 0.0, 0.0, 0.0

    def step_ob30(
        self, cmd: CmdData, sensor: SimSensorData, dt: float = 0.020
    ) -> tuple[ActuatorData, TelemetryData]:
        self._cycle_counter += 1
        self._sim_time_s = self._cycle_counter * dt

        # Detect rising edges
        fault_reset_re = cmd.fault_reset and not self._prev_fault_reset
        self._prev_fault_reset = cmd.fault_reset
        sim_reset_re = cmd.sim_reset_pulse and not self._prev_sim_reset
        self._prev_sim_reset = cmd.sim_reset_pulse
        if sim_reset_re:
            self.reset_internal()

        # Evaluate fault conditions (priority: ESTOP > BALL_OFF > TILT_LIMIT)
        # Critical #4: NaN/Inf sensor inputs MUST trip fault + ALARM_SENSOR_FAULT
        sensor_nan = not (
            math.isfinite(sensor.ball_x_mm)
            and math.isfinite(sensor.ball_y_mm)
            and math.isfinite(sensor.servo_actual_x_deg)
            and math.isfinite(sensor.servo_actual_y_deg)
        )
        safe_bx = sensor.ball_x_mm if math.isfinite(sensor.ball_x_mm) else 0.0
        safe_by = sensor.ball_y_mm if math.isfinite(sensor.ball_y_mm) else 0.0
        safe_sx = sensor.servo_actual_x_deg if math.isfinite(sensor.servo_actual_x_deg) else 0.0
        safe_sy = sensor.servo_actual_y_deg if math.isfinite(sensor.servo_actual_y_deg) else 0.0

        estop_active = bool(cmd.estop)
        ball_off_active = (
            (not sensor.ball_detected)
            or (math.isfinite(sensor.ball_x_mm) and abs(sensor.ball_x_mm) > BALL_OFF_TRIP_MM)
            or (math.isfinite(sensor.ball_y_mm) and abs(sensor.ball_y_mm) > BALL_OFF_TRIP_MM)
        )
        tilt_limit_active = (
            sensor_nan
            or abs(safe_sx) > SERVO_FAULT_TRIP_DEG
            or abs(safe_sy) > SERVO_FAULT_TRIP_DEG
            or sensor.sensor_status != 0
        )

        alarm_word = 0
        if estop_active:
            alarm_word |= ALARM_ESTOP
            self._fault_code = STATE_FAULT_ESTOP
        elif ball_off_active:
            alarm_word |= ALARM_BALL_OFF
            if self._fault_code != STATE_FAULT_ESTOP:
                self._fault_code = STATE_FAULT_BALL_OFF
        elif tilt_limit_active:
            alarm_word |= ALARM_TILT_LIMIT
            if sensor.sensor_status != 0 or sensor_nan:
                alarm_word |= ALARM_SENSOR_FAULT
            if self._fault_code not in (STATE_FAULT_ESTOP, STATE_FAULT_BALL_OFF):
                self._fault_code = STATE_FAULT_TILT_LIMIT

        # Keep alarm bit set while latched
        if self._fault_code == STATE_FAULT_ESTOP:
            alarm_word |= ALARM_ESTOP
        elif self._fault_code == STATE_FAULT_BALL_OFF:
            alarm_word |= ALARM_BALL_OFF
        elif self._fault_code == STATE_FAULT_TILT_LIMIT:
            alarm_word |= ALARM_TILT_LIMIT
            if sensor.sensor_status != 0 or sensor_nan:
                alarm_word |= ALARM_SENSOR_FAULT

        # Manual FaultReset rising edge clears latch only once all sources are safe
        ball_safe_for_reset = (
            (not sensor_nan)
            and sensor.ball_detected
            and abs(safe_bx) <= BALL_SAFE_RESET_MM
            and abs(safe_by) <= BALL_SAFE_RESET_MM
        )
        just_reset = False
        if (
            self._fault_code != 0
            and fault_reset_re
            and (not estop_active)
            and ball_safe_for_reset
            and (not tilt_limit_active)
        ):
            self._fault_code = 0
            alarm_word = 0
            self._pid_x.reset()
            self._pid_y.reset()
            self._prev_mode = 0
            self._homing_active = False
            self._sp_ramp_active = False
            just_reset = True

        # Clamp all controller tuning inputs safely (NaN/Inf-proof)
        kp_x = _safe_finite(cmd.kp_x, 0.13, 0.005, 1.0)
        ti_x = 0.0 if (math.isfinite(cmd.ti_x) and cmd.ti_x <= 0.0) else _safe_finite(cmd.ti_x, 45.0, 1.0, 200.0)
        td_x = _safe_finite(cmd.td_x, 0.48, 0.0, 3.0)
        kp_y = _safe_finite(cmd.kp_y, 0.13, 0.005, 1.0)
        ti_y = 0.0 if (math.isfinite(cmd.ti_y) and cmd.ti_y <= 0.0) else _safe_finite(cmd.ti_y, 45.0, 1.0, 200.0)
        td_y = _safe_finite(cmd.td_y, 0.48, 0.0, 3.0)
        a_filt = _safe_finite(cmd.deriv_filter_a, 0.10, 0.05, 1.0)
        b_wt = _safe_finite(cmd.prop_weight_b, 1.0, 0.0, 1.0)
        tilt_lim = _safe_finite(cmd.tilt_limit_deg, 15.0, 1.0, 15.0)
        ff_gain = _safe_finite(cmd.ff_gain, 1.0, 0.0, 1.5)

        ramp_step = MAX_RAMP_DEG_PER_S * dt
        pid_out_x = 0.0
        pid_out_y = 0.0
        ff_out_x = 0.0
        ff_out_y = 0.0
        pid_state = 0
        dweight_used = 0.0
        valid_active_mode = cmd.mode in (1, 2, 3)

        if self._fault_code != 0:
            sys_state = self._fault_code
            self._pid_x.reset()
            self._pid_y.reset()
            self._tilt_cmd_x = _slew_toward(self._tilt_cmd_x, 0.0, ramp_step)
            self._tilt_cmd_y = _slew_toward(self._tilt_cmd_y, 0.0, ramp_step)
            self._sp_x = 0.0
            self._sp_y = 0.0
        elif just_reset or cmd.fault_reset or (not cmd.enable) or (not valid_active_mode):
            sys_state = STATE_IDLE
            self._pid_x.reset()
            self._pid_y.reset()
            self._prev_mode = 0
            self._homing_active = False
            self._sp_ramp_active = False
            self._tilt_cmd_x = _slew_toward(self._tilt_cmd_x, 0.0, ramp_step)
            self._tilt_cmd_y = _slew_toward(self._tilt_cmd_y, 0.0, ramp_step)
            self._sp_x = 0.0
            self._sp_y = 0.0
        else:
            sys_state, spx, spy, ax_ff, ay_ff, dweight_used = self._compute_trajectory(
                cmd.mode, cmd, dt
            )
            self._sp_x, self._sp_y = spx, spy
            pid_state = 3  # Automatic
            pid_out_x = self._pid_x.step(
                spx, safe_bx, kp_x, ti_x, td_x, a_filt, b_wt, dweight_used, tilt_lim, dt
            )
            pid_out_y = self._pid_y.step(
                spy, safe_by, kp_y, ti_y, td_y, a_filt, b_wt, dweight_used, tilt_lim, dt
            )
            if cmd.feedforward_enable:
                ff_out_x = ff_gain * ax_ff / K_PLANT_MM_S2_PER_DEG
                ff_out_y = ff_gain * ay_ff / K_PLANT_MM_S2_PER_DEG
            self._tilt_cmd_x = _clamp(pid_out_x + ff_out_x, -tilt_lim, tilt_lim)
            self._tilt_cmd_y = _clamp(pid_out_y + ff_out_y, -tilt_lim, tilt_lim)

        servo_cmd_x, servo_cmd_y = inverse_kinematics(self._tilt_cmd_x, self._tilt_cmd_y, self.geom)
        act_tx, act_ty = forward_kinematics(safe_sx, safe_sy, self.geom)

        err_x = self._sp_x - safe_bx
        err_y = self._sp_y - safe_by

        act = ActuatorData(
            plate_tilt_cmd_x_deg=self._tilt_cmd_x,
            plate_tilt_cmd_y_deg=self._tilt_cmd_y,
            servo_cmd_x_deg=servo_cmd_x,
            servo_cmd_y_deg=servo_cmd_y,
            pid_out_x_deg=pid_out_x,
            pid_out_y_deg=pid_out_y,
            ff_out_x_deg=ff_out_x,
            ff_out_y_deg=ff_out_y,
        )
        tel = TelemetryData(
            system_state=sys_state,
            pid_state_x=pid_state,
            pid_state_y=pid_state,
            active_dweight_mode=1 if dweight_used >= 0.5 else 0,
            active_sp_x_mm=self._sp_x,
            active_sp_y_mm=self._sp_y,
            err_x_mm=err_x,
            err_y_mm=err_y,
            err_norm_mm=math.hypot(err_x, err_y),
            sim_time_s=self._sim_time_s,
            pid_error_bits_x=0,
            pid_error_bits_y=0,
            cycle_counter=self._cycle_counter,
            plate_tilt_actual_x_deg=act_tx,
            plate_tilt_actual_y_deg=act_ty,
            alarm_word=alarm_word,
            heartbeat_echo=sensor.sim_heartbeat,
        )
        return act, tel
