"""Strict 196-byte DB100 (BallPlateIO_DB) S7 big-endian protocol codec.

Matches projects/ball-plate/specs/io-map.md v1.0.0 byte-for-byte:
  - Cmd:       offset   0 ..  71 (72 B)
  - SimSensor: offset  72 .. 103 (32 B)
  - Actuator:  offset 104 .. 135 (32 B)
  - Telemetry: offset 136 .. 195 (60 B)
"""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass

DB100_NUMBER = 100
DB100_SIZE = 196

CMD_OFFSET = 0
CMD_SIZE = 72
SENSOR_OFFSET = 72
SENSOR_SIZE = 32
ACTUATOR_OFFSET = 104
ACTUATOR_SIZE = 32
TELEMETRY_OFFSET = 136
TELEMETRY_SIZE = 60

# SystemState codes (specs/state-machine.md)
STATE_IDLE = 0
STATE_HOMING = 10
STATE_SETPOINT = 20
STATE_CIRCLE = 30
STATE_SQUARE = 40
STATE_FAULT_BALL_OFF = 90
STATE_FAULT_TILT_LIMIT = 91
STATE_FAULT_ESTOP = 99

# AlarmWord bits
ALARM_ESTOP = 1 << 0
ALARM_BALL_OFF = 1 << 1
ALARM_TILT_LIMIT = 1 << 2
ALARM_PID_X_ERR = 1 << 3
ALARM_PID_Y_ERR = 1 << 4
ALARM_SENSOR_FAULT = 1 << 5

_CMD_FMT = ">BBhffffffffffffffffi"
_SENSOR_FMT = ">BBhffffffi"
_ACTUATOR_FMT = ">ffffffff"
_TELEMETRY_FMT = ">hhhhffffffIIiffHhi"

assert struct.calcsize(_CMD_FMT) == CMD_SIZE
assert struct.calcsize(_SENSOR_FMT) == SENSOR_SIZE
assert struct.calcsize(_ACTUATOR_FMT) == ACTUATOR_SIZE
assert struct.calcsize(_TELEMETRY_FMT) == TELEMETRY_SIZE


def _finite_clamp(val: float, lo: float, hi: float, name: str) -> float:
    if not math.isfinite(val):
        raise ValueError(f"{name} must be finite, got {val!r}")
    return max(lo, min(hi, float(val)))


def _finite_only(val: float, name: str) -> float:
    if not math.isfinite(val):
        raise ValueError(f"{name} must be finite, got {val!r}")
    return float(val)


@dataclass
class CmdData:
    enable: bool = False
    estop: bool = False
    fault_reset: bool = False
    feedforward_enable: bool = False
    tuning_apply_pulse: bool = False
    use_external_sensor: bool = True
    sim_reset_pulse: bool = False
    mode: int = 0
    manual_sp_x_mm: float = 0.0
    manual_sp_y_mm: float = 0.0
    circle_radius_mm: float = 80.0
    circle_period_s: float = 8.0
    square_side_mm: float = 140.0
    square_edge_time_s: float = 3.0
    kp_x: float = 0.13
    ti_x: float = 45.0
    td_x: float = 0.48
    kp_y: float = 0.13
    ti_y: float = 45.0
    td_y: float = 0.48
    deriv_filter_a: float = 0.10
    prop_weight_b: float = 1.00
    tilt_limit_deg: float = 15.0
    ff_gain: float = 1.00
    cmd_reserved: int = 0


@dataclass
class SimSensorData:
    ball_detected: bool = True
    sensor_status: int = 0
    ball_x_mm: float = 0.0
    ball_y_mm: float = 0.0
    ball_vx_mm_s: float = 0.0
    ball_vy_mm_s: float = 0.0
    servo_actual_x_deg: float = 0.0
    servo_actual_y_deg: float = 0.0
    sim_heartbeat: int = 0


@dataclass
class ActuatorData:
    plate_tilt_cmd_x_deg: float = 0.0
    plate_tilt_cmd_y_deg: float = 0.0
    servo_cmd_x_deg: float = 0.0
    servo_cmd_y_deg: float = 0.0
    pid_out_x_deg: float = 0.0
    pid_out_y_deg: float = 0.0
    ff_out_x_deg: float = 0.0
    ff_out_y_deg: float = 0.0


@dataclass
class TelemetryData:
    system_state: int = 0
    pid_state_x: int = 0
    pid_state_y: int = 0
    active_dweight_mode: int = 0
    active_sp_x_mm: float = 0.0
    active_sp_y_mm: float = 0.0
    err_x_mm: float = 0.0
    err_y_mm: float = 0.0
    err_norm_mm: float = 0.0
    sim_time_s: float = 0.0
    pid_error_bits_x: int = 0
    pid_error_bits_y: int = 0
    cycle_counter: int = 0
    plate_tilt_actual_x_deg: float = 0.0
    plate_tilt_actual_y_deg: float = 0.0
    alarm_word: int = 0
    heartbeat_echo: int = 0


@dataclass
class BallPlateSnapshot:
    cmd: CmdData
    sensor: SimSensorData
    actuator: ActuatorData
    telemetry: TelemetryData


def _clamp_ti(val: float, name: str) -> float:
    v = _finite_only(val, name)
    if v <= 0.0:
        return 0.0
    return max(1.0, min(200.0, v))


def pack_cmd(cmd: CmdData) -> bytes:
    flags = 0
    if cmd.enable:
        flags |= 1 << 0
    if cmd.estop:
        flags |= 1 << 1
    if cmd.fault_reset:
        flags |= 1 << 2
    if cmd.feedforward_enable:
        flags |= 1 << 3
    if cmd.tuning_apply_pulse:
        flags |= 1 << 4
    if cmd.use_external_sensor:
        flags |= 1 << 5
    if cmd.sim_reset_pulse:
        flags |= 1 << 6

    mode = max(0, min(3, int(cmd.mode)))
    return struct.pack(
        _CMD_FMT,
        flags,
        0,
        mode,
        _finite_clamp(cmd.manual_sp_x_mm, -140.0, 140.0, "manual_sp_x_mm"),
        _finite_clamp(cmd.manual_sp_y_mm, -140.0, 140.0, "manual_sp_y_mm"),
        _finite_clamp(cmd.circle_radius_mm, 10.0, 140.0, "circle_radius_mm"),
        _finite_clamp(cmd.circle_period_s, 3.0, 30.0, "circle_period_s"),
        _finite_clamp(cmd.square_side_mm, 20.0, 240.0, "square_side_mm"),
        _finite_clamp(cmd.square_edge_time_s, 1.5, 15.0, "square_edge_time_s"),
        _finite_clamp(cmd.kp_x, 0.005, 1.0, "kp_x"),
        _clamp_ti(cmd.ti_x, "ti_x"),
        _finite_clamp(cmd.td_x, 0.0, 3.0, "td_x"),
        _finite_clamp(cmd.kp_y, 0.005, 1.0, "kp_y"),
        _clamp_ti(cmd.ti_y, "ti_y"),
        _finite_clamp(cmd.td_y, 0.0, 3.0, "td_y"),
        _finite_clamp(cmd.deriv_filter_a, 0.05, 1.0, "deriv_filter_a"),
        _finite_clamp(cmd.prop_weight_b, 0.0, 1.0, "prop_weight_b"),
        _finite_clamp(cmd.tilt_limit_deg, 1.0, 15.0, "tilt_limit_deg"),
        _finite_clamp(cmd.ff_gain, 0.0, 1.5, "ff_gain"),
        int(cmd.cmd_reserved),
    )


def unpack_cmd(buf: bytes) -> CmdData:
    if len(buf) != CMD_SIZE:
        raise ValueError(f"Expected {CMD_SIZE} bytes for Cmd, got {len(buf)}")
    vals = struct.unpack(_CMD_FMT, buf)
    flags = vals[0]
    return CmdData(
        enable=bool(flags & (1 << 0)),
        estop=bool(flags & (1 << 1)),
        fault_reset=bool(flags & (1 << 2)),
        feedforward_enable=bool(flags & (1 << 3)),
        tuning_apply_pulse=bool(flags & (1 << 4)),
        use_external_sensor=bool(flags & (1 << 5)),
        sim_reset_pulse=bool(flags & (1 << 6)),
        mode=vals[2],
        manual_sp_x_mm=vals[3],
        manual_sp_y_mm=vals[4],
        circle_radius_mm=vals[5],
        circle_period_s=vals[6],
        square_side_mm=vals[7],
        square_edge_time_s=vals[8],
        kp_x=vals[9],
        ti_x=vals[10],
        td_x=vals[11],
        kp_y=vals[12],
        ti_y=vals[13],
        td_y=vals[14],
        deriv_filter_a=vals[15],
        prop_weight_b=vals[16],
        tilt_limit_deg=vals[17],
        ff_gain=vals[18],
        cmd_reserved=vals[19],
    )


def pack_sim_sensor(sensor: SimSensorData) -> bytes:
    flags = 0x01 if sensor.ball_detected else 0x00
    return struct.pack(
        _SENSOR_FMT,
        flags,
        0,
        int(sensor.sensor_status),
        _finite_clamp(sensor.ball_x_mm, -250.0, 250.0, "ball_x_mm"),
        _finite_clamp(sensor.ball_y_mm, -250.0, 250.0, "ball_y_mm"),
        _finite_clamp(sensor.ball_vx_mm_s, -5000.0, 5000.0, "ball_vx_mm_s"),
        _finite_clamp(sensor.ball_vy_mm_s, -5000.0, 5000.0, "ball_vy_mm_s"),
        _finite_clamp(sensor.servo_actual_x_deg, -90.0, 90.0, "servo_actual_x_deg"),
        _finite_clamp(sensor.servo_actual_y_deg, -90.0, 90.0, "servo_actual_y_deg"),
        int(sensor.sim_heartbeat),
    )


def unpack_sim_sensor(buf: bytes) -> SimSensorData:
    if len(buf) != SENSOR_SIZE:
        raise ValueError(f"Expected {SENSOR_SIZE} bytes for SimSensor, got {len(buf)}")
    vals = struct.unpack(_SENSOR_FMT, buf)
    return SimSensorData(
        ball_detected=bool(vals[0] & 0x01),
        sensor_status=vals[2],
        ball_x_mm=vals[3],
        ball_y_mm=vals[4],
        ball_vx_mm_s=vals[5],
        ball_vy_mm_s=vals[6],
        servo_actual_x_deg=vals[7],
        servo_actual_y_deg=vals[8],
        sim_heartbeat=vals[9],
    )


def pack_actuator(act: ActuatorData) -> bytes:
    return struct.pack(
        _ACTUATOR_FMT,
        _finite_only(act.plate_tilt_cmd_x_deg, "plate_tilt_cmd_x_deg"),
        _finite_only(act.plate_tilt_cmd_y_deg, "plate_tilt_cmd_y_deg"),
        _finite_only(act.servo_cmd_x_deg, "servo_cmd_x_deg"),
        _finite_only(act.servo_cmd_y_deg, "servo_cmd_y_deg"),
        _finite_only(act.pid_out_x_deg, "pid_out_x_deg"),
        _finite_only(act.pid_out_y_deg, "pid_out_y_deg"),
        _finite_only(act.ff_out_x_deg, "ff_out_x_deg"),
        _finite_only(act.ff_out_y_deg, "ff_out_y_deg"),
    )


def unpack_actuator(buf: bytes) -> ActuatorData:
    if len(buf) != ACTUATOR_SIZE:
        raise ValueError(f"Expected {ACTUATOR_SIZE} bytes for Actuator, got {len(buf)}")
    vals = struct.unpack(_ACTUATOR_FMT, buf)
    return ActuatorData(*vals)


def pack_telemetry(tel: TelemetryData) -> bytes:
    return struct.pack(
        _TELEMETRY_FMT,
        int(tel.system_state),
        int(tel.pid_state_x),
        int(tel.pid_state_y),
        int(tel.active_dweight_mode),
        _finite_only(tel.active_sp_x_mm, "active_sp_x_mm"),
        _finite_only(tel.active_sp_y_mm, "active_sp_y_mm"),
        _finite_only(tel.err_x_mm, "err_x_mm"),
        _finite_only(tel.err_y_mm, "err_y_mm"),
        _finite_only(tel.err_norm_mm, "err_norm_mm"),
        _finite_only(tel.sim_time_s, "sim_time_s"),
        int(tel.pid_error_bits_x) & 0xFFFFFFFF,
        int(tel.pid_error_bits_y) & 0xFFFFFFFF,
        int(tel.cycle_counter),
        _finite_only(tel.plate_tilt_actual_x_deg, "plate_tilt_actual_x_deg"),
        _finite_only(tel.plate_tilt_actual_y_deg, "plate_tilt_actual_y_deg"),
        int(tel.alarm_word) & 0xFFFF,
        0,
        int(tel.heartbeat_echo),
    )


def unpack_telemetry(buf: bytes) -> TelemetryData:
    if len(buf) != TELEMETRY_SIZE:
        raise ValueError(f"Expected {TELEMETRY_SIZE} bytes for Telemetry, got {len(buf)}")
    vals = struct.unpack(_TELEMETRY_FMT, buf)
    return TelemetryData(
        system_state=vals[0],
        pid_state_x=vals[1],
        pid_state_y=vals[2],
        active_dweight_mode=vals[3],
        active_sp_x_mm=vals[4],
        active_sp_y_mm=vals[5],
        err_x_mm=vals[6],
        err_y_mm=vals[7],
        err_norm_mm=vals[8],
        sim_time_s=vals[9],
        pid_error_bits_x=vals[10],
        pid_error_bits_y=vals[11],
        cycle_counter=vals[12],
        plate_tilt_actual_x_deg=vals[13],
        plate_tilt_actual_y_deg=vals[14],
        alarm_word=vals[15],
        heartbeat_echo=vals[17],
    )


def unpack_snapshot(buf: bytes) -> BallPlateSnapshot:
    if len(buf) != DB100_SIZE:
        raise ValueError(f"Expected {DB100_SIZE} bytes for DB100 snapshot, got {len(buf)}")
    return BallPlateSnapshot(
        cmd=unpack_cmd(buf[CMD_OFFSET : CMD_OFFSET + CMD_SIZE]),
        sensor=unpack_sim_sensor(buf[SENSOR_OFFSET : SENSOR_OFFSET + SENSOR_SIZE]),
        actuator=unpack_actuator(buf[ACTUATOR_OFFSET : ACTUATOR_OFFSET + ACTUATOR_SIZE]),
        telemetry=unpack_telemetry(buf[TELEMETRY_OFFSET : TELEMETRY_OFFSET + TELEMETRY_SIZE]),
    )
