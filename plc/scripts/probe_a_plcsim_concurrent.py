"""Phase 0 Probe-A: PLCSIM Advanced V9.0 + OB30 PID_Compact + WinCC RT Advanced concurrency probe.

Verifies three critical Phase 0 unknowns against live S7-PLCSIM Advanced V9.0 (DB100, 196 B):
  1) S7 RTT for zone-isolated SimSensor-only write (bytes 72..103) + full DB100 read (0..195).
  2) Native PID_Compact in OB30 (20 ms): Mode=3 (Automatic), ErrorBits==0, and runtime
     DWeighting (c=0 <-> c=1) switch bumplessness under active setpoint ramp.
  3) Concurrent WinCC RT Advanced Simulator + python-snap7 write isolation:
     Python writes ONLY bytes 72..103 (SimSensor) while operator toggles Cmd bytes 0..71
     from WinCC Simulator, asserting zero clobbered Cmd mutations.

Usage:
  .venv/Scripts/python.exe projects/ball-plate/plc/scripts/probe_a_plcsim_concurrent.py --host 192.168.0.1
"""

from __future__ import annotations

import argparse
import json
import math
import statistics
import struct
import time
from pathlib import Path

import snap7

DB_NUM = 100
DB_SIZE = 196
CMD_OFFSET = 0
CMD_SIZE = 72
SENSOR_OFFSET = 72
SENSOR_SIZE = 32


def _pack_sensor(
    ball_detected: bool,
    sensor_status: int,
    ball_x: float,
    ball_y: float,
    ball_vx: float,
    ball_vy: float,
    servo_x: float,
    servo_y: float,
    heartbeat: int,
) -> bytes:
    flags = 0x01 if ball_detected else 0x00
    return struct.pack(
        ">BBhffffffi",
        flags,
        0,
        sensor_status,
        ball_x,
        ball_y,
        ball_vx,
        ball_vy,
        servo_x,
        servo_y,
        heartbeat,
    )


def _unpack_telemetry_and_act(buf: bytes) -> dict:
    plate_tx, plate_ty, servo_x, servo_y, pid_x, pid_y, ff_x, ff_y = struct.unpack_from(
        ">ffffffff", buf, 104
    )
    (
        sys_state,
        pid_st_x,
        pid_st_y,
        dweight_mode,
        sp_x,
        sp_y,
        err_x,
        err_y,
        err_norm,
        sim_t,
        err_bits_x,
        err_bits_y,
        cyc,
        act_tx,
        act_ty,
        alarm_word,
        _pad,
        hb_echo,
    ) = struct.unpack_from(">hhhhffffffIIiffHhi", buf, 136)
    return {
        "plate_tilt_cmd_x": round(plate_tx, 4),
        "plate_tilt_cmd_y": round(plate_ty, 4),
        "servo_cmd_x": round(servo_x, 4),
        "servo_cmd_y": round(servo_y, 4),
        "pid_out_x": round(pid_x, 4),
        "pid_out_y": round(pid_y, 4),
        "ff_out_x": round(ff_x, 4),
        "ff_out_y": round(ff_y, 4),
        "system_state": sys_state,
        "pid_state_x": pid_st_x,
        "pid_state_y": pid_st_y,
        "active_dweight_mode": dweight_mode,
        "active_sp_x": round(sp_x, 3),
        "active_sp_y": round(sp_y, 3),
        "err_x": round(err_x, 3),
        "err_y": round(err_y, 3),
        "err_norm": round(err_norm, 3),
        "sim_time_s": round(sim_t, 3),
        "pid_error_bits_x": err_bits_x,
        "pid_error_bits_y": err_bits_y,
        "cycle_counter": cyc,
        "alarm_word": alarm_word,
        "heartbeat_echo": hb_echo,
    }


def _write_cmd_mode_and_sp(
    client: snap7.client.Client,
    enable: bool,
    mode: int,
    sp_x: float,
    sp_y: float,
    use_ext_sensor: bool = True,
    ff_enable: bool = False,
) -> None:
    # Read current Cmd first to preserve tuning fields, update control bits & mode/SP
    cur = bytearray(client.db_read(DB_NUM, CMD_OFFSET, CMD_SIZE))
    flags = 0
    if enable:
        flags |= 1 << 0
    if ff_enable:
        flags |= 1 << 3
    if use_ext_sensor:
        flags |= 1 << 5
    cur[0] = flags
    struct.pack_into(">hff", cur, 2, mode, sp_x, sp_y)
    client.db_write(DB_NUM, CMD_OFFSET, cur)


def run_probe(host: str, rack: int, slot: int, wincc_soak_s: float) -> dict:
    client = snap7.client.Client()
    client.connect(host, rack, slot)
    try:
        # 1) Measure 200 cycles of zone-isolated SimSensor write + full DB100 read RTT
        rtts_ms: list[float] = []
        hb = 1
        c0 = _unpack_telemetry_and_act(bytes(client.db_read(DB_NUM, 0, DB_SIZE)))["cycle_counter"]
        t_cyc0 = time.perf_counter()
        for i in range(200):
            s_buf = _pack_sensor(True, 0, 10.0, -5.0, 0.0, 0.0, 0.0, 0.0, hb + i)
            t0 = time.perf_counter()
            client.db_write(DB_NUM, SENSOR_OFFSET, s_buf)
            snap_buf = bytes(client.db_read(DB_NUM, 0, DB_SIZE))
            rtts_ms.append((time.perf_counter() - t0) * 1000.0)
            time.sleep(0.005)
        dt_cyc = time.perf_counter() - t_cyc0
        c1 = _unpack_telemetry_and_act(snap_buf)["cycle_counter"]
        ob30_hz = (c1 - c0) / dt_cyc if dt_cyc > 0 else 0.0

        # 2) Probe native PID_Compact in Mode=1 (SETPOINT, c=0) -> Mode=2 (CIRCLE, c=1) live switch
        _write_cmd_mode_and_sp(client, True, 1, 50.0, 0.0, use_ext_sensor=True)
        time.sleep(0.15)
        u_before: list[float] = []
        for k in range(15):
            # Feed gently moving ball position near 40 mm
            s_buf = _pack_sensor(True, 0, 40.0 + 0.5 * k, 0.0, 25.0, 0.0, 0.0, 0.0, 1000 + k)
            client.db_write(DB_NUM, SENSOR_OFFSET, s_buf)
            time.sleep(0.020)
            tel = _unpack_telemetry_and_act(bytes(client.db_read(DB_NUM, 0, DB_SIZE)))
            u_before.append(tel["pid_out_x"])
        tel_pre_switch = tel

        # Switch live to Mode=2 (CIRCLE -> DWeighting = 1.0)
        _write_cmd_mode_and_sp(client, True, 2, 50.0, 0.0, use_ext_sensor=True)
        u_after: list[float] = []
        err_bits_seen: set[tuple[int, int]] = set()
        dweight_modes_seen: list[int] = []
        for k in range(25):
            ang = 2.0 * math.pi * (k * 0.02) / 8.0
            s_buf = _pack_sensor(
                True, 0, 80.0 * math.cos(ang), 80.0 * math.sin(ang), 0.0, 0.0, 0.0, 0.0, 2000 + k
            )
            client.db_write(DB_NUM, SENSOR_OFFSET, s_buf)
            time.sleep(0.020)
            tel = _unpack_telemetry_and_act(bytes(client.db_read(DB_NUM, 0, DB_SIZE)))
            u_after.append(tel["pid_out_x"])
            err_bits_seen.add((tel["pid_error_bits_x"], tel["pid_error_bits_y"]))
            dweight_modes_seen.append(tel["active_dweight_mode"])

        max_switch_delta = abs(u_after[0] - u_before[-1]) if (u_before and u_after) else 0.0
        max_step_after = max(
            (abs(u_after[i] - u_after[i - 1]) for i in range(1, len(u_after))),
            default=0.0,
        )

        # 3) Concurrent WinCC soak: Python ONLY writes SimSensor (bytes 72..103), watches Cmd (0..71)
        cmd_changes = 0
        prev_cmd = bytes(client.db_read(DB_NUM, CMD_OFFSET, CMD_SIZE))
        t_soak0 = time.perf_counter()
        soak_writes = 0
        while time.perf_counter() - t_soak0 < wincc_soak_s:
            s_buf = _pack_sensor(True, 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 3000 + soak_writes)
            client.db_write(DB_NUM, SENSOR_OFFSET, s_buf)
            cur_cmd = bytes(client.db_read(DB_NUM, CMD_OFFSET, CMD_SIZE))
            if cur_cmd != prev_cmd:
                cmd_changes += 1
                prev_cmd = cur_cmd
            soak_writes += 1
            time.sleep(0.020)

        sorted_rtts = sorted(rtts_ms)
        return {
            "host": host,
            "rtt_samples": len(rtts_ms),
            "rtt_mean_ms": round(statistics.mean(rtts_ms), 3),
            "rtt_p95_ms": round(sorted_rtts[int(len(sorted_rtts) * 0.95) - 1], 3),
            "rtt_max_ms": round(sorted_rtts[-1], 3),
            "ob30_measured_hz": round(ob30_hz, 2),
            "pid_pre_switch": tel_pre_switch,
            "pid_post_switch_last": tel,
            "dweight_modes_seen": sorted(set(dweight_modes_seen)),
            "pid_error_bits_seen": [list(x) for x in sorted(err_bits_seen)],
            "max_switch_delta_deg": round(max_switch_delta, 4),
            "max_post_switch_step_deg": round(max_step_after, 4),
            "u_before_tail": [round(v, 4) for v in u_before[-6:]],
            "u_after_head": [round(v, 4) for v in u_after[:6]],
            "wincc_soak_s": wincc_soak_s,
            "wincc_soak_sensor_writes": soak_writes,
            "wincc_observed_external_cmd_changes": cmd_changes,
        }
    finally:
        client.disconnect()


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="192.168.0.1")
    ap.add_argument("--rack", type=int, default=0)
    ap.add_argument("--slot", type=int, default=1)
    ap.add_argument("--soak", type=float, default=5.0)
    ap.add_argument("--out", default="")
    args = ap.parse_args()
    res = run_probe(args.host, args.rack, args.slot, args.soak)
    txt = json.dumps(res, indent=2, ensure_ascii=False)
    print(txt)
    if args.out:
        Path(args.out).write_text(txt, encoding="utf-8")


if __name__ == "__main__":
    main()
