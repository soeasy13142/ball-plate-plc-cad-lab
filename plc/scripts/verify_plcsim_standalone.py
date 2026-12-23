"""Phase 1 standalone PLCSIM Advanced verification script (UseExternalSensor = FALSE).

Verifies live S7-1500 BallPlate_S7_1500 PLC executing OB30 (20 ms) + dual native PID_Compact
against its built-in FB_InternalPlant before L2 bridge attachment:
  1) OB30 executes at ~50 Hz, PID_Compact_X/Y enter State=3 with ErrorBits=0.
  2) Step (0,0) -> (80,60) mm settles within <=3.0 s, Mp <= 10%, |e_ss| <= 1.0 mm.
  3) Circle R=80 mm, T=8 s with Feedforward ON tracks with RMSE <= 2.5 mm.
  4) EStop immediately latches SystemState=99, ramps tilt to 0 deg, and FaultReset returns IDLE.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np
import snap7

SUBPROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(SUBPROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(SUBPROJECT_ROOT))

from bridge.protocol import (
    CMD_OFFSET,
    DB100_NUMBER,
    DB100_SIZE,
    STATE_FAULT_ESTOP,
    STATE_IDLE,
    CmdData,
    pack_cmd,
    unpack_snapshot,
)


def _write_cmd(client: snap7.client.Client, cmd: CmdData) -> None:
    client.db_write(DB100_NUMBER, CMD_OFFSET, bytearray(pack_cmd(cmd)))


def _read_snap(client: snap7.client.Client):
    return unpack_snapshot(bytes(client.db_read(DB100_NUMBER, 0, DB100_SIZE)))


def verify_standalone(host: str, rack: int = 0, slot: int = 1) -> dict:
    client = snap7.client.Client()
    client.connect(host, rack, slot)
    try:
        # 0. Reset internal plant & enter IDLE
        cmd = CmdData(enable=False, use_external_sensor=False, sim_reset_pulse=True, mode=0)
        _write_cmd(client, cmd)
        time.sleep(0.15)
        cmd.sim_reset_pulse = False
        _write_cmd(client, cmd)
        time.sleep(0.15)

        s0 = _read_snap(client)
        t0 = time.perf_counter()
        time.sleep(1.0)
        s1 = _read_snap(client)
        ob30_hz = (s1.telemetry.cycle_counter - s0.telemetry.cycle_counter) / (time.perf_counter() - t0)

        # 1. Step (0,0) -> (80,60) mm for 6.0 s
        cmd.enable = True
        cmd.mode = 1
        cmd.manual_sp_x_mm = 80.0
        cmd.manual_sp_y_mm = 60.0
        _write_cmd(client, cmd)
        t_start = time.perf_counter()
        step_pts = []
        while time.perf_counter() - t_start < 6.0:
            sn = _read_snap(client)
            step_pts.append((time.perf_counter() - t_start, sn.sensor.ball_x_mm, sn.sensor.ball_y_mm, sn.telemetry.pid_state_x, sn.telemetry.pid_error_bits_x))
            time.sleep(0.025)
        ts = np.array([p[0] for p in step_pts])
        xs = np.array([p[1] for p in step_pts])
        ys = np.array([p[2] for p in step_pts])
        mp_x = float((xs.max() - 80.0) / 80.0 * 100.0)
        out_x = np.where(np.abs(xs - 80.0) > 1.6)[0]
        ts_x = float(ts[out_x[-1]]) if len(out_x) else 0.0
        ess_x = abs(float(xs[-1]) - 80.0)
        ess_y = abs(float(ys[-1]) - 60.0)
        pid_state_ok = all(p[3] == 3 for p in step_pts[-20:])
        pid_err_ok = all(p[4] == 0 for p in step_pts)

        # 2. Circle R=80 mm, T=8 s with Feedforward ON (1.0s homing + 1.5s ramp + 1.5 laps)
        cmd.mode = 2
        cmd.feedforward_enable = True
        _write_cmd(client, cmd)
        t_c0 = time.perf_counter()
        circ_pts = []
        while time.perf_counter() - t_c0 < 14.5:
            sn = _read_snap(client)
            el = time.perf_counter() - t_c0
            if el >= 6.5:
                circ_pts.append((sn.sensor.ball_x_mm, sn.sensor.ball_y_mm, sn.telemetry.active_sp_x_mm, sn.telemetry.active_sp_y_mm))
            time.sleep(0.025)
        cx = np.array([p[0] for p in circ_pts])
        cy = np.array([p[1] for p in circ_pts])
        cspx = np.array([p[2] for p in circ_pts])
        cspy = np.array([p[3] for p in circ_pts])
        circle_track_rmse = float(np.sqrt(np.mean((cx - cspx) ** 2 + (cy - cspy) ** 2)))
        circle_contour_rmse = float(np.sqrt(np.mean((np.hypot(cx, cy) - 80.0) ** 2)))

        # 3. E-Stop latch & FaultReset recovery
        cmd.estop = True
        _write_cmd(client, cmd)
        time.sleep(0.08)
        sn_estop = _read_snap(client)
        time.sleep(0.6)
        sn_leveled = _read_snap(client)

        cmd.estop = False
        cmd.enable = False
        cmd.mode = 0
        cmd.sim_reset_pulse = True
        _write_cmd(client, cmd)
        time.sleep(0.08)
        cmd.sim_reset_pulse = False
        cmd.fault_reset = True
        _write_cmd(client, cmd)
        time.sleep(0.08)
        sn_reset = _read_snap(client)
        cmd.fault_reset = False
        _write_cmd(client, cmd)

        result = {
            "ob30_hz": round(ob30_hz, 2),
            "step_mp_x_pct": round(mp_x, 2),
            "step_ts_x_s": round(ts_x, 2),
            "step_ess_x_mm": round(ess_x, 3),
            "step_ess_y_mm": round(ess_y, 3),
            "pid_state_auto": pid_state_ok,
            "pid_zero_errors": pid_err_ok,
            "circle_ff_track_rmse_mm": round(circle_track_rmse, 3),
            "circle_ff_contour_rmse_mm": round(circle_contour_rmse, 3),
            "estop_latched_99": sn_estop.telemetry.system_state == STATE_FAULT_ESTOP,
            "estop_leveled_deg": round(max(abs(sn_leveled.actuator.plate_tilt_cmd_x_deg), abs(sn_leveled.actuator.plate_tilt_cmd_y_deg)), 4),
            "reset_returned_idle": sn_reset.telemetry.system_state == STATE_IDLE,
        }
        assert 45.0 <= ob30_hz <= 55.0, f"Unexpected OB30 Hz: {ob30_hz}"
        assert pid_state_ok and pid_err_ok, f"PID state/error fail: {result}"
        assert mp_x <= 10.0 and ts_x <= 3.0 and ess_x <= 1.0 and ess_y <= 1.0, f"Step fail: {result}"
        assert circle_track_rmse <= 2.5 and circle_contour_rmse <= 2.5, f"Circle fail: {result}"
        assert result["estop_latched_99"] and result["estop_leveled_deg"] <= 0.02 and result["reset_returned_idle"], f"Safety fail: {result}"
        return result
    finally:
        client.disconnect()


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="192.168.0.1")
    args = ap.parse_args()
    res = verify_standalone(args.host)
    print(json.dumps(res, indent=2))


if __name__ == "__main__":
    main()
