"""Task 9 TDD: Zone-isolated S7 client (Review Focus #5) and MockPLCClient tests."""

from __future__ import annotations

import pytest

from bridge.plc_client import MockPLCClient, Snap7PLCClient
from bridge.protocol import (
    CMD_OFFSET,
    CMD_SIZE,
    DB100_NUMBER,
    DB100_SIZE,
    SENSOR_OFFSET,
    SENSOR_SIZE,
    ActuatorData,
    CmdData,
    SimSensorData,
    TelemetryData,
    pack_actuator,
    pack_cmd,
    pack_sim_sensor,
    pack_telemetry,
)


class _SpySnap7:
    """In-memory spy implementing the snap7.client.Client interface used by Snap7PLCClient."""

    def __init__(self) -> None:
        self.connected = False
        self.db_mem = bytearray(
            pack_cmd(CmdData())
            + pack_sim_sensor(SimSensorData())
            + pack_actuator(ActuatorData())
            + pack_telemetry(TelemetryData())
        )
        self.writes: list[tuple[int, int, int]] = []
        self.reads: list[tuple[int, int, int]] = []

    def connect(self, host: str, rack: int, slot: int) -> None:
        self.connected = True

    def disconnect(self) -> None:
        self.connected = False

    def get_connected(self) -> bool:
        return self.connected

    def db_write(self, db_num: int, offset: int, data: bytearray | bytes) -> None:
        buf = bytes(data)
        self.writes.append((db_num, offset, len(buf)))
        self.db_mem[offset : offset + len(buf)] = buf

    def db_read(self, db_num: int, offset: int, size: int) -> bytearray:
        self.reads.append((db_num, offset, size))
        return bytearray(self.db_mem[offset : offset + size])


def test_snap7_client_zone_isolation_never_clobbers_cmd_bytes() -> None:
    """Review Focus #5: write_sim_sensor MUST write ONLY DB100 bytes 72..103."""
    spy = _SpySnap7()
    # Seed distinct sentinel in Cmd bytes 0..71 (simulating WinCC operator input)
    wincc_cmd = CmdData(enable=True, mode=2, manual_sp_x_mm=42.5, kp_x=0.19)
    wincc_bytes = pack_cmd(wincc_cmd)
    spy.db_mem[CMD_OFFSET : CMD_OFFSET + CMD_SIZE] = wincc_bytes

    client = Snap7PLCClient("192.168.0.1", _client_factory=lambda: spy)
    client.connect()
    try:
        client.write_sim_sensor(
            SimSensorData(ball_detected=True, ball_x_mm=12.5, ball_y_mm=-7.5, sim_heartbeat=77)
        )
        assert spy.writes == [(DB100_NUMBER, SENSOR_OFFSET, SENSOR_SIZE)]
        # WinCC Cmd zone must be untouched byte-for-byte
        assert bytes(spy.db_mem[CMD_OFFSET : CMD_OFFSET + CMD_SIZE]) == wincc_bytes

        snap = client.read_snapshot()
        assert spy.reads == [(DB100_NUMBER, 0, DB100_SIZE)]
        assert snap.cmd.mode == 2
        assert snap.cmd.manual_sp_x_mm == pytest.approx(42.5, abs=1e-4)
        assert snap.sensor.ball_x_mm == pytest.approx(12.5, abs=1e-4)
        assert snap.sensor.sim_heartbeat == 77
        stats = client.get_rtt_stats()
        assert stats["samples"] >= 1
        assert stats["rtt_mean_ms"] >= 0.0
    finally:
        client.disconnect()


def test_snap7_client_write_cmd_only_touches_cmd_zone() -> None:
    spy = _SpySnap7()
    orig_tail = bytes(spy.db_mem[SENSOR_OFFSET:])

    client = Snap7PLCClient("192.168.0.1", _client_factory=lambda: spy)
    client.connect()
    try:
        client.write_cmd(CmdData(enable=True, mode=1, manual_sp_x_mm=80.0, manual_sp_y_mm=60.0))
        assert spy.writes == [(DB100_NUMBER, CMD_OFFSET, CMD_SIZE)]
        assert bytes(spy.db_mem[SENSOR_OFFSET:]) == orig_tail
    finally:
        client.disconnect()


def test_mock_plc_client_roundtrip_and_ob30_stepping() -> None:
    client = MockPLCClient()
    client.connect()
    client.write_cmd(CmdData(enable=True, mode=1, manual_sp_x_mm=80.0, manual_sp_y_mm=60.0))
    client.write_sim_sensor(SimSensorData(ball_detected=True, ball_x_mm=0.0, ball_y_mm=0.0, sim_heartbeat=5))
    snap = client.read_snapshot()
    assert snap.telemetry.cycle_counter == 1
    assert snap.telemetry.heartbeat_echo == 5
    assert snap.actuator.plate_tilt_cmd_x_deg > 0.0
    client.disconnect()
