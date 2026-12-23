"""Zone-isolated S7-1500 PLC client (Snap7PLCClient) and offline MockPLCClient.

Enforces strict DB100 write-zone isolation (Review Focus #5):
  - write_sim_sensor(): writes ONLY DB100 bytes 72..103 (32 B), never touching Cmd (0..71).
  - write_cmd():        writes ONLY DB100 bytes  0..71  (72 B), never touching SimSensor/Actuator/Telemetry.
  - read_snapshot():    reads full DB100 bytes  0..195 (196 B) and records S7 RTT statistics.
"""

from __future__ import annotations

import statistics
import threading
import time
from collections import deque
from dataclasses import replace
from typing import Any, Callable, Protocol

from .mock_plc import MockBallPlatePLC
from .protocol import (
    CMD_OFFSET,
    DB100_NUMBER,
    DB100_SIZE,
    SENSOR_OFFSET,
    ActuatorData,
    BallPlateSnapshot,
    CmdData,
    SimSensorData,
    TelemetryData,
    pack_cmd,
    pack_sim_sensor,
    unpack_cmd,
    unpack_sim_sensor,
    unpack_snapshot,
)


class PLCClientProtocol(Protocol):
    def connect(self) -> None: ...
    def disconnect(self) -> None: ...
    def read_snapshot(self) -> BallPlateSnapshot: ...
    def write_sim_sensor(self, sensor: SimSensorData) -> None: ...
    def write_cmd(self, cmd: CmdData) -> None: ...
    def get_rtt_stats(self) -> dict[str, float]: ...


class Snap7PLCClient:
    """Thread-safe zone-isolated S7 client for S7-PLCSIM Advanced / real S7-1500."""

    def __init__(
        self,
        host: str = "192.168.0.1",
        rack: int = 0,
        slot: int = 1,
        _client_factory: Callable[[], Any] | None = None,
    ) -> None:
        self.host = host
        self.rack = int(rack)
        self.slot = int(slot)
        self._client_factory = _client_factory
        self._client: Any | None = None
        self._lock = threading.Lock()
        self._rtts_ms: deque[float] = deque(maxlen=200)

    def _make_client(self) -> Any:
        if self._client_factory is not None:
            return self._client_factory()
        import snap7

        return snap7.client.Client()

    def connect(self) -> None:
        with self._lock:
            if self._client is None:
                self._client = self._make_client()
            self._client.connect(self.host, self.rack, self.slot)

    def disconnect(self) -> None:
        with self._lock:
            if self._client is not None:
                try:
                    self._client.disconnect()
                finally:
                    self._client = None

    def _ensure_connected(self) -> Any:
        if self._client is None:
            raise RuntimeError("Snap7PLCClient is not connected")
        return self._client

    def write_sim_sensor(self, sensor: SimSensorData) -> None:
        buf = bytearray(pack_sim_sensor(sensor))
        with self._lock:
            cli = self._ensure_connected()
            t0 = time.perf_counter()
            cli.db_write(DB100_NUMBER, SENSOR_OFFSET, buf)
            self._rtts_ms.append((time.perf_counter() - t0) * 1000.0)

    def write_cmd(self, cmd: CmdData) -> None:
        buf = bytearray(pack_cmd(cmd))
        with self._lock:
            cli = self._ensure_connected()
            t0 = time.perf_counter()
            cli.db_write(DB100_NUMBER, CMD_OFFSET, buf)
            self._rtts_ms.append((time.perf_counter() - t0) * 1000.0)

    def read_snapshot(self) -> BallPlateSnapshot:
        with self._lock:
            cli = self._ensure_connected()
            t0 = time.perf_counter()
            raw = bytes(cli.db_read(DB100_NUMBER, 0, DB100_SIZE))
            self._rtts_ms.append((time.perf_counter() - t0) * 1000.0)
        return unpack_snapshot(raw)

    def get_rtt_stats(self) -> dict[str, float]:
        with self._lock:
            samples = list(self._rtts_ms)
        if not samples:
            return {"samples": 0, "rtt_mean_ms": 0.0, "rtt_p95_ms": 0.0, "rtt_max_ms": 0.0}
        s = sorted(samples)
        p95_idx = max(0, int(len(s) * 0.95) - 1)
        return {
            "samples": len(s),
            "rtt_mean_ms": round(statistics.mean(s), 3),
            "rtt_p95_ms": round(s[p95_idx], 3),
            "rtt_max_ms": round(s[-1], 3),
        }


class MockPLCClient:
    """In-memory offline PLC client backed by MockBallPlatePLC (OB30 = 20 ms)."""

    def __init__(self, dt_ob30_s: float = 0.020) -> None:
        self._dt = float(dt_ob30_s)
        self._plc = MockBallPlatePLC()
        self._lock = threading.Lock()
        self._connected = False
        self._cmd = CmdData(use_external_sensor=True)
        self._sensor = SimSensorData(ball_detected=True)
        self._actuator = ActuatorData()
        self._telemetry = TelemetryData()

    def connect(self) -> None:
        with self._lock:
            self._connected = True

    def disconnect(self) -> None:
        with self._lock:
            self._connected = False

    def write_cmd(self, cmd: CmdData) -> None:
        # Round-trip through pack/unpack to enforce exact DB100 clamping semantics
        clamped = unpack_cmd(pack_cmd(cmd))
        with self._lock:
            self._cmd = clamped

    def write_sim_sensor(self, sensor: SimSensorData) -> None:
        clamped = unpack_sim_sensor(pack_sim_sensor(sensor))
        with self._lock:
            self._sensor = clamped
            act, tel = self._plc.step_ob30(self._cmd, self._sensor, dt=self._dt)
            self._actuator = act
            self._telemetry = tel

    def read_snapshot(self) -> BallPlateSnapshot:
        with self._lock:
            return BallPlateSnapshot(
                cmd=replace(self._cmd),
                sensor=replace(self._sensor),
                actuator=replace(self._actuator),
                telemetry=replace(self._telemetry),
            )

    def get_rtt_stats(self) -> dict[str, float]:
        return {"samples": 1, "rtt_mean_ms": 0.05, "rtt_p95_ms": 0.08, "rtt_max_ms": 0.10}
