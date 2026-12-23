"""Task 11 TDD: FastAPI backend endpoints and Review Focus #1 input validation."""

from __future__ import annotations

from pathlib import Path

from fastapi.testclient import TestClient

from bridge.engine import CoSimEngine
from bridge.plc_client import MockPLCClient
from bridge.web_server import create_app


def _make_client(export_dir: Path | None = None) -> tuple[TestClient, CoSimEngine]:
    plc = MockPLCClient()
    plc.connect()
    engine = CoSimEngine(plc=plc)
    kwargs = {"engine": engine, "auto_start_engine": False}
    if export_dir is not None:
        kwargs["export_dir"] = export_dir
    app = create_app(**kwargs)
    return TestClient(app), engine


def test_web_static_root_state_cmd_disturbance_safety_and_csv(tmp_path: Path) -> None:
    client, engine = _make_client(export_dir=tmp_path)
    try:
        r_root = client.get("/")
        assert r_root.status_code == 200
        assert "text/html" in r_root.headers.get("content-type", "")
        assert "Ball-and-Plate" in r_root.text or "双自由度球板" in r_root.text

        r_st = client.get("/api/state")
        assert r_st.status_code == 200
        data = r_st.json()
        assert "telemetry" in data and "system_state" in data["telemetry"]
        assert "physics" in data and "x_mm" in data["physics"]
        assert "metrics" in data

        # Switch to CIRCLE mode
        r_cmd = client.post(
            "/api/cmd",
            json={"enable": True, "mode": 2, "feedforward_enable": True, "circle_radius_mm": 80.0},
        )
        assert r_cmd.status_code == 200
        assert r_cmd.json()["cmd"]["mode"] == 2

        # Step engine a few ticks so trace has data
        for _ in range(5):
            engine.step_once()

        # Disturbance & non-ideality toggle
        vx0 = engine.physics.state.vx_mm_s
        r_dist = client.post(
            "/api/disturbance",
            json={"dvx_mm_s": 100.0, "dvy_mm_s": -40.0, "noise_enabled": True, "bias_enabled": True},
        )
        assert r_dist.status_code == 200
        assert abs(engine.physics.state.vx_mm_s - (vx0 + 100.0)) < 1e-4
        assert engine.physics.config.noise_enabled is True
        assert engine.physics.config.bias_enabled is True

        # Safety endpoint
        r_saf = client.post("/api/safety", json={"estop": True})
        assert r_saf.status_code == 200
        assert r_saf.json()["cmd"]["estop"] is True

        # Safe basename CSV export inside configured export_dir
        r_csv = client.post("/api/export-csv", json={"filename": "web_trace.csv"})
        assert r_csv.status_code == 200
        exported = Path(r_csv.json()["path"])
        assert exported.exists()
        assert exported.resolve().is_relative_to(tmp_path.resolve())

        # Critical #1: reject absolute paths, path traversal, and non-.csv extensions
        for bad_name in (str(tmp_path / "abs.csv"), "../escape.csv", "sub/nested.csv", "evil.py"):
            r_bad = client.post("/api/export-csv", json={"filename": bad_name})
            assert r_bad.status_code == 400, f"Expected 400 for {bad_name!r}, got {r_bad.status_code}"
    finally:
        engine.plc.disconnect()


def test_web_api_rejects_out_of_bounds_and_nan_without_mutating_state() -> None:
    """Review Focus #1: bad tuning/cmd inputs must return 400/422 and leave state untouched."""
    client, engine = _make_client()
    try:
        orig_kp = engine.get_state()["cmd"]["kp_x"]
        orig_tilt = engine.get_state()["cmd"]["tilt_limit_deg"]
        orig_mode = engine.get_state()["cmd"]["mode"]

        # Negative Kp
        r1 = client.post("/api/tuning", json={"kp_x": -0.5})
        assert r1.status_code in (400, 422)

        # TiltLimit > 15 deg
        r2 = client.post("/api/tuning", json={"tilt_limit_deg": 25.0})
        assert r2.status_code in (400, 422)

        # NaN string
        r3 = client.post("/api/tuning", json={"kp_x": "NaN"})
        assert r3.status_code in (400, 422)

        # Circle radius > 140 mm
        r4 = client.post("/api/cmd", json={"circle_radius_mm": 250.0})
        assert r4.status_code in (400, 422)

        # Invalid mode 9
        r5 = client.post("/api/cmd", json={"mode": 9})
        assert r5.status_code in (400, 422)

        # Verify zero mutation occurred
        st = engine.get_state()["cmd"]
        assert st["kp_x"] == orig_kp
        assert st["tilt_limit_deg"] == orig_tilt
        assert st["mode"] == orig_mode
    finally:
        engine.plc.disconnect()
