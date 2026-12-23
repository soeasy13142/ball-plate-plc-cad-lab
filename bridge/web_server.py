"""Task 11: FastAPI backend & SSE telemetry server for the 2-DOF Ball-and-Plate L2 Web HMI.

Provides:
  - Static frontend (/) + /static/* + SolidWorks .glb meshes (/meshes/*)
  - GET  /api/state       : snapshot, physics, metrics, non-idealities, SW driver stats
  - GET  /api/events      : 25 Hz SSE telemetry stream
  - POST /api/cmd         : strict validated mode/enable/feedforward/trajectory commands
  - POST /api/tuning      : strict validated online PID_Compact tuning (Review Focus #1)
  - POST /api/safety      : E-Stop, FaultReset, SimReset
  - POST /api/disturbance : velocity impulse injection + noise/bias toggles
  - POST /api/export-csv  : export current trace CSV
"""

from __future__ import annotations

import asyncio
import json
import math
import time
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Any

from fastapi import FastAPI, HTTPException
from fastapi.responses import FileResponse, StreamingResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, ConfigDict, Field, field_validator

from .engine import CoSimEngine

SUBPROJECT_ROOT = Path(__file__).resolve().parents[1]
WEB_DIR = Path(__file__).resolve().parent / "web"
MESHES_DIR = SUBPROJECT_ROOT / "cad" / "exports"
DEFAULT_EXPORT_DIR = SUBPROJECT_ROOT / "docs" / "eval" / "l2_traces"


def _check_finite(v: float | None) -> float | None:
    if v is not None and not math.isfinite(v):
        raise ValueError("Value must be finite (NaN/Inf rejected)")
    return v


class CmdRequest(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)

    enable: bool | None = None
    feedforward_enable: bool | None = None
    use_external_sensor: bool | None = None
    mode: int | None = Field(default=None, ge=0, le=3)
    manual_sp_x_mm: float | None = Field(default=None, ge=-140.0, le=140.0)
    manual_sp_y_mm: float | None = Field(default=None, ge=-140.0, le=140.0)
    circle_radius_mm: float | None = Field(default=None, ge=10.0, le=140.0)
    circle_period_s: float | None = Field(default=None, ge=3.0, le=30.0)
    square_side_mm: float | None = Field(default=None, ge=20.0, le=240.0)
    square_edge_time_s: float | None = Field(default=None, ge=1.5, le=15.0)
    ff_gain: float | None = Field(default=None, ge=0.0, le=1.5)


class TuningRequest(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)

    kp_x: float | None = Field(default=None, ge=0.005, le=1.0)
    ti_x: float | None = Field(default=None, ge=0.0, le=200.0)
    td_x: float | None = Field(default=None, ge=0.0, le=3.0)
    kp_y: float | None = Field(default=None, ge=0.005, le=1.0)
    ti_y: float | None = Field(default=None, ge=0.0, le=200.0)
    td_y: float | None = Field(default=None, ge=0.0, le=3.0)
    deriv_filter_a: float | None = Field(default=None, ge=0.05, le=1.0)
    prop_weight_b: float | None = Field(default=None, ge=0.0, le=1.0)
    tilt_limit_deg: float | None = Field(default=None, ge=1.0, le=15.0)

    @field_validator("ti_x", "ti_y")
    @classmethod
    def _validate_ti_range(cls, v: float | None) -> float | None:
        _check_finite(v)
        if v is not None and 0.0 < v < 1.0:
            raise ValueError("Ti must be 0 (integral off) or in [1.0, 200.0] s")
        return v


class SafetyRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")

    estop: bool | None = None
    fault_reset: bool | None = None
    sim_reset: bool | None = None


class DisturbanceRequest(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)

    dvx_mm_s: float | None = Field(default=None, ge=-500.0, le=500.0)
    dvy_mm_s: float | None = Field(default=None, ge=-500.0, le=500.0)
    noise_enabled: bool | None = None
    bias_enabled: bool | None = None


class ExportCsvRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")

    filename: str | None = None


def create_app(
    engine: CoSimEngine,
    auto_start_engine: bool = True,
    sw_driver: Any | None = None,
    export_dir: Path = DEFAULT_EXPORT_DIR,
) -> FastAPI:
    resolved_export_dir = Path(export_dir).resolve()
    @asynccontextmanager
    async def lifespan(_app: FastAPI):
        if sw_driver is not None:
            sw_driver.start()
        if auto_start_engine:
            engine.start()
        try:
            yield
        finally:
            if auto_start_engine:
                engine.stop()
            if sw_driver is not None:
                sw_driver.stop()

    app = FastAPI(title="Ball-and-Plate 2-DOF Digital Twin HMI", lifespan=lifespan)

    if WEB_DIR.exists():
        app.mount("/static", StaticFiles(directory=str(WEB_DIR)), name="static")
    MESHES_DIR.mkdir(parents=True, exist_ok=True)
    app.mount("/meshes", StaticFiles(directory=str(MESHES_DIR)), name="meshes")

    @app.get("/")
    async def index() -> FileResponse:
        return FileResponse(str(WEB_DIR / "index.html"), media_type="text/html")

    @app.get("/api/state")
    async def get_state() -> dict[str, Any]:
        return engine.get_state()

    @app.get("/api/events")
    async def sse_events() -> StreamingResponse:
        async def _gen():
            while True:
                payload = json.dumps(engine.get_state(), separators=(",", ":"))
                yield f"data: {payload}\n\n"
                await asyncio.sleep(0.04)  # 25 Hz SSE

        return StreamingResponse(
            _gen(),
            media_type="text/event-stream",
            headers={"Cache-Control": "no-cache", "X-Accel-Buffering": "no"},
        )

    @app.post("/api/cmd")
    async def post_cmd(req: CmdRequest) -> dict[str, Any]:
        patch = {k: v for k, v in req.model_dump().items() if v is not None}
        if not patch:
            return engine.get_state()
        try:
            engine.send_cmd(patch)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        return engine.get_state()

    @app.post("/api/tuning")
    async def post_tuning(req: TuningRequest) -> dict[str, Any]:
        patch = {k: v for k, v in req.model_dump().items() if v is not None}
        if not patch:
            return engine.get_state()
        try:
            engine.send_cmd(patch)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        return engine.get_state()

    @app.post("/api/safety")
    async def post_safety(req: SafetyRequest) -> dict[str, Any]:
        patch: dict[str, Any] = {}
        if req.estop is not None:
            patch["estop"] = req.estop
        if req.fault_reset is not None:
            patch["fault_reset"] = req.fault_reset
        if req.sim_reset is not None:
            patch["sim_reset_pulse"] = req.sim_reset
        if patch:
            engine.send_cmd(patch, auto_clear_ticks=3)
        return engine.get_state()

    @app.post("/api/disturbance")
    async def post_disturbance(req: DisturbanceRequest) -> dict[str, Any]:
        if req.noise_enabled is not None or req.bias_enabled is not None:
            engine.set_non_idealities(
                noise_enabled=req.noise_enabled,
                bias_enabled=req.bias_enabled,
            )
        if req.dvx_mm_s is not None or req.dvy_mm_s is not None:
            engine.inject_disturbance(req.dvx_mm_s or 0.0, req.dvy_mm_s or 0.0)
        return engine.get_state()

    @app.post("/api/export-csv")
    async def post_export_csv(req: ExportCsvRequest | None = None) -> dict[str, Any]:
        fname = req.filename if (req and req.filename) else f"web_trace_{int(time.time())}.csv"
        raw_path = Path(fname)
        # Critical #1: strictly allow single-segment .csv basenames inside resolved_export_dir
        if (
            raw_path.is_absolute()
            or "/" in fname
            or "\\" in fname
            or ".." in fname
            or raw_path.name != fname
            or raw_path.suffix.lower() != ".csv"
        ):
            raise HTTPException(
                status_code=400,
                detail="filename must be a simple .csv basename without directory separators",
            )
        target = (resolved_export_dir / raw_path.name).resolve()
        if not target.is_relative_to(resolved_export_dir):
            raise HTTPException(status_code=400, detail="filename escapes export directory")
        out = engine.export_trace_csv(target)
        return {"path": str(out), "samples": engine.get_state()["trace_len"]}

    return app
