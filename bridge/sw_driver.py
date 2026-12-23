"""Task 10: Decoupled asynchronous SolidWorks 2026 COM driver (Review Focus #4).

Architecture:
  - Dedicated STA COM worker thread calling pythoncom.CoInitialize()
  - Always calls ModelViewManager.ActivateModelTab() before any mate write (prevents Motion tab t=0 lock)
  - Non-blocking single-slot latest-wins pose handoff (never stalls 50 Hz PLC / 200 Hz physics loop)
  - Deadband idle-skip (< 0.05 deg and < 0.2 mm) to save CPU/GPU when stationary
  - Hard angle/position clamps (+/-15.0 deg, +/-187.5 mm) to guarantee zero mate flips
"""

from __future__ import annotations

import math
import statistics
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Protocol

import yaml

SUBPROJECT_ROOT = Path(__file__).resolve().parents[1]
SPECS_PATH = SUBPROJECT_ROOT / "specs" / "dimensions.yaml"
DEFAULT_ASM_PATH = SUBPROJECT_ROOT / "cad" / "models" / "BallPlateAssembly.SLDASM"


@dataclass(frozen=True)
class SWPose:
    theta_x_deg: float
    theta_y_deg: float
    beta_x_deg: float
    beta_y_deg: float
    ball_x_mm: float
    ball_y_mm: float


class SWBackendProtocol(Protocol):
    def attach(self) -> None: ...
    def activate_model_tab(self) -> None: ...
    def apply_pose_and_rebuild(
        self, tilt_x_rad: float, tilt_y_rad: float, ball_x_m: float, ball_z_m: float
    ) -> bool: ...
    def detach(self) -> None: ...


class LiveSolidWorksBackend:
    """Real SolidWorks 2026 COM backend operating inside a dedicated STA thread."""

    def __init__(
        self,
        asm_path: Path = DEFAULT_ASM_PATH,
        specs_path: Path = SPECS_PATH,
    ) -> None:
        self.asm_path = Path(asm_path).resolve()
        self.specs_path = Path(specs_path).resolve()
        self._sw: Any | None = None
        self._asm: Any | None = None
        self._dim_tx: Any | None = None
        self._dim_ty: Any | None = None
        self._dim_bx: Any | None = None
        self._dim_bz: Any | None = None
        self._coinit = False

    def _import_sw_common(self) -> Any:
        scripts_dir = str(SUBPROJECT_ROOT / "cad" / "scripts")
        if scripts_dir not in sys.path:
            sys.path.insert(0, scripts_dir)
        import sw_common

        return sw_common

    def attach(self) -> None:
        import pythoncom

        pythoncom.CoInitialize()
        self._coinit = True
        swc = self._import_sw_common()
        spec = yaml.safe_load(self.specs_path.read_text(encoding="utf-8"))
        drv = spec["cad_mate_drivers"]

        self._sw = swc.connect_sw(visible=True)
        # Reuse already-open BallPlateAssembly.SLDASM if active, else open it
        asm = None
        act = self._sw.ActiveDoc
        if act is not None and self.asm_path.name.lower() in str(swc.com_get(act, "GetTitle")).lower():
            asm = act
        if asm is None:
            asm = self._sw.OpenDoc(str(self.asm_path), 2)
        if asm is None:
            raise RuntimeError(f"Failed to open SolidWorks assembly: {self.asm_path}")
        self._sw.ActivateDoc(str(swc.com_get(asm, "GetTitle")))
        self._asm = asm
        self._dim_tx = swc.get_mate_dim(asm, str(drv["plate_tilt_x"]))
        self._dim_ty = swc.get_mate_dim(asm, str(drv["plate_tilt_y"]))
        self._dim_bx = swc.get_mate_dim(asm, str(drv["ball_x_dist"]))
        self._dim_bz = swc.get_mate_dim(asm, str(drv["ball_z_dist"]))

    def activate_model_tab(self) -> None:
        if self._asm is None:
            raise RuntimeError("SolidWorks assembly not attached")
        swc = self._import_sw_common()
        swc.activate_model_tab(self._asm)
        try:
            mv = swc.com_get(self._asm, "ActiveView")
            if mv is not None:
                mv.DisplayMode = 5  # Shaded with edges
        except Exception:
            pass

    def apply_pose_and_rebuild(
        self, tilt_x_rad: float, tilt_y_rad: float, ball_x_m: float, ball_z_m: float
    ) -> bool:
        if self._asm is None:
            raise RuntimeError("SolidWorks assembly not attached")
        swc = self._import_sw_common()
        self._dim_tx.SystemValue = float(tilt_x_rad)
        self._dim_ty.SystemValue = float(tilt_y_rad)
        self._dim_bx.SystemValue = float(ball_x_m)
        self._dim_bz.SystemValue = float(ball_z_m)
        return swc.edit_rebuild(self._asm)

    def detach(self) -> None:
        self._dim_tx = None
        self._dim_ty = None
        self._dim_bx = None
        self._dim_bz = None
        self._asm = None
        self._sw = None
        if self._coinit:
            import pythoncom

            pythoncom.CoUninitialize()
            self._coinit = False


class AsyncSolidWorksDriver:
    """Latest-wins asynchronous SolidWorks COM pose driver."""

    def __init__(
        self,
        backend: SWBackendProtocol | None = None,
        specs_path: Path = SPECS_PATH,
        tilt_x_sign: int | None = None,
        tilt_y_sign: int | None = None,
        ball_ref_offset_mm: float | None = None,
        max_tilt_deg: float = 15.0,
        ball_limit_mm: float = 187.5,
        angle_deadband_deg: float = 0.05,
        pos_deadband_mm: float = 0.20,
    ) -> None:
        spec = yaml.safe_load(Path(specs_path).read_text(encoding="utf-8")) if Path(specs_path).exists() else {}
        drv = spec.get("cad_mate_drivers", {})
        plate = spec.get("plate", {})

        self.backend: SWBackendProtocol = backend if backend is not None else LiveSolidWorksBackend(specs_path=specs_path)
        self.tilt_x_sign = int(tilt_x_sign if tilt_x_sign is not None else drv.get("plate_tilt_x_sign", -1))
        self.tilt_y_sign = int(tilt_y_sign if tilt_y_sign is not None else drv.get("plate_tilt_y_sign", 1))
        self.ball_ref_offset_mm = float(ball_ref_offset_mm if ball_ref_offset_mm is not None else drv.get("ball_ref_offset_mm", 250.0))
        self.max_tilt_deg = float(plate.get("max_tilt_deg", max_tilt_deg))
        self.ball_limit_mm = float(plate.get("physical_ball_center_limit_mm", ball_limit_mm))
        self.angle_deadband_deg = float(angle_deadband_deg)
        self.pos_deadband_mm = float(pos_deadband_mm)

        self._cond = threading.Condition()
        self._pending_pose: SWPose | None = None
        self._last_rendered_pose: SWPose | None = None
        self._stop_flag = False
        self._thread: threading.Thread | None = None

        self._frames_rendered = 0
        self._frames_dropped = 0
        self._idle_skipped = 0
        self._clamped_count = 0
        self._rebuild_ms: deque[float] = deque(maxlen=100)
        self._last_error: str | None = None
        self._attached = False

    def start(self) -> None:
        with self._cond:
            if self._thread is not None and self._thread.is_alive():
                return
            self._stop_flag = False
            self._thread = threading.Thread(target=self._worker, name="ball-plate-sw-com", daemon=True)
            self._thread.start()

    def stop(self) -> None:
        with self._cond:
            self._stop_flag = True
            self._cond.notify_all()
            th = self._thread
        if th is not None:
            th.join(timeout=5.0)
            self._thread = None

    def submit_pose(self, pose: SWPose) -> None:
        """Non-blocking latest-wins pose handoff; never stalls caller."""
        with self._cond:
            if self._pending_pose is not None:
                self._frames_dropped += 1
            self._pending_pose = pose
            self._cond.notify()

    def _clamp_pose(self, pose: SWPose) -> tuple[SWPose, bool]:
        clamped = False
        def _c(v: float, lo: float, hi: float) -> float:
            nonlocal clamped
            if not math.isfinite(v):
                clamped = True
                return 0.0
            if v < lo:
                clamped = True
                return lo
            if v > hi:
                clamped = True
                return hi
            return v

        tx = _c(pose.theta_x_deg, -self.max_tilt_deg, self.max_tilt_deg)
        ty = _c(pose.theta_y_deg, -self.max_tilt_deg, self.max_tilt_deg)
        bx = _c(pose.ball_x_mm, -self.ball_limit_mm, self.ball_limit_mm)
        by = _c(pose.ball_y_mm, -self.ball_limit_mm, self.ball_limit_mm)
        return (
            SWPose(
                theta_x_deg=tx,
                theta_y_deg=ty,
                beta_x_deg=pose.beta_x_deg,
                beta_y_deg=pose.beta_y_deg,
                ball_x_mm=bx,
                ball_y_mm=by,
            ),
            clamped,
        )

    def _within_deadband(self, prev: SWPose | None, cur: SWPose) -> bool:
        if prev is None:
            return False
        return (
            abs(cur.theta_x_deg - prev.theta_x_deg) < self.angle_deadband_deg
            and abs(cur.theta_y_deg - prev.theta_y_deg) < self.angle_deadband_deg
            and abs(cur.ball_x_mm - prev.ball_x_mm) < self.pos_deadband_mm
            and abs(cur.ball_y_mm - prev.ball_y_mm) < self.pos_deadband_mm
        )

    def _worker(self) -> None:
        try:
            self.backend.attach()
            self.backend.activate_model_tab()
            with self._cond:
                self._attached = True
        except Exception as exc:
            with self._cond:
                self._last_error = f"attach failed: {exc!r}"
                self._attached = False
            return

        try:
            while True:
                with self._cond:
                    while self._pending_pose is None and not self._stop_flag:
                        self._cond.wait(timeout=0.1)
                    if self._stop_flag:
                        break
                    raw_pose = self._pending_pose
                    self._pending_pose = None

                if raw_pose is None:
                    continue
                pose, was_clamped = self._clamp_pose(raw_pose)
                if was_clamped:
                    with self._cond:
                        self._clamped_count += 1

                if self._within_deadband(self._last_rendered_pose, pose):
                    with self._cond:
                        self._idle_skipped += 1
                    continue

                tilt_x_rad = math.radians(90.0 + self.tilt_x_sign * pose.theta_x_deg)
                tilt_y_rad = math.radians(90.0 + self.tilt_y_sign * pose.theta_y_deg)
                ball_x_m = (self.ball_ref_offset_mm + pose.ball_x_mm) / 1000.0
                ball_z_m = (self.ball_ref_offset_mm - pose.ball_y_mm) / 1000.0

                t0 = time.perf_counter()
                try:
                    ok = self.backend.apply_pose_and_rebuild(tilt_x_rad, tilt_y_rad, ball_x_m, ball_z_m)
                    dt_ms = (time.perf_counter() - t0) * 1000.0
                    with self._cond:
                        self._frames_rendered += 1
                        self._rebuild_ms.append(dt_ms)
                        if ok:
                            self._last_rendered_pose = pose
                            self._last_error = None
                        else:
                            self._last_error = "EditRebuild3 returned False"
                except Exception as exc:
                    with self._cond:
                        self._last_error = repr(exc)
        finally:
            try:
                self.backend.detach()
            except Exception:
                pass
            with self._cond:
                self._attached = False

    def get_stats(self) -> dict[str, Any]:
        with self._cond:
            times = list(self._rebuild_ms)
            mean_ms = statistics.mean(times) if times else 0.0
            s_times = sorted(times)
            p95_ms = s_times[max(0, int(len(s_times) * 0.95) - 1)] if s_times else 0.0
            fps = (1000.0 / mean_ms) if mean_ms > 0.0 else 0.0
            return {
                "enabled": True,
                "attached": self._attached,
                "frames_rendered": self._frames_rendered,
                "frames_dropped": self._frames_dropped,
                "idle_skipped": self._idle_skipped,
                "clamped_count": self._clamped_count,
                "mean_ms": round(mean_ms, 2),
                "p95_ms": round(p95_ms, 2),
                "fps": round(fps, 2),
                "last_error": self._last_error,
            }
