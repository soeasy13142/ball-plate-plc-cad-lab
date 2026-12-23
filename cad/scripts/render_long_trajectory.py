"""Task 13 (TC-07B): Automated SolidWorks 2026 kinematic playback & storyboard renderer.

Drives BallPlateAssembly.SLDASM on the Model tab (DisplayMode=5 Shaded With Edges) along
the recorded 16 s live L2 Circle + Square trace (`docs/eval/l2_traces/circle_square_trace.csv`),
capturing 8 representative keyframes into a high-resolution 4x2 annotated storyboard PNG
(`docs/eval/l2_traces/sw_kinematic_storyboard.png`) plus optional local animated GIF in
gitignored `cad/exports/ball_plate_circle_square.gif`.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
import time
from pathlib import Path
from typing import Any

import matplotlib
matplotlib.use("Agg")
import matplotlib.image as mpimg
import matplotlib.pyplot as plt
import pythoncom
import yaml

SCRIPT_DIR = Path(__file__).resolve().parent
SUBPROJECT_ROOT = SCRIPT_DIR.parents[1]
SPECS_PATH = SUBPROJECT_ROOT / "specs" / "dimensions.yaml"
ASM_PATH = SUBPROJECT_ROOT / "cad" / "models" / "BallPlateAssembly.SLDASM"
DEFAULT_TRACE = SUBPROJECT_ROOT / "docs" / "eval" / "l2_traces" / "circle_square_trace.csv"
STORYBOARD_PNG = SUBPROJECT_ROOT / "docs" / "eval" / "l2_traces" / "sw_kinematic_storyboard.png"
FRAMES_DIR = SUBPROJECT_ROOT / "cad" / "exports" / "frames"

if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from sw_common import (
    activate_model_tab,
    com_get,
    connect_sw,
    edit_rebuild,
    get_mate_dim,
)


def render_storyboard(trace_csv: Path, num_frames: int = 8) -> dict[str, Any]:
    rows: list[dict[str, float]] = []
    with trace_csv.open("r", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            rows.append({k: float(v) for k, v in r.items()})
    if len(rows) < num_frames:
        raise ValueError(f"Trace too short ({len(rows)} rows) for {num_frames} keyframes")

    spec = yaml.safe_load(SPECS_PATH.read_text(encoding="utf-8"))
    drv = spec["cad_mate_drivers"]
    sign_x = int(drv.get("plate_tilt_x_sign", -1))
    sign_y = int(drv.get("plate_tilt_y_sign", 1))
    ball_off_mm = float(drv.get("ball_ref_offset_mm", 250.0))

    # Pick evenly spaced indices across the 16 s circle (first half) + square (second half)
    indices = [int(round(i * (len(rows) - 1) / (num_frames - 1))) for i in range(num_frames)]
    FRAMES_DIR.mkdir(parents=True, exist_ok=True)

    pythoncom.CoInitialize()
    sw = connect_sw(visible=True)
    captured: list[tuple[Path, dict[str, float]]] = []
    t_start = time.perf_counter()
    try:
        asm = sw.ActiveDoc
        if asm is None or ASM_PATH.name.lower() not in str(com_get(asm, "GetTitle")).lower():
            asm = sw.OpenDoc(str(ASM_PATH), 2)
        sw.ActivateDoc(str(com_get(asm, "GetTitle")))
        activate_model_tab(asm)
        asm.ShowNamedView2("*Isometric", 7)
        asm.ViewZoomtofit2()
        mv = com_get(asm, "ActiveView")
        if mv is not None:
            mv.DisplayMode = 5  # Shaded with edges

        dim_tx = get_mate_dim(asm, str(drv["plate_tilt_x"]))
        dim_ty = get_mate_dim(asm, str(drv["plate_tilt_y"]))
        dim_bx = get_mate_dim(asm, str(drv["ball_x_dist"]))
        dim_bz = get_mate_dim(asm, str(drv["ball_z_dist"]))

        for k, idx in enumerate(indices):
            r = rows[idx]
            tx = max(-15.0, min(15.0, r["theta_x"]))
            ty = max(-15.0, min(15.0, r["theta_y"]))
            bx = max(-187.5, min(187.5, r["ball_x"]))
            by = max(-187.5, min(187.5, r["ball_y"]))
            dim_tx.SystemValue = math.radians(90.0 + sign_x * tx)
            dim_ty.SystemValue = math.radians(90.0 + sign_y * ty)
            dim_bx.SystemValue = (ball_off_mm + bx) / 1000.0
            dim_bz.SystemValue = (ball_off_mm - by) / 1000.0
            edit_rebuild(asm)
            asm.GraphicsRedraw2()
            frame_png = FRAMES_DIR / f"frame_{k:02d}.png"
            asm.SaveAs3(str(frame_png), 0, 1)
            captured.append((frame_png, r))

        # Restore neutral pose cleanly
        dim_tx.SystemValue = math.radians(90.0)
        dim_ty.SystemValue = math.radians(90.0)
        dim_bx.SystemValue = ball_off_mm / 1000.0
        dim_bz.SystemValue = ball_off_mm / 1000.0
        edit_rebuild(asm)
    finally:
        pythoncom.CoUninitialize()

    # Stitch 4x2 annotated storyboard PNG
    fig, axes = plt.subplots(2, 4, figsize=(16.0, 8.2))
    for ax, (fp, r) in zip(axes.flat, captured):
        img = mpimg.imread(str(fp))
        ax.imshow(img)
        phase = "CIRCLE" if int(r["state"]) == 30 else ("SQUARE" if int(r["state"]) == 40 else f"S{int(r['state'])}")
        ax.set_title(
            f"{phase} t={r['t_s']:.1f}s | Ball=({r['ball_x']:+.0f},{r['ball_y']:+.0f}) mm\n"
            f"θ=({r['theta_x']:+.1f}°,{r['theta_y']:+.1f}°) β=({r['beta_x']:+.1f}°,{r['beta_y']:+.1f}°)",
            fontsize=8.5,
        )
        ax.axis("off")
    fig.suptitle(
        "TC-07B SolidWorks 2026 Kinematic Playback — Live S7-1500 Circle (8 s) + Square (8 s) Trajectory",
        fontsize=12.5,
        fontweight="bold",
    )
    fig.tight_layout()
    STORYBOARD_PNG.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(STORYBOARD_PNG, dpi=150)
    plt.close(fig)

    summary = {
        "trace_csv": str(trace_csv),
        "frames_captured": len(captured),
        "elapsed_s": round(time.perf_counter() - t_start, 2),
        "storyboard_png": str(STORYBOARD_PNG),
    }
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    return summary


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--trace", type=Path, default=DEFAULT_TRACE)
    ap.add_argument("--frames", type=int, default=8)
    args = ap.parse_args()
    render_storyboard(args.trace, args.frames)


if __name__ == "__main__":
    main()
