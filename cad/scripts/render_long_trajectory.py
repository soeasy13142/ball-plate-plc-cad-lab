"""Task 13 (TC-07B): Automated SolidWorks 2026 kinematic playback, storyboard & Hero GIF renderer.

Drives BallPlateAssembly.SLDASM on the Model tab (DisplayMode=5 Shaded With Edges) along
the recorded 16 s live L2 Circle + Square trace (`docs/eval/l2_traces/circle_square_trace.csv`),
producing either:
  - 4x2 annotated storyboard PNG (`docs/eval/l2_traces/sw_kinematic_storyboard.png`)
  - Smooth 48-frame README Hero GIF (`docs/assets/ball_plate_demo.gif`) pairing real
    SolidWorks 2026 isometric renders with a synchronized live f(x) trajectory & telemetry sidebar.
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
from PIL import Image, ImageDraw, ImageFont
import pythoncom
import yaml

SCRIPT_DIR = Path(__file__).resolve().parent
SUBPROJECT_ROOT = SCRIPT_DIR.parents[1]
SPECS_PATH = SUBPROJECT_ROOT / "specs" / "dimensions.yaml"
ASM_PATH = SUBPROJECT_ROOT / "cad" / "models" / "BallPlateAssembly.SLDASM"
DEFAULT_TRACE = SUBPROJECT_ROOT / "docs" / "eval" / "l2_traces" / "circle_square_trace.csv"
STORYBOARD_PNG = SUBPROJECT_ROOT / "docs" / "eval" / "l2_traces" / "sw_kinematic_storyboard.png"
HERO_GIF = SUBPROJECT_ROOT / "docs" / "assets" / "ball_plate_demo.gif"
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


def _load_trace(trace_csv: Path) -> list[dict[str, float]]:
    rows: list[dict[str, float]] = []
    with trace_csv.open("r", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            rows.append({k: float(v) for k, v in r.items()})
    return rows


def _capture_sw_frames(
    rows: list[dict[str, float]],
    indices: list[int],
    prefix: str = "frame",
) -> list[tuple[Path, int, dict[str, float]]]:
    spec = yaml.safe_load(SPECS_PATH.read_text(encoding="utf-8"))
    drv = spec["cad_mate_drivers"]
    sign_x = int(drv.get("plate_tilt_x_sign", -1))
    sign_y = int(drv.get("plate_tilt_y_sign", 1))
    ball_off_mm = float(drv.get("ball_ref_offset_mm", 250.0))

    FRAMES_DIR.mkdir(parents=True, exist_ok=True)
    pythoncom.CoInitialize()
    sw = connect_sw(visible=True)
    captured: list[tuple[Path, int, dict[str, float]]] = []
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
            frame_png = FRAMES_DIR / f"{prefix}_{k:03d}.png"
            asm.SaveAs3(str(frame_png), 0, 1)
            captured.append((frame_png, idx, r))

        # Restore neutral pose cleanly (do not overwrite .SLDASM)
        dim_tx.SystemValue = math.radians(90.0)
        dim_ty.SystemValue = math.radians(90.0)
        dim_bx.SystemValue = ball_off_mm / 1000.0
        dim_bz.SystemValue = ball_off_mm / 1000.0
        edit_rebuild(asm)
    finally:
        pythoncom.CoUninitialize()
    return captured


def _load_font(size: int, bold: bool = False) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    candidates = (
        ["C:/Windows/Fonts/segoeuib.ttf", "C:/Windows/Fonts/arialbd.ttf", "C:/Windows/Fonts/consolab.ttf"]
        if bold
        else ["C:/Windows/Fonts/segoeui.ttf", "C:/Windows/Fonts/consola.ttf", "C:/Windows/Fonts/arial.ttf"]
    )
    for path in candidates:
        if Path(path).exists():
            return ImageFont.truetype(path, size)
    return ImageFont.load_default()


def _load_mono_font(size: int, bold: bool = False) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    candidates = (
        ["C:/Windows/Fonts/consolab.ttf", "C:/Windows/Fonts/segoeuib.ttf"]
        if bold
        else ["C:/Windows/Fonts/consola.ttf", "C:/Windows/Fonts/segoeui.ttf"]
    )
    for path in candidates:
        if Path(path).exists():
            return ImageFont.truetype(path, size)
    return ImageFont.load_default()


def _compose_hero_frame(
    sw_img_path: Path,
    all_rows: list[dict[str, float]],
    cur_idx: int,
    width: int = 960,
    height: int = 540,
) -> Image.Image:
    left_w = 620
    right_w = width - left_w
    canvas = Image.new("RGB", (width, height), (15, 23, 42))

    # Left: tightly cropped SolidWorks isometric viewport
    sw_im = Image.open(sw_img_path).convert("RGB")
    sw_w, sw_h = sw_im.size
    # Trim excess left/right studio padding around the centered assembly
    target_aspect = left_w / height
    crop_h = int(sw_h * 0.94)
    crop_w = min(sw_w, int(crop_h * target_aspect))
    cx = sw_w // 2
    cy = int(sw_h * 0.49)
    x0 = max(0, cx - crop_w // 2)
    y0 = max(0, cy - crop_h // 2)
    sw_cropped = sw_im.crop((x0, y0, x0 + crop_w, y0 + crop_h)).resize(
        (left_w, height), Image.Resampling.LANCZOS
    )
    canvas.paste(sw_cropped, (0, 0))

    draw = ImageDraw.Draw(canvas)
    f_title = _load_font(15, bold=True)
    f_badge = _load_font(13, bold=True)
    f_sub = _load_font(12, bold=False)
    f_mono = _load_mono_font(13, bold=False)
    f_mono_b = _load_mono_font(14, bold=True)

    # Top-left pill over SolidWorks render
    draw.rounded_rectangle((14, 12, 396, 40), radius=6, fill=(15, 23, 42))
    draw.text((24, 18), "SOLIDWORKS 2026  |  1:1 R-S-S Assembly (0 Interference)", fill=(226, 232, 240), font=f_sub)

    # Bottom-left caption bar
    draw.rounded_rectangle((14, height - 38, left_w - 14, height - 12), radius=6, fill=(15, 23, 42))
    draw.text(
        (24, height - 32),
        "Live L2 Co-Sim Playback: S7-1500 OB30 (50 Hz) + Dual PID_Compact + FF",
        fill=(148, 163, 184),
        font=f_sub,
    )

    # Vertical divider
    draw.line((left_w, 0, left_w, height), fill=(51, 65, 85), width=2)

    # Right sidebar header
    r = all_rows[cur_idx]
    st = int(r["state"])
    is_circle = st == 30
    mode_label = "CIRCLE (30)  R=80 mm" if is_circle else "SQUARE (40)  140x140 mm"
    accent = (56, 189, 248) if is_circle else (251, 191, 36)

    sx = left_w + 18
    draw.text((sx, 14), "2-DOF Ball-and-Plate Twin", fill=(248, 250, 252), font=f_title)
    draw.rounded_rectangle((sx, 40, width - 18, 66), radius=5, fill=(30, 41, 59), outline=accent, width=1)
    draw.text((sx + 10, 45), f"MODE: {mode_label}", fill=accent, font=f_badge)

    # Synchronized 2D f(x) trajectory plot box
    plot_size = 276
    px0 = left_w + (right_w - plot_size) // 2
    py0 = 80
    px1 = px0 + plot_size
    py1 = py0 + plot_size
    draw.rounded_rectangle((px0, py0, px1, py1), radius=6, fill=(11, 18, 32), outline=(51, 65, 85), width=1)

    span_mm = 135.0  # [-135, +135] mm window
    def to_px(x_mm: float, y_mm: float) -> tuple[float, float]:
        ux = px0 + (x_mm + span_mm) / (2.0 * span_mm) * plot_size
        uy = py1 - (y_mm + span_mm) / (2.0 * span_mm) * plot_size
        return ux, uy

    # Grid lines at -100, -50, 0, +50, +100 mm
    for g in (-100.0, -50.0, 0.0, 50.0, 100.0):
        col = (51, 65, 85) if g == 0.0 else (30, 41, 59)
        gx, _ = to_px(g, 0.0)
        _, gy = to_px(0.0, g)
        draw.line((gx, py0 + 2, gx, py1 - 2), fill=col, width=1)
        draw.line((px0 + 2, gy, px1 - 2, gy), fill=col, width=1)

    draw.text((px0 + 6, py0 + 5), "f(x) Live Trajectory (mm)", fill=(148, 163, 184), font=f_sub)

    # Collect rows belonging to current mode segment
    seg_indices = [i for i, row in enumerate(all_rows) if int(row["state"]) == st]
    seg_start = seg_indices[0] if seg_indices else 0

    # Full closed geometric reference contour (analytical setpoint of TC-02 / TC-03)
    if is_circle:
        ref_pts = [
            to_px(80.0 * math.cos(2.0 * math.pi * k / 120), 80.0 * math.sin(2.0 * math.pi * k / 120))
            for k in range(121)
        ]
    else:
        ref_pts = [
            to_px(-70.0, -70.0),
            to_px(70.0, -70.0),
            to_px(70.0, 70.0),
            to_px(-70.0, 70.0),
            to_px(-70.0, -70.0),
        ]
    draw.line(ref_pts, fill=(45, 160, 200), width=2)

    # Actual ball trail up to current frame in current mode
    trail_pts = [to_px(all_rows[i]["ball_x"], all_rows[i]["ball_y"]) for i in range(seg_start, cur_idx + 1, 2)]
    if len(trail_pts) > 1:
        draw.line(trail_pts, fill=(248, 113, 113), width=3)

    # Current target setpoint marker (cyan ring)
    tx_p, ty_p = to_px(r["sp_x"], r["sp_y"])
    draw.ellipse((tx_p - 6, ty_p - 6, tx_p + 6, ty_p + 6), outline=(56, 189, 248), width=2)

    # Current steel ball marker (coral filled dot with highlight)
    bx_p, by_p = to_px(r["ball_x"], r["ball_y"])
    draw.ellipse((bx_p - 6, by_p - 6, bx_p + 6, by_p + 6), fill=(248, 113, 113), outline=(255, 255, 255), width=2)

    # Legend inside bottom of plot
    draw.line((px0 + 8, py1 - 13, px0 + 22, py1 - 13), fill=(56, 189, 248), width=2)
    draw.text((px0 + 26, py1 - 20), "Setpoint", fill=(148, 163, 184), font=f_sub)
    draw.line((px0 + 96, py1 - 13, px0 + 110, py1 - 13), fill=(248, 113, 113), width=3)
    draw.text((px0 + 114, py1 - 20), "Steel Ball", fill=(148, 163, 184), font=f_sub)

    # Telemetry readout cards below plot
    err_mm = math.hypot(r["sp_x"] - r["ball_x"], r["sp_y"] - r["ball_y"])
    ry = py1 + 14
    card_h = height - ry - 14
    draw.rounded_rectangle((sx, ry, width - 18, ry + card_h), radius=6, fill=(22, 33, 52), outline=(51, 65, 85), width=1)

    lines = [
        ("Time   :", f"{r['t_s']:5.2f} s   |  |e| = {err_mm:4.2f} mm", (248, 250, 252)),
        ("Target :", f"({r['sp_x']:+6.1f}, {r['sp_y']:+6.1f}) mm", (56, 189, 248)),
        ("Ball   :", f"({r['ball_x']:+6.1f}, {r['ball_y']:+6.1f}) mm", (248, 113, 113)),
        ("Plate  :", f"({r['theta_x']:+5.2f}, {r['theta_y']:+5.2f}) deg", (167, 243, 208)),
        ("Servo  :", f"({r['beta_x']:+5.2f}, {r['beta_y']:+5.2f}) deg", (253, 224, 71)),
    ]
    for k, (lbl, val, col) in enumerate(lines):
        ly = ry + 12 + k * 27
        draw.text((sx + 12, ly), lbl, fill=(148, 163, 184), font=f_mono)
        draw.text((sx + 84, ly), val, fill=col, font=f_mono_b if k == 0 else f_mono)

    return canvas


def render_storyboard(trace_csv: Path, num_frames: int = 8) -> dict[str, Any]:
    rows = _load_trace(trace_csv)
    if len(rows) < num_frames:
        raise ValueError(f"Trace too short ({len(rows)} rows) for {num_frames} keyframes")
    indices = [int(round(i * (len(rows) - 1) / (num_frames - 1))) for i in range(num_frames)]
    t_start = time.perf_counter()
    captured = _capture_sw_frames(rows, indices, prefix="frame")

    fig, axes = plt.subplots(2, 4, figsize=(16.0, 8.2))
    for ax, (fp, _, r) in zip(axes.flat, captured):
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


def render_hero_gif(
    trace_csv: Path,
    out_gif: Path = HERO_GIF,
    num_frames: int = 48,
    duration_ms: int = 110,
) -> dict[str, Any]:
    rows = _load_trace(trace_csv)
    circle_idxs = [i for i, r in enumerate(rows) if int(r["state"]) == 30]
    square_idxs = [i for i, r in enumerate(rows) if int(r["state"]) == 40]
    half = max(4, num_frames // 2)
    pick_c = [circle_idxs[int(round(i * (len(circle_idxs) - 1) / (half - 1)))] for i in range(half)]
    pick_s = [square_idxs[int(round(i * (len(square_idxs) - 1) / (num_frames - half - 1)))] for i in range(num_frames - half)]
    indices = pick_c + pick_s

    t_start = time.perf_counter()
    captured = _capture_sw_frames(rows, indices, prefix="hero")

    pil_frames: list[Image.Image] = []
    for fp, idx, _ in captured:
        rgb = _compose_hero_frame(fp, rows, idx, width=960, height=540)
        pal = rgb.quantize(colors=256, method=Image.Quantize.FASTOCTREE, dither=Image.Dither.NONE)
        pil_frames.append(pal)

    out_gif.parent.mkdir(parents=True, exist_ok=True)
    pil_frames[0].save(
        out_gif,
        save_all=True,
        append_images=pil_frames[1:],
        duration=duration_ms,
        loop=0,
        optimize=True,
    )
    summary = {
        "trace_csv": str(trace_csv),
        "frames_captured": len(pil_frames),
        "elapsed_s": round(time.perf_counter() - t_start, 2),
        "out_gif": str(out_gif),
        "size_bytes": out_gif.stat().st_size,
        "size_mb": round(out_gif.stat().st_size / (1024 * 1024), 2),
    }
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    return summary


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--trace", type=Path, default=DEFAULT_TRACE)
    ap.add_argument("--frames", type=int, default=8)
    ap.add_argument("--hero-gif", action="store_true", help="Render smooth 48-frame README Hero GIF")
    ap.add_argument("--out-gif", type=Path, default=HERO_GIF)
    ap.add_argument("--duration-ms", type=int, default=110)
    args = ap.parse_args()
    if args.hero_gif:
        render_hero_gif(args.trace, args.out_gif, num_frames=max(args.frames, 48) if args.frames == 8 else args.frames, duration_ms=args.duration_ms)
    else:
        render_storyboard(args.trace, args.frames)


if __name__ == "__main__":
    main()
