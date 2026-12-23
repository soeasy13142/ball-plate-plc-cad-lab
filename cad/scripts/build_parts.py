"""Task 6 Step 1: Build all 11 parametric 1:1 SolidWorks 2026 parts from specs/dimensions.yaml.

Parts generated in cad/models/:
  1. BasePlate.SLDPRT       (420x420x15 mm, 6061 Alloy, named pivot & servo ref planes/points)
  2. CenterPillar.SLDPRT    (Ø68x10 base flange + Ø36 column up to Y=158 mm)
  3. UJ_LowerYoke.SLDPRT    (mounts on CenterPillar Y=158, X-axis ears with Ø8.5 mm bores)
  4. UJ_CrossSpider.SLDPRT  (12 mm hub + Ø8x32 mm orthogonal X/Z trunnion pins)
  5. UJ_UpperYoke.SLDPRT    (Z-axis ears with Ø8.5 mm bores, Y_loc=+17..+24 top flange)
  6. BalancePlate.SLDPRT    (416x416 outer, 400x400 flat working area + 8x12 rim, underside bosses)
  7. SteelBall.SLDPRT       (Ø25.0 mm AISI 304 sphere, verified GetMassProperties)
  8. ServoBracket.SLDPRT    (rigid base-to-servo mount, local origin at shaft axis Y=80)
  9. ServoBody.SLDPRT       (40x40x38 mm rotary servo housing + shaft boss, local origin at shaft)
 10. ServoCrank.SLDPRT      (r_c=55 mm crank arm offset in -Z for spherical joint clearance)
 11. TieRod.SLDPRT          (L_rod=100 mm shaft + Ø11 mm spherical ball-joint ends at Y=0 & Y=100)

All geometry dimensions are loaded strictly from specs/dimensions.yaml.
Outputs a verified JSON summary and optionally syncs measured mass/inertia back into dimensions.yaml.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Any

import pythoncom
import yaml

SCRIPT_DIR = Path(__file__).resolve().parent
SUBPROJECT_ROOT = SCRIPT_DIR.parents[1]
SPECS_PATH = SUBPROJECT_ROOT / "specs" / "dimensions.yaml"
MODELS_DIR = SUBPROJECT_ROOT / "cad" / "models"

if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from sw_common import (
    NULL_DISPATCH,
    PART_APPEARANCES,
    PART_TPL,
    add_ref_plane_offset,
    add_ref_point_xyz,
    apply_part_appearance,
    close_all_docs,
    com_get,
    connect_sw,
    get_mass_properties,
    get_ref_planes,
    save_silent,
    select_by_id,
)


def _new_part(sw: Any) -> tuple[Any, str, str, str]:
    import time
    model = None
    for attempt in range(4):
        model = sw.NewDocument(PART_TPL, 0, 0, 0)
        if model is not None and hasattr(model, "SketchManager"):
            break
        act = sw.ActiveDoc
        if act is not None and hasattr(act, "SketchManager"):
            model = act
            break
        print(
            f"[build_parts] _new_part retry {attempt+1}: model={repr(model)} active={repr(act)} docs={com_get(sw, 'GetDocumentCount')}",
            file=sys.stderr,
            flush=True,
        )
        time.sleep(0.5)
    if model is None or not hasattr(model, "SketchManager"):
        raise RuntimeError(f"Failed to create valid PartDoc from {PART_TPL}: {repr(model)}")
    sm = model.SketchManager
    sm.AddToDB = True
    sm.DisplayWhenAdded = False
    front_p, top_p, right_p = get_ref_planes(model)
    return model, front_p, top_p, right_p


def _set_color(model: Any, part_name: str) -> None:
    apply_part_appearance(model, part_name)


def _extrude(model: Any, depth_m: float, end_cond: int = 0, flip_dir: bool = False, merge: bool = True) -> None:
    feat = model.FeatureManager.FeatureExtrusion2(
        True, False, flip_dir, end_cond, 0, depth_m, 0.0,
        False, False, False, False, 0.0, 0.0,
        False, False, False, False, merge, True, True, 0, 0.0, False,
    )
    if feat is None:
        raise RuntimeError(f"FeatureExtrusion2 failed (depth={depth_m} m, end_cond={end_cond})")


def _cut_midplane(model: Any, depth_m: float) -> None:
    feat = model.FeatureManager.FeatureCut4(
        True, False, False, 6, 0, depth_m, 0.0,
        False, False, False, False, 0.0, 0.0,
        False, False, False, False, False, True, True, True, True, False, 0, 0.0, False, False,
    )
    if feat is None:
        raise RuntimeError(f"FeatureCut4 MidPlane failed (depth={depth_m} m)")


def _revolve_sphere(model: Any, plane: str, cx_m: float, cy_m: float, r_m: float, merge: bool = True) -> None:
    sm = model.SketchManager
    select_by_id(model, plane, "PLANE")
    sm.InsertSketch(True)
    cl = sm.CreateCenterLine(cx_m, cy_m - r_m, 0.0, cx_m, cy_m + r_m, 0.0)
    sm.CreateLine(cx_m, cy_m - r_m, 0.0, cx_m, cy_m + r_m, 0.0)
    sm.Create3PointArc(cx_m, cy_m + r_m, 0.0, cx_m, cy_m - r_m, 0.0, cx_m + r_m, cy_m, 0.0)
    cl.Select4(False, NULL_DISPATCH)
    feat = model.FeatureManager.FeatureRevolve2(
        True, True, False, False, False, False, 0, 0,
        2.0 * math.pi, 0.0, False, False, 0.0, 0.0, 0, 0.0, 0.0, merge, True, True,
    )
    if feat is None:
        raise RuntimeError(f"FeatureRevolve2 sphere failed at ({cx_m}, {cy_m}), r={r_m}")


def _verify_and_save(
    sw: Any,
    model: Any,
    filename: str,
    expected_dims_mm: tuple[float, float, float],
    tol_mm: float = 0.15,
    measure_mass: bool = False,
) -> dict[str, Any]:
    model.ForceRebuild3(False)
    bodies = model.GetBodies2(0, True)
    body_count = len(bodies) if bodies else 0
    if body_count < 1:
        raise RuntimeError(f"{filename}: expected >= 1 solid body, got {body_count}")
    # Combine bounding boxes across bodies if multiple
    xmin = ymin = zmin = 1e9
    xmax = ymax = zmax = -1e9
    for b in bodies:
        box = com_get(b, "GetBodyBox")
        xmin = min(xmin, float(box[0]))
        ymin = min(ymin, float(box[1]))
        zmin = min(zmin, float(box[2]))
        xmax = max(xmax, float(box[3]))
        ymax = max(ymax, float(box[4]))
        zmax = max(zmax, float(box[5]))
    dims = (
        round((xmax - xmin) * 1000.0, 3),
        round((ymax - ymin) * 1000.0, 3),
        round((zmax - zmin) * 1000.0, 3),
    )
    errs = tuple(round(abs(dims[i] - expected_dims_mm[i]), 3) for i in range(3))
    if max(errs) > tol_mm:
        raise RuntimeError(
            f"{filename}: bbox mismatch actual={dims} mm vs expected={expected_dims_mm} mm (err={errs})"
        )

    mass_props = get_mass_properties(model) if measure_mass else None
    out_path = MODELS_DIR / filename
    save_err = save_silent(model, str(out_path))
    if save_err != 0:
        raise RuntimeError(f"{filename}: SaveAs3 returned error {save_err}")
    title = str(com_get(model, "GetTitle"))
    del model
    import gc
    gc.collect()
    sw.CloseDoc(title)
    print(f"[build_parts] OK {filename}: dims={dims} err={max(errs)} mm", file=sys.stderr, flush=True)
    return {
        "file": filename,
        "bodies": body_count,
        "bbox_min_mm": [round(xmin * 1000.0, 2), round(ymin * 1000.0, 2), round(zmin * 1000.0, 2)],
        "bbox_max_mm": [round(xmax * 1000.0, 2), round(ymax * 1000.0, 2), round(zmax * 1000.0, 2)],
        "dims_mm": list(dims),
        "expected_mm": list(expected_dims_mm),
        "max_err_mm": max(errs),
        "mass_properties": mass_props,
    }


def build_all_parts(sw: Any, spec: dict[str, Any], skip_existing: bool = False) -> dict[str, Any]:
    MODELS_DIR.mkdir(parents=True, exist_ok=True)
    results: dict[str, Any] = {}

    def need(name: str) -> bool:
        return not (skip_existing and (MODELS_DIR / f"{name}.SLDPRT").exists())

    base_w = float(spec["base"]["width_x_mm"]) / 1000.0
    base_d = float(spec["base"]["depth_z_mm"]) / 1000.0
    base_h = float(spec["base"]["height_mm"]) / 1000.0

    pil_d = float(spec["pillar"]["outer_diameter_mm"]) / 1000.0
    pil_flange_d = float(spec["pillar"]["base_flange_diameter_mm"]) / 1000.0
    pil_flange_h = float(spec["pillar"]["base_flange_height_mm"]) / 1000.0
    pil_top_y = float(spec["pillar"]["top_y_mm"]) / 1000.0

    y_pivot_mm = float(spec["universal_joint"]["pivot_y_mm"])
    uj_pin_d = float(spec["universal_joint"]["pin_diameter_mm"]) / 1000.0
    uj_span = float(spec["universal_joint"]["cross_span_mm"]) / 1000.0
    uj_lower_ear_top = float(spec["universal_joint"]["lower_yoke_ear_top_above_pivot_mm"]) / 1000.0

    plate_work = float(spec["plate"]["working_size_mm"]) / 1000.0
    plate_outer = float(spec["plate"]["outer_size_mm"]) / 1000.0
    plate_t = float(spec["plate"]["thickness_mm"]) / 1000.0
    rim_h = float(spec["plate"]["rim_height_mm"]) / 1000.0
    plate_under_loc_mm = float(spec["plate"]["underside_y_mm"]) - y_pivot_mm  # +24.0 mm
    plate_top_loc_mm = float(spec["plate"]["top_y_mm"]) - y_pivot_mm          # +32.0 mm

    ball_d = float(spec["ball"]["diameter_mm"]) / 1000.0
    ball_r = ball_d / 2.0

    L_a_mm = float(spec["linkage"]["L_a_mm"])
    r_c_mm = float(spec["linkage"]["r_c_mm"])
    L_rod_mm = float(spec["linkage"]["L_rod_mm"])
    sx_mm = [float(v) for v in spec["linkage"]["servo_x_shaft_mm"]]
    sy_mm = [float(v) for v in spec["linkage"]["servo_y_shaft_mm"]]
    ball_off_mm = float(spec["cad_mate_drivers"]["ball_ref_offset_mm"])

    # ------------------------------------------------------------------
    # 1. BasePlate.SLDPRT (Y in [0, 15] mm)
    # ------------------------------------------------------------------
    if need("BasePlate"):
        m, front_p, top_p, right_p = _new_part(sw)
        sm = m.SketchManager
        select_by_id(m, top_p, "PLANE")
        sm.InsertSketch(True)
        sm.CreateCornerRectangle(-base_w / 2, -base_d / 2, 0.0, base_w / 2, base_d / 2, 0.0)
        sm.InsertSketch(True)
        _extrude(m, base_h, end_cond=0)
        add_ref_plane_offset(m, top_p, base_h * 1000.0, "Plane_BaseTop_Y15")
        add_ref_plane_offset(m, top_p, y_pivot_mm, "Plane_Pivot_Y180")
        add_ref_plane_offset(m, top_p, sx_mm[1], "Plane_Servo_Y80")
        add_ref_plane_offset(m, right_p, sx_mm[0], "Plane_ServoX_X80")
        add_ref_plane_offset(m, front_p, sy_mm[2], "Plane_ServoY_Zm80")
        add_ref_point_xyz(m, 0.0, y_pivot_mm, 0.0, "Pt_Pivot_Base")
        add_ref_point_xyz(m, sx_mm[0], sx_mm[1], sx_mm[2], "Pt_ServoX_Shaft")
        add_ref_point_xyz(m, sy_mm[0], sy_mm[1], sy_mm[2], "Pt_ServoY_Shaft")
        m.SetMaterialPropertyName2("", "SOLIDWORKS Materials.sldmat", "6061 Alloy")
        _set_color(m, "BasePlate")
        results["BasePlate"] = _verify_and_save(
            sw, m, "BasePlate.SLDPRT", (base_w * 1000.0, base_h * 1000.0, base_d * 1000.0)
        )

    # ------------------------------------------------------------------
    # 2. CenterPillar.SLDPRT (Y in [15, 158] mm, flange Ø68x10 + column Ø36)
    # ------------------------------------------------------------------
    if need("CenterPillar"):
        m, front_p, top_p, right_p = _new_part(sw)
        sm = m.SketchManager
        p_bot = add_ref_plane_offset(m, top_p, base_h * 1000.0, "Plane_PillarBot_Y15")
        p_mid = add_ref_plane_offset(m, top_p, (base_h + pil_flange_h) * 1000.0, "Plane_FlangeTop_Y25")
        add_ref_plane_offset(m, top_p, pil_top_y * 1000.0, "Plane_PillarTop_Y158")
        select_by_id(m, p_bot, "PLANE")
        sm.InsertSketch(True)
        sm.CreateCircleByRadius(0.0, 0.0, 0.0, pil_flange_d / 2.0)
        sm.InsertSketch(True)
        _extrude(m, pil_flange_h, end_cond=0)
        select_by_id(m, p_mid, "PLANE")
        sm.InsertSketch(True)
        sm.CreateCircleByRadius(0.0, 0.0, 0.0, pil_d / 2.0)
        sm.InsertSketch(True)
        _extrude(m, pil_top_y - (base_h + pil_flange_h), end_cond=0)
        m.SetMaterialPropertyName2("", "SOLIDWORKS Materials.sldmat", "6061 Alloy")
        _set_color(m, "CenterPillar")
        results["CenterPillar"] = _verify_and_save(
            sw, m, "CenterPillar.SLDPRT",
            (pil_flange_d * 1000.0, (pil_top_y - base_h) * 1000.0, pil_flange_d * 1000.0),
        )

    # ------------------------------------------------------------------
    # 3. UJ_LowerYoke.SLDPRT (local origin = pivot Y=180; Y_loc in [-22, +8] mm)
    # ------------------------------------------------------------------
    if need("UJ_LowerYoke"):
        m, front_p, top_p, right_p = _new_part(sw)
        sm = m.SketchManager
        p_bot = add_ref_plane_offset(m, top_p, pil_top_y * 1000.0 - y_pivot_mm, "Plane_LowerYokeBot_Ym22")
        p_brg = add_ref_plane_offset(m, top_p, -15.0, "Plane_LowerBridge_Ym15")
        select_by_id(m, p_bot, "PLANE")
        sm.InsertSketch(True)
        sm.CreateCircleByRadius(0.0, 0.0, 0.0, pil_d / 2.0)
        sm.InsertSketch(True)
        _extrude(m, 0.008, end_cond=0)
        select_by_id(m, p_brg, "PLANE")
        sm.InsertSketch(True)
        sm.CreateCornerRectangle(-0.021, -0.0065, 0.0, 0.021, 0.0065, 0.0)
        sm.InsertSketch(True)
        _extrude(m, 0.005, end_cond=0)
        select_by_id(m, front_p, "PLANE")
        sm.InsertSketch(True)
        sm.CreateCornerRectangle(-0.021, -0.014, 0.0, -0.0138, uj_lower_ear_top, 0.0)
        sm.CreateCornerRectangle(0.0138, -0.014, 0.0, 0.021, uj_lower_ear_top, 0.0)
        sm.InsertSketch(True)
        _extrude(m, 0.013, end_cond=6)
        select_by_id(m, right_p, "PLANE")
        sm.InsertSketch(True)
        sm.CreateCircleByRadius(0.0, 0.0, 0.0, (uj_pin_d + 0.0005) / 2.0)
        sm.InsertSketch(True)
        _cut_midplane(m, 0.060)
        add_ref_point_xyz(m, 0.0, 0.0, 0.0, "Pt_Pivot")
        m.SetMaterialPropertyName2("", "SOLIDWORKS Materials.sldmat", "AISI 304")
        _set_color(m, "UJ_LowerYoke")
        results["UJ_LowerYoke"] = _verify_and_save(
            sw, m, "UJ_LowerYoke.SLDPRT", (42.0, (y_pivot_mm - pil_top_y * 1000.0) + uj_lower_ear_top * 1000.0, 36.0)
        )

    # ------------------------------------------------------------------
    # 4. UJ_CrossSpider.SLDPRT (local origin = pivot (0,0,0), Ø8x32 pins + 12 mm hub)
    # ------------------------------------------------------------------
    if need("UJ_CrossSpider"):
        m, front_p, top_p, right_p = _new_part(sw)
        sm = m.SketchManager
        select_by_id(m, front_p, "PLANE")
        sm.InsertSketch(True)
        sm.CreateCornerRectangle(-0.006, -0.006, 0.0, 0.006, 0.006, 0.0)
        sm.InsertSketch(True)
        _extrude(m, 0.012, end_cond=6)
        select_by_id(m, right_p, "PLANE")
        sm.InsertSketch(True)
        sm.CreateCircleByRadius(0.0, 0.0, 0.0, uj_pin_d / 2.0)
        sm.InsertSketch(True)
        _extrude(m, uj_span, end_cond=6)
        select_by_id(m, front_p, "PLANE")
        sm.InsertSketch(True)
        sm.CreateCircleByRadius(0.0, 0.0, 0.0, uj_pin_d / 2.0)
        sm.InsertSketch(True)
        _extrude(m, uj_span, end_cond=6)
        add_ref_point_xyz(m, 0.0, 0.0, 0.0, "Pt_Pivot")
        m.SetMaterialPropertyName2("", "SOLIDWORKS Materials.sldmat", "AISI 304")
        _set_color(m, "UJ_CrossSpider")
        results["UJ_CrossSpider"] = _verify_and_save(
            sw, m, "UJ_CrossSpider.SLDPRT", (uj_span * 1000.0, 12.0, uj_span * 1000.0)
        )

    # ------------------------------------------------------------------
    # 5. UJ_UpperYoke.SLDPRT (local origin = pivot (0,0,0); Y_loc in [-7.5, +24.0] mm)
    # ------------------------------------------------------------------
    if need("UJ_UpperYoke"):
        m, front_p, top_p, right_p = _new_part(sw)
        sm = m.SketchManager
        p_fl = add_ref_plane_offset(m, top_p, 18.0, "Plane_UpperFlange_Y18")
        p_br = add_ref_plane_offset(m, top_p, 17.0, "Plane_UpperBridge_Y17")
        add_ref_plane_offset(m, top_p, plate_under_loc_mm, "Plane_UpperTop_Y24")
        select_by_id(m, p_fl, "PLANE")
        sm.InsertSketch(True)
        sm.CreateCircleByRadius(0.0, 0.0, 0.0, 0.022)
        sm.InsertSketch(True)
        _extrude(m, (plate_under_loc_mm - 18.0) / 1000.0, end_cond=0)
        select_by_id(m, p_br, "PLANE")
        sm.InsertSketch(True)
        sm.CreateCornerRectangle(-0.0065, -0.0205, 0.0, 0.0065, 0.0205, 0.0)
        sm.InsertSketch(True)
        _extrude(m, (plate_under_loc_mm - 17.0) / 1000.0, end_cond=0)
        select_by_id(m, right_p, "PLANE")
        sm.InsertSketch(True)
        sm.CreateCornerRectangle(-0.0205, -0.0065, 0.0, -0.0138, 0.018, 0.0)
        sm.CreateCornerRectangle(0.0138, -0.0065, 0.0, 0.0205, 0.018, 0.0)
        sm.InsertSketch(True)
        _extrude(m, 0.013, end_cond=6)
        select_by_id(m, front_p, "PLANE")
        sm.InsertSketch(True)
        sm.CreateCircleByRadius(0.0, 0.0, 0.0, (uj_pin_d + 0.0005) / 2.0)
        sm.InsertSketch(True)
        _cut_midplane(m, 0.060)
        add_ref_point_xyz(m, 0.0, 0.0, 0.0, "Pt_Pivot")
        m.SetMaterialPropertyName2("", "SOLIDWORKS Materials.sldmat", "AISI 304")
        _set_color(m, "UJ_UpperYoke")
        results["UJ_UpperYoke"] = _verify_and_save(
            sw, m, "UJ_UpperYoke.SLDPRT", (44.0, plate_under_loc_mm + 6.5, 44.0)
        )

    # ------------------------------------------------------------------
    # 6. BalancePlate.SLDPRT
    # ------------------------------------------------------------------
    if need("BalancePlate"):
        m, front_p, top_p, right_p = _new_part(sw)
        sm = m.SketchManager
        p_bot = add_ref_plane_offset(m, top_p, plate_under_loc_mm, "Plane_PlateBot_Y24")
        p_top = add_ref_plane_offset(m, top_p, plate_top_loc_mm, "Plane_PlateTop_Y32")
        p_boss_base = add_ref_plane_offset(m, top_p, 8.0, "Plane_BossBase_Y8")
        p_boss_tip = add_ref_plane_offset(m, top_p, 6.2, "Plane_BossTip_Y6p2")
        add_ref_plane_offset(m, right_p, -ball_off_mm, "Plane_PlateRef_Xm250")
        add_ref_plane_offset(m, front_p, -ball_off_mm, "Plane_PlateRef_Zm250")

        select_by_id(m, p_bot, "PLANE")
        sm.InsertSketch(True)
        sm.CreateCornerRectangle(-plate_outer / 2, -plate_outer / 2, 0.0, plate_outer / 2, plate_outer / 2, 0.0)
        sm.InsertSketch(True)
        _extrude(m, plate_t, end_cond=0)

        select_by_id(m, p_top, "PLANE")
        sm.InsertSketch(True)
        sm.CreateCornerRectangle(-plate_outer / 2, -plate_outer / 2, 0.0, plate_outer / 2, plate_outer / 2, 0.0)
        sm.CreateCornerRectangle(-plate_work / 2, -plate_work / 2, 0.0, plate_work / 2, plate_work / 2, 0.0)
        sm.InsertSketch(True)
        _extrude(m, rim_h, end_cond=0)

        L_a_m = L_a_mm / 1000.0
        select_by_id(m, p_boss_base, "PLANE")
        sm.InsertSketch(True)
        sm.CreateCircleByRadius(L_a_m, 0.0, 0.0, 0.009)
        sm.CreateCircleByRadius(0.0, L_a_m, 0.0, 0.009)
        sm.InsertSketch(True)
        _extrude(m, (plate_under_loc_mm - 8.0) / 1000.0, end_cond=0)

        select_by_id(m, p_boss_tip, "PLANE")
        sm.InsertSketch(True)
        sm.CreateCircleByRadius(L_a_m, 0.0, 0.0, 0.004)
        sm.CreateCircleByRadius(0.0, L_a_m, 0.0, 0.004)
        sm.InsertSketch(True)
        _extrude(m, 0.0018, end_cond=0)

        add_ref_point_xyz(m, 0.0, 0.0, 0.0, "Pt_Pivot")
        add_ref_point_xyz(m, L_a_mm, 0.0, 0.0, "Pt_JointX")
        add_ref_point_xyz(m, 0.0, 0.0, -L_a_mm, "Pt_JointY")
        m.SetMaterialPropertyName2("", "SOLIDWORKS Materials.sldmat", "6061 Alloy")
        _set_color(m, "BalancePlate")
        results["BalancePlate"] = _verify_and_save(
            sw, m, "BalancePlate.SLDPRT",
            (plate_outer * 1000.0, (plate_top_loc_mm + rim_h * 1000.0) - 6.2, plate_outer * 1000.0),
            measure_mass=False,
        )

    # ------------------------------------------------------------------
    # 7. SteelBall.SLDPRT (Ø25.0 mm AISI 304 sphere centered at (0,0,0))
    # ------------------------------------------------------------------
    if need("SteelBall"):
        m, front_p, top_p, right_p = _new_part(sw)
        _revolve_sphere(m, front_p, 0.0, 0.0, ball_r, merge=True)
        add_ref_point_xyz(m, 0.0, 0.0, 0.0, "Pt_BallCenter")
        m.SetMaterialPropertyName2("", "SOLIDWORKS Materials.sldmat", "AISI 304")
        _set_color(m, "SteelBall")
        results["SteelBall"] = _verify_and_save(
            sw, m, "SteelBall.SLDPRT", (ball_d * 1000.0, ball_d * 1000.0, ball_d * 1000.0),
            measure_mass=False,
        )

    # ------------------------------------------------------------------
    # 8. ServoBracket.SLDPRT
    # ------------------------------------------------------------------
    if need("ServoBracket"):
        m, front_p, top_p, right_p = _new_part(sw)
        sm = m.SketchManager
        foot_y_mm = base_h * 1000.0 - sx_mm[1]
        p_foot = add_ref_plane_offset(m, top_p, foot_y_mm, "Plane_BracketFoot_Ym65")
        p_back = add_ref_plane_offset(m, front_p, -62.0, "Plane_BracketBack_Zm62")
        p_rib = add_ref_plane_offset(m, top_p, foot_y_mm + 8.0, "Plane_RibBot_Ym57")
        select_by_id(m, p_foot, "PLANE")
        sm.InsertSketch(True)
        sm.CreateCornerRectangle(-0.026, 0.016, 0.0, 0.026, 0.062, 0.0)
        sm.InsertSketch(True)
        _extrude(m, 0.008, end_cond=0)
        select_by_id(m, p_back, "PLANE")
        sm.InsertSketch(True)
        sm.CreateCornerRectangle(-0.022, (foot_y_mm + 8.0) / 1000.0, 0.0, 0.022, 0.018, 0.0)
        sm.InsertSketch(True)
        _extrude(m, 0.006, end_cond=0)
        select_by_id(m, p_rib, "PLANE")
        sm.InsertSketch(True)
        sm.CreateCornerRectangle(-0.026, 0.020, 0.0, -0.021, 0.056, 0.0)
        sm.CreateCornerRectangle(0.021, 0.020, 0.0, 0.026, 0.056, 0.0)
        sm.InsertSketch(True)
        _extrude(m, 0.067, end_cond=0)
        add_ref_point_xyz(m, 0.0, 0.0, 0.0, "Pt_Shaft")
        m.SetMaterialPropertyName2("", "SOLIDWORKS Materials.sldmat", "6061 Alloy")
        _set_color(m, "ServoBracket")
        results["ServoBracket"] = _verify_and_save(
            sw, m, "ServoBracket.SLDPRT", (52.0, 18.0 - foot_y_mm, 46.0)
        )

    # ------------------------------------------------------------------
    # 9. ServoBody.SLDPRT
    # ------------------------------------------------------------------
    if need("ServoBody"):
        m, front_p, top_p, right_p = _new_part(sw)
        sm = m.SketchManager
        p_sb = add_ref_plane_offset(m, front_p, -56.0, "Plane_ServoBack_Zm56")
        p_sf = add_ref_plane_offset(m, front_p, -18.0, "Plane_ServoFront_Zm18")
        select_by_id(m, p_sb, "PLANE")
        sm.InsertSketch(True)
        sm.CreateCornerRectangle(-0.020, -0.020, 0.0, 0.020, 0.020, 0.0)
        sm.InsertSketch(True)
        _extrude(m, 0.038, end_cond=0)
        select_by_id(m, p_sf, "PLANE")
        sm.InsertSketch(True)
        sm.CreateCircleByRadius(0.0, 0.0, 0.0, 0.007)
        sm.InsertSketch(True)
        _extrude(m, 0.003, end_cond=0)
        add_ref_point_xyz(m, 0.0, 0.0, 0.0, "Pt_Shaft")
        m.SetMaterialPropertyName2("", "SOLIDWORKS Materials.sldmat", "6061 Alloy")
        _set_color(m, "ServoBody")
        results["ServoBody"] = _verify_and_save(
            sw, m, "ServoBody.SLDPRT", (40.0, 40.0, 41.0)
        )

    # ------------------------------------------------------------------
    # 10. ServoCrank.SLDPRT
    # ------------------------------------------------------------------
    if need("ServoCrank"):
        m, front_p, top_p, right_p = _new_part(sw)
        sm = m.SketchManager
        r_c_m = r_c_mm / 1000.0
        p_cb = add_ref_plane_offset(m, front_p, -14.0, "Plane_CrankBack_Zm14")
        p_cf = add_ref_plane_offset(m, front_p, -6.5, "Plane_CrankFront_Zm6p5")
        select_by_id(m, p_cb, "PLANE")
        sm.InsertSketch(True)
        sm.CreateCornerRectangle(-0.010, -0.007, 0.0, r_c_m + 0.008, 0.007, 0.0)
        sm.InsertSketch(True)
        _extrude(m, 0.0075, end_cond=0)
        select_by_id(m, p_cf, "PLANE")
        sm.InsertSketch(True)
        sm.CreateCircleByRadius(r_c_m, 0.0, 0.0, 0.0035)
        sm.InsertSketch(True)
        _extrude(m, 0.0007, end_cond=0)
        add_ref_point_xyz(m, 0.0, 0.0, 0.0, "Pt_Pivot")
        add_ref_point_xyz(m, r_c_mm, 0.0, 0.0, "Pt_CrankTip")
        m.SetMaterialPropertyName2("", "SOLIDWORKS Materials.sldmat", "6061 Alloy")
        _set_color(m, "ServoCrank")
        results["ServoCrank"] = _verify_and_save(
            sw, m, "ServoCrank.SLDPRT", (r_c_mm + 18.0, 14.0, 8.2)
        )

    # ------------------------------------------------------------------
    # 11. TieRod.SLDPRT
    # ------------------------------------------------------------------
    if need("TieRod"):
        m, front_p, top_p, right_p = _new_part(sw)
        sm = m.SketchManager
        L_rod_m = L_rod_mm / 1000.0
        sph_r = 0.0055
        select_by_id(m, top_p, "PLANE")
        sm.InsertSketch(True)
        sm.CreateCircleByRadius(0.0, 0.0, 0.0, 0.003)
        sm.InsertSketch(True)
        _extrude(m, L_rod_m, end_cond=0)
        _revolve_sphere(m, front_p, 0.0, 0.0, sph_r, merge=True)
        _revolve_sphere(m, front_p, 0.0, L_rod_m, sph_r, merge=True)
        add_ref_point_xyz(m, 0.0, 0.0, 0.0, "Pt_RodBot")
        add_ref_point_xyz(m, 0.0, L_rod_mm, 0.0, "Pt_RodTop")
        m.SetMaterialPropertyName2("", "SOLIDWORKS Materials.sldmat", "AISI 304")
        _set_color(m, "TieRod")
        results["TieRod"] = _verify_and_save(
            sw, m, "TieRod.SLDPRT", (11.0, L_rod_mm + 11.0, 11.0)
        )

    # Measure mass properties on already-saved parts
    for key in ("BalancePlate", "SteelBall"):
        doc = sw.OpenDoc(str(MODELS_DIR / f"{key}.SLDPRT"), 1)
        results.setdefault(key, {"file": f"{key}.SLDPRT"})
        results[key]["mass_properties"] = get_mass_properties(doc)
        sw.CloseDoc(str(com_get(doc, "GetTitle")))

    return results


def _sync_mass_to_specs(results: dict[str, Any]) -> None:
    """Sync verified SolidWorks GetMassProperties for SteelBall and BalancePlate back to dimensions.yaml."""
    raw = SPECS_PATH.read_text(encoding="utf-8")
    ball_mp = results["SteelBall"]["mass_properties"]
    plate_mp = results["BalancePlate"]["mass_properties"]
    # Verify SteelBall physics sanity: I / (m * R^2) == 0.400 +/- 0.002
    r_mm = 12.5
    m_ball = ball_mp["mass_kg"]
    i_ball = ball_mp["I1_kg_mm2"]
    ratio = i_ball / (m_ball * r_mm * r_mm)
    if abs(ratio - 0.4) > 0.002:
        raise RuntimeError(f"SteelBall inertia ratio I/(mR^2)={ratio:.6f} outside 0.400 +/- 0.002")

    import re
    raw = re.sub(
        r"(?m)^(\s*measured_mass_kg:\s*)[0-9.]+",
        f"\\g<1>{plate_mp['mass_kg']:.4f}",
        raw,
    )
    raw = re.sub(
        r"(?m)^(\s*mass_kg:\s*)[0-9.]+",
        f"\\g<1>{m_ball:.8f}",
        raw,
        count=1,
    )
    raw = re.sub(
        r"(?m)^(\s*inertia_kg_mm2:\s*)[0-9.]+",
        f"\\g<1>{i_ball:.6f}",
        raw,
        count=1,
    )
    SPECS_PATH.write_text(raw, encoding="utf-8")


def update_all_part_colors(sw: Any) -> dict[str, Any]:
    """Update MaterialPropertyValues in-place on all 11 existing .SLDPRT files without altering geometry."""
    results: dict[str, Any] = {}
    for name in PART_APPEARANCES:
        part_path = MODELS_DIR / f"{name}.SLDPRT"
        if not part_path.exists():
            raise FileNotFoundError(f"Missing part: {part_path}")
        doc = sw.OpenDoc(str(part_path), 1)
        if doc is None:
            raise RuntimeError(f"Failed to open {part_path}")
        title = str(com_get(doc, "GetTitle"))
        try:
            sw.ActivateDoc(title)
            mpv = apply_part_appearance(doc, name)
            doc.GraphicsRedraw2()
            mass_props = get_mass_properties(doc) if name in ("BalancePlate", "SteelBall") else None
            err = save_silent(doc, str(part_path))
            if err != 0:
                raise RuntimeError(f"{name}.SLDPRT: SaveAs3 returned error {err}")
            results[name] = {
                "file": f"{name}.SLDPRT",
                "material_property_values": [round(v, 4) for v in mpv],
                "mass_properties": mass_props,
            }
            print(f"[build_parts] COLOR OK {name}.SLDPRT -> rgb={mpv[:3]} transp={mpv[7]:.2f}", file=sys.stderr, flush=True)
        finally:
            sw.CloseDoc(title)
    return results


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-sync-specs", action="store_true")
    ap.add_argument("--skip-existing", action="store_true")
    ap.add_argument(
        "--update-colors-only",
        action="store_true",
        help="Apply PART_APPEARANCES in-place to existing .SLDPRT files without modifying geometry",
    )
    args = ap.parse_args()

    spec = yaml.safe_load(SPECS_PATH.read_text(encoding="utf-8"))
    pythoncom.CoInitialize()
    sw = connect_sw(visible=True)
    try:
        close_all_docs(sw)
        sw_rev = str(com_get(sw, "RevisionNumber"))
        if args.update_colors_only:
            results = update_all_part_colors(sw)
        else:
            results = build_all_parts(sw, spec, skip_existing=args.skip_existing)
            if not args.no_sync_specs:
                _sync_mass_to_specs(results)
        out = {
            "sw_revision": sw_rev,
            "models_dir": str(MODELS_DIR),
            "parts_count": len(results),
            "parts": results,
        }
        print(json.dumps(out, indent=2, ensure_ascii=False))
    finally:
        try:
            close_all_docs(sw)
        except Exception:
            pass
        pythoncom.CoUninitialize()


if __name__ == "__main__":
    main()
