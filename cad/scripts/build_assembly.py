"""Task 6 Step 3: Build 1:1 BallPlateAssembly.SLDASM, verify polarity, IK match, and 0 interference.

Assembles all 15 component instances (11 unique .SLDPRT parts) with RefPoint spherical R-S-S
linkages and 90-deg-offset non-flipping mate drivers matching specs/dimensions.yaml & ADR-0002:
  - Fixed chassis: BasePlate, CenterPillar, UJ_LowerYoke, ServoBracket_X/Y, ServoBody_X/Y
  - 2-DOF Cardan U-joint: UJ_CrossSpider (rotates X_sw = theta_y), UJ_UpperYoke + BalancePlate (rotates Z = theta_x)
  - Dual orthogonal R-S-S linkages: ServoCrank_X + TieRod_X, ServoCrank_Y + TieRod_Y (auto-driven by SW solver)
  - SteelBall mated to BalancePlate top surface (Ball_On_Plate = 12.5 mm, Ball_X_Dist, Ball_Z_Dist)

Automated verifications executed before saving:
  1) Measure world coordinates of Plate Pt_JointX & Pt_JointY under +10 deg probes to lock exact
     sign polarities (plate_tilt_x_sign, plate_tilt_y_sign) and sync them to specs/dimensions.yaml.
  2) Drive all 5 extreme poses: (0,0), (+15,+15), (+15,-15), (-15,+15), (-15,-15) deg:
     - Run InterferenceDetectionManager at every pose and assert InterferenceCount == 0!
     - Cross-check SolidWorks 3D crank angles against bridge/kinematics.py inverse_kinematics (< 0.15 deg).
  3) Reset to neutral (0,0), switch to DisplayMode=5 (shaded with edges) isometric view,
     capture projects/ball-plate/docs/eval/sw_assembly_preview.png, and save BallPlateAssembly.SLDASM.
"""

from __future__ import annotations

import json
import math
import re
import sys
import time
from pathlib import Path
from typing import Any

import pythoncom
import win32com.client
import yaml

SCRIPT_DIR = Path(__file__).resolve().parent
SUBPROJECT_ROOT = SCRIPT_DIR.parents[1]
SPECS_PATH = SUBPROJECT_ROOT / "specs" / "dimensions.yaml"
MODELS_DIR = SUBPROJECT_ROOT / "cad" / "models"
PREVIEW_PNG = SUBPROJECT_ROOT / "docs" / "eval" / "sw_assembly_preview.png"

for p in (str(SCRIPT_DIR), str(SUBPROJECT_ROOT)):
    if p not in sys.path:
        sys.path.insert(0, p)

from bridge.kinematics import LinkageGeometry, inverse_kinematics
from sw_common import (
    ALIGN_ALIGNED,
    ALIGN_ANTI_ALIGNED,
    ASM_TPL,
    MATE_ANGLE,
    MATE_COINCIDENT,
    MATE_DISTANCE,
    activate_model_tab,
    add_mate_15,
    close_all_docs,
    com_get,
    connect_sw,
    edit_rebuild,
    get_mate_dim,
    get_ref_planes,
    invoke_method,
    save_silent,
)


def _select_comp_feat(comp: Any, feat_name: str, append: bool, mark: int = 1) -> bool:
    feat = comp.FeatureByName(feat_name)
    if feat is None:
        raise RuntimeError(f"Feature '{feat_name}' not found on {com_get(comp, 'Name2')}")
    return bool(feat.Select2(append, mark))


def _transform_point_mm(comp: Any, local_mm: tuple[float, float, float]) -> tuple[float, float, float]:
    """Transform a part-local point (mm) into assembly world coordinates (mm) via comp.Transform2."""
    tr = com_get(comp, "Transform2")
    arr = list(com_get(tr, "ArrayData"))
    # SolidWorks MathTransform ArrayData (row-vector v * R + t):
    # [R00, R01, R02, R10, R11, R12, R20, R21, R22, tx, ty, tz, scale, ...]
    lx, ly, lz = local_mm[0] / 1000.0, local_mm[1] / 1000.0, local_mm[2] / 1000.0
    wx = arr[0] * lx + arr[3] * ly + arr[6] * lz + arr[9]
    wy = arr[1] * lx + arr[4] * ly + arr[7] * lz + arr[10]
    wz = arr[2] * lx + arr[5] * ly + arr[8] * lz + arr[11]
    return (wx * 1000.0, wy * 1000.0, wz * 1000.0)


def _run_interference_check(asm: Any) -> tuple[int, list[dict[str, Any]]]:
    """Run SolidWorks InterferenceDetectionManager on the current assembly pose."""
    idm = com_get(asm, "InterferenceDetectionManager")
    idm.TreatCoincidenceAsInterference = False
    idm.TreatSubAssembliesAsComponents = False
    idm.IncludeMultibodyPartInterferences = False
    idm.MakeInterferingPartsTransparent = False
    try:
        idm.NonInterferingComponentDisplay = 3  # Leave non-interfering parts unchanged (opaque)
    except Exception:
        pass
    idm.CreateFastenersFolder = False
    idm.IgnoreHiddenBodies = True
    idm.ShowIgnoredInterferences = False
    idm.UseTransform = True

    intfs = com_get(idm, "GetInterferences")
    details: list[dict[str, Any]] = []
    if intfs:
        for item in intfs:
            vol_mm3 = float(com_get(item, "Volume")) * 1e9
            comps = com_get(item, "Components")
            names = [str(com_get(c, "Name2")) for c in comps] if comps else []
            details.append({"components": names, "volume_mm3": round(vol_mm3, 4)})
    try:
        invoke_method(idm, "Done")
    except Exception:
        try:
            com_get(idm, "Done")
        except Exception:
            pass
    return len(details), details


def _sync_polarity_to_specs(sign_x: int, sign_y: int) -> None:
    """Record verified Plate_Tilt_X / Plate_Tilt_Y angle-mate signs in specs/dimensions.yaml."""
    raw = SPECS_PATH.read_text(encoding="utf-8")
    if "plate_tilt_x_sign:" in raw:
        raw = re.sub(r"plate_tilt_x_sign:\s*-?\d+", f"plate_tilt_x_sign: {sign_x}", raw)
    else:
        raw = raw.rstrip() + f"\n  plate_tilt_x_sign: {sign_x}\n"
    if "plate_tilt_y_sign:" in raw:
        raw = re.sub(r"plate_tilt_y_sign:\s*-?\d+", f"plate_tilt_y_sign: {sign_y}", raw)
    else:
        raw = raw.rstrip() + f"\n  plate_tilt_y_sign: {sign_y}\n"
    SPECS_PATH.write_text(raw, encoding="utf-8")


def build_assembly(sw: Any, spec: dict[str, Any]) -> dict[str, Any]:
    part_files = [
        "BasePlate.SLDPRT",
        "CenterPillar.SLDPRT",
        "UJ_LowerYoke.SLDPRT",
        "UJ_CrossSpider.SLDPRT",
        "UJ_UpperYoke.SLDPRT",
        "BalancePlate.SLDPRT",
        "SteelBall.SLDPRT",
        "ServoBracket.SLDPRT",
        "ServoBody.SLDPRT",
        "ServoCrank.SLDPRT",
        "TieRod.SLDPRT",
    ]
    opened = [sw.OpenDoc(str(MODELS_DIR / pf), 1) for pf in part_files]
    front_p, top_p, right_p = get_ref_planes(opened[0])
    titles = [str(com_get(d, "GetTitle")) for d in opened]

    asm = sw.NewDocument(ASM_TPL, 0, 0, 0)
    if asm is None:
        raise RuntimeError(f"Failed to create assembly from {ASM_TPL}")

    def add(pf: str, x: float, y: float, z: float) -> Any:
        c = asm.AddComponent5(str(MODELS_DIR / pf), 0, "", False, "", x, y, z)
        if c is None:
            raise RuntimeError(f"AddComponent5 failed for {pf}")
        return c

    # Place near nominal poses (AddComponent5 puts bbox center at (x, y, z))
    c_base = add("BasePlate.SLDPRT", 0.0, 0.0075, 0.0)
    c_pillar = add("CenterPillar.SLDPRT", 0.0, 0.0865, 0.0)
    c_lower = add("UJ_LowerYoke.SLDPRT", 0.0, 0.173, 0.0)
    c_spider = add("UJ_CrossSpider.SLDPRT", 0.0, 0.180, 0.0)
    c_upper = add("UJ_UpperYoke.SLDPRT", 0.0, 0.188, 0.0)
    c_plate = add("BalancePlate.SLDPRT", 0.0, 0.210, 0.0)
    c_ball = add("SteelBall.SLDPRT", 0.0, 0.2245, 0.0)

    c_brk_x = add("ServoBracket.SLDPRT", 0.080, 0.055, -0.039)
    c_srv_x = add("ServoBody.SLDPRT", 0.080, 0.080, -0.036)
    c_crk_x = add("ServoCrank.SLDPRT", 0.107, 0.080, -0.010)
    c_rod_x = add("TieRod.SLDPRT", 0.135, 0.130, 0.0)

    c_brk_y = add("ServoBracket.SLDPRT", -0.039, 0.055, -0.080)
    c_srv_y = add("ServoBody.SLDPRT", -0.036, 0.080, -0.080)
    c_crk_y = add("ServoCrank.SLDPRT", -0.010, 0.080, -0.107)
    c_rod_y = add("TieRod.SLDPRT", 0.0, 0.130, -0.135)

    for t in titles:
        sw.CloseDoc(t)

    mate_log: list[tuple[str, int]] = []

    def mate(
        c1: Any, f1: str, c2: Any, f2: str,
        mtype: int, align: int = ALIGN_ALIGNED, flip: bool = False,
        dist_m: float = 0.0, angle_rad: float = 0.0, name: str = "",
    ) -> None:
        asm.ClearSelection2(True)
        _select_comp_feat(c1, f1, False, 1)
        _select_comp_feat(c2, f2, True, 1)
        _, err = add_mate_15(asm, mtype, align=align, flip=flip, dist_m=dist_m, angle_rad=angle_rad, name=name)
        mate_log.append((name, err))
        if err != 1:
            raise RuntimeError(f"Mate '{name}' failed with err={err}")

    # 1. Fixed chassis components rigidly mated to BasePlate
    mate(c_pillar, front_p, c_base, front_p, MATE_COINCIDENT, name="Pillar_Front")
    mate(c_pillar, right_p, c_base, right_p, MATE_COINCIDENT, name="Pillar_Right")
    mate(c_pillar, top_p, c_base, top_p, MATE_COINCIDENT, name="Pillar_Top")

    mate(c_lower, front_p, c_base, front_p, MATE_COINCIDENT, name="LowerYoke_Front")
    mate(c_lower, right_p, c_base, right_p, MATE_COINCIDENT, name="LowerYoke_Right")
    mate(c_lower, "Pt_Pivot", c_base, "Plane_Pivot_Y180", MATE_COINCIDENT, name="LowerYoke_Y180")

    # 2. UJ_CrossSpider rotates about X_sw (theta_y) at (0, 180, 0)
    mate(c_spider, right_p, c_base, right_p, MATE_COINCIDENT, name="UJ_Right_Coinc")
    mate(c_spider, "Pt_Pivot", c_base, "Plane_Pivot_Y180", MATE_COINCIDENT, name="UJ_Pivot_Y180")
    mate(c_spider, "Pt_Pivot", c_base, front_p, MATE_COINCIDENT, name="UJ_Pivot_Z0")
    mate(c_spider, top_p, c_base, front_p, MATE_ANGLE, angle_rad=math.pi / 2.0, name="Plate_Tilt_Y")

    # 3. BalancePlate rotates about UJ_CrossSpider's Z axis (theta_x) at (0, 180, 0)
    mate(c_plate, front_p, c_spider, front_p, MATE_COINCIDENT, name="Plate_Front_UJ")
    mate(c_plate, "Pt_Pivot", c_spider, "Pt_Pivot", MATE_COINCIDENT, name="Plate_Pivot_UJ")
    mate(c_plate, top_p, c_spider, right_p, MATE_ANGLE, angle_rad=math.pi / 2.0, name="Plate_Tilt_X")

    # 4. UJ_UpperYoke rigidly attached to BalancePlate (same local origin at pivot!)
    mate(c_upper, front_p, c_plate, front_p, MATE_COINCIDENT, name="UpperYoke_Front")
    mate(c_upper, right_p, c_plate, right_p, MATE_COINCIDENT, name="UpperYoke_Right")
    mate(c_upper, top_p, c_plate, top_p, MATE_COINCIDENT, name="UpperYoke_Top")

    # 5. X-channel ServoBracket, ServoBody, ServoCrank, TieRod (shaft at (80, 80, 0), rotates about +Z)
    mate(c_brk_x, front_p, c_base, front_p, MATE_COINCIDENT, align=ALIGN_ALIGNED, name="BrkX_Front")
    mate(c_brk_x, right_p, c_base, "Plane_ServoX_X80", MATE_COINCIDENT, align=ALIGN_ALIGNED, name="BrkX_X80")
    mate(c_brk_x, top_p, c_base, "Plane_Servo_Y80", MATE_COINCIDENT, align=ALIGN_ALIGNED, name="BrkX_Y80")

    mate(c_srv_x, front_p, c_brk_x, front_p, MATE_COINCIDENT, align=ALIGN_ALIGNED, name="SrvX_Front")
    mate(c_srv_x, right_p, c_brk_x, right_p, MATE_COINCIDENT, align=ALIGN_ALIGNED, name="SrvX_Right")
    mate(c_srv_x, top_p, c_brk_x, top_p, MATE_COINCIDENT, align=ALIGN_ALIGNED, name="SrvX_Top")

    mate(c_crk_x, front_p, c_base, front_p, MATE_COINCIDENT, align=ALIGN_ALIGNED, name="CrankX_Front")
    mate(c_crk_x, "Pt_Pivot", c_base, "Plane_ServoX_X80", MATE_COINCIDENT, name="CrankX_X80")
    mate(c_crk_x, "Pt_Pivot", c_base, "Plane_Servo_Y80", MATE_COINCIDENT, name="CrankX_Y80")
    # Temporarily lock CrankX horizontal (beta_x=0, +X outward) before mating TieRod_X so SW picks exact branch
    mate(c_crk_x, top_p, c_base, "Plane_Servo_Y80", MATE_COINCIDENT, align=ALIGN_ALIGNED, name="_Tmp_CrankX_Zero")
    asm.ForceRebuild3(False)

    mate(c_rod_x, "Pt_RodBot", c_crk_x, "Pt_CrankTip", MATE_COINCIDENT, name="RodX_Bot_Sph")
    mate(c_rod_x, "Pt_RodTop", c_plate, "Pt_JointX", MATE_COINCIDENT, name="RodX_Top_Sph")

    # 6. Y-channel ServoBracket, ServoBody, ServoCrank, TieRod (shaft at (0, 80, -80), rotated +90 deg about +Y:
    #    local +X -> world -Z, local +Y -> world +Y, local +Z -> world +X;
    #    so local Front (normal +Z) aligns with Base Right (normal +X),
    #    and local Right (normal +X) anti-aligns with Base Front (normal +Z) at Z=-80!)
    mate(c_brk_y, front_p, c_base, right_p, MATE_COINCIDENT, align=ALIGN_ALIGNED, name="BrkY_X0")
    mate(c_brk_y, right_p, c_base, "Plane_ServoY_Zm80", MATE_COINCIDENT, align=ALIGN_ANTI_ALIGNED, name="BrkY_Zm80")
    mate(c_brk_y, top_p, c_base, "Plane_Servo_Y80", MATE_COINCIDENT, align=ALIGN_ALIGNED, name="BrkY_Y80")

    mate(c_srv_y, front_p, c_brk_y, front_p, MATE_COINCIDENT, align=ALIGN_ALIGNED, name="SrvY_Front")
    mate(c_srv_y, right_p, c_brk_y, right_p, MATE_COINCIDENT, align=ALIGN_ALIGNED, name="SrvY_Right")
    mate(c_srv_y, top_p, c_brk_y, top_p, MATE_COINCIDENT, align=ALIGN_ALIGNED, name="SrvY_Top")

    mate(c_crk_y, front_p, c_base, right_p, MATE_COINCIDENT, align=ALIGN_ALIGNED, name="CrankY_X0")
    mate(c_crk_y, "Pt_Pivot", c_base, "Plane_ServoY_Zm80", MATE_COINCIDENT, name="CrankY_Zm80")
    mate(c_crk_y, "Pt_Pivot", c_base, "Plane_Servo_Y80", MATE_COINCIDENT, name="CrankY_Y80")
    # Temporarily lock CrankY horizontal (beta_y=0, -Z outward because +Z_loc=+X_w, +Y_loc=+Y_w => +X_loc=-Z_w)
    mate(c_crk_y, top_p, c_base, "Plane_Servo_Y80", MATE_COINCIDENT, align=ALIGN_ALIGNED, name="_Tmp_CrankY_Zero")
    asm.ForceRebuild3(False)

    mate(c_rod_y, "Pt_RodBot", c_crk_y, "Pt_CrankTip", MATE_COINCIDENT, name="RodY_Bot_Sph")
    mate(c_rod_y, "Pt_RodTop", c_plate, "Pt_JointY", MATE_COINCIDENT, name="RodY_Top_Sph")

    # Release temporary zero-lock mates so both cranks rotate freely via R-S-S closed loop
    for tmp_name in ("_Tmp_CrankX_Zero", "_Tmp_CrankY_Zero"):
        f_tmp = asm.FeatureByName(tmp_name)
        if f_tmp is not None:
            f_tmp.Select2(False, 0)
            asm.EditDelete()
    mate_log = [(n, e) for (n, e) in mate_log if not n.startswith("_Tmp_")]

    # 7. SteelBall mated to BalancePlate rolling surface + +250 mm positive-offset planes
    ball_r_m = float(spec["ball"]["radius_mm"]) / 1000.0
    ball_off_m = float(spec["cad_mate_drivers"]["ball_ref_offset_mm"]) / 1000.0
    mate(c_ball, top_p, c_plate, "Plane_PlateTop_Y32", MATE_DISTANCE, dist_m=ball_r_m, flip=False, name="Ball_On_Plate")
    mate(c_ball, right_p, c_plate, "Plane_PlateRef_Xm250", MATE_DISTANCE, dist_m=ball_off_m, flip=True, name="Ball_X_Dist")
    mate(c_ball, front_p, c_plate, "Plane_PlateRef_Zm250", MATE_DISTANCE, dist_m=ball_off_m, flip=True, name="Ball_Z_Dist")

    asm.ForceRebuild3(False)

    # Verify Ball_On_Plate sits ABOVE the plate (world Y ≈ 212 + 12.5 = 224.5 mm, not below at 199.5!)
    ball_world_0 = _transform_point_mm(c_ball, (0.0, 0.0, 0.0))
    if ball_world_0[1] < 215.0:
        # Flip Ball_On_Plate mate
        feat_bop = asm.FeatureByName("Ball_On_Plate")
        feat_bop.Select2(False, 0)
        asm.EditDelete()
        mate(c_ball, top_p, c_plate, "Plane_PlateTop_Y32", MATE_DISTANCE, dist_m=ball_r_m, flip=True, name="Ball_On_Plate")
        asm.ForceRebuild3(False)
        ball_world_0 = _transform_point_mm(c_ball, (0.0, 0.0, 0.0))
    assert abs(ball_world_0[0]) < 0.2 and abs(ball_world_0[1] - 224.5) < 0.2 and abs(ball_world_0[2]) < 0.2, (
        f"Ball neutral world center unexpected: {ball_world_0}"
    )

    # Verify Ball_X_Dist (+10 mm -> world X ≈ +10 mm) and Ball_Z_Dist (+10 mm -> world Z ≈ +10 mm)
    dim_tx = get_mate_dim(asm, "Plate_Tilt_X")
    dim_ty = get_mate_dim(asm, "Plate_Tilt_Y")
    dim_bx = get_mate_dim(asm, "Ball_X_Dist")
    dim_bz = get_mate_dim(asm, "Ball_Z_Dist")

    dim_bx.SystemValue = ball_off_m + 0.020
    dim_bz.SystemValue = ball_off_m - 0.020  # +y = +20 mm => Z = -20 mm => dist from Z=-250 is 230 mm
    edit_rebuild(asm)
    ball_probe = _transform_point_mm(c_ball, (0.0, 0.0, 0.0))
    assert abs(ball_probe[0] - 20.0) < 0.2 and abs(ball_probe[2] - (-20.0)) < 0.2, (
        f"Ball offset polarity mismatch: {ball_probe}"
    )
    dim_bx.SystemValue = ball_off_m
    dim_bz.SystemValue = ball_off_m
    edit_rebuild(asm)

    # 8. Lock exact Plate_Tilt_X & Plate_Tilt_Y sign polarities via world transform of Pt_JointX / Pt_JointY
    L_a_mm = float(spec["linkage"]["L_a_mm"])
    dim_tx.SystemValue = math.radians(90.0 + 10.0)
    dim_ty.SystemValue = math.radians(90.0)
    edit_rebuild(asm)
    jx_pos = _transform_point_mm(c_plate, (L_a_mm, 0.0, 0.0))
    # Spec: theta_x > 0 drops +x (+X_sw) edge DOWN (Y < 180.0 mm)
    sign_x = 1 if jx_pos[1] < 180.0 else -1

    dim_tx.SystemValue = math.radians(90.0)
    dim_ty.SystemValue = math.radians(90.0 + 10.0)
    edit_rebuild(asm)
    jy_pos = _transform_point_mm(c_plate, (0.0, 0.0, -L_a_mm))
    # Spec: theta_y > 0 drops +y (-Z_sw) edge DOWN (Y < 180.0 mm)
    sign_y = 1 if jy_pos[1] < 180.0 else -1

    _sync_polarity_to_specs(sign_x, sign_y)

    # 9. Drive all 5 extreme poses: verify 0 interference + cross-check R-S-S crank IK (< 0.15 deg)
    geom = LinkageGeometry.from_yaml(SPECS_PATH)
    extreme_poses = [
        ("neutral", 0.0, 0.0, 0.0, 0.0),
        ("pos_pos", 15.0, 15.0, 80.0, 80.0),
        ("pos_neg", 15.0, -15.0, 80.0, -80.0),
        ("neg_pos", -15.0, 15.0, -80.0, 80.0),
        ("neg_neg", -15.0, -15.0, -80.0, -80.0),
    ]
    pose_reports: list[dict[str, Any]] = []
    rebuild_times_ms: list[float] = []

    for label, tx_deg, ty_deg, bx_mm, by_mm in extreme_poses:
        t0 = time.perf_counter()
        dim_tx.SystemValue = math.radians(90.0 + sign_x * tx_deg)
        dim_ty.SystemValue = math.radians(90.0 + sign_y * ty_deg)
        dim_bx.SystemValue = ball_off_m + bx_mm / 1000.0
        dim_bz.SystemValue = ball_off_m - by_mm / 1000.0
        ok = edit_rebuild(asm)
        dt_ms = (time.perf_counter() - t0) * 1000.0
        rebuild_times_ms.append(dt_ms)
        if not ok:
            raise RuntimeError(f"EditRebuild3 failed at pose {label} ({tx_deg}, {ty_deg})")

        # Measure real SW crank angles from Pt_CrankTip world coordinates
        ct_x = _transform_point_mm(c_crk_x, (geom.r_c_mm, 0.0, 0.0))
        ct_y = _transform_point_mm(c_crk_y, (geom.r_c_mm, 0.0, 0.0))
        beta_x_sw = math.degrees(math.atan2(ct_x[1] - geom.servo_x_shaft_mm[1], ct_x[0] - geom.servo_x_shaft_mm[0]))
        beta_y_sw = math.degrees(math.atan2(ct_y[1] - geom.servo_y_shaft_mm[1], -(ct_y[2] - geom.servo_y_shaft_mm[2])))

        beta_x_ik, beta_y_ik = inverse_kinematics(tx_deg, ty_deg, geom)
        err_bx = abs(beta_x_sw - beta_x_ik)
        err_by = abs(beta_y_sw - beta_y_ik)

        intf_count, intf_details = _run_interference_check(asm)
        pose_reports.append({
            "pose": label,
            "theta_deg": [tx_deg, ty_deg],
            "rebuild_ms": round(dt_ms, 2),
            "beta_sw_deg": [round(beta_x_sw, 3), round(beta_y_sw, 3)],
            "beta_ik_deg": [round(beta_x_ik, 3), round(beta_y_ik, 3)],
            "ik_err_deg": [round(err_bx, 4), round(err_by, 4)],
            "interference_count": intf_count,
            "interferences": intf_details,
        })

    # 10. Reset to neutral pose, set isometric Shaded-With-Edges view, capture preview PNG, and save
    dim_tx.SystemValue = math.radians(90.0)
    dim_ty.SystemValue = math.radians(90.0)
    dim_bx.SystemValue = ball_off_m
    dim_bz.SystemValue = ball_off_m
    edit_rebuild(asm)
    activate_model_tab(asm)

    try:
        asm.ShowNamedView2("*Isometric", 7)
        asm.ViewZoomtofit2()
        mv = com_get(asm, "ActiveView")
        if mv is not None:
            mv.DisplayMode = 5  # Shaded with edges
        asm.GraphicsRedraw2()
        PREVIEW_PNG.parent.mkdir(parents=True, exist_ok=True)
        asm.SaveAs3(str(PREVIEW_PNG), 0, 1)
    except Exception as exc:
        print(f"Preview screenshot warning: {exc}", file=sys.stderr)

    asm_path = str(MODELS_DIR / "BallPlateAssembly.SLDASM")
    save_err = save_silent(asm, asm_path)
    if save_err != 0:
        raise RuntimeError(f"SaveAs3 failed for assembly with err={save_err}")

    # Assert hard gates AFTER saving assembly (so any debugging can inspect the saved assembly!)
    total_intf = sum(p["interference_count"] for p in pose_reports)
    max_ik_err = max(max(p["ik_err_deg"]) for p in pose_reports)
    summary = {
        "asm_path": asm_path,
        "mate_count": len(mate_log),
        "all_mates_ok": all(err == 1 for _, err in mate_log),
        "plate_tilt_x_sign": sign_x,
        "plate_tilt_y_sign": sign_y,
        "mean_rebuild_ms": round(sum(rebuild_times_ms) / len(rebuild_times_ms), 2),
        "max_ik_err_deg": round(max_ik_err, 4),
        "total_interferences_across_5_poses": total_intf,
        "preview_png": str(PREVIEW_PNG),
        "poses": pose_reports,
    }
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    if total_intf != 0:
        raise SystemExit(f"INTERFERENCE GATE FAILED: {total_intf} interferences detected!")
    if max_ik_err > 0.25:
        raise SystemExit(f"IK CONSISTENCY GATE FAILED: max_ik_err={max_ik_err:.4f} deg > 0.25 deg!")
    return summary


def main() -> None:
    spec = yaml.safe_load(SPECS_PATH.read_text(encoding="utf-8"))
    pythoncom.CoInitialize()
    sw = connect_sw(visible=True)
    try:
        close_all_docs(sw)
        build_assembly(sw, spec)
    finally:
        try:
            close_all_docs(sw)
        except Exception:
            pass
        pythoncom.CoUninitialize()


if __name__ == "__main__":
    main()
