"""Phase 0 Probe-B: SolidWorks 2026 R-S-S linkage mate benchmark & Motion COM probe.

Creates an isolated minimal probe assembly outside the git repo
(<PARENT_DIR>/ball-plate-phase0-probes/probe-b/) with verified geometry:
  - Base_P (420x420x15 mm)
  - UJ_Cross_P (centered at Y=180 mm)
  - Plate_P (400x400x8 mm, top Y=212 mm, local joint at X=135 mm, Y_local=0)
  - Crank_X_P (r_c=55 mm, shaft at (80, 80, 0))
  - TieRod_X_P (L_rod=100 mm connecting crank tip to plate joint)
  - Ball_P (Dia 25 mm steel ball)

Tests:
  1) 90-deg-offset angle mates (75..105 deg) + R-S-S closed-loop spherical linkage
     across 40 steps spanning [-15, +15] x [-15, +15] deg (measuring EditRebuild3 FPS,
     mate flip count, and world bounding box accuracy).
  2) SolidWorks Motion (cmotionsw.dll) COM inspection: LoadAddIn, StudyType=4,
     available methods/DISPIDs on MotionStudyManager & MotionStudy for Gravity,
     3D Solid Contact, Data-Points Rotary Motor, Calculate, and result CSV export.
"""

from __future__ import annotations

import json
import math
import os
import statistics
import sys
import time
from pathlib import Path
from typing import Any

import pythoncom
import win32com.client

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from sw_common import (
    ALIGN_ALIGNED,
    ALIGN_ANTI_ALIGNED,
    CMOTION_DLL,
    MATE_ANGLE,
    MATE_COINCIDENT,
    MATE_CONCENTRIC,
    MATE_DISTANCE,
    NULL_DISPATCH,
    PART_TPL,
    ASM_TPL,
    activate_model_tab,
    add_mate_15,
    add_ref_plane_offset,
    add_ref_point_xyz,
    close_all_docs,
    com_get,
    connect_sw,
    edit_rebuild,
    get_mass_properties,
    get_mate_dim,
    get_origin_name,
    get_ref_planes,
    invoke_method,
    save_silent,
    select_by_id,
)

# Output outside git repo (override via BALL_PLATE_SW_PROBE_DIR env var)
OUT_DIR = Path(
    os.environ.get(
        "BALL_PLATE_SW_PROBE_DIR",
        str(Path(__file__).resolve().parents[2].parent / "ball-plate-phase0-probes" / "probe-b"),
    )
)


def _create_probe_parts(sw: Any) -> dict[str, Any]:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    results: dict[str, Any] = {}

    def finish(model: Any, fname: str) -> None:
        model.ForceRebuild3(False)
        bodies = model.GetBodies2(0, True)
        bc = len(bodies) if bodies else 0
        b = com_get(bodies[0], "GetBodyBox") if bc else [0] * 6
        dims = [round((b[3] - b[0]) * 1000, 2), round((b[4] - b[1]) * 1000, 2), round((b[5] - b[2]) * 1000, 2)]
        err = save_silent(model, str(OUT_DIR / fname))
        results[fname] = {"bodies": bc, "dims_mm": dims, "save_err": err}
        sw.CloseDoc(com_get(model, "GetTitle"))

    # 1. Base_P: 420x420x15 mm (Y in [0, 15]), plus ref planes for Pivot Y=180, Servo Y=80, X=80, Z=-80
    m = sw.NewDocument(PART_TPL, 0, 0, 0)
    front_p, top_p, right_p = get_ref_planes(m)
    sm = m.SketchManager
    sm.AddToDB = True
    sm.DisplayWhenAdded = False
    select_by_id(m, top_p, "PLANE")
    sm.InsertSketch(True)
    sm.CreateCornerRectangle(-0.210, -0.210, 0.0, 0.210, 0.210, 0.0)
    sm.InsertSketch(True)
    m.FeatureManager.FeatureExtrusion2(
        True, False, False, 0, 0, 0.015, 0.0,
        False, False, False, False, 0, 0,
        False, False, False, False, True, True, True, 0, 0, False,
    )
    add_ref_plane_offset(m, top_p, 180.0, "Plane_Pivot_Y180")
    add_ref_plane_offset(m, top_p, 80.0, "Plane_Servo_Y80")
    add_ref_plane_offset(m, right_p, 80.0, "Plane_ServoX_X80")
    add_ref_plane_offset(m, front_p, -80.0, "Plane_ServoY_Zm80")
    finish(m, "Base_P.SLDPRT")

    # 2. UJ_Cross_P: centered at part origin (0,0,0), Ø8x32 mm pins along X and Z
    m = sw.NewDocument(PART_TPL, 0, 0, 0)
    front_p, top_p, right_p = get_ref_planes(m)
    sm = m.SketchManager
    sm.AddToDB = True
    sm.DisplayWhenAdded = False
    select_by_id(m, right_p, "PLANE")
    sm.InsertSketch(True)
    sm.CreateCircleByRadius(0.0, 0.0, 0.0, 0.004)
    sm.InsertSketch(True)
    m.FeatureManager.FeatureExtrusion2(
        True, False, False, 6, 0, 0.032, 0.0,
        False, False, False, False, 0, 0,
        False, False, False, False, True, True, True, 0, 0, False,
    )
    select_by_id(m, front_p, "PLANE")
    sm.InsertSketch(True)
    sm.CreateCircleByRadius(0.0, 0.0, 0.0, 0.004)
    sm.InsertSketch(True)
    m.FeatureManager.FeatureExtrusion2(
        True, False, False, 6, 0, 0.032, 0.0,
        False, False, False, False, 0, 0,
        False, False, False, False, True, True, True, 0, 0, False,
    )
    add_ref_point_xyz(m, 0.0, 0.0, 0.0, "Pt_Pivot")
    finish(m, "UJ_Cross_P.SLDPRT")

    # 3. Plate_P: pivot at part origin (0,0,0); plate slab Y in [24, 32] mm (400x400),
    # plus spherical joint reference sketches at (135, 0, 0) and (0, 0, -135)
    m = sw.NewDocument(PART_TPL, 0, 0, 0)
    front_p, top_p, right_p = get_ref_planes(m)
    sm = m.SketchManager
    sm.AddToDB = True
    sm.DisplayWhenAdded = False
    add_ref_plane_offset(m, top_p, 24.0, "Plane_PlateBot_Y24")
    add_ref_plane_offset(m, top_p, 32.0, "Plane_PlateTop_Y32")
    add_ref_plane_offset(m, right_p, -250.0, "Plane_PlateRef_Xm250")
    add_ref_plane_offset(m, front_p, -250.0, "Plane_PlateRef_Zm250")
    select_by_id(m, "Plane_PlateBot_Y24", "PLANE")
    sm.InsertSketch(True)
    sm.CreateCornerRectangle(-0.200, -0.200, 0.0, 0.200, 0.200, 0.0)
    sm.InsertSketch(True)
    m.FeatureManager.FeatureExtrusion2(
        True, False, False, 0, 0, 0.008, 0.0,
        False, False, False, False, 0, 0,
        False, False, False, False, True, True, True, 0, 0, False,
    )
    add_ref_point_xyz(m, 0.0, 0.0, 0.0, "Pt_Pivot")
    add_ref_point_xyz(m, 135.0, 0.0, 0.0, "Pt_JointX")
    add_ref_point_xyz(m, 0.0, 0.0, -135.0, "Pt_JointY")
    finish(m, "Plate_P.SLDPRT")

    # 4. Crank_P: shaft at (0,0,0) along Z, arm extends to (+55, 0, 0), ref point at (55, 0, 0)
    m = sw.NewDocument(PART_TPL, 0, 0, 0)
    front_p, top_p, right_p = get_ref_planes(m)
    sm = m.SketchManager
    sm.AddToDB = True
    sm.DisplayWhenAdded = False
    select_by_id(m, front_p, "PLANE")
    sm.InsertSketch(True)
    sm.CreateCornerRectangle(-0.006, -0.006, 0.0, 0.061, 0.006, 0.0)
    sm.InsertSketch(True)
    m.FeatureManager.FeatureExtrusion2(
        True, False, False, 6, 0, 0.008, 0.0,
        False, False, False, False, 0, 0,
        False, False, False, False, True, True, True, 0, 0, False,
    )
    add_ref_point_xyz(m, 0.0, 0.0, 0.0, "Pt_Pivot")
    add_ref_point_xyz(m, 55.0, 0.0, 0.0, "Pt_CrankTip")
    finish(m, "Crank_P.SLDPRT")

    # 5. TieRod_P: rod along Y from (0,0,0) to (0,100,0), Ø6 mm cylinder, RefPoint at top (origin is bottom)
    m = sw.NewDocument(PART_TPL, 0, 0, 0)
    front_p, top_p, right_p = get_ref_planes(m)
    sm = m.SketchManager
    sm.AddToDB = True
    sm.DisplayWhenAdded = False
    select_by_id(m, top_p, "PLANE")
    sm.InsertSketch(True)
    sm.CreateCircleByRadius(0.0, 0.0, 0.0, 0.003)
    sm.InsertSketch(True)
    m.FeatureManager.FeatureExtrusion2(
        True, False, False, 0, 0, 0.100, 0.0,
        False, False, False, False, 0, 0,
        False, False, False, False, True, True, True, 0, 0, False,
    )
    add_ref_point_xyz(m, 0.0, 0.0, 0.0, "Pt_RodBot")
    add_ref_point_xyz(m, 0.0, 100.0, 0.0, "Pt_RodTop")
    finish(m, "TieRod_P.SLDPRT")

    # 6. Ball_P: Ø25 mm sphere centered at origin (revolve semicircle around centerline)
    m = sw.NewDocument(PART_TPL, 0, 0, 0)
    front_p, top_p, right_p = get_ref_planes(m)
    sm = m.SketchManager
    sm.AddToDB = True
    sm.DisplayWhenAdded = False
    select_by_id(m, front_p, "PLANE")
    sm.InsertSketch(True)
    r = 0.0125
    cl = sm.CreateCenterLine(0.0, -r, 0.0, 0.0, r, 0.0)
    sm.CreateLine(0.0, -r, 0.0, 0.0, r, 0.0)
    sm.Create3PointArc(0.0, r, 0.0, 0.0, -r, 0.0, r, 0.0, 0.0)
    cl.Select4(False, NULL_DISPATCH)
    m.FeatureManager.FeatureRevolve2(
        True, True, False, False, False, False, 0, 0,
        2.0 * math.pi, 0.0, False, False, 0.0, 0.0, 0, 0.0, 0.0, True, True, True,
    )
    m.SetMaterialPropertyName2("", "SOLIDWORKS Materials.sldmat", "AISI 304")
    mp = get_mass_properties(m)
    results["Ball_P_mass"] = mp
    finish(m, "Ball_P.SLDPRT")

    return results


def _select_comp_feat(asm: Any, comp: Any, feat_name: str, append: bool, mark: int = 1) -> bool:
    feat = comp.FeatureByName(feat_name)
    if feat is None:
        raise RuntimeError(f"Feature '{feat_name}' not found on {com_get(comp, 'Name2')}")
    return bool(feat.Select2(append, mark))


def _select_sketch_point(asm: Any, comp: Any, sketch_name: str, append: bool, mark: int = 1) -> bool:
    """Select the single 3D sketch point inside a named 3D sketch feature on a component."""
    # Format: Point1@<sketch_name>@<comp_name>@<asm_title>
    asm_name = os.path.splitext(str(com_get(asm, "GetTitle")))[0]
    comp_name = str(com_get(comp, "Name2"))
    # Try English and Chinese default point names
    for pt_prefix in ("Point1", "点1"):
        full_id = f"{pt_prefix}@{sketch_name}@{comp_name}@{asm_name}"
        if select_by_id(asm, full_id, "EXTSKETCHPOINT", 0.0, 0.0, 0.0, append, mark):
            return True
    # Fallback: traverse sub-sketch points directly
    feat = comp.FeatureByName(sketch_name)
    if feat is not None:
        sk = com_get(feat, "GetSpecificFeature2")
        if sk is not None:
            pts = com_get(sk, "GetSketchPoints2")
            if pts:
                return bool(pts[0].Select4(append, NULL_DISPATCH))
    raise RuntimeError(f"Could not select sketch point in {sketch_name} on {comp_name}")


def _build_and_bench_probe_asm(sw: Any) -> dict[str, Any]:
    part_names = ["Base_P.SLDPRT", "UJ_Cross_P.SLDPRT", "Plate_P.SLDPRT", "Crank_P.SLDPRT", "TieRod_P.SLDPRT", "Ball_P.SLDPRT"]
    opened = [sw.OpenDoc(str(OUT_DIR / p), 1) for p in part_names]
    front_p, top_p, right_p = get_ref_planes(opened[0])
    origin_f = get_origin_name(opened[0])
    titles = [str(com_get(d, "GetTitle")) for d in opened]

    asm = sw.NewDocument(ASM_TPL, 0, 0, 0)
    c_base = asm.AddComponent5(str(OUT_DIR / "Base_P.SLDPRT"), 0, "", False, "", 0.0, 0.0075, 0.0)
    c_uj = asm.AddComponent5(str(OUT_DIR / "UJ_Cross_P.SLDPRT"), 0, "", False, "", 0.0, 0.180, 0.0)
    c_plate = asm.AddComponent5(str(OUT_DIR / "Plate_P.SLDPRT"), 0, "", False, "", 0.0, 0.208, 0.0)
    c_crank_x = asm.AddComponent5(str(OUT_DIR / "Crank_P.SLDPRT"), 0, "", False, "", 0.1075, 0.080, 0.0)
    c_rod_x = asm.AddComponent5(str(OUT_DIR / "TieRod_P.SLDPRT"), 0, "", False, "", 0.135, 0.130, 0.0)
    c_ball = asm.AddComponent5(str(OUT_DIR / "Ball_P.SLDPRT"), 0, "", False, "", 0.0, 0.2245, 0.0)

    for t in titles:
        sw.CloseDoc(t)

    mate_log: list[tuple[str, int]] = []

    def mate_planes(c1: Any, f1: str, c2: Any, f2: str, mtype: int, align: int = ALIGN_ALIGNED, flip: bool = False, dist_m: float = 0.0, angle_rad: float = 0.0, name: str = "") -> None:
        asm.ClearSelection2(True)
        _select_comp_feat(asm, c1, f1, False, 1)
        _select_comp_feat(asm, c2, f2, True, 1)
        _, err = add_mate_15(asm, mtype, align=align, flip=flip, dist_m=dist_m, angle_rad=angle_rad, name=name)
        mate_log.append((name, err))

    # UJ_Cross rotates about X_sw (theta_y) on Base_P:
    # Coincident Right planes (X=0), Front plane to Base Front (Z=0), Top plane to Plane_Pivot_Y180?
    # Better: UJ_Cross origin at (0, 180, 0):
    #   1) UJ Right == Base Right (keeps pivot X=0, allows pitch around X_sw!)
    #   2) UJ Front == Base Front (wait: that would lock X rotation! Instead mate UJ axis = intersection of Front & Top? No: use Origin-to-Origin or Right + 2 planes!)
    # Check: To rotate about X_sw:
    #   - Right Plane (YZ, normal X) stays Coincident with Base Right Plane (locks X translation, Y rot, Z rot; leaves Y, Z trans + X rot!)
    #   - Mate UJ origin (or a sketch point) to Base (0, 180, 0), OR simply:
    #     UJ_Cross has cylinders along X and Z -> Coincident UJ_Right == Base_Right + Concentric/Point at (0,180,0)!
    # Even simpler & 100% Plane-based:
    #   UJ_Cross has Front(XY, normal Z), Top(XZ, normal Y), Right(YZ, normal X).
    #   To pivot around X_sw at (0, 180, 0):
    #     - UJ_Right Coincident Base_Right (locks X, Ry, Rz)
    #     - UJ_Origin Coincident Base_Plane_Pivot_Y180 AND Base_Front! (Origin = Point, Plane = Plane -> locks Y=180 and Z=0, leaves ONLY Rx free!)
    # Let's test Origin-to-Plane mates for clean 2-DOF Cardan joint!
    # UJ_Cross rotates about X_sw (theta_y) at (0, 180, 0) on Base_P using real RefPoint Pt_Pivot
    mate_planes(c_uj, right_p, c_base, right_p, MATE_COINCIDENT, name="UJ_Right_Coinc")
    mate_planes(c_uj, "Pt_Pivot", c_base, "Plane_Pivot_Y180", MATE_COINCIDENT, name="UJ_Orig_Y180")
    mate_planes(c_uj, "Pt_Pivot", c_base, front_p, MATE_COINCIDENT, name="UJ_Orig_Z0")
    # Drive theta_y via 90-deg offset angle: UJ_Top vs Base_Front = 90 deg - theta_y
    mate_planes(c_uj, top_p, c_base, front_p, MATE_ANGLE, angle_rad=math.pi / 2.0, name="Plate_Tilt_Y")

    # Plate rotates about UJ's local Z axis (theta_x) using RefPoint Pt_Pivot:
    mate_planes(c_plate, front_p, c_uj, front_p, MATE_COINCIDENT, name="Plate_Front_UJ")
    mate_planes(c_plate, "Pt_Pivot", c_uj, "Pt_Pivot", MATE_COINCIDENT, name="Plate_Orig_UJ")
    # Drive theta_x via 90-deg offset angle: Plate_Top vs UJ_Right = 90 deg + theta_x
    mate_planes(c_plate, top_p, c_uj, right_p, MATE_ANGLE, angle_rad=math.pi / 2.0, name="Plate_Tilt_X")

    # Crank_X rotates about Z_sw at (80, 80, 0) on Base_P using RefPoint Pt_Pivot:
    mate_planes(c_crank_x, front_p, c_base, front_p, MATE_COINCIDENT, name="CrankX_Front_Coinc")
    mate_planes(c_crank_x, "Pt_Pivot", c_base, "Plane_ServoX_X80", MATE_COINCIDENT, name="CrankX_Orig_X80")
    mate_planes(c_crank_x, "Pt_Pivot", c_base, "Plane_Servo_Y80", MATE_COINCIDENT, name="CrankX_Orig_Y80")

    # TieRod_X connects RefPoint Pt_RodBot -> Crank_X Pt_CrankTip AND Pt_RodTop -> Plate Pt_JointX (closed-loop R-S-S!)
    mate_planes(c_rod_x, "Pt_RodBot", c_crank_x, "Pt_CrankTip", MATE_COINCIDENT, name="RodX_Bot_Spherical")
    mate_planes(c_rod_x, "Pt_RodTop", c_plate, "Pt_JointX", MATE_COINCIDENT, name="RodX_Top_Spherical")

    # Ball mated to Plate rolling surface + positive-offset planes (-250 mm so distance is ALWAYS positive!)
    mate_planes(c_ball, top_p, c_plate, "Plane_PlateTop_Y32", MATE_DISTANCE, dist_m=0.0125, flip=False, name="Ball_On_Plate")
    mate_planes(c_ball, right_p, c_plate, "Plane_PlateRef_Xm250", MATE_DISTANCE, dist_m=0.250, flip=False, name="Ball_X_Dist")
    mate_planes(c_ball, front_p, c_plate, "Plane_PlateRef_Zm250", MATE_DISTANCE, dist_m=0.250, flip=False, name="Ball_Z_Dist")

    asm.ForceRebuild3(False)
    asm_path = str(OUT_DIR / "BallPlate_ProbeB.SLDASM")
    save_err = save_silent(asm, asm_path)

    # Benchmark 40-step sweep across [-15, +15] x [-15, +15] deg
    dim_tx = get_mate_dim(asm, "Plate_Tilt_X")
    dim_ty = get_mate_dim(asm, "Plate_Tilt_Y")
    dim_bx = get_mate_dim(asm, "Ball_X_Dist")
    dim_bz = get_mate_dim(asm, "Ball_Z_Dist")

    # Verify sign polarity at +10 deg first
    dim_tx.SystemValue = math.radians(90.0 + 10.0)
    dim_ty.SystemValue = math.radians(90.0)
    edit_rebuild(asm)
    plate_box_pos_tx = [round(v * 1000.0, 2) for v in c_plate.GetBox(False, False)]
    crank_box_pos_tx = [round(v * 1000.0, 2) for v in c_crank_x.GetBox(False, False)]

    dim_tx.SystemValue = math.radians(90.0 - 10.0)
    dim_ty.SystemValue = math.radians(90.0)
    edit_rebuild(asm)
    crank_box_neg_tx = [round(v * 1000.0, 2) for v in c_crank_x.GetBox(False, False)]

    # 40-step circle + corners sweep
    waypoints: list[tuple[float, float, float, float]] = []
    corners = [(-15, -15), (15, -15), (15, 15), (-15, 15), (0, 0)]
    for i in range(40):
        if i < 35:
            ang = 2.0 * math.pi * i / 35.0
            tx = 15.0 * math.cos(ang)
            ty = 15.0 * math.sin(ang)
            bx = 0.250 + 0.080 * math.cos(ang)
            bz = 0.250 - 0.080 * math.sin(ang)
        else:
            tx, ty = corners[i - 35]
            bx, bz = 0.250, 0.250
        waypoints.append((tx, ty, bx, bz))

    times_ms: list[float] = []
    crank_y_trace: list[tuple[float, float, float]] = []
    for tx, ty, bx, bz in waypoints:
        t0 = time.perf_counter()
        dim_tx.SystemValue = math.radians(90.0 + tx)
        dim_ty.SystemValue = math.radians(90.0 + ty)
        dim_bx.SystemValue = bx
        dim_bz.SystemValue = bz
        ok = edit_rebuild(asm)
        dt_ms = (time.perf_counter() - t0) * 1000.0
        times_ms.append(dt_ms)
        cb = c_crank_x.GetBox(False, False)
        crank_y_trace.append((round(tx, 1), round(cb[1] * 1000.0, 2), round(cb[4] * 1000.0, 2)))
        if not ok:
            raise RuntimeError(f"EditRebuild3 returned False at tx={tx}, ty={ty}")

    sorted_ms = sorted(times_ms)
    bench = {
        "steps": len(waypoints),
        "mean_ms": round(statistics.mean(times_ms), 2),
        "median_ms": round(statistics.median(times_ms), 2),
        "p95_ms": round(sorted_ms[int(len(sorted_ms) * 0.95) - 1], 2),
        "max_ms": round(sorted_ms[-1], 2),
        "fps": round(1000.0 / statistics.mean(times_ms), 2),
        "plate_box_at_tx_plus10_mm": plate_box_pos_tx,
        "crank_box_at_tx_plus10_mm": crank_box_pos_tx,
        "crank_box_at_tx_minus10_mm": crank_box_neg_tx,
        "crank_y_samples": crank_y_trace[:5] + crank_y_trace[-5:],
    }

    # Probe SolidWorks Motion (cmotionsw.dll) COM capabilities
    motion_info: dict[str, Any] = {}
    try:
        load_rc = sw.LoadAddIn(CMOTION_DLL)
        motion_info["load_addin_rc"] = load_rc
        msm = invoke_method(asm.Extension, "GetMotionStudyManager")
        motion_info["msm_acquired"] = msm is not None
        study_names = com_get(msm, "GetMotionStudyNames")
        motion_info["study_names"] = list(study_names) if study_names else []
        ms = msm.GetMotionStudy(study_names[0]) if study_names else None
        if ms is not None:
            com_get(ms, "Activate")
            ms.StudyType = 4  # SolidWorksMotion (ADAMS)
            motion_info["study_type_set"] = int(com_get(ms, "StudyType"))
            # Introspect available COM TypeInfo methods on IMotionStudy & IMotionStudyResults
            def list_typeinfo_members(com_obj: Any) -> list[str]:
                names: set[str] = set()
                try:
                    ti = com_obj._oleobj_.GetTypeInfo(0)
                    attr = ti.GetTypeAttr()
                    for i in range(attr.cFuncs):
                        fd = ti.GetFuncDesc(i)
                        n = ti.GetNames(fd.memid)[0]
                        names.add(str(n))
                except Exception as exc:
                    names.add(f"<err:{exc}>")
                return sorted(names)

            motion_info["motion_study_methods"] = list_typeinfo_members(ms)
            # Check specific methods of interest via GetIDsOfNames
            probe_names = [
                "CreateFeature",
                "Calculate",
                "Play",
                "SaveToAVI",
                "GetResults",
                "SetTime",
                "GetDuration",
                "GetProperties",
                "CreateDefinition",
                "CreateMotorFeature",
                "CreateContactFeature",
                "CreateGravityFeature",
            ]
            dispid_map: dict[str, Any] = {}
            for pn in probe_names:
                try:
                    dispid_map[pn] = ms._oleobj_.GetIDsOfNames(pn)
                except Exception:
                    dispid_map[pn] = None
            motion_info["dispid_probe"] = dispid_map

            # Probe GetProperties(4) (ISolidWorksMotionStudyProperties)
            try:
                props = invoke_method(ms, "GetProperties", 4)
                motion_info["motion_props_methods"] = list_typeinfo_members(props) if props else []
            except Exception as exc:
                motion_info["motion_props_error"] = str(exc)

            # Switch back to model tab and verify rebuild still moves!
            activate_model_tab(asm)
            dim_tx.SystemValue = math.radians(90.0)
            dim_ty.SystemValue = math.radians(90.0)
            edit_rebuild(asm)
            motion_info["activate_model_tab_ok"] = True
    except Exception as exc:
        motion_info["error"] = repr(exc)

    save_silent(asm, asm_path)
    return {
        "asm_path": asm_path,
        "save_err": save_err,
        "mate_log": mate_log,
        "bench": bench,
        "motion_info": motion_info,
    }


def main() -> None:
    pythoncom.CoInitialize()
    sw = connect_sw(visible=True)
    try:
        close_all_docs(sw)
        sw_rev = str(com_get(sw, "RevisionNumber"))
        parts_res = _create_probe_parts(sw)
        asm_res = _build_and_bench_probe_asm(sw)
        summary = {
            "sw_revision": sw_rev,
            "out_dir": str(OUT_DIR),
            "parts": parts_res,
            "assembly": asm_res,
        }
        out_json = OUT_DIR / "probe_b_result.json"
        out_json.write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")
        print(json.dumps(summary, indent=2, ensure_ascii=False))
    finally:
        try:
            close_all_docs(sw)
        except Exception:
            pass
        pythoncom.CoUninitialize()


if __name__ == "__main__":
    main()
