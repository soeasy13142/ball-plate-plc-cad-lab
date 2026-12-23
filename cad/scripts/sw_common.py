"""Shared SolidWorks 2026 Python COM helpers for projects/ball-plate.

Encapsulates the verified pywin32 late-binding rules from solidworks-elevator-com:
- Explicit GB templates (gb_part.prtdot / gb_assembly.asmdot)
- Dynamic RefPlane discovery regardless of UI locale
- com_get() for zero-arg methods exposed as properties under late binding
- Full 15-argument AddMate5 with VT_BYREF | VT_I4 error output
- DISPATCH_METHOD invocation for GetMotionStudyManager, GetFirstDisplayDimension,
  and ModelViewManager.ActivateModelTab
- Silent save via SaveAs3(path, 0, 1)
"""

from __future__ import annotations

import os
from typing import Any

import pythoncom
import win32com.client

PART_TPL = r"C:\ProgramData\SOLIDWORKS\SOLIDWORKS 2026\templates\gb_part.prtdot"
ASM_TPL = r"C:\ProgramData\SOLIDWORKS\SOLIDWORKS 2026\templates\gb_assembly.asmdot"
CMOTION_DLL = r"C:\Program Files\SOLIDWORKS Corp\SOLIDWORKS\cmotionsw.dll"
NULL_DISPATCH = win32com.client.VARIANT(pythoncom.VT_DISPATCH, None)

# Common swMateType_e constants
MATE_COINCIDENT = 0
MATE_CONCENTRIC = 1
MATE_PERPENDICULAR = 2
MATE_PARALLEL = 3
MATE_TANGENT = 4
MATE_DISTANCE = 5
MATE_ANGLE = 6

# Common swMateAlign_e constants
ALIGN_ALIGNED = 0
ALIGN_ANTI_ALIGNED = 1
ALIGN_CLOSEST = 2


def com_get(obj: Any, attr: str) -> Any:
    """Safely read a late-bound COM member that may be property or zero-arg method.

    Note: pywin32 CDispatch objects define __call__ for DISPID_VALUE, so never
    call a returned COM object (has _oleobj_).
    """
    val = getattr(obj, attr)
    if callable(val) and not hasattr(val, "_oleobj_"):
        return val()
    return val


def invoke_method(obj: Any, method_name: str, *args: Any) -> Any:
    """Invoke a COM method explicitly with DISPATCH_METHOD (bypasses pywin32 prop confusion)."""
    dispid = obj._oleobj_.GetIDsOfNames(method_name)
    res = obj._oleobj_.Invoke(dispid, 0, pythoncom.DISPATCH_METHOD, True, *args)
    if hasattr(res, "QueryInterface"):
        return win32com.client.Dispatch(res)
    return res


def connect_sw(visible: bool = True) -> Any:
    """Attach to running SolidWorks 2026 or launch a new COM instance."""
    sw = win32com.client.Dispatch("SldWorks.Application")
    sw.Visible = visible
    try:
        sw.UserControl = True
    except Exception:
        pass
    return sw


def close_all_docs(sw: Any) -> None:
    """Close all open documents in SolidWorks without saving."""
    while int(com_get(sw, "GetDocumentCount")) > 0:
        doc = sw.ActiveDoc
        if doc is None:
            break
        sw.CloseDoc(com_get(doc, "GetTitle"))


def get_ref_planes(model: Any) -> tuple[str, str, str]:
    """Return (Front, Top, Right) localized reference plane names."""
    planes: list[str] = []
    feat = com_get(model, "FirstFeature")
    while feat is not None:
        ftype = com_get(feat, "GetTypeName2")
        if ftype == "RefPlane":
            planes.append(str(com_get(feat, "Name")))
            if len(planes) == 3:
                break
        feat = com_get(feat, "GetNextFeature")
    if len(planes) < 3:
        raise RuntimeError(f"Expected 3 reference planes, found {planes}")
    return planes[0], planes[1], planes[2]


def get_origin_name(model: Any) -> str:
    """Return localized Origin feature name (e.g. '原点' or 'Origin')."""
    feat = com_get(model, "FirstFeature")
    while feat is not None:
        if com_get(feat, "GetTypeName2") == "OriginProfileFeature":
            return str(com_get(feat, "Name"))
        feat = com_get(feat, "GetNextFeature")
    raise RuntimeError("OriginProfileFeature not found")


def add_ref_plane_offset(
    model: Any, base_plane: str, offset_mm: float, name: str
) -> str:
    """Create a named RefPlane parallel to base_plane at signed offset_mm (+ or -).

    Returns the created plane's name (or base_plane if abs(offset_mm) < 1e-6).
    """
    if abs(offset_mm) < 1e-6:
        return base_plane
    model.ClearSelection2(True)
    select_by_id(model, base_plane, "PLANE", 0.0, 0.0, 0.0, False, 0)
    # swRefPlaneReferenceConstraint_Distance = 8, Flip = 256
    opt = 8 | (256 if offset_mm < 0.0 else 0)
    rp = model.FeatureManager.InsertRefPlane(opt, abs(offset_mm) / 1000.0, 0, 0, 0, 0)
    if rp is None:
        raise RuntimeError(f"InsertRefPlane failed for {name} ({offset_mm} mm)")
    rp.Name = name
    return name


def add_ref_point_xyz(
    model: Any, x_mm: float, y_mm: float, z_mm: float, name: str
) -> str:
    """Create a named first-class RefPoint feature at exact part (x, y, z) mm.

    Constructed purely from RefPlanes -> RefAxis -> InsertReferencePoint(6),
    so assemblies can select it reliably via comp.FeatureByName(name).Select2().
    """
    front_p, top_p, right_p = get_ref_planes(model)
    # Right plane normal = +X, Top plane normal = +Y, Front plane normal = +Z
    px = add_ref_plane_offset(model, right_p, x_mm, f"_pX_{name}")
    py = add_ref_plane_offset(model, top_p, y_mm, f"_pY_{name}")
    pz = add_ref_plane_offset(model, front_p, z_mm, f"_pZ_{name}")

    model.ClearSelection2(True)
    select_by_id(model, px, "PLANE", 0.0, 0.0, 0.0, False, 0)
    select_by_id(model, pz, "PLANE", 0.0, 0.0, 0.0, True, 0)
    if not model.InsertAxis2(True):
        raise RuntimeError(f"InsertAxis2 failed for {name}")
    ax_feat = model.FeatureByPositionReverse(0)
    ax_name = f"_ax_{name}"
    ax_feat.Name = ax_name

    model.ClearSelection2(True)
    select_by_id(model, ax_name, "AXIS", 0.0, 0.0, 0.0, False, 0)
    select_by_id(model, py, "PLANE", 0.0, 0.0, 0.0, True, 0)
    ref = model.FeatureManager.InsertReferencePoint(6, 0, 0.0, 1)
    if not ref or ref[0] is None:
        raise RuntimeError(f"InsertReferencePoint(6) failed for {name}")
    ref[0].Name = name
    return name


def select_by_id(
    model: Any,
    name: str,
    obj_type: str,
    x: float = 0.0,
    y: float = 0.0,
    z: float = 0.0,
    append: bool = False,
    mark: int = 0,
) -> bool:
    """Wrapper around Extension.SelectByID2 with valid VT_DISPATCH None callout."""
    return bool(
        model.Extension.SelectByID2(
            name, obj_type, x, y, z, append, mark, NULL_DISPATCH, 0
        )
    )


def add_mate_15(
    asm: Any,
    mate_type: int,
    align: int = ALIGN_ALIGNED,
    flip: bool = False,
    dist_m: float = 0.0,
    angle_rad: float = 0.0,
    name: str | None = None,
) -> tuple[Any, int]:
    """Call AddMate5 with complete 15 arguments and VT_BYREF | VT_I4 error output.

    Returns (mate_feature, error_code) where error_code == 1 (swAddMateError_NoError).
    """
    err = win32com.client.VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    mate = asm.AddMate5(
        mate_type,
        align,
        flip,
        dist_m,
        dist_m,
        dist_m,
        1.0,
        1.0,
        angle_rad,
        angle_rad,
        angle_rad,
        False,
        False,
        0,
        err,
    )
    err_val = int(err.value)
    if mate is not None and name:
        mate.Name = name
    return mate, err_val


def get_mate_dim(asm: Any, mate_name: str) -> Any:
    """Fetch the driving IDimension object for a named Distance/Angle mate."""
    feat = asm.FeatureByName(mate_name)
    if feat is None:
        raise RuntimeError(f"Mate feature not found: {mate_name}")
    try:
        dd = com_get(feat, "GetFirstDisplayDimension")
    except Exception:
        dd = invoke_method(feat, "GetFirstDisplayDimension")
    if dd is None:
        raise RuntimeError(f"No DisplayDimension on mate: {mate_name}")
    return dd.GetDimension2(0)


def edit_rebuild(asm: Any) -> bool:
    """Call EditRebuild3 safely under pywin32 late binding."""
    return bool(com_get(asm, "EditRebuild3"))


def activate_model_tab(asm: Any) -> None:
    """Switch active view back to Model tab (prevents Motion Study tab t=0 lock)."""
    mvm = asm.ModelViewManager
    invoke_method(mvm, "ActivateModelTab")


def save_silent(model: Any, path: str) -> int:
    """Save model silently via SaveAs3(path, 0, 1); returns 0 on success."""
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    return int(model.SaveAs3(os.path.abspath(path), 0, 1))


def get_mass_properties(model: Any) -> dict[str, float]:
    """Read verified mass (kg), volume (m^3), CoM (mm), and principal inertias (kg*mm^2)."""
    mp = None
    for mname in ("CreateMassProperty2", "CreateMassProperty"):
        try:
            mp = invoke_method(model.Extension, mname)
            if mp is not None:
                break
        except Exception:
            try:
                mp = com_get(model.Extension, mname)
                if mp is not None:
                    break
            except Exception:
                pass
    if mp is None:
        raise RuntimeError("Failed to create MassProperty object")
    try:
        invoke_method(mp, "Recalculate")
    except Exception:
        pass
    mass_kg = float(com_get(mp, "Mass"))
    vol_m3 = float(com_get(mp, "Volume"))
    com = com_get(mp, "CenterOfMass")
    # PrincipalMomentsOfInertia returns [Ixx, Iyy, Izz] in kg*m^2
    pmi = com_get(mp, "PrincipalMomentsOfInertia")
    res = {
        "mass_kg": mass_kg,
        "volume_m3": vol_m3,
        "com_x_mm": float(com[0]) * 1000.0,
        "com_y_mm": float(com[1]) * 1000.0,
        "com_z_mm": float(com[2]) * 1000.0,
        "I1_kg_mm2": float(pmi[0]) * 1e6,
        "I2_kg_mm2": float(pmi[1]) * 1e6,
        "I3_kg_mm2": float(pmi[2]) * 1e6,
    }
    del mp
    import gc
    gc.collect()
    return res
