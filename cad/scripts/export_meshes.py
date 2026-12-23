"""Task 6 Step 4: Export local .STL and Three.js-ready .glb meshes from SolidWorks 2026 parts.

Writes meshes into cad/exports/ (.glb tracked for out-of-the-box 60 FPS Web PBR 3D; .STL gitignored).
Follows verified SolidWorks 2026 COM best practices: activates each part document cleanly before SaveAs3,
exports binary STL (in meters, matching glTF 2.0 standard units), and packs each STL into a
valid PBR glTF 2.0 binary (.glb) file with authentic per-part material colors & metallic/roughness.
"""

from __future__ import annotations

import json
import struct
import sys
from pathlib import Path
from typing import Any

import numpy as np
import pythoncom

SCRIPT_DIR = Path(__file__).resolve().parent
SUBPROJECT_ROOT = SCRIPT_DIR.parents[1]
MODELS_DIR = SUBPROJECT_ROOT / "cad" / "models"
EXPORTS_DIR = SUBPROJECT_ROOT / "cad" / "exports"

if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from sw_common import PART_APPEARANCES, close_all_docs, com_get, connect_sw, save_silent

# Part list: (RGBA, metallic, roughness, exact part-local bbox_min_mm from build_parts.py)
# RGB channels are derived directly from sw_common.PART_APPEARANCES so SolidWorks and WebGL match.
# Shifting each STL so pos.min(axis=0) == bbox_min_mm/1000 guarantees exact part-origin
# alignment even when SolidWorks STL export translates geometry into the positive octant.
def _rgba(part_name: str) -> list[float]:
    r, g, b = PART_APPEARANCES[part_name][:3]
    return [r, g, b, 1.0]


PART_MATERIALS: dict[str, tuple[list[float], float, float, tuple[float, float, float]]] = {
    "BasePlate": (_rgba("BasePlate"), 0.45, 0.55, (-210.0, 0.0, -210.0)),
    "CenterPillar": (_rgba("CenterPillar"), 0.75, 0.30, (-34.0, 15.0, -34.0)),
    "UJ_LowerYoke": (_rgba("UJ_LowerYoke"), 0.75, 0.32, (-21.0, -22.0, -18.0)),
    "UJ_CrossSpider": (_rgba("UJ_CrossSpider"), 0.85, 0.25, (-16.0, -6.0, -16.0)),
    "UJ_UpperYoke": (_rgba("UJ_UpperYoke"), 0.75, 0.32, (-22.0, -6.5, -22.0)),
    "BalancePlate": (_rgba("BalancePlate"), 0.45, 0.45, (-208.0, 6.2, -208.0)),
    "SteelBall": (_rgba("SteelBall"), 0.75, 0.16, (-12.5, -12.5, -12.5)),
    "ServoBracket": (_rgba("ServoBracket"), 0.50, 0.50, (-26.0, -65.0, -62.0)),
    "ServoBody": (_rgba("ServoBody"), 0.35, 0.60, (-20.0, -20.0, -56.0)),
    "ServoCrank": (_rgba("ServoCrank"), 0.65, 0.32, (-10.0, -7.0, -14.0)),
    "TieRod": (_rgba("TieRod"), 0.85, 0.22, (-5.5, -5.5, -5.5)),
}


def _read_stl_triangles_m(stl_path: Path, unit_scale_to_m: float = 0.001) -> tuple[np.ndarray, np.ndarray]:
    """Parse binary or ASCII STL into (positions_f32 [N,3], normals_f32 [N,3]) in meters."""
    data = stl_path.read_bytes()
    if len(data) >= 84:
        tri_count = struct.unpack_from("<I", data, 80)[0]
        if 84 + tri_count * 50 == len(data):
            dtype = np.dtype([
                ("normal", "<f4", (3,)),
                ("v0", "<f4", (3,)),
                ("v1", "<f4", (3,)),
                ("v2", "<f4", (3,)),
                ("attr", "<u2"),
            ])
            arr = np.frombuffer(data, dtype=dtype, offset=84, count=tri_count)
            pos = np.empty((tri_count * 3, 3), dtype="<f4")
            nrm = np.empty((tri_count * 3, 3), dtype="<f4")
            pos[0::3] = arr["v0"]
            pos[1::3] = arr["v1"]
            pos[2::3] = arr["v2"]
            # Recompute clean unit normals
            e1 = pos[1::3] - pos[0::3]
            e2 = pos[2::3] - pos[0::3]
            cn = np.cross(e1, e2)
            lens = np.linalg.norm(cn, axis=1, keepdims=True)
            lens = np.where(lens < 1e-12, 1.0, lens)
            cn = (cn / lens).astype("<f4")
            nrm[0::3] = cn
            nrm[1::3] = cn
            nrm[2::3] = cn
            return (pos * np.float32(unit_scale_to_m)).astype("<f4"), nrm

    # ASCII STL fallback
    verts: list[list[float]] = []
    for line in data.decode("utf-8", errors="ignore").splitlines():
        s = line.strip()
        if s.startswith("vertex "):
            parts = s.split()
            verts.append([float(parts[1]), float(parts[2]), float(parts[3])])
    pos = (np.array(verts, dtype="<f4") * np.float32(unit_scale_to_m)).astype("<f4")
    nrm = np.zeros_like(pos)
    for i in range(0, len(pos) - 2, 3):
        v = np.cross(pos[i + 1] - pos[i], pos[i + 2] - pos[i])
        ln = float(np.linalg.norm(v))
        if ln > 1e-12:
            v = v / ln
        nrm[i : i + 3] = v
    return pos, nrm


def stl_to_glb(
    stl_path: Path,
    glb_path: Path,
    rgba: list[float],
    metallic: float,
    roughness: float,
    target_bbox_min_mm: tuple[float, float, float] | None = None,
) -> int:
    """Convert an STL mesh (SolidWorks mm output) into a self-contained glTF 2.0 .glb (meters)."""
    pos, nrm = _read_stl_triangles_m(stl_path, unit_scale_to_m=0.001)
    if len(pos) == 0:
        raise RuntimeError(f"Empty STL mesh: {stl_path}")
    if target_bbox_min_mm is not None:
        cur_min = pos.min(axis=0)
        tgt_min = np.array(target_bbox_min_mm, dtype="<f4") * np.float32(0.001)
        pos = (pos + (tgt_min - cur_min)).astype("<f4")

    pos_bytes = pos.tobytes()
    nrm_bytes = nrm.tobytes()
    bin_blob = pos_bytes + nrm_bytes
    while len(bin_blob) % 4 != 0:
        bin_blob += b"\x00"

    pmin = [float(v) for v in pos.min(axis=0)]
    pmax = [float(v) for v in pos.max(axis=0)]

    gltf = {
        "asset": {"version": "2.0", "generator": "ball-plate-cad-exporter"},
        "scene": 0,
        "scenes": [{"nodes": [0]}],
        "nodes": [{"mesh": 0, "name": stl_path.stem}],
        "materials": [{
            "name": f"{stl_path.stem}_Mat",
            "pbrMetallicRoughness": {
                "baseColorFactor": rgba,
                "metallicFactor": metallic,
                "roughnessFactor": roughness,
            },
            "doubleSided": False,
        }],
        "meshes": [{
            "name": stl_path.stem,
            "primitives": [{
                "attributes": {"POSITION": 0, "NORMAL": 1},
                "material": 0,
                "mode": 4,
            }],
        }],
        "buffers": [{"byteLength": len(bin_blob)}],
        "bufferViews": [
            {"buffer": 0, "byteOffset": 0, "byteLength": len(pos_bytes), "target": 34962},
            {"buffer": 0, "byteOffset": len(pos_bytes), "byteLength": len(nrm_bytes), "target": 34962},
        ],
        "accessors": [
            {
                "bufferView": 0,
                "componentType": 5126,
                "count": int(len(pos)),
                "type": "VEC3",
                "min": pmin,
                "max": pmax,
            },
            {
                "bufferView": 1,
                "componentType": 5126,
                "count": int(len(nrm)),
                "type": "VEC3",
            },
        ],
    }

    json_bytes = json.dumps(gltf, separators=(",", ":")).encode("utf-8")
    while len(json_bytes) % 4 != 0:
        json_bytes += b" "

    total_len = 12 + 8 + len(json_bytes) + 8 + len(bin_blob)
    header = struct.pack("<III", 0x46546C67, 2, total_len)
    chunk0 = struct.pack("<II", len(json_bytes), 0x4E4F534A) + json_bytes
    chunk1 = struct.pack("<II", len(bin_blob), 0x004E4942) + bin_blob
    glb_path.parent.mkdir(parents=True, exist_ok=True)
    glb_path.write_bytes(header + chunk0 + chunk1)
    return int(len(pos) // 3)


def export_all_meshes(sw: Any) -> dict[str, Any]:
    EXPORTS_DIR.mkdir(parents=True, exist_ok=True)
    # Ensure STL export uses binary format + millimeters + do-not-translate-to-positive!
    # swSTLBinaryFormat = 109 (bool), swSTLTranslateToPositive = 112 (bool) — set safely inside try
    try:
        sw.SetUserPreferenceToggle(109, True)   # Binary STL
        sw.SetUserPreferenceToggle(112, False)  # Preserve exact part origin coordinates!
    except Exception:
        pass

    summary: dict[str, Any] = {}
    for name, (rgba, metallic, roughness, bbox_min_mm) in PART_MATERIALS.items():
        part_path = MODELS_DIR / f"{name}.SLDPRT"
        if not part_path.exists():
            raise FileNotFoundError(f"Missing part: {part_path}")
        doc = sw.OpenDoc(str(part_path), 1)
        title = str(com_get(doc, "GetTitle"))
        sw.ActivateDoc(title)
        stl_path = EXPORTS_DIR / f"{name}.STL"
        glb_path = EXPORTS_DIR / f"{name}.glb"
        err = save_silent(doc, str(stl_path))
        sw.CloseDoc(title)
        if err != 0 or not stl_path.exists():
            raise RuntimeError(f"STL export failed for {name}: err={err}")
        tris = stl_to_glb(stl_path, glb_path, rgba, metallic, roughness, bbox_min_mm)
        summary[name] = {
            "stl_bytes": stl_path.stat().st_size,
            "glb_bytes": glb_path.stat().st_size,
            "triangles": tris,
        }

    # Also export assembled STL + GLB preview
    asm_path = MODELS_DIR / "BallPlateAssembly.SLDASM"
    if asm_path.exists():
        doc = sw.OpenDoc(str(asm_path), 2)
        title = str(com_get(doc, "GetTitle"))
        sw.ActivateDoc(title)
        asm_stl = EXPORTS_DIR / "BallPlateAssembly.STL"
        asm_glb = EXPORTS_DIR / "BallPlateAssembly.glb"
        err = save_silent(doc, str(asm_stl))
        sw.CloseDoc(title)
        if err == 0 and asm_stl.exists():
            tris = stl_to_glb(asm_stl, asm_glb, [0.7, 0.74, 0.8, 1.0], 0.6, 0.38)
            summary["BallPlateAssembly"] = {
                "stl_bytes": asm_stl.stat().st_size,
                "glb_bytes": asm_glb.stat().st_size,
                "triangles": tris,
            }
    return summary


def repack_existing_stls() -> dict[str, Any]:
    """Repack existing STL exports into origin-aligned PBR .glb files without launching SolidWorks."""
    summary: dict[str, Any] = {}
    for name, (rgba, metallic, roughness, bbox_min_mm) in PART_MATERIALS.items():
        stl_path = EXPORTS_DIR / f"{name}.STL"
        glb_path = EXPORTS_DIR / f"{name}.glb"
        if not stl_path.exists():
            raise FileNotFoundError(f"Missing STL: {stl_path}")
        tris = stl_to_glb(stl_path, glb_path, rgba, metallic, roughness, bbox_min_mm)
        summary[name] = {"glb_bytes": glb_path.stat().st_size, "triangles": tris}
    return summary


def main() -> None:
    if "--repack-only" in sys.argv:
        print(json.dumps(repack_existing_stls(), indent=2, ensure_ascii=False))
        return
    pythoncom.CoInitialize()
    sw = connect_sw(visible=True)
    try:
        close_all_docs(sw)
        res = export_all_meshes(sw)
        print(json.dumps(res, indent=2, ensure_ascii=False))
    finally:
        try:
            close_all_docs(sw)
        except Exception:
            pass
        pythoncom.CoUninitialize()


if __name__ == "__main__":
    main()
