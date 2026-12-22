"""Contract tests validating frozen electromechanical specs under projects/ball-plate/specs/."""

from __future__ import annotations

import math
import re
from pathlib import Path

import yaml

SPEC_DIR = Path(__file__).resolve().parents[1] / "specs"


def test_dimensions_yaml_envelope_and_clearances() -> None:
    dims = yaml.safe_load((SPEC_DIR / "dimensions.yaml").read_text(encoding="utf-8"))
    assert dims["schema_version"] == "1.0.0"
    assert dims["status"] == "frozen"

    # Authoritative plate, ball, and R-S-S linkage dimensions
    assert dims["plate"]["working_size_mm"] == 400.0
    assert dims["plate"]["thickness_mm"] == 8.0
    assert dims["plate"]["top_y_mm"] == 212.0
    assert dims["plate"]["underside_y_mm"] == 204.0
    assert dims["plate"]["pivot_to_top_offset_mm"] == 32.0
    assert dims["plate"]["max_tilt_deg"] == 15.0
    assert dims["plate"]["mechanical_clearance_deg"] == 18.0
    assert dims["plate"]["software_ball_off_limit_mm"] == 175.0
    assert dims["plate"]["physical_ball_center_limit_mm"] == 187.5

    assert dims["ball"]["diameter_mm"] == 25.0
    assert dims["ball"]["radius_mm"] == 12.5
    assert math.isclose(dims["ball"]["rolling_inertia_factor"], 5.0 / 7.0, rel_tol=1e-4)

    link = dims["linkage"]
    assert link["L_a_mm"] == 135.0
    assert link["r_c_mm"] == 55.0
    assert link["L_rod_mm"] == 100.0
    assert link["pivot_y_mm"] == 180.0
    assert link["servo_y_mm"] == 80.0
    assert link["servo_x_shaft_mm"] == [80.0, 80.0, 0.0]
    assert link["servo_y_shaft_mm"] == [0.0, 80.0, -80.0]

    # Exact 3D universal joint clearance at simultaneous +/-18 deg mechanical diagonal tilt
    uj = dims["universal_joint"]
    assert uj["pin_diameter_mm"] == 8.0
    assert uj["cross_span_mm"] == 32.0
    underside_above_pivot = dims["plate"]["underside_y_mm"] - link["pivot_y_mm"]
    ear_radius = uj["cross_span_mm"] / 2.0 + 4.0  # outer edge of lower yoke ear
    lower_yoke_top_above_pivot = uj["lower_yoke_ear_top_above_pivot_mm"]
    for tilt_deg, min_clear_mm in ((15.0, 7.0), (18.0, 5.0)):
        diag_rad = math.radians(math.hypot(tilt_deg, tilt_deg))
        rotated_underside_y = underside_above_pivot * math.cos(diag_rad) - ear_radius * math.sin(diag_rad)
        clearance_mm = rotated_underside_y - lower_yoke_top_above_pivot
        assert clearance_mm >= min_clear_mm, (
            f"U-joint clearance at +-{tilt_deg} deg diagonal too small: {clearance_mm:.2f} mm"
        )

    # Lowest servo crank tip clearance above base plate top at -45 deg
    base_top_y = dims["base"]["height_mm"]
    crank_tip_radius = link["r_c_mm"] + 6.0
    lowest_crank_y = link["servo_y_mm"] - link["r_c_mm"] * math.sin(math.radians(45.0)) - 6.0
    assert (lowest_crank_y - base_top_y) >= 20.0, f"Crank clearance: {lowest_crank_y - base_top_y:.2f} mm"
    _ = crank_tip_radius

    # Required CAD mate driver names exist
    drivers = dims["cad_mate_drivers"]
    for req in ("plate_tilt_x", "plate_tilt_y", "ball_x_dist", "ball_z_dist", "ball_on_plate"):
        assert req in drivers and drivers[req]


def test_io_map_db100_196_bytes_aligned() -> None:
    text = (SPEC_DIR / "io-map.md").read_text(encoding="utf-8")
    assert "DB100" in text
    assert "196" in text

    # Parse markdown table rows of form: | `offset` | `Section.Field` | `Type` | ...
    row_re = re.compile(
        r"^\|\s*`(\d+(?:\.\d+)?)`\s*\|\s*`(Cmd|SimSensor|Actuator|Telemetry)\.([A-Za-z0-9_]+)`\s*\|\s*`(Bool|Byte|Int|Word|Real|DInt|DWord)`\s*\|",
        re.MULTILINE,
    )
    matches = row_re.findall(text)
    assert len(matches) >= 50, f"Expected >=50 DB100 entries, parsed {len(matches)}"

    type_sizes = {"Bool": 0, "Byte": 1, "Int": 2, "Word": 2, "Real": 4, "DInt": 4, "DWord": 4}
    seen_bits: set[tuple[int, int]] = set()
    occupied_bytes: dict[int, str] = {}
    max_end = 0

    for off_s, sec, field, dtype in matches:
        if dtype == "Bool":
            byte_i, bit_i = map(int, off_s.split("."))
            assert 0 <= bit_i <= 7
            key = (byte_i, bit_i)
            assert key not in seen_bits, f"Duplicate bit offset {off_s} for {sec}.{field}"
            seen_bits.add(key)
            max_end = max(max_end, byte_i + 1)
        else:
            assert "." not in off_s, f"Non-bool {sec}.{field} must have integer byte offset"
            byte_i = int(off_s)
            sz = type_sizes[dtype]
            if sz == 4:
                assert byte_i % 4 == 0, f"4-byte field {sec}.{field} at unaligned offset {byte_i}"
            elif sz == 2:
                assert byte_i % 2 == 0, f"2-byte field {sec}.{field} at unaligned offset {byte_i}"
            for b in range(byte_i, byte_i + sz):
                assert b not in occupied_bytes, f"Byte overlap at {b} between {occupied_bytes[b]} and {sec}.{field}"
                occupied_bytes[b] = f"{sec}.{field}"
            max_end = max(max_end, byte_i + sz)

    assert max_end == 196, f"Expected DB100 total size 196 B, got {max_end} B"


def test_state_machine_and_control_spec_present() -> None:
    sm = (SPEC_DIR / "state-machine.md").read_text(encoding="utf-8")
    ctrl = (SPEC_DIR / "control-spec.md").read_text(encoding="utf-8")
    for code in ("0", "10", "20", "30", "40", "90", "91", "99"):
        assert code in sm
    for tc in ("TC-01", "TC-02", "TC-03", "TC-04", "TC-05", "TC-06", "TC-07A", "TC-07B"):
        assert tc in ctrl
    assert "0.02" in ctrl
    assert "Retain.CtrlParams.Cycle" in ctrl
