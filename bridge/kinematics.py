"""Exact spatial R-S-S linkage inverse & forward kinematics for 2-DOF ball-and-plate.

Coordinate & sign convention (specs/dimensions.yaml):
  - SolidWorks 3D right-handed frame: +Y up, base bottom Y=0, U-joint pivot at (0, pivot_y, 0)
  - 2D board coordinates: +x = +X_sw, +y = -Z_sw
  - Positive plate tilt theta_x > 0 tilts +x edge DOWN (rotation Rz(-theta_x))
  - Positive plate tilt theta_y > 0 tilts +y (-Z_sw) edge DOWN (rotation Rx(-theta_y))
  - Composite rotation: R(theta_x, theta_y) = Rx(-theta_y) @ Rz(-theta_x)
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import yaml


@dataclass(frozen=True)
class LinkageGeometry:
    L_a_mm: float = 135.0
    r_c_mm: float = 55.0
    L_rod_mm: float = 100.0
    pivot_y_mm: float = 180.0
    servo_y_mm: float = 80.0
    servo_x_shaft_mm: tuple[float, float, float] = (80.0, 80.0, 0.0)
    servo_y_shaft_mm: tuple[float, float, float] = (0.0, 80.0, -80.0)
    max_tilt_deg: float = 15.0
    servo_angle_limit_deg: float = 60.0

    @classmethod
    def from_yaml(cls, path: Path) -> "LinkageGeometry":
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
        link = data["linkage"]
        plate = data["plate"]
        sx = link["servo_x_shaft_mm"]
        sy = link["servo_y_shaft_mm"]
        return cls(
            L_a_mm=float(link["L_a_mm"]),
            r_c_mm=float(link["r_c_mm"]),
            L_rod_mm=float(link["L_rod_mm"]),
            pivot_y_mm=float(link["pivot_y_mm"]),
            servo_y_mm=float(link["servo_y_mm"]),
            servo_x_shaft_mm=(float(sx[0]), float(sx[1]), float(sx[2])),
            servo_y_shaft_mm=(float(sy[0]), float(sy[1]), float(sy[2])),
            max_tilt_deg=float(plate["max_tilt_deg"]),
            servo_angle_limit_deg=float(link["servo_angle_limit_deg"]),
        )


def _require_finite(val: float, name: str) -> float:
    if not math.isfinite(val):
        raise ValueError(f"{name} must be finite, got {val!r}")
    return float(val)


def _clamp(val: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, val))


def _joint_world_positions(
    theta_x_rad: float, theta_y_rad: float, geom: LinkageGeometry
) -> tuple[tuple[float, float, float], tuple[float, float, float]]:
    """Compute world (X_sw, Y_sw, Z_sw) of X-joint (L_a, 0, 0) and Y-joint (0, 0, -L_a).

    Applies R = Rx(-theta_y) * Rz(-theta_x) around pivot (0, pivot_y, 0).
    """
    cx, sx = math.cos(theta_x_rad), math.sin(theta_x_rad)
    cy, sy = math.cos(theta_y_rad), math.sin(theta_y_rad)
    L_a = geom.L_a_mm

    # Rz(-tx) * [L_a, 0, 0] = [L_a*cx, -L_a*sx, 0]
    # Rx(-ty) * [x1, y1, 0] = [x1, y1*cy, -y1*sy]
    jx = (
        L_a * cx,
        geom.pivot_y_mm - L_a * sx * cy,
        L_a * sx * sy,
    )

    # Rz(-tx) * [0, 0, -L_a] = [0, 0, -L_a]
    # Rx(-ty) * [0, 0, -L_a] = [0, -L_a*sy, -L_a*cy]
    jy = (
        0.0,
        geom.pivot_y_mm - L_a * sy,
        -L_a * cy,
    )
    return jx, jy


def _solve_crank_angle_rad(
    u_rel: float, v_rel: float, w_rel: float, r_c: float, L_rod: float
) -> float:
    """Solve ||(u_rel - r_c*cos b, v_rel - r_c*sin b, w_rel)|| = L_rod for branch nearest b=0."""
    d2 = u_rel * u_rel + v_rel * v_rel + w_rel * w_rel
    rhs = (d2 + r_c * r_c - L_rod * L_rod) / (2.0 * r_c)
    planar_r = math.hypot(u_rel, v_rel)
    if planar_r < 1e-9:
        raise ValueError("Degenerate crank geometry: zero planar shaft-to-joint distance")
    ratio = rhs / planar_r
    if abs(ratio) > 1.0 + 1e-9:
        raise ValueError(f"Unreachable R-S-S linkage pose: cos_delta={ratio:.6f}")
    ratio = _clamp(ratio, -1.0, 1.0)
    phi = math.atan2(v_rel, u_rel)
    delta = math.acos(ratio)
    b1 = math.atan2(math.sin(phi - delta), math.cos(phi - delta))
    b2 = math.atan2(math.sin(phi + delta), math.cos(phi + delta))
    return b1 if abs(b1) <= abs(b2) else b2


def inverse_kinematics(
    theta_x_deg: float, theta_y_deg: float, geom: LinkageGeometry | None = None
) -> tuple[float, float]:
    """Map plate tilt (theta_x_deg, theta_y_deg) -> servo crank angles (beta_x_deg, beta_y_deg)."""
    g = geom or LinkageGeometry()
    tx_d = _clamp(_require_finite(theta_x_deg, "theta_x_deg"), -g.max_tilt_deg, g.max_tilt_deg)
    ty_d = _clamp(_require_finite(theta_y_deg, "theta_y_deg"), -g.max_tilt_deg, g.max_tilt_deg)

    jx, jy = _joint_world_positions(math.radians(tx_d), math.radians(ty_d), g)

    # X servo crank moves in XY plane (Z = servo_x_shaft[2] = 0), +u = +X_sw, +v = +Y_sw
    ux = jx[0] - g.servo_x_shaft_mm[0]
    vx = jx[1] - g.servo_x_shaft_mm[1]
    wx = jx[2] - g.servo_x_shaft_mm[2]
    bx_rad = _solve_crank_angle_rad(ux, vx, wx, g.r_c_mm, g.L_rod_mm)

    # Y servo crank moves in YZ plane (X = servo_y_shaft[0] = 0), +u = -Z_sw (+y_plate), +v = +Y_sw
    uy = -(jy[2] - g.servo_y_shaft_mm[2])
    vy = jy[1] - g.servo_y_shaft_mm[1]
    wy = jy[0] - g.servo_y_shaft_mm[0]
    by_rad = _solve_crank_angle_rad(uy, vy, wy, g.r_c_mm, g.L_rod_mm)

    bx_deg = _clamp(math.degrees(bx_rad), -g.servo_angle_limit_deg, g.servo_angle_limit_deg)
    by_deg = _clamp(math.degrees(by_rad), -g.servo_angle_limit_deg, g.servo_angle_limit_deg)
    return bx_deg, by_deg


def forward_kinematics(
    beta_x_deg: float,
    beta_y_deg: float,
    geom: LinkageGeometry | None = None,
    max_iter: int = 20,
    tol_deg: float = 1e-8,
) -> tuple[float, float]:
    """Solve servo crank angles (beta_x_deg, beta_y_deg) -> plate tilt (theta_x_deg, theta_y_deg)."""
    g = geom or LinkageGeometry()
    bx_tgt = _clamp(_require_finite(beta_x_deg, "beta_x_deg"), -g.servo_angle_limit_deg, g.servo_angle_limit_deg)
    by_tgt = _clamp(_require_finite(beta_y_deg, "beta_y_deg"), -g.servo_angle_limit_deg, g.servo_angle_limit_deg)

    # Good linear initial guess: theta ≈ -(r_c / L_a) * beta
    ratio = g.r_c_mm / g.L_a_mm
    tx = _clamp(-bx_tgt * ratio, -g.max_tilt_deg, g.max_tilt_deg)
    ty = _clamp(-by_tgt * ratio, -g.max_tilt_deg, g.max_tilt_deg)

    eps = 1e-4
    # Temporarily widen internal clamp slightly during Newton iteration for boundary convergence
    wide_g = LinkageGeometry(
        L_a_mm=g.L_a_mm,
        r_c_mm=g.r_c_mm,
        L_rod_mm=g.L_rod_mm,
        pivot_y_mm=g.pivot_y_mm,
        servo_y_mm=g.servo_y_mm,
        servo_x_shaft_mm=g.servo_x_shaft_mm,
        servo_y_shaft_mm=g.servo_y_shaft_mm,
        max_tilt_deg=g.max_tilt_deg + 3.0,
        servo_angle_limit_deg=g.servo_angle_limit_deg + 10.0,
    )

    for _ in range(max_iter):
        fx, fy = inverse_kinematics(tx, ty, wide_g)
        rx = fx - bx_tgt
        ry = fy - by_tgt
        if max(abs(rx), abs(ry)) < tol_deg:
            break
        fx_dx, fy_dx = inverse_kinematics(tx + eps, ty, wide_g)
        fx_dy, fy_dy = inverse_kinematics(tx, ty + eps, wide_g)
        j00 = (fx_dx - fx) / eps
        j10 = (fy_dx - fy) / eps
        j01 = (fx_dy - fx) / eps
        j11 = (fy_dy - fy) / eps
        det = j00 * j11 - j01 * j10
        if abs(det) < 1e-12:
            break
        dtx = -(j11 * rx - j01 * ry) / det
        dty = -(-j10 * rx + j00 * ry) / det
        tx = _clamp(tx + dtx, -wide_g.max_tilt_deg, wide_g.max_tilt_deg)
        ty = _clamp(ty + dty, -wide_g.max_tilt_deg, wide_g.max_tilt_deg)

    return _clamp(tx, -g.max_tilt_deg, g.max_tilt_deg), _clamp(ty, -g.max_tilt_deg, g.max_tilt_deg)


def transmission_angle_deg(
    theta_x_deg: float, theta_y_deg: float, geom: LinkageGeometry | None = None
) -> tuple[float, float]:
    """Compute crank-to-rod transmission angles (deg, 90 deg is ideal, 0 deg is dead-center)."""
    g = geom or LinkageGeometry()
    tx_d = _clamp(_require_finite(theta_x_deg, "theta_x_deg"), -g.max_tilt_deg, g.max_tilt_deg)
    ty_d = _clamp(_require_finite(theta_y_deg, "theta_y_deg"), -g.max_tilt_deg, g.max_tilt_deg)
    bx_d, by_d = inverse_kinematics(tx_d, ty_d, g)
    bx, by = math.radians(bx_d), math.radians(by_d)
    jx, jy = _joint_world_positions(math.radians(tx_d), math.radians(ty_d), g)

    # X channel vectors
    cx_x, cy_x = g.r_c_mm * math.cos(bx), g.r_c_mm * math.sin(bx)
    rx_x = jx[0] - (g.servo_x_shaft_mm[0] + cx_x)
    ry_x = jx[1] - (g.servo_x_shaft_mm[1] + cy_x)
    dot_x = _clamp((cx_x * rx_x + cy_x * ry_x) / (g.r_c_mm * g.L_rod_mm), -1.0, 1.0)
    ang_x = math.degrees(math.acos(dot_x))
    trans_x = min(ang_x, 180.0 - ang_x)

    # Y channel vectors (u = -Z_sw, v = +Y_sw)
    cu_y, cv_y = g.r_c_mm * math.cos(by), g.r_c_mm * math.sin(by)
    ru_y = -(jy[2] - g.servo_y_shaft_mm[2]) - cu_y
    rv_y = (jy[1] - g.servo_y_shaft_mm[1]) - cv_y
    dot_y = _clamp((cu_y * ru_y + cv_y * rv_y) / (g.r_c_mm * g.L_rod_mm), -1.0, 1.0)
    ang_y = math.degrees(math.acos(dot_y))
    trans_y = min(ang_y, 180.0 - ang_y)

    return trans_x, trans_y
