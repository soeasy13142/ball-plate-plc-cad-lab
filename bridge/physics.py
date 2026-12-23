"""5 ms RK4 coupled Lagrangian nonlinear ball-and-plate physics engine.

Models:
  - Solid steel sphere rolling without slip (alpha = m / (m + I/R^2) = 5/7)
  - Centrifugal/Coriolis coupling terms from plate angular velocity
  - Viscous rolling damping + smooth Coulomb rolling resistance
  - Retaining rim wall collision with restitution at +/-187.5 mm
  - 2nd-order servo actuator dynamics + slew-rate clamp + exact R-S-S forward kinematics
  - Toggleable Gaussian measurement noise (+/-0.3 mm) and static tilt zero-bias (+/-0.2 deg)
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass
from pathlib import Path

import yaml

from .kinematics import LinkageGeometry, forward_kinematics

G_MM_S2 = 9810.0


@dataclass
class PhysicsConfig:
    mass_kg: float = 0.06544985
    radius_mm: float = 12.5
    inertia_kg_mm2: float = 4.090615
    pivot_to_top_offset_mm: float = 32.0
    viscous_damp: float = 0.05
    coulomb_mu_r: float = 0.0015
    servo_wn: float = 35.0
    servo_zeta: float = 0.80
    servo_max_rate_deg_s: float = 300.0
    servo_angle_limit_deg: float = 60.0
    wall_limit_mm: float = 187.5
    wall_restitution: float = 0.40
    noise_enabled: bool = False
    noise_sigma_mm: float = 0.15
    bias_enabled: bool = False
    bias_x_deg: float = 0.20
    bias_y_deg: float = -0.15

    @property
    def rolling_factor(self) -> float:
        return self.mass_kg / (self.mass_kg + self.inertia_kg_mm2 / (self.radius_mm ** 2))

    @classmethod
    def from_yaml(cls, path: Path) -> "PhysicsConfig":
        data = yaml.safe_load(path.read_text(encoding="utf-8"))
        ball = data["ball"]
        plate = data["plate"]
        link = data["linkage"]
        return cls(
            mass_kg=float(ball["mass_kg"]),
            radius_mm=float(ball["radius_mm"]),
            inertia_kg_mm2=float(ball["inertia_kg_mm2"]),
            pivot_to_top_offset_mm=float(plate["pivot_to_top_offset_mm"]),
            servo_angle_limit_deg=float(link["servo_angle_limit_deg"]),
            wall_limit_mm=float(plate["physical_ball_center_limit_mm"]),
        )


@dataclass
class BallPlateState:
    x_mm: float = 0.0
    vx_mm_s: float = 0.0
    y_mm: float = 0.0
    vy_mm_s: float = 0.0
    beta_x_deg: float = 0.0
    dbeta_x_deg_s: float = 0.0
    beta_y_deg: float = 0.0
    dbeta_y_deg_s: float = 0.0
    theta_x_deg: float = 0.0
    theta_y_deg: float = 0.0
    dtheta_x_rad_s: float = 0.0
    dtheta_y_rad_s: float = 0.0
    sim_time_s: float = 0.0


class BallPlatePhysics:
    """High-rate (5 ms) coupled nonlinear ball-and-plate plant simulator."""

    def __init__(
        self,
        config: PhysicsConfig | None = None,
        geom: LinkageGeometry | None = None,
        seed: int = 1234,
    ) -> None:
        self.config = config or PhysicsConfig()
        self.geom = geom or LinkageGeometry()
        self._rng = random.Random(seed)
        self.state = BallPlateState()
        self.ball_detected: bool = True

    def reset(self, x_mm: float = 0.0, y_mm: float = 0.0) -> BallPlateState:
        self.state = BallPlateState(x_mm=float(x_mm), y_mm=float(y_mm))
        self.ball_detected = True
        return self.state

    def inject_impulse(self, dvx_mm_s: float, dvy_mm_s: float) -> None:
        if not (math.isfinite(dvx_mm_s) and math.isfinite(dvy_mm_s)):
            raise ValueError(f"Impulse velocity must be finite, got ({dvx_mm_s!r}, {dvy_mm_s!r})")
        self.state.vx_mm_s += float(dvx_mm_s)
        self.state.vy_mm_s += float(dvy_mm_s)

    def _ball_accel(
        self,
        x: float,
        vx: float,
        y: float,
        vy: float,
        tx_rad: float,
        ty_rad: float,
        dtx: float,
        dty: float,
    ) -> tuple[float, float]:
        cfg = self.config
        alpha = cfg.rolling_factor
        g_eff = alpha * G_MM_S2

        # Gravity + centrifugal/Coriolis coupling + viscous damping + smooth Coulomb rolling resistance
        grav_x = g_eff * math.sin(tx_rad) * math.cos(ty_rad)
        grav_y = g_eff * math.sin(ty_rad)

        cor_x = alpha * (x * dtx * dtx + y * dtx * dty)
        cor_y = alpha * (y * dty * dty + x * dtx * dty)

        damp_x = cfg.viscous_damp * vx
        damp_y = cfg.viscous_damp * vy

        v_eps = 5.0
        coul_x = alpha * cfg.coulomb_mu_r * G_MM_S2 * math.cos(tx_rad) * math.tanh(vx / v_eps)
        coul_y = alpha * cfg.coulomb_mu_r * G_MM_S2 * math.cos(ty_rad) * math.tanh(vy / v_eps)

        ax = grav_x + cor_x - damp_x - coul_x
        ay = grav_y + cor_y - damp_y - coul_y
        return ax, ay

    def _step_servo(self, beta: float, dbeta: float, beta_cmd: float, dt: float) -> tuple[float, float]:
        cfg = self.config
        cmd_c = max(-cfg.servo_angle_limit_deg, min(cfg.servo_angle_limit_deg, beta_cmd))
        wn = cfg.servo_wn
        zeta = cfg.servo_zeta
        n_sub = max(1, int(math.ceil(wn * dt / 0.25)))
        h = dt / n_sub
        b_cur, db_cur = beta, dbeta
        for _ in range(n_sub):
            dd1 = wn * wn * (cmd_c - b_cur) - 2.0 * zeta * wn * db_cur
            db_mid = max(-cfg.servo_max_rate_deg_s, min(cfg.servo_max_rate_deg_s, db_cur + 0.5 * dd1 * h))
            b_mid = b_cur + 0.5 * db_cur * h
            dd2 = wn * wn * (cmd_c - b_mid) - 2.0 * zeta * wn * db_mid
            db_cur = max(-cfg.servo_max_rate_deg_s, min(cfg.servo_max_rate_deg_s, db_cur + dd2 * h))
            b_cur = max(-cfg.servo_angle_limit_deg, min(cfg.servo_angle_limit_deg, b_cur + db_cur * h))
        return b_cur, db_cur

    def step(self, beta_cmd_x_deg: float, beta_cmd_y_deg: float, dt: float = 0.005) -> BallPlateState:
        if not (math.isfinite(beta_cmd_x_deg) and math.isfinite(beta_cmd_y_deg) and math.isfinite(dt) and dt > 0.0):
            raise ValueError(
                f"step inputs must be finite with dt>0, got ({beta_cmd_x_deg!r}, {beta_cmd_y_deg!r}, dt={dt!r})"
            )
        st = self.state
        cfg = self.config

        # 1. Step 2nd-order servo dynamics and map through exact R-S-S forward kinematics
        bx_new, dbx_new = self._step_servo(st.beta_x_deg, st.dbeta_x_deg_s, beta_cmd_x_deg, dt)
        by_new, dby_new = self._step_servo(st.beta_y_deg, st.dbeta_y_deg_s, beta_cmd_y_deg, dt)

        prev_tx_deg, prev_ty_deg = st.theta_x_deg, st.theta_y_deg
        tx_deg, ty_deg = forward_kinematics(bx_new, by_new, self.geom)
        dtx_rad_s = math.radians(tx_deg - prev_tx_deg) / dt if dt > 0 else 0.0
        dty_rad_s = math.radians(ty_deg - prev_ty_deg) / dt if dt > 0 else 0.0

        eff_tx_rad = math.radians(tx_deg + (cfg.bias_x_deg if cfg.bias_enabled else 0.0))
        eff_ty_rad = math.radians(ty_deg + (cfg.bias_y_deg if cfg.bias_enabled else 0.0))

        # 2. 4th-order Runge-Kutta for coupled ball motion
        x0, vx0, y0, vy0 = st.x_mm, st.vx_mm_s, st.y_mm, st.vy_mm_s

        ax1, ay1 = self._ball_accel(x0, vx0, y0, vy0, eff_tx_rad, eff_ty_rad, dtx_rad_s, dty_rad_s)
        k1 = (vx0, ax1, vy0, ay1)

        ax2, ay2 = self._ball_accel(
            x0 + 0.5 * dt * k1[0], vx0 + 0.5 * dt * k1[1],
            y0 + 0.5 * dt * k1[2], vy0 + 0.5 * dt * k1[3],
            eff_tx_rad, eff_ty_rad, dtx_rad_s, dty_rad_s,
        )
        k2 = (vx0 + 0.5 * dt * k1[1], ax2, vy0 + 0.5 * dt * k1[3], ay2)

        ax3, ay3 = self._ball_accel(
            x0 + 0.5 * dt * k2[0], vx0 + 0.5 * dt * k2[1],
            y0 + 0.5 * dt * k2[2], vy0 + 0.5 * dt * k2[3],
            eff_tx_rad, eff_ty_rad, dtx_rad_s, dty_rad_s,
        )
        k3 = (vx0 + 0.5 * dt * k2[1], ax3, vy0 + 0.5 * dt * k2[3], ay3)

        ax4, ay4 = self._ball_accel(
            x0 + dt * k3[0], vx0 + dt * k3[1],
            y0 + dt * k3[2], vy0 + dt * k3[3],
            eff_tx_rad, eff_ty_rad, dtx_rad_s, dty_rad_s,
        )
        k4 = (vx0 + dt * k3[1], ax4, vy0 + dt * k3[3], ay4)

        x_new = x0 + (dt / 6.0) * (k1[0] + 2.0 * k2[0] + 2.0 * k3[0] + k4[0])
        vx_new = vx0 + (dt / 6.0) * (k1[1] + 2.0 * k2[1] + 2.0 * k3[1] + k4[1])
        y_new = y0 + (dt / 6.0) * (k1[2] + 2.0 * k2[2] + 2.0 * k3[2] + k4[2])
        vy_new = vy0 + (dt / 6.0) * (k1[3] + 2.0 * k2[3] + 2.0 * k3[3] + k4[3])

        # 3. Retaining rim wall bounce at +/-wall_limit_mm
        w = cfg.wall_limit_mm
        e = cfg.wall_restitution
        if x_new > w:
            x_new = w
            if vx_new > 0.0:
                vx_new = -e * vx_new
        elif x_new < -w:
            x_new = -w
            if vx_new < 0.0:
                vx_new = -e * vx_new

        if y_new > w:
            y_new = w
            if vy_new > 0.0:
                vy_new = -e * vy_new
        elif y_new < -w:
            y_new = -w
            if vy_new < 0.0:
                vy_new = -e * vy_new

        st.x_mm = x_new
        st.vx_mm_s = vx_new
        st.y_mm = y_new
        st.vy_mm_s = vy_new
        st.beta_x_deg = bx_new
        st.dbeta_x_deg_s = dbx_new
        st.beta_y_deg = by_new
        st.dbeta_y_deg_s = dby_new
        st.theta_x_deg = tx_deg
        st.theta_y_deg = ty_deg
        st.dtheta_x_rad_s = dtx_rad_s
        st.dtheta_y_rad_s = dty_rad_s
        st.sim_time_s += dt
        return st

    def read_sensor(self, heartbeat: int) -> "SimSensorData":
        from .protocol import SimSensorData

        st = self.state
        cfg = self.config
        nx = self._rng.gauss(0.0, cfg.noise_sigma_mm) if cfg.noise_enabled else 0.0
        ny = self._rng.gauss(0.0, cfg.noise_sigma_mm) if cfg.noise_enabled else 0.0
        return SimSensorData(
            ball_detected=self.ball_detected,
            sensor_status=0,
            ball_x_mm=st.x_mm + nx,
            ball_y_mm=st.y_mm + ny,
            ball_vx_mm_s=st.vx_mm_s,
            ball_vy_mm_s=st.vy_mm_s,
            servo_actual_x_deg=st.beta_x_deg,
            servo_actual_y_deg=st.beta_y_deg,
            sim_heartbeat=heartbeat,
        )
