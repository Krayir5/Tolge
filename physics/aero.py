"""Lifting-surface + body aerodynamics with explicit circulation, and the
roll/yaw asymmetry produced when a surface is lost or the CM shifts.

For each surface (flat panel containing the body x-axis, unit normal n):
    local velocity      v_s = v_cm + ω × (r_cp − r_cm)        (body frame, vs air)
    local AoA           α_s = atan2(v_s·n, v_s·x)
    normal coefficient  C_N = C_Nα · clip(δ − α_s, ±α_stall)  (δ = incidence/cant)
    circulation         Γ   = ½ |V| c C_N                     (per unit span)
    normal force        F_N = ρ |V| Γ b = q S C_N             (Kutta–Joukowski)
    drag                F_D = −q S (C_D0 + k C_N²) v̂
Moments about the CM: M = Σ (r_cp − r_cm) × F.  Body axes: x nose, y right, z down
→ roll = M_x, pitch = M_y, yaw = M_z.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .vec import cross

_X = np.array([1.0, 0.0, 0.0])


@dataclass(frozen=True)
class AeroSurface:
    name: str
    part: str                 # mass-model part this surface belongs to
    cp: np.ndarray            # centre of pressure, body frame
    normal: np.ndarray        # unit normal (⟂ x), positive-force direction
    chord: float
    span: float
    cn_alpha: float = 2 * np.pi
    cd0: float = 0.01
    k_induced: float = 0.05
    incidence: float = 0.0    # rad (cant / wing incidence)
    alpha_stall: float = np.radians(15.0)

    def __post_init__(self):
        n = np.asarray(self.normal, float)
        object.__setattr__(self, "cp", np.asarray(self.cp, float))
        object.__setattr__(self, "normal", n / np.linalg.norm(n))

    @property
    def area(self) -> float:
        return self.chord * self.span


@dataclass(frozen=True)
class BodyAero:
    ref_area: float
    cd: float
    cp: np.ndarray
    cn_alpha: float = 2.0     # per rad, slender-body normal force slope

    def __post_init__(self):
        object.__setattr__(self, "cp", np.asarray(self.cp, float))


@dataclass(frozen=True)
class AeroLoads:
    force: np.ndarray
    moment: np.ndarray
    circulation: dict

    @property
    def roll(self):
        return self.moment[0]

    @property
    def pitch(self):
        return self.moment[1]

    @property
    def yaw(self):
        return self.moment[2]


def surface_force(s: AeroSurface, v_local, rho: float):
    """Return (force body-frame, circulation Γ per unit span)."""
    V = float(np.linalg.norm(v_local))
    if V < 1e-9 or rho <= 0:
        return np.zeros(3), 0.0
    alpha = np.arctan2(v_local @ s.normal, v_local @ _X)
    cn = s.cn_alpha * np.clip(s.incidence - alpha, -s.alpha_stall, s.alpha_stall)
    gamma = 0.5 * V * s.chord * cn
    fn = rho * V * gamma * s.span                       # == q S C_N
    q = 0.5 * rho * V * V
    drag = -q * s.area * (s.cd0 + s.k_induced * cn * cn) * (v_local / V)
    return fn * s.normal + drag, gamma


def body_force(b: BodyAero, v_local, rho: float):
    V = float(np.linalg.norm(v_local))
    if V < 1e-9 or rho <= 0:
        return np.zeros(3)
    q = 0.5 * rho * V * V
    f = -q * b.ref_area * b.cd * (v_local / V)
    v_perp = v_local - (v_local @ _X) * _X
    vp = float(np.linalg.norm(v_perp))
    if vp > 1e-12:
        alpha_t = np.arctan2(vp, v_local @ _X)
        f = f - q * b.ref_area * b.cn_alpha * alpha_t * (v_perp / vp)
    return f


def aero_loads(surfaces, body: BodyAero | None, v_cm, omega, cm, rho: float) -> AeroLoads:
    """Total aero force/moment about the CM (body frame)."""
    F = np.zeros(3)
    M = np.zeros(3)
    circ = {}
    for s in surfaces:
        arm = s.cp - cm
        f, g = surface_force(s, v_cm + cross(omega, arm), rho)
        F += f
        M += cross(arm, f)
        circ[s.name] = g
    if body is not None:
        arm = body.cp - cm
        f = body_force(body, v_cm + cross(omega, arm), rho)
        F += f
        M += cross(arm, f)
    return AeroLoads(F, M, circ)


def asymmetry(nominal: AeroLoads, damaged: AeroLoads) -> dict:
    """Roll/pitch/yaw moment and side-force change caused by damage."""
    dM = damaged.moment - nominal.moment
    dF = damaged.force - nominal.force
    return {"d_roll": dM[0], "d_pitch": dM[1], "d_yaw": dM[2],
            "d_side_force": dF[1], "d_normal_force": dF[2], "d_axial_force": dF[0]}
