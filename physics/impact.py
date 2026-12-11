"""Impulsive impact (bird strike, debris / micrometeoroid grazing) on a rigid
vehicle, with structural-failure check of the struck part's attachment.

Impulse model (Newton restitution + Coulomb friction, rigid body at contact
point ρ = r_contact − r_cm, outward unit normal n):

    k_n  = 1/M + n · [(I⁻¹ (ρ×n)) × ρ]         effective inverse mass along n
    μ_n  = 1 / (1/m_p + k_n)                    reduced mass
    J_n  = (1 + e) μ_n (−v_rel·n)               normal impulse magnitude
    J_t  = min(μ_f J_n, |v_t| / (1/m_p + k_t))  friction, capped at sticking
    Δv_cm = J / M,   Δω = I⁻¹ (ρ × J)

Load: contact time τ = L / |v_rel| (squash-up time; L = impactor length or
diameter). Average force J/τ, half-sine peak = (π/2)·J/τ.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .mass_properties import MassProperties


@dataclass(frozen=True)
class ImpactResult:
    impulse: np.ndarray        # on the vehicle, body frame [N·s]
    delta_v: np.ndarray        # vehicle CM velocity change, body frame
    delta_omega: np.ndarray    # body rate change [rad/s]
    impactor_delta_v: np.ndarray
    normal_impulse: float
    tangential_impulse: float
    grazing_angle: float       # rad; 0 = pure graze, π/2 = head-on
    contact_time: float
    peak_force: float          # [N]
    absorbed_energy: float     # [J] dissipated in normal direction

    @property
    def occurred(self) -> bool:
        return self.normal_impulse > 0


def _inv_mass_along(mp: MassProperties, rho, u):
    return 1.0 / mp.mass + u @ np.cross(mp.inertia_inv @ np.cross(rho, u), rho)


def resolve_impact(mp: MassProperties, impactor_mass: float, v_rel, point, normal, *,
                   restitution: float = 0.1, friction: float = 0.3,
                   impactor_length: float = 0.2) -> ImpactResult:
    """v_rel: impactor velocity relative to the vehicle surface point (body frame)."""
    v_rel = np.asarray(v_rel, float)
    n = np.asarray(normal, float)
    n = n / np.linalg.norm(n)
    rho = np.asarray(point, float) - mp.cm
    speed = float(np.linalg.norm(v_rel))
    vn = float(v_rel @ n)
    zero = np.zeros(3)
    if vn >= 0 or speed == 0:
        return ImpactResult(zero, zero, zero, zero, 0.0, 0.0, 0.0, np.inf, 0.0, 0.0)

    inv_mp = 1.0 / impactor_mass
    mu_n = 1.0 / (inv_mp + _inv_mass_along(mp, rho, n))
    jn = (1.0 + restitution) * mu_n * (-vn)
    J = -jn * n                                   # pushes vehicle along impactor motion

    vt = v_rel - vn * n
    vt_mag = float(np.linalg.norm(vt))
    jt = 0.0
    if vt_mag > 1e-12 and friction > 0:
        t = vt / vt_mag
        jt = min(friction * jn, vt_mag / (inv_mp + _inv_mass_along(mp, rho, t)))
        J = J + jt * t

    tau = impactor_length / speed
    jmag = float(np.linalg.norm(J))
    return ImpactResult(
        impulse=J,
        delta_v=J / mp.mass,
        delta_omega=mp.inertia_inv @ np.cross(rho, J),
        impactor_delta_v=-J * inv_mp,
        normal_impulse=jn,
        tangential_impulse=jt,
        grazing_angle=float(np.arcsin(min(1.0, -vn / speed))),
        contact_time=tau,
        peak_force=0.5 * np.pi * jmag / tau,
        absorbed_energy=0.5 * mu_n * vn * vn * (1.0 - restitution**2),
    )


@dataclass(frozen=True)
class FractureCheck:
    fractured: bool
    load: float
    strength: float
    margin: float              # strength / (SF·load) − 1 ; negative → failure


def check_fracture(peak_force: float, joint_strength: float, safety_factor: float = 1.0):
    load = safety_factor * peak_force
    margin = np.inf if load == 0 else joint_strength / load - 1.0
    return FractureCheck(bool(margin < 0), peak_force, joint_strength, float(margin))
