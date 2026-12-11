"""Station translational loads: drag over the remaining surfaces and reboost thrust.

Drag (station holds LVLH, so the ram-facing areas are fixed in the body frame):
    F_B = −½ ρ C_d A_tot |v_rel| v_rel,B ,   v_rel = v − Ω_E × r  (co-rotating air)
    τ_B = (c_A − r_cm) × F_B                  (all elements parallel → exact with the
                                               area centroid c_A)
Reboost: F_B = T x̂ at the aft thruster point, ṁ = −T / (I_sp g₀),
    τ_B = (p_thr − r_cm) × F_B  (CM offset → attitude disturbance during the burn)
Circular decay (check): da/dt = −ρ (C_d A / m) √(μ a).
"""
from __future__ import annotations

import math

import numpy as np

from ..constants import G0, MU_EARTH, R_EARTH
from ..gravity import circular_decay_rate  # noqa: F401  (re-exported for tests/diagnostics)
from .config import drag_surfaces, layout


def drag_geometry(design, part_names):
    """(total ram area A, area centroid c_A) of the surfaces still attached."""
    surf = drag_surfaces(design)
    items = [surf[n] for n in part_names if n in surf]
    A = sum(a for a, _ in items)
    c = sum((a * c for a, c in items), np.zeros(3)) / A
    return A, c


def drag_force(rho, v_rel_B, cd, area, centroid, cm):
    speed = math.sqrt(float(v_rel_B @ v_rel_B))
    F = (-0.5 * rho * cd * area * speed) * v_rel_B
    return F, np.cross(centroid - cm, F)


def thruster_point(design, cm_nominal_z=0.0):
    """Main engines are aligned through the NOMINAL CM height; ``thruster_offset_z``
    is the alignment error (design fault → pitch torque during reboost)."""
    return np.array([layout(design).thruster_x, 0.0, cm_nominal_z + design.thruster_offset_z])


def thrust_load(design, cm, cm_nominal_z=0.0):
    F = np.array([design.reboost_thrust, 0.0, 0.0])
    return (F, np.cross(thruster_point(design, cm_nominal_z) - cm, F),
            -design.reboost_thrust / (design.reboost_isp * G0))


def altitude(r):
    return float(np.linalg.norm(r)) - R_EARTH


def ideal_reboost_dv(thrust, isp, m0, duration):
    """Rocket equation Δv for a burn of given duration (checks)."""
    mdot = thrust / (isp * G0)
    return isp * G0 * math.log(m0 / (m0 - mdot * duration))


def hohmann_like_da(a, dv, mu=MU_EARTH):
    """Semi-major-axis change from a small tangential Δv on a circular orbit: Δa ≈ 2 a Δv / v."""
    return 2.0 * a * dv / math.sqrt(mu / a)
