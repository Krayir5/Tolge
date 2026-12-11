"""Two-body + J2 gravitational acceleration in an Earth-centred inertial frame.

All functions accept r with shape (3,) or (N, 3) (batch, last axis = xyz).
"""
from __future__ import annotations

import numpy as np

from .constants import J2_EARTH, MU_EARTH, R_EARTH


def accel_two_body(r, mu: float = MU_EARTH):
    rn = np.linalg.norm(r, axis=-1, keepdims=True)
    return -mu * r / rn**3


def accel_j2(r, mu: float = MU_EARTH, re: float = R_EARTH, j2: float = J2_EARTH):
    """J2 oblateness perturbation:
    a = 1.5 J2 mu Re^2 / r^5 * [x(5z²/r²-1), y(5z²/r²-1), z(5z²/r²-3)]
    """
    x, y, z = r[..., 0], r[..., 1], r[..., 2]
    r2 = x * x + y * y + z * z
    rn = np.sqrt(r2)
    k = 1.5 * j2 * mu * re**2 / (r2 * r2 * rn)
    zz = 5.0 * z * z / r2
    return np.stack([k * x * (zz - 1.0), k * y * (zz - 1.0), k * z * (zz - 3.0)], axis=-1)


def accel_gravity(r, j2: bool = True):
    a = accel_two_body(r)
    return a + accel_j2(r) if j2 else a


def orbit_rhs(j2: bool = True):
    """Return f(t, y) for y = [r, v] (6,) or (N, 6)."""
    def f(t, y):
        r, v = y[..., :3], y[..., 3:6]
        return np.concatenate([v, accel_gravity(r, j2)], axis=-1)
    return f


# --- orbital helpers ---------------------------------------------------------

def specific_energy(r, v, mu: float = MU_EARTH):
    return 0.5 * np.sum(v * v, axis=-1) - mu / np.linalg.norm(r, axis=-1)


def j2_potential_energy(r, mu=MU_EARTH, re=R_EARTH, j2=J2_EARTH):
    """Specific potential of the J2 term (energy check with J2 on)."""
    rn = np.linalg.norm(r, axis=-1)
    s = r[..., 2] / rn
    return mu * j2 * re**2 / (2.0 * rn**3) * (3.0 * s * s - 1.0)


def raan(r, v):
    h = np.cross(r, v)
    return np.arctan2(h[..., 0], -h[..., 1])


def inclination(r, v):
    h = np.cross(r, v)
    return np.arccos(h[..., 2] / np.linalg.norm(h, axis=-1))


def circular_speed(radius: float, mu: float = MU_EARTH) -> float:
    return float(np.sqrt(mu / radius))


def j2_raan_rate(a: float, e: float, i: float, mu=MU_EARTH, re=R_EARTH, j2=J2_EARTH) -> float:
    """Secular nodal regression dΩ/dt = -1.5 n J2 (Re/p)^2 cos i."""
    n = np.sqrt(mu / a**3)
    p = a * (1.0 - e * e)
    return float(-1.5 * n * j2 * (re / p) ** 2 * np.cos(i))
