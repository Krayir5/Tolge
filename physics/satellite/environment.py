"""Orbit geometry for verification: sun vector from the beta angle and a
smoothed cylindrical Earth shadow (smoothing keeps the RK4 right-hand side
continuous across the terminator; width ≈ penumbra scale)."""
from __future__ import annotations

import math

import numpy as np

from ..constants import MU_EARTH, R_EARTH

SOLAR_FLUX = 1361.0          # W/m² (TSI at 1 AU)
EARTH_IR = 237.0             # W/m² outgoing long-wave
ALBEDO = 0.30
SRP_PRESSURE = SOLAR_FLUX / 299792458.0   # N/m²
SHADOW_WIDTH = 20e3          # m, terminator smoothing


def orbit_initial_state(altitude, inclination_deg, raan_deg=0.0):
    r0 = R_EARTH + altitude
    i, O = math.radians(inclination_deg), math.radians(raan_deg)
    node = np.array([math.cos(O), math.sin(O), 0.0])
    normal = np.array([math.sin(i) * math.sin(O), -math.sin(i) * math.cos(O), math.cos(i)])
    v = math.sqrt(MU_EARTH / r0)
    return np.concatenate([r0 * node, v * np.cross(normal, node)]), node, normal


def sun_vector(node, normal, beta_deg):
    """Unit vector to the Sun at angle β above the orbit plane (anti-node side
    → eclipse centred on the descending node)."""
    b = math.radians(beta_deg)
    s = math.cos(b) * node + math.sin(b) * normal
    return s / np.linalg.norm(s)


def illumination(r, s):
    """1 = full sun, 0 = umbra (cylindrical shadow, tanh-smoothed edge)."""
    d = float(r @ s)
    if d >= 0.0:
        return 1.0
    perp = math.sqrt(max(float(r @ r) - d * d, 0.0))
    return 0.5 * (1.0 - math.tanh((R_EARTH - perp) / SHADOW_WIDTH))


def eclipse_fraction_analytic(altitude, beta_deg):
    """Fraction of the orbit in shadow (cylindrical model):
    f = acos( sqrt(h² + 2 R h) / ((R + h) cos β) ) / π."""
    r = R_EARTH + altitude
    c = math.sqrt(altitude**2 + 2 * R_EARTH * altitude) / (r * math.cos(math.radians(beta_deg)))
    return 0.0 if c >= 1.0 else math.acos(c) / math.pi


def orbital_period(altitude):
    return 2 * math.pi * math.sqrt((R_EARTH + altitude) ** 3 / MU_EARTH)
