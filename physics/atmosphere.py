"""Exponential piecewise atmosphere (US Standard 1976 fit, Vallado Table 8-4)
and dynamic pressure. Valid 0 – ~1000 km; above that the last layer is extended.
"""
from __future__ import annotations

import numpy as np

# base altitude [km], base density [kg/m^3], scale height [km]
_TABLE = np.array([
    (0, 1.225, 7.249), (25, 3.899e-2, 6.349), (30, 1.774e-2, 6.682),
    (40, 3.972e-3, 7.554), (50, 1.057e-3, 8.382), (60, 3.206e-4, 7.714),
    (70, 8.770e-5, 6.549), (80, 1.905e-5, 5.799), (90, 3.396e-6, 5.382),
    (100, 5.297e-7, 5.877), (110, 9.661e-8, 7.263), (120, 2.438e-8, 9.473),
    (130, 8.484e-9, 12.636), (140, 3.845e-9, 16.149), (150, 2.070e-9, 22.523),
    (180, 5.464e-10, 29.740), (200, 2.789e-10, 37.105), (250, 7.248e-11, 45.546),
    (300, 2.418e-11, 53.628), (350, 9.518e-12, 53.298), (400, 3.725e-12, 58.515),
    (450, 1.585e-12, 60.828), (500, 6.967e-13, 63.822), (600, 1.454e-13, 71.835),
    (700, 3.614e-14, 88.667), (800, 1.170e-14, 124.64), (900, 5.245e-15, 181.05),
    (1000, 3.019e-15, 268.00),
])
_H0 = _TABLE[:, 0] * 1e3
_RHO0 = _TABLE[:, 1]
_HS = _TABLE[:, 2] * 1e3


def density(h):
    """Air density [kg/m^3] at geometric altitude h [m] (scalar or array)."""
    h = np.asarray(h, dtype=float)
    hc = np.maximum(h, 0.0)
    idx = np.clip(np.searchsorted(_H0, hc, side="right") - 1, 0, len(_H0) - 1)
    rho = _RHO0[idx] * np.exp(-(hc - _H0[idx]) / _HS[idx])
    return float(rho) if rho.ndim == 0 else rho


def dynamic_pressure(rho, speed):
    """q = ½ ρ V²  [Pa]."""
    return 0.5 * rho * speed * speed
