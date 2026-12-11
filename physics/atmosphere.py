"""Atmosphere: US Standard Atmosphere 1976 / ISA layered model (0–86 km) with
the piecewise-exponential Vallado fit above, plus non-standard-day and density
dispersion inputs.

ISA (geopotential altitude H = r0 z / (r0 + z), r0 = 6 356 766 m):
    T = T_b + L_b (H − H_b)
    L_b ≠ 0:  p = p_b (T / T_b)^(−g0 / (R L_b))
    L_b = 0:  p = p_b exp(−g0 (H − H_b) / (R T_b))
    ρ = p / (R T),  a = sqrt(γ R T),  μ = 1.458e-6 T^1.5 / (T + 110.4)  (Sutherland)
Non-standard day: T = T_ISA + ΔT (pressure altitude kept), ρ = p/(R T)·(1+δρ).
Above 86 km the exponential table is scaled so density stays continuous at
86 km; the scale blends linearly back to 1 by 150 km.
"""
from __future__ import annotations

import bisect
import math

import numpy as np

G0 = 9.80665
R_AIR = 287.05287          # J/(kg K), US76: R*/M0
GAMMA = 1.4
R0_GEOPOT = 6356766.0      # m
ISA_TOP = 86000.0          # m geometric (84.852 km geopotential)

# geopotential base altitude [m], lapse rate [K/m]
_LAYERS = [(0.0, -0.0065), (11000.0, 0.0), (20000.0, 0.0010), (32000.0, 0.0028),
           (47000.0, 0.0), (51000.0, -0.0028), (71000.0, -0.0020)]
_HB = [h for h, _ in _LAYERS]
_TB, _PB = [288.15], [101325.0]
for (h0, lapse), (h1, _) in zip(_LAYERS, _LAYERS[1:]):   # derive bases → exactly continuous
    t0, p0 = _TB[-1], _PB[-1]
    t1 = t0 + lapse * (h1 - h0)
    p1 = p0 * (t1 / t0) ** (-G0 / (R_AIR * lapse)) if lapse else p0 * math.exp(-G0 * (h1 - h0) / (R_AIR * t0))
    _TB.append(t1)
    _PB.append(p1)

# Vallado Table 8-4: base altitude [km], base density [kg/m^3], scale height [km]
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
_EH = list(_TABLE[:, 0] * 1e3)
_ER = list(_TABLE[:, 1])
_ES = list(_TABLE[:, 2] * 1e3)
_BLEND_TOP = 150000.0


def geopotential(z: float) -> float:
    return R0_GEOPOT * z / (R0_GEOPOT + z)


def _isa_tp(z: float):
    H = geopotential(z)
    i = bisect.bisect_right(_HB, H) - 1
    lapse = _LAYERS[i][1]
    T = _TB[i] + lapse * (H - _HB[i])
    if lapse:
        p = _PB[i] * (T / _TB[i]) ** (-G0 / (R_AIR * lapse))
    else:
        p = _PB[i] * math.exp(-G0 * (H - _HB[i]) / (R_AIR * _TB[i]))
    return T, p


def _rho_exp(z: float) -> float:
    i = max(bisect.bisect_right(_EH, z) - 1, 0)
    return _ER[i] * math.exp(-(z - _EH[i]) / _ES[i])


_T_TOP, _P_TOP = _isa_tp(ISA_TOP)
_RHO_SCALE_TOP = (_P_TOP / (R_AIR * _T_TOP)) / _rho_exp(ISA_TOP)


def properties(h: float, delta_T: float = 0.0, density_scale: float = 1.0):
    """Scalar fast path. Returns (T [K], p [Pa], rho [kg/m^3], a [m/s])."""
    z = h if h > 0.0 else 0.0
    if z <= ISA_TOP:
        T, p = _isa_tp(z)
        T += delta_T
        rho = p / (R_AIR * T)
    else:
        k = 1.0 + (_RHO_SCALE_TOP - 1.0) * max(0.0, (_BLEND_TOP - z) / (_BLEND_TOP - ISA_TOP))
        T = _T_TOP + delta_T
        rho = _rho_exp(z) * k
        p = rho * R_AIR * T
    return T, p, rho * density_scale, math.sqrt(GAMMA * R_AIR * T)


def density(h, delta_T: float = 0.0, density_scale: float = 1.0):
    """Air density [kg/m^3] at geometric altitude h [m] (scalar or array)."""
    if np.ndim(h) == 0:
        return properties(float(h), delta_T, density_scale)[2]
    return np.array([properties(float(x), delta_T, density_scale)[2] for x in np.ravel(h)]).reshape(np.shape(h))


def speed_of_sound(h, delta_T: float = 0.0):
    return properties(float(h), delta_T)[3]


def viscosity(T: float) -> float:
    """Sutherland's law [Pa s]."""
    return 1.458e-6 * T**1.5 / (T + 110.4)


def dynamic_pressure(rho, speed):
    """q = ½ ρ V²  [Pa]."""
    return 0.5 * rho * speed * speed
