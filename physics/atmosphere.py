"""Atmosphere, 0 km to space: all five layers, continuous and smooth.

Layers (boundaries where the temperature gradient changes sign, plus the exobase):

    troposphere   0 – 11 km (geopotential)   T falls 6.5 K/km; weather, wind shear, gusts, icing
    stratosphere  11 – 51 km                 isothermal, then warming (ozone); jet stream below, max-q
    mesosphere    51 – 86 km (geometric)     T falls to the mesopause minimum (~187 K)
    thermosphere  86 km – exobase            T rises to T∞ (solar EUV); orbital drag set by solar activity
    exosphere     above the exobase          collisionless: mean free path > scale height, drag ≈ 0

0–86 km: US Standard Atmosphere 1976 / ISA (geopotential H = r0 z / (r0 + z), r0 = 6 356 766 m):
    T = T_b + L_b (H − H_b)
    L_b ≠ 0:  p = p_b (T / T_b)^(−g0 / (R L_b))
    L_b = 0:  p = p_b exp(−g0 (H − H_b) / (R T_b))
    ρ = p / (R T),  a = sqrt(γ R T),  μ = 1.458e-6 T^1.5 / (T + 110.4)  (Sutherland)
Non-standard day: T = T_ISA + ΔT (pressure altitude kept), ρ = p/(R T)·(1+δρ).

Above 86 km (US76 thermosphere temperature, geometric z):
    86–91 km   T = 186.87 K (mesopause)
    91–110 km  elliptical arc T = 263.19 − 76.32 √(1 − ((z − 91)/19.94)²)
    110–120 km T = 240 + 12 (z − 110)
    > 120 km   Bates profile T = T∞ − (T∞ − 360) exp(−λ ξ),  ξ = (z − 120)(R + 120)/(R + z),
               λ = 12 / (T∞ − 360)  (so dT/dz = 12 K/km at 120 km: C¹)
Reference density (T∞ = 1000 K): monotone cubic Hermite (Fritsch–Carlson) in ln ρ through the
Vallado Table 8-4 nodes, anchored at the ISA value and slope at 86 km, so ρ and dρ/dz are continuous
everywhere (no steps for RK4 to trip on). Beyond 1000 km: the last scale height.
Solar activity: T∞ = 1000 K + 3.24 (F10.7 − 150) + 1.3 (Ap − 15) (Jacchia-type sensitivities);
the scale height above 120 km goes with T, so
    ln ρ(z) = ln ρ_ref(z) + c (ln ρ_ref(z) − ln ρ₁₂₀)(T_ref(z)/T(z) − 1),  c = 0.6
(= ρ_ref when T∞ = 1000 K; c calibrates the swing to MSIS-class solar max/min at 400–600 km),
which is C¹ at 120 km; above ~600 km (helium) the term levels off. Composition: mean molar mass M(z) from US76 (N₂/O₂ → O → He), p = ρ R* T / M,
γ from 1.4 (diatomic) to 5/3 (atomic). The ΔT of a non-standard day is faded out over 86–150 km.
Exobase: the height where the mean free path λ = 1/(√2 σ n) equals the scale height H = R* T/(M g);
it rises with solar activity (≈ 490 km at the reference, higher at solar maximum).
"""
from __future__ import annotations

import bisect
import math
from functools import lru_cache

import numpy as np

G0 = 9.80665
R_AIR = 287.05287          # J/(kg K), US76: R*/M0
R_STAR = 8.31432           # J/(mol K)
M0 = 0.0289644             # kg/mol, sea-level molar mass
N_A = 6.022169e23
GAMMA = 1.4
R0_GEOPOT = 6356766.0      # m
R_EARTH_US76 = 6356.766    # km (US76 thermosphere formulas)
ISA_TOP = 86000.0          # m geometric (84.852 km geopotential)
SIGMA_COLL = 3.0e-19       # m², effective collision cross-section (N₂/O mix)
T_INF_REF = 1000.0         # K, US76 exospheric temperature (F10.7 = 150, Ap = 15)
LAYERS = ("troposphere", "stratosphere", "mesosphere", "thermosphere", "exosphere")
TROPOPAUSE_H, STRATOPAUSE_H = 11000.0, 51000.0      # geopotential m
MESOPAUSE_Z = ISA_TOP                               # geometric m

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

# US76 mean molar mass [g/mol] vs geometric altitude [km]
_MOLAR = ((86, 28.9644), (100, 28.40), (110, 27.27), (120, 26.20), (150, 24.10), (200, 21.30), (250, 19.19),
          (300, 17.73), (400, 15.98), (500, 14.33), (600, 11.51), (700, 8.17), (800, 5.54), (900, 4.40),
          (1000, 3.94))
_MZ = [z * 1e3 for z, _ in _MOLAR]
_MM = [m * 1e-3 for _, m in _MOLAR]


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


_T_TOP, _P_TOP = _isa_tp(ISA_TOP)
_RHO_TOP = _P_TOP / (R_AIR * _T_TOP)


def _isa_dlnrho(z: float) -> float:
    """d ln ρ / dz of the ISA at geometric z (top layer, 71–86 km)."""
    H = geopotential(z)
    i = bisect.bisect_right(_HB, H) - 1
    lapse = _LAYERS[i][1]
    T = _TB[i] + lapse * (H - _HB[i])
    dH = (R0_GEOPOT / (R0_GEOPOT + z)) ** 2
    # ln ρ = ln p − ln T:  d ln p/dH = −g0/(R T),  d ln T/dH = L/T
    return (-G0 / (R_AIR * T) - lapse / T) * dH


# --- reference thermosphere density: monotone cubic Hermite in ln ρ -----------------------------
_NZ = [ISA_TOP] + [float(z) * 1e3 for z in _TABLE[:, 0] if z >= 90]
_NL = [math.log(_RHO_TOP)] + [math.log(r) for z, r in zip(_TABLE[:, 0], _TABLE[:, 1]) if z >= 90]
_TOP_SLOPE = -1.0 / (_TABLE[-1, 2] * 1e3)


def _pchip_slopes(x, y, d0, dn):
    n = len(x)
    h = [x[i + 1] - x[i] for i in range(n - 1)]
    s = [(y[i + 1] - y[i]) / h[i] for i in range(n - 1)]
    d = [0.0] * n
    d[0], d[-1] = d0, dn
    for i in range(1, n - 1):
        if s[i - 1] * s[i] <= 0:
            d[i] = 0.0
        else:   # weighted harmonic mean (Fritsch–Butland), keeps the curve monotone
            w1, w2 = 2 * h[i] + h[i - 1], h[i] + 2 * h[i - 1]
            d[i] = (w1 + w2) / (w1 / s[i - 1] + w2 / s[i])
    return d


_ND = _pchip_slopes(_NZ, _NL, _isa_dlnrho(ISA_TOP), _TOP_SLOPE)


def _ln_rho_ref(z: float) -> float:
    if z >= _NZ[-1]:
        return _NL[-1] + _TOP_SLOPE * (z - _NZ[-1])
    i = bisect.bisect_right(_NZ, z) - 1
    h = _NZ[i + 1] - _NZ[i]
    s = (z - _NZ[i]) / h
    s2, s3 = s * s, s * s * s
    return ((2 * s3 - 3 * s2 + 1) * _NL[i] + (s3 - 2 * s2 + s) * h * _ND[i]
            + (-2 * s3 + 3 * s2) * _NL[i + 1] + (s3 - s2) * h * _ND[i + 1])


_LN_RHO_120 = None   # set below


def thermosphere_temperature(z: float, t_inf: float = T_INF_REF) -> float:
    """US76 kinetic temperature above 86 km [K], exospheric temperature ``t_inf``."""
    zk = z / 1e3
    if zk <= 91.0:
        return _T_TOP
    if zk <= 110.0:
        u = (zk - 91.0) / -19.9429
        s = (zk - 91.0) / 19.0          # US76's arc starts at 186.8673 K; ours at the ISA's 186.946 K:
        w = 1.0 - s * s * (3.0 - 2.0 * s)  # fade the 0.08 K offset out by 110 km (C¹ at both ends)
        return 263.1905 - 76.3232 * math.sqrt(max(1.0 - u * u, 0.0)) + _T91_OFFSET * w
    if zk <= 120.0:
        return 240.0 + 12.0 * (zk - 110.0)
    xi = (zk - 120.0) * (R_EARTH_US76 + 120.0) / (R_EARTH_US76 + zk)
    return t_inf - (t_inf - 360.0) * math.exp(-12.0 / (t_inf - 360.0) * xi)


_T91_OFFSET = _T_TOP - (263.1905 - 76.3232)


def exospheric_t_inf(f107: float = 150.0, ap: float = 15.0) -> float:
    """Exospheric temperature [K] for this model: US76's 1000 K at F10.7 = 150, Ap = 15, with Jacchia
    sensitivities 3.24 K/sfu and 1.3 K per Ap. Bounded below by 600 K (deep solar minimum)."""
    return max(T_INF_REF + 3.24 * (f107 - 150.0) + 1.3 * (ap - 15.0), 600.0)


SOLAR_KNEE, SOLAR_SPAN = 500e3, 200e3      # m: the solar term levels off above ~600 km (helium)
SOLAR_GAIN = 0.6     # pure H ∝ T overstates it: ×0.6 gives ≈ ×3.5 (max) / ×0.14 (min) at 400 km, MSIS-like


def _solar_ln_ratio(z: float, t_inf: float) -> float:
    """ln(ρ/ρ_ref) from the hotter/cooler thermosphere. Above SOLAR_KNEE the altitude entering it is
    softly capped (z_s = knee + span·tanh((z − knee)/span), C¹), since helium — insensitive to T∞ —
    takes over there; otherwise the power law would overstate solar-maximum density by ×10 at 1000 km."""
    if z > SOLAR_KNEE:
        z = SOLAR_KNEE + SOLAR_SPAN * math.tanh((z - SOLAR_KNEE) / SOLAR_SPAN)
    lr = _ln_rho_ref(z)
    k = thermosphere_temperature(z) / thermosphere_temperature(z, t_inf)
    return SOLAR_GAIN * (lr - _LN_RHO_120) * (k - 1.0)


def _ln_rho_upper(z: float, t_inf: float) -> float:
    lr = _ln_rho_ref(z)
    if z <= 120e3 or t_inf == T_INF_REF:
        return lr
    return lr + _solar_ln_ratio(z, t_inf)


_LN_RHO_120 = _ln_rho_ref(120e3)


def solar_density_ratio(z: float, t_inf: float) -> float:
    """ρ(z; T∞) / ρ(z; reference). 1 at and below 120 km."""
    if z <= 120e3 or t_inf == T_INF_REF:
        return 1.0
    return math.exp(_ln_rho_upper(z, t_inf) - _ln_rho_ref(z))


def molar_mass(z: float) -> float:
    """Mean molar mass [kg/mol] (US76 composition)."""
    if z <= ISA_TOP:
        return M0
    if z >= _MZ[-1]:
        return _MM[-1]
    i = bisect.bisect_right(_MZ, z) - 1
    return _MM[i] + (_MM[i + 1] - _MM[i]) * (z - _MZ[i]) / (_MZ[i + 1] - _MZ[i])


def _gamma(M: float) -> float:
    x = min(max((M0 - M) / (M0 - 0.016), 0.0), 1.0)          # share of atomic species
    return 1.4 + (5.0 / 3.0 - 1.4) * x


def _fade(z: float) -> float:
    """1 at 86 km → 0 at 150 km, C¹ (smoothstep)."""
    if z <= ISA_TOP:
        return 1.0
    if z >= 150e3:
        return 0.0
    s = (z - ISA_TOP) / (150e3 - ISA_TOP)
    return 1.0 - s * s * (3.0 - 2.0 * s)


def properties(h: float, delta_T: float = 0.0, density_scale: float = 1.0, t_inf: float = T_INF_REF):
    """Scalar fast path. Returns (T [K], p [Pa], rho [kg/m^3], a [m/s])."""
    z = h if h > 0.0 else 0.0
    if z <= ISA_TOP:
        T, p = _isa_tp(z)
        T += delta_T
        rho = p / (R_AIR * T)
        a = math.sqrt(GAMMA * R_AIR * T)
    else:
        w = _fade(z)
        T0 = thermosphere_temperature(z, t_inf)
        rho = math.exp(_ln_rho_upper(z, t_inf))
        if delta_T and w:                  # keep ρ continuous with the non-standard day at 86 km
            rho *= 1.0 + (_T_TOP / (_T_TOP + delta_T) - 1.0) * w
        T = T0 + delta_T * w
        M = molar_mass(z)
        p = rho * R_STAR * T / M
        a = math.sqrt(_gamma(M) * R_STAR * T / M)
    return T, p, rho * density_scale, a


def density(h, delta_T: float = 0.0, density_scale: float = 1.0, t_inf: float = T_INF_REF):
    """Air density [kg/m^3] at geometric altitude h [m] (scalar or array)."""
    if np.ndim(h) == 0:
        return properties(float(h), delta_T, density_scale, t_inf)[2]
    return np.array([properties(float(x), delta_T, density_scale, t_inf)[2]
                     for x in np.ravel(h)]).reshape(np.shape(h))


def speed_of_sound(h, delta_T: float = 0.0):
    return properties(float(h), delta_T)[3]


def viscosity(T: float) -> float:
    """Sutherland's law [Pa s]."""
    return 1.458e-6 * T**1.5 / (T + 110.4)


def dynamic_pressure(rho, speed):
    """q = ½ ρ V²  [Pa]."""
    return 0.5 * rho * speed * speed


# --- rarefaction, layers -------------------------------------------------------------------------

def mean_free_path(rho: float, z: float) -> float:
    """λ = M / (√2 σ N_A ρ) [m] (hard-sphere)."""
    if rho <= 0.0:
        return math.inf
    return molar_mass(z) / (math.sqrt(2.0) * SIGMA_COLL * N_A * rho)


def scale_height(T: float, z: float) -> float:
    g = G0 * (R0_GEOPOT / (R0_GEOPOT + z)) ** 2
    return R_STAR * T / (molar_mass(z) * g)


@lru_cache(maxsize=64)
def _exobase(t_inf_rounded: float) -> float:
    lo, hi = 150e3, 3000e3                 # λ < H at lo, λ > H at hi
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        T, _, rho, _ = properties(mid, t_inf=t_inf_rounded)
        if mean_free_path(rho, mid) < scale_height(T, mid):
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def exobase_altitude(t_inf: float = T_INF_REF) -> float:
    """Height [m] where the mean free path equals the scale height (cached per 1 K of T∞)."""
    return _exobase(round(float(t_inf)))


def layer_index(h: float, t_inf: float = T_INF_REF) -> int:
    z = h if h > 0.0 else 0.0
    if z > ISA_TOP:
        return 4 if z >= exobase_altitude(t_inf) else 3
    H = geopotential(z)
    return 0 if H < TROPOPAUSE_H else 1 if H < STRATOPAUSE_H else 2


def layer(h: float, t_inf: float = T_INF_REF) -> str:
    """Atmospheric layer at geometric altitude h [m]."""
    return LAYERS[layer_index(h, t_inf)]


def layer_bounds(t_inf: float = T_INF_REF) -> dict:
    """Geometric altitude ranges [m] of the five layers."""
    def z_of(H):
        return R0_GEOPOT * H / (R0_GEOPOT - H)
    tp, sp, xb = z_of(TROPOPAUSE_H), z_of(STRATOPAUSE_H), exobase_altitude(t_inf)
    return {"troposphere": (0.0, tp), "stratosphere": (tp, sp), "mesosphere": (sp, MESOPAUSE_Z),
            "thermosphere": (MESOPAUSE_Z, xb), "exosphere": (xb, math.inf)}


def local(h: float, delta_T: float = 0.0, density_scale: float = 1.0, t_inf: float = T_INF_REF,
          length_m: float = 1.0) -> dict:
    """Everything about the air at h, for telemetry: layer, T, p, ρ, a, molar mass, mean free path,
    Knudsen number on ``length_m`` and the flow regime."""
    T, p, rho, a = properties(h, delta_T, density_scale, t_inf)
    z = max(h, 0.0)
    mfp = mean_free_path(rho, z)
    kn = mfp / length_m if length_m > 0 else math.inf
    return {"layer": layer(z, t_inf), "T": T, "p": p, "rho": rho, "a": a, "M": molar_mass(z),
            "mfp": mfp, "kn": kn, "regime": flow_regime(kn)}


# Knudsen bridging (continuum → free molecular). Wilmoth-type: b = sin²(π/8 (3 + log₁₀ Kn)) for
# 10⁻³ < Kn < 10, 0 below, 1 above; C¹ at both ends.
KN_CONTINUUM, KN_FREE = 1e-3, 10.0


def bridge(kn: float) -> float:
    if kn <= KN_CONTINUUM:
        return 0.0
    if kn >= KN_FREE:
        return 1.0
    return math.sin(math.pi / 8.0 * (3.0 + math.log10(kn))) ** 2


def flow_regime(kn: float) -> str:
    return ("continuum" if kn < KN_CONTINUUM else "slip" if kn < 0.1 else "transitional" if kn < KN_FREE
            else "free molecular")
