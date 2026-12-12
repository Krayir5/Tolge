"""Two-body + J2 gravitational acceleration in an Earth-centred inertial frame.

All functions accept r with shape (3,) or (N, 3) (batch, last axis = xyz).
"""
from __future__ import annotations

import math

import numpy as np

from . import atmosphere
from .constants import J2_EARTH, MU_EARTH, OMEGA_EARTH, R_EARTH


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


def accel_drag(r, v, ballistic, earth_rotation: bool = True):
    """Orbital drag a_d = −½ ρ (C_d A / m) |v_rel| v_rel,  v_rel = v − Ω_E × r.

    ``ballistic`` is C_d A / m [m²/kg] (scalar or (N,) for batch runs).
    """
    v_rel = v - np.cross([0.0, 0.0, OMEGA_EARTH], r) if earth_rotation else v
    h = np.linalg.norm(r, axis=-1) - R_EARTH
    rho = atmosphere.density(h)
    speed = np.linalg.norm(v_rel, axis=-1)
    k = -0.5 * rho * np.asarray(ballistic) * speed
    return k[..., None] * v_rel if np.ndim(k) else k * v_rel


def orbit_rhs(j2: bool = True, ballistic=None, earth_rotation: bool = True, *, patched: bool = False,
              third_body: bool = False, epoch_days: float = 0.0):
    """Return f(t, y) for y = [r, v] (6,) or (N, 6).
    ballistic = C_d A / m [m²/kg] enables atmospheric drag (None → vacuum).
    patched: sphere-of-influence gravity (physics.soi) instead of the Earth alone."""
    if patched:
        from .soi import accel_patched

    def f(t, y):
        r, v = y[..., :3], y[..., 3:6]
        a = accel_patched(r, t, j2, third_body, epoch_days) if patched else accel_gravity(r, j2)
        if ballistic is not None:
            a = a + accel_drag(r, v, ballistic, earth_rotation)
        return np.concatenate([v, a], axis=-1)
    return f


# --- orbital helpers ---------------------------------------------------------

LIFETIME_REENTRY_KM = 120.0
LIFETIME_CAP_DAYS = 36525.0          # 100 years


def orbit_lifetime_days(perigee_km: float, apogee_km: float, ballistic: float,
                        t_inf: float = atmosphere.T_INF_REF, mu: float = MU_EARTH) -> float:
    """Drag lifetime of an orbit [days] in the five-layer atmosphere with solar activity ``t_inf``.

    Orbit-averaged decay da/dt = −β √(μ a) ⟨ρ⟩ (⟨ρ⟩: time average over 24 mean-anomaly samples,
    r = a(1 − e cos E)); drag at perigee lowers the apogee first, so the perigee radius is held until the
    orbit is circular, then the circle decays. Ends at LIFETIME_REENTRY_KM; capped at 100 years.
    β = C_D A / m [m²/kg]."""
    if ballistic <= 0 or not (math.isfinite(perigee_km) and math.isfinite(apogee_km)):
        return LIFETIME_CAP_DAYS                             # no drag, or escaping: it never decays
    rp = R_EARTH + perigee_km * 1e3
    a = R_EARTH + 0.5 * (perigee_km + apogee_km) * 1e3
    if rp - R_EARTH < LIFETIME_REENTRY_KM * 1e3:
        return 0.0
    M = (np.arange(24) + 0.5) * (2 * np.pi / 24)
    t = 0.0
    while t < LIFETIME_CAP_DAYS * 86400.0:
        rp = min(rp, a)
        e = 1.0 - rp / a
        E = M.copy()
        for _ in range(6):                                   # Kepler, Newton
            E -= (E - e * np.sin(E) - M) / (1.0 - e * np.cos(E))
        h = a * (1.0 - e * np.cos(E)) - R_EARTH
        rho = float(np.mean([atmosphere.properties(float(x), t_inf=t_inf)[2] for x in h]))
        if a - R_EARTH < LIFETIME_REENTRY_KM * 1e3 or rho <= 0:
            break
        rate = ballistic * np.sqrt(mu * a) * rho                # m/s
        hs = max(atmosphere.scale_height(atmosphere.properties(rp - R_EARTH, t_inf=t_inf)[0], rp - R_EARTH), 5e3)
        da = min(0.02 * hs, 0.05 * (a - rp) + 0.02 * hs)        # resolve the decay on the scale height
        t += da / rate
        a -= da
        if a < rp:
            rp = a
    return float(min(t / 86400.0, LIFETIME_CAP_DAYS))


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


def semi_major_axis(r, v, mu: float = MU_EARTH):
    return -mu / (2.0 * specific_energy(r, v, mu))


def eccentricity_vector(r, v, mu: float = MU_EARTH):
    rn = np.linalg.norm(r, axis=-1, keepdims=True)
    return np.cross(v, np.cross(r, v)) / mu - r / rn


def arg_perigee(r, v, mu: float = MU_EARTH):
    """Argument of perigee ω (rad), angle from ascending node to the eccentricity vector."""
    h = np.cross(r, v)
    n = np.stack([-h[..., 1], h[..., 0], np.zeros_like(h[..., 0])], axis=-1)
    e = eccentricity_vector(r, v, mu)
    nn = n / np.linalg.norm(n, axis=-1, keepdims=True)
    cosw = np.sum(nn * e, axis=-1) / np.linalg.norm(e, axis=-1)
    w = np.arccos(np.clip(cosw, -1, 1))
    return np.where(e[..., 2] < 0, 2 * np.pi - w, w)


def j2_argp_rate(a: float, e: float, i: float, mu=MU_EARTH, re=R_EARTH, j2=J2_EARTH) -> float:
    """Secular apsidal rotation dω/dt = ¾ n J2 (Re/p)² (5 cos² i − 1)."""
    n = np.sqrt(mu / a**3)
    p = a * (1.0 - e * e)
    return float(0.75 * n * j2 * (re / p) ** 2 * (5.0 * np.cos(i) ** 2 - 1.0))


def circular_decay_rate(a: float, ballistic: float, rho: float, mu: float = MU_EARTH) -> float:
    """da/dt = −ρ (C_d A/m) √(μ a) for a near-circular orbit (Gauss equations;
    caganmakale §5 with C_b = C_d A / 2m). Decay time ∝ 1 / ballistic."""
    return float(-rho * ballistic * np.sqrt(mu * a))


def j2_raan_rate(a: float, e: float, i: float, mu=MU_EARTH, re=R_EARTH, j2=J2_EARTH) -> float:
    """Secular nodal regression dΩ/dt = -1.5 n J2 (Re/p)^2 cos i."""
    n = np.sqrt(mu / a**3)
    p = a * (1.0 - e * e)
    return float(-1.5 * n * j2 * (re / p) ** 2 * np.cos(i))
