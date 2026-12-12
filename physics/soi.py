"""Patched conics: sphere-of-influence (SOI) gravity for the Earth, the Moon and the planets.

A full N-body sum is too slow for a low-end PC at every RK4 stage, and the simulator's state
stays Earth-centred (ECI, z along the pole). Instead one body is the dominant one at a time:
the body whose sphere of influence

    r_SOI = a (m / M)^(2/5)          (Laplace; a: orbit radius about the parent of mass M)

holds the spacecraft (the smallest such sphere wins: Moon inside Earth inside the Sun's
reach). The spacecraft then follows a two-body conic about that body; crossing an SOI boundary
switches the centre, and the trajectory's reference with it (``SoiMonitor`` logs each switch).

In Earth-centred coordinates the acceleration is the dominant body's pull plus the acceleration
of the frame itself, so the motion relative to that body is an exact conic:

    Earth SOI:  a = -mu_E r/|r|³ (+ J2)
    Moon SOI:   a = -mu_M d/|d|³ + a_Moon,             d = r - r_Moon
    planet SOI: a = -mu_P d/|d|³ + a_P - a_E           (heliocentric, d = R - R_P)
    Sun:        a = -mu_S R/|R|³ - a_E,                R = r + R_E (heliocentric position)

Optional perturbation (``third_body=True``): inside the Earth's SOI the tidal pull of the Moon
and the Sun, mu_b [(r_b - r)/|r_b - r|³ - r_b/|r_b|³], is added to the conic.

Ephemerides are circular (mean motion, J2000 mean longitudes, ecliptic tilt 23.439°): enough for
SOI hand-offs and to keep the cost to a few trig calls. Below FAST_R (250,000 km, well inside the
Moon SOI's inner edge at ≈318,000 km) the ephemerides are not even evaluated: every launch,
orbit and re-entry runs exactly the old two-body + J2 model at the old cost.

t is the simulation time [s]; ``epoch_days`` is the days from J2000 at t = 0.
"""
from __future__ import annotations

import math

import numpy as np

from .constants import MU_EARTH, R_EARTH
from .gravity import accel_gravity

AU = 1.495978707e11                  # m
DAY = 86400.0
MU_SUN = 1.32712440018e20            # m³/s²
OBLIQUITY = math.radians(23.439)     # ecliptic → equator (J2000)
FAST_R = 2.5e8                       # m: below this (and no perturbation) plain Earth gravity

# name: mu [m³/s²], radius [m], parent, orbit radius a [m], period [d], mean longitude at J2000 [deg],
#       inclination to the ecliptic [deg], ascending node [deg]
BODIES = {
    "earth": dict(mu=MU_EARTH, radius=R_EARTH, parent="sun", a=AU, period=365.25636, L0=100.464, inc=0.0, node=0.0),
    "moon": dict(mu=4.9048695e12, radius=1737.4e3, parent="earth", a=3.844e8, period=27.321661, L0=218.316,
                 inc=5.145, node=125.045),
    "venus": dict(mu=3.24858592e14, radius=6051.8e3, parent="sun", a=0.723332 * AU, period=224.701, L0=181.979,
                  inc=0.0, node=0.0),
    "mars": dict(mu=4.282837e13, radius=3389.5e3, parent="sun", a=1.523679 * AU, period=686.98, L0=355.453,
                 inc=0.0, node=0.0),
}
PLANETS = ("venus", "mars")          # heliocentric bodies with an SOI of their own besides the Earth


def soi_radius(a: float, m: float, M: float) -> float:
    """Laplace sphere of influence of a body of mass (or mu) m on an orbit of radius a about M."""
    return float(a) * (float(m) / float(M)) ** 0.4


def _parent_mu(b):
    return MU_SUN if BODIES[b]["parent"] == "sun" else BODIES[BODIES[b]["parent"]]["mu"]


SOI = {b: soi_radius(BODIES[b]["a"], BODIES[b]["mu"], _parent_mu(b)) for b in BODIES}


def _rot_x(v, ang):
    c, s = math.cos(ang), math.sin(ang)
    return np.array([v[0], c * v[1] - s * v[2], s * v[1] + c * v[2]])


def _circular(b: str, t: float, epoch_days: float):
    """Position and acceleration of body b about its parent, equatorial (ECI) axes."""
    k = BODIES[b]
    n = 2.0 * math.pi / (k["period"] * DAY)
    lam = math.radians(k["L0"]) + n * (t + epoch_days * DAY)
    node, inc = math.radians(k["node"]), math.radians(k["inc"])
    u = lam - node                                       # argument of latitude
    x, y = math.cos(u), math.sin(u)
    ci, si, cn, sn = math.cos(inc), math.sin(inc), math.cos(node), math.sin(node)
    ecl = k["a"] * np.array([cn * x - sn * ci * y, sn * x + cn * ci * y, si * y])
    p = _rot_x(ecl, OBLIQUITY)
    return p, -n * n * p                                 # circular: a = -n² r (kinematic, exact)


def ephemeris(t: float, epoch_days: float = 0.0) -> dict:
    """{body: (position, acceleration)}: the Moon about the Earth (geocentric), the Earth and the
    planets about the Sun (heliocentric); ECI axes, m and m/s²."""
    return {b: _circular(b, t, epoch_days) for b in BODIES}


def dominant_body(r, t: float = 0.0, epoch_days: float = 0.0, eph: dict | None = None) -> str:
    """The body whose sphere of influence holds the Earth-centred position r: the smallest one wins."""
    r = np.asarray(r, dtype=float)
    rn = float(np.linalg.norm(r))
    if rn < FAST_R:
        return "earth"
    eph = eph or ephemeris(t, epoch_days)
    if np.linalg.norm(r - eph["moon"][0]) < SOI["moon"]:
        return "moon"
    if rn < SOI["earth"]:
        return "earth"
    R = r + eph["earth"][0]
    for b in PLANETS:
        if np.linalg.norm(R - eph[b][0]) < SOI[b]:
            return b
    return "sun"


def _pull(d, mu):
    n = np.linalg.norm(d, axis=-1, keepdims=True)
    return -mu * d / n ** 3


def _tidal(r, rb, mu):
    """Third-body perturbation in a frame centred on the attracting body (rb: third body)."""
    d = rb - r
    return mu * (d / np.linalg.norm(d, axis=-1, keepdims=True) ** 3 - rb / np.linalg.norm(rb) ** 3)


def accel_patched(r, t: float = 0.0, j2: bool = True, third_body: bool = False, epoch_days: float = 0.0):
    """Earth-centred acceleration under patched conics (module docstring); r: (3,) or (N, 3)."""
    r = np.asarray(r, dtype=float)
    rn = np.linalg.norm(r, axis=-1)
    if not third_body and np.all(rn < FAST_R):          # every Earth-bound flight: no ephemeris at all
        return accel_gravity(r, j2)
    eph = ephemeris(t, epoch_days)
    single = r.ndim == 1
    rs = r.reshape(-1, 3)
    out = np.empty_like(rs)
    for i, ri in enumerate(rs):                         # (N, 3) only for batch propagation: rare and small
        out[i] = _accel_one(ri, j2, third_body, eph)
    return out[0] if single else out


def _accel_one(r, j2, third_body, eph):
    body = dominant_body(r, eph=eph)
    if body == "earth":
        a = accel_gravity(r, j2)
        if third_body:
            a = a + _tidal(r, eph["moon"][0], BODIES["moon"]["mu"]) + _tidal(r, -eph["earth"][0], MU_SUN)
        return a
    if body == "moon":
        pm, am = eph["moon"]
        return _pull(r - pm, BODIES["moon"]["mu"]) + am
    RE, aE = eph["earth"]
    R = r + RE
    if body == "sun":
        return _pull(R, MU_SUN) - aE
    pp, ap = eph[body]
    return _pull(R - pp, BODIES[body]["mu"]) + ap - aE


def relative_state(body: str, r, v, t: float = 0.0, epoch_days: float = 0.0):
    """Position and velocity relative to ``body`` (circular ephemeris velocities: n × r)."""
    r, v = np.asarray(r, dtype=float), np.asarray(v, dtype=float)
    if body == "earth":
        return r, v

    def vel(b):
        p, _ = _circular(b, t, epoch_days)
        k = BODIES[b]
        n = 2.0 * math.pi / (k["period"] * DAY)
        inc, node = math.radians(k["inc"]), math.radians(k["node"])
        h = _rot_x(np.array([math.sin(inc) * math.sin(node), -math.sin(inc) * math.cos(node), math.cos(inc)]), OBLIQUITY)
        return p, n * np.cross(h, p)

    if body == "moon":
        p, w = vel("moon")
        return r - p, v - w
    pE, vE = vel("earth")
    if body == "sun":
        return r + pE, v + vE
    pB, vB = vel(body)
    return r + pE - pB, v + vE - vB


class SoiMonitor:
    """Logs every sphere-of-influence crossing as {"kind": "soi", "from", "to", ...}: the dominant
    body (the centre of the conic and of the trajectory's reference) switches there."""
    key = "soi"

    def __init__(self, epoch_days: float = 0.0):
        self.epoch_days = float(epoch_days)
        self.body = "earth"
        self.transitions = []
        self.max_range_km = 0.0

    def on_events(self, sim, entries, y):
        pass

    def after_step(self, sim, t0, y0, t1, y1):
        r = y1[0:3]
        rn = float(np.linalg.norm(r))
        if not math.isfinite(rn):
            return
        self.max_range_km = max(self.max_range_km, rn / 1e3)
        if rn < FAST_R and self.body == "earth":
            return                                       # the usual case: one norm per step
        to = dominant_body(r, t1, self.epoch_days)
        if to == self.body:
            return
        d, w = relative_state(to, r, y1[3:6], t1, self.epoch_days)
        e = {"kind": "soi", "t": float(t1), "from": self.body, "to": to,
             "r_rel_km": float(np.linalg.norm(d)) / 1e3, "v_rel_kms": float(np.linalg.norm(w)) / 1e3,
             "soi_km": (SOI[to] / 1e3) if to in SOI else None}
        self.transitions.append(e)
        sim.log.append(e)
        self.body = to

    def summary(self):
        return {"body": self.body, "transitions": [dict(e) for e in self.transitions],
                "max_range_km": self.max_range_km}
