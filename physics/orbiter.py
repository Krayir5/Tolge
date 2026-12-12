"""Deployed spacecraft that stay in orbit: the satellite and the space-station module.

The launch run ends a few seconds after the payload is released (physics/separation.py:
DEPLOY_COAST_S, so a live run keeps its 30 s wall budget). The payload itself does not end
there: this module follows it on from the handoff state (physics/separation.handoff_state) as a
point mass, cheaply enough for a low-end PC:

  * gravity: patched conics (physics/soi.accel_patched): Earth two-body + J2 in LEO, the Moon or
    the Sun as the centre if it ever leaves the Earth's sphere of influence;
  * drag: the five-layer atmosphere (thermosphere with the run's solar activity), C_D 2.2 on the
    spacecraft's cross-section: slow decay, never a sudden drop;
  * light: cylindrical Earth shadow along the Sun direction (circular ephemeris, physics/soi);
  * power: solar arrays in sunlight charge the battery, the bus load drains it, in eclipse the
    battery alone carries the load (state of charge 0..1).

RK4 at a fixed step (10 s in LEO: ~550 steps per orbit). ``OrbiterSpec`` holds per-kind defaults;
the browser (visuals/src/scene/orbiters.js) propagates the same orbit and power model live.
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass

import numpy as np

from . import atmosphere
from .constants import MU_EARTH, OMEGA_EARTH, R_EARTH
from .integrators import rk4_step
from .soi import accel_patched, dominant_body, ephemeris

CD = 2.2


@dataclass(frozen=True)
class OrbiterSpec:
    kind: str = "satellite"           # satellite | station
    name: str = "Uydu"
    mass: float = 300.0               # kg
    area: float = 2.0                 # m², drag cross-section
    array_w: float = 600.0            # W, solar array output in full sunlight
    load_w: float = 320.0             # W, average bus load
    battery_wh: float = 1200.0        # Wh, usable battery capacity

    @property
    def ballistic(self) -> float:
        return CD * self.area / self.mass


def orbiter_spec(kind: str, mass: float, diameter: float | None = None, name: str | None = None) -> OrbiterSpec:
    """Defaults for a deployed satellite or station module of ``mass`` kg (``diameter`` m: drag area)."""
    if kind == "station":
        d = diameter or 2.6
        return OrbiterSpec("station", name or "Uzay istasyonu modülü", float(mass), math.pi * d * d / 4,
                           array_w=9000.0, load_w=4200.0, battery_wh=24000.0)
    d = diameter or 1.6
    return OrbiterSpec("satellite", name or "Uydu", float(mass), math.pi * d * d / 4)


def payload_kind(name: str) -> str:
    """'station' for a payload (or design) named like a space-station module, else 'satellite'."""
    n = (name or "").lower()
    return "station" if ("istasyon" in n or "station" in n or "modül" in n or "module" in n) else "satellite"


def sun_direction(t: float, epoch_days: float = 0.0) -> np.ndarray:
    """Unit vector from the Earth to the Sun, ECI."""
    p = -ephemeris(t, epoch_days)["earth"][0]
    return p / np.linalg.norm(p)


def in_shadow(r, s_hat) -> bool:
    """Cylindrical Earth shadow: behind the Earth and within one Earth radius of the Sun line."""
    along = float(np.dot(r, s_hat))
    return along < 0.0 and float(np.linalg.norm(r - along * s_hat)) < R_EARTH


def _rhs(spec: OrbiterSpec, t_inf: float, epoch_days: float):
    beta = spec.ballistic
    omega = np.array([0.0, 0.0, OMEGA_EARTH])

    def f(t, y):
        r, v = y[:3], y[3:6]
        a = accel_patched(r, t, j2=True, epoch_days=epoch_days)
        alt = float(np.linalg.norm(r)) - R_EARTH
        if alt < 1500e3:                               # above that the air adds nothing measurable
            rho = atmosphere.density(alt, t_inf=t_inf)
            vr = v - np.cross(omega, r)
            a = a - 0.5 * rho * beta * np.linalg.norm(vr) * vr
        return np.concatenate([v, a])
    return f


def propagate_orbiter(handoff: dict, spec: OrbiterSpec, duration_s: float, dt: float = 10.0,
                      epoch_days: float = 0.0, t_inf: float = atmosphere.T_INF_REF, soc0: float = 1.0,
                      samples: int = 0) -> dict:
    """Follow a deployed spacecraft ``duration_s`` past its handoff. Returns a summary: final state,
    altitude range, sunlit fraction, eclipse passes, battery state of charge, dominant body, and
    (``samples`` > 0) that many evenly spaced [t, x, y, z] points."""
    t = float(handoff["t"])
    y = np.concatenate([np.asarray(handoff["r"], float), np.asarray(handoff["v"], float)])
    f = _rhs(spec, t_inf, epoch_days)
    n = max(1, int(math.ceil(duration_s / dt)))
    h = duration_s / n
    soc, cap_j = float(soc0), spec.battery_wh * 3600.0
    lit_s = 0.0
    eclipses, shadow = 0, False
    alt_min = alt_max = float(np.linalg.norm(y[:3])) - R_EARTH
    soc_min = soc
    body = "earth"
    pts = []
    every = max(1, n // samples) if samples else 0
    ok = True
    for k in range(n):
        y = rk4_step(f, t, y, h)
        t += h
        if not np.all(np.isfinite(y)):
            ok = False
            break
        r = y[:3]
        alt = float(np.linalg.norm(r)) - R_EARTH
        alt_min, alt_max = min(alt_min, alt), max(alt_max, alt)
        dark = in_shadow(r, sun_direction(t, epoch_days))
        if dark and not shadow:
            eclipses += 1
        shadow = dark
        p = (0.0 if dark else spec.array_w) - spec.load_w
        soc = min(1.0, max(0.0, soc + p * h / cap_j))
        soc_min = min(soc_min, soc)
        lit_s += 0.0 if dark else h
        if alt < 100e3:                               # re-entered: it does not stay
            body = "reentry"
            break
        if every and k % every == 0:
            pts.append([t, *r.tolist()])
    if body != "reentry":
        body = dominant_body(y[:3], t, epoch_days)
    from .guidance import elements
    hp, ha, e, inc, a = elements(y[:3], y[3:6])
    period = 2 * math.pi * math.sqrt(a ** 3 / MU_EARTH) if a > 0 else float("inf")
    flown = t - float(handoff["t"])
    return {"spec": asdict(spec), "finite": ok, "t": t, "r": y[:3].tolist(), "v": y[3:6].tolist(),
            "duration_s": flown, "alt_min_km": alt_min / 1e3, "alt_max_km": alt_max / 1e3,
            "perigee_km": hp / 1e3, "apogee_km": ha / 1e3, "eccentricity": e, "inclination_deg": inc,
            "period_s": period, "sunlit_fraction": lit_s / flown if flown > 0 else 1.0,
            "eclipses": eclipses, "soc": soc, "soc_min": soc_min, "body": body,
            "in_orbit": ok and body != "reentry" and hp > 120e3, "samples": pts}


def deployed_orbiter(result, design_doc: dict | None = None, epoch_days: float = 0.0,
                     t_inf: float = atmosphere.T_INF_REF, orbits: float = 1.0) -> dict | None:
    """The spacecraft a launch run left in orbit (None if it deployed none or it is not in orbit):
    kind, spec and one orbit (``orbits``) followed on, for the done message and the tests."""
    sep = getattr(result, "separation", None) or {}
    ho = sep.get("handoff")
    if not ho or ho.get("escape") or not (ho.get("perigee_km", 0) > 120.0):
        return None
    pay = ((design_doc or {}).get("separation") or {}).get("payload") or {}
    name = pay.get("name") or (pay.get("parts") or ["Uydu"])[0]
    kind = pay.get("kind") or payload_kind(name)
    spec = orbiter_spec(kind, float(ho["mass"]), pay.get("diameter_m"), name)
    hp, ha = float(ho["perigee_km"]), float(ho["apogee_km"])
    a = R_EARTH + 0.5 * (hp + ha) * 1e3
    period = 2 * math.pi * math.sqrt(a ** 3 / MU_EARTH)
    s = propagate_orbiter(ho, spec, orbits * period, epoch_days=epoch_days, t_inf=t_inf)
    s.pop("samples", None)
    return {"kind": kind, "name": name, "mass": float(ho["mass"]), "t": float(ho["t"]),
            "r": np.asarray(ho["r"], float).tolist(), "v": np.asarray(ho["v"], float).tolist(),
            "perigee_km": hp, "apogee_km": ha, "lifetime_days": ho.get("lifetime_days"), "followed": s}
