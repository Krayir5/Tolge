"""Ground contact: the Earth's surface is solid.

Contact is on the whole hull, not on one point. The hull is a cylinder along the body x axis
(``Hull``): its axial extent comes from the parts (centre ± half length, the length recovered from
each part's inertia as L² = 6(I_yy + I_zz − I_xx)/m, exact for cylinders and boxes), its radius
from the aero reference area. The pad convention puts the base at r (|r| = R_E standing on the
pad, as the 3D scene draws it), so the hull runs from x_lo to x_hi above r along the nose axis.
Its lowest point, with u = nose · up, is

    h_low = |r| − R_E + min(x_lo·u, x_hi·u) − ρ·√(1 − u²)

so a nose-first or sideways fall touches with the nose or the side, not when the motor end
arrives. After a stage separation the remaining stack is used (the dropped parts are gone).

Once the vehicle has left the pad (h_low higher than ``AIRBORNE_M``), a step that ends with
h_low ≤ 0 is cut at the crossing. The crossing fraction s comes from linear interpolation of
h_low over the step, and the state is interpolated to it. The flight then ends with a touchdown
entry:

    {"kind": "proximity", "hazard": "surface", "event": "touchdown", "t", "speed" (relative to
     the ground), "vertical_speed", "outcome": landing | hard landing | crash, "impact_energy_kJ"}

The recorded last state rests with its lowest hull point on the surface (attitude kept):
velocity = Earth rotation velocity ω_E × r, body rates zero. The touchdown speed is in the entry. Crewed
designs use the same cut (physics/crew.py); this monitor covers every other rocket.

With a ``terrain`` (physics/terrain.py, the 3D scene's elevation around the pad) the surface is
that ground instead of the pad-height sphere: h_low is measured from the ground under the vehicle,
and the touchdown state rests on it. Without one, nothing changes.
"""
from __future__ import annotations

import numpy as np

from .constants import OMEGA_EARTH, R_EARTH
from .frames import quat_to_dcm
from .vehicle import M, Q, R, V, W

AIRBORNE_M = 2.0
SINK_M = 2.0                # depth into the ground that ends a flight that never left the pad
LANDING_MPS = 9.0           # default touchdown limits (a design's crew/recovery section can override)
CRASH_MPS = 15.0


def ground_velocity(r):
    return np.cross([0.0, 0.0, OMEGA_EARTH], r)


def _extent(vehicle):
    """(x_lo, x_hi, radius) of the vehicle's parts in its body frame (about the body origin)."""
    lo, hi = np.inf, -np.inf
    for p in vehicle.assembly.parts:
        I = p.inertia_cm
        half = 0.5 * float(np.sqrt(max(6.0 * (I[1, 1] + I[2, 2] - I[0, 0]) / p.mass, 0.0)))
        lo, hi = min(lo, p.cm[0] - half), max(hi, p.cm[0] + half)
    body = vehicle.body
    if body is not None and body.ref_area > 0:
        rad = float(np.sqrt(body.ref_area / np.pi))
    else:
        rad = max((float(np.sqrt(max(2.0 * p.inertia_cm[0, 0] / p.mass, 0.0))) for p in vehicle.assembly.parts), default=0.0)
    return float(lo), float(hi), rad


class Hull:
    """The vehicle's hull for ground contact (see the module docstring). Built from the vehicle on
    the pad, whose lowest part end defines the base at r; later vehicles (after a separation) keep
    that datum, so the remaining stack sits where it was in the full stack."""

    def __init__(self, vehicle, length: float | None = None, terrain=None):
        """``length``: the design's geometry length, m; the parts' span is scaled to it (the part
        lengths from inertia are approximate: grains, fins and point masses overhang or fall short)."""
        lo, hi, rad = _extent(vehicle)
        self.offset = -lo if np.isfinite(lo) else 0.0
        span = hi - lo
        self.scale = length / span if length and span > 0 else 1.0
        self.terrain = terrain
        self._cache = {}
        self._cache[id(vehicle.assembly)] = (vehicle.assembly, (0.0, span * self.scale, rad))

    def bounds(self, vehicle):
        key = id(vehicle.assembly)
        hit = self._cache.get(key)
        if hit is None or hit[0] is not vehicle.assembly:
            lo, hi, rad = _extent(vehicle)
            hit = (vehicle.assembly, ((lo + self.offset) * self.scale, (hi + self.offset) * self.scale, rad))
            self._cache[key] = hit
        return hit[1]

    def ground(self, t, r) -> float:
        """Ground height under r at time t relative to the pad sphere (0 without terrain)."""
        return 0.0 if self.terrain is None or t is None else self.terrain.height_rel(t, r)

    def lowest(self, y, vehicle, t=None) -> float:
        """Height of the lowest hull point above the surface, m (≤ 0: touching or below).
        ``t``: time of the state, needed to find the terrain under it (Earth turns)."""
        r = y[R]
        rn = float(np.linalg.norm(r))
        lo, hi, rad = self.bounds(vehicle)
        q = y[Q]
        nose = quat_to_dcm(q / np.linalg.norm(q))[:, 0]
        u = float(nose @ r) / rn
        h = rn - R_EARTH + min(lo * u, hi * u) - rad * float(np.sqrt(max(1.0 - u * u, 0.0)))
        if self.terrain is not None and t is not None:
            if h > self.terrain.max_rel + 500.0:      # far above any ground: a lower bound is enough
                return h - self.terrain.max_rel
            h -= self.terrain.height_rel(t, r)
        return h


def touchdown_state(t0, y0, t1, y1, h0=None, h1=None, ground=None):
    """(s, t, y, speed_rel, v_vertical) at the surface crossing inside the step [t0, t1].
    h0, h1: lowest-hull heights at both ends (``Hull.lowest``); default: the reference point's
    altitude. The returned state rests with that lowest point on the surface. ``ground``:
    (t, r) -> ground height relative to the pad sphere (``Hull.ground``); None: the sphere."""
    a0 = float(np.linalg.norm(y0[R]) - R_EARTH)
    a1 = float(np.linalg.norm(y1[R]) - R_EARTH)
    h0 = a0 if h0 is None else h0
    h1 = a1 if h1 is None else h1
    s = min(max(h0 / (h0 - h1), 0.0), 1.0) if h0 != h1 else 1.0
    t = t0 + s * (t1 - t0)
    y = (1.0 - s) * y0 + s * y1
    r = y[R]
    up = r / np.linalg.norm(r)
    v_rel = y[V] - ground_velocity(r)
    speed = float(np.linalg.norm(v_rel))
    v_vert = float(v_rel @ up)
    g = ground(t, r) if ground is not None else 0.0
    below = (1.0 - s) * (a0 - g - h0) + s * (a1 - g - h1)   # reference point's height above the lowest hull point
    y[R] = up * (R_EARTH + g + below)
    y[V] = ground_velocity(y[R])
    y[W] = 0.0
    q = y[Q]
    y[Q] = q / np.linalg.norm(q)
    return s, float(t), y, speed, v_vert


def outcome(speed, landing=LANDING_MPS, crash=CRASH_MPS):
    return "landing" if speed <= landing else "hard landing" if speed <= crash else "crash"


class GroundMonitor:
    key = "ground"

    def __init__(self, landing_mps: float = LANDING_MPS, crash_mps: float = CRASH_MPS, length: float | None = None,
                 terrain=None):
        self.landing_mps, self.crash_mps = landing_mps, crash_mps
        self.terrain = terrain           # physics/terrain.py Terrain, or None (pad-height sphere)
        self.length = length             # geometry length for the hull (Hull)
        self.airborne = False
        self.terminated = False
        self.landing = None
        self.hull = None
        self._h = None                   # lowest-hull height at the end of the previous step

    def on_events(self, sim, entries, y):
        pass

    def after_step(self, sim, t0, y0, t1, y1):
        if self.terminated:
            return
        veh = sim.dyn.vehicle
        if self.hull is None:
            self.hull = Hull(veh, self.length, self.terrain)
        h0 = self._h if self._h is not None else self.hull.lowest(y0, veh, t0)
        h1 = self._h = self.hull.lowest(y1, veh, t1)
        if h1 > AIRBORNE_M:
            self.airborne = True
        # off the pad: any contact ends the flight; a vehicle that never got AIRBORNE_M up (tipped over
        # at the launcher, too little thrust) still cannot sink into the ground
        if h1 > 0.0 or (not self.airborne and h1 > -SINK_M):
            return
        _, t, y, speed, v_vert = touchdown_state(t0, y0, t1, y1, h0, h1, self.hull.ground)
        out = outcome(speed, self.landing_mps, self.crash_mps)
        energy = 0.5 * float(y[M]) * speed * speed / 1e3
        terminal = "landed" if out == "landing" else "hard_impact"     # the trajectory locks here
        self.landing = {"t": t, "speed": speed, "vertical_speed": v_vert, "outcome": out, "terminal": terminal,
                        "impact_energy_kJ": energy}
        sim.t, sim.y = t, y
        sim.log.append({"kind": "proximity", "t": t, "hazard": "surface", "event": "touchdown", "distance": 0.0,
                        "speed": speed, "vertical_speed": v_vert, "outcome": out, "terminal": terminal,
                        "impact_energy_kJ": energy})
        self.terminated = True

    def summary(self):
        return self.landing
