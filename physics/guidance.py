"""Orbit insertion: main-engine cutoff at the target orbit's energy.

With ``control.mode: gravity_turn`` and a target orbit (DesignParams.target_perigee_km /
target_apogee_km), the engine is cut off once the osculating semi-major axis reaches the target
one, a = R_E + (h_p + h_a)/2 (vis-viva: v² = μ(2/r − 1/a)). The upper stage then coasts and the
flight ends COAST_S later if the perigee is above ~100 km (otherwise it flies on to re-entry). The
achieved orbit (perigee, apogee, eccentricity, inclination) is logged and returned; a perigee
below ~100 km means the stage was too weak or pitched over too late and it re-enters.
"""
from __future__ import annotations

import math
from dataclasses import replace

import numpy as np

from .constants import MU_EARTH, R_EARTH


def elements(r, v):
    """(perigee altitude m, apogee altitude m, eccentricity, inclination deg, a m) of an inertial state.
    Escape (e ≥ 1): the perigee is still the real closest approach h²/(μ(1+e)); apogee and a are inf."""
    rn, vn = float(np.linalg.norm(r)), float(np.linalg.norm(v))
    eps = 0.5 * vn * vn - MU_EARTH / rn
    a = -MU_EARTH / (2 * eps) if eps < 0 else np.inf
    h = np.cross(r, v)
    e_vec = np.cross(v, h) / MU_EARTH - r / rn
    e = float(np.linalg.norm(e_vec))
    inc = float(np.degrees(np.arccos(np.clip(h[2] / np.linalg.norm(h), -1, 1))))
    if not np.isfinite(a):                           # escape trajectory: closest approach, no apogee
        rp = float(np.dot(h, h)) / (MU_EARTH * (1.0 + e))
        return rp - R_EARTH, float(np.inf), e, inc, a
    return a * (1 - e) - R_EARTH, a * (1 + e) - R_EARTH, e, inc, a


def _time_to_go(dv, m0, F, mdot, max_g=math.inf):
    """Burn time for a speed gain dv [m/s] at thrust F [N], mass m0 [kg], mass flow mdot [kg/s]:
    rocket equation (the acceleration F/m grows as the propellant goes) until the max-g throttle cap
    a_max = max_g·g0, then a constant a_max. A stage already at the cap gets dv / a_max."""
    if dv <= 0 or F <= 0 or m0 <= 0:
        return 0.0
    if mdot <= 1e-9:                                 # no mass flow reported: constant acceleration
        return dv * m0 / F
    ve = F / mdot
    a_max = max_g * 9.80665 if math.isfinite(max_g) and max_g > 0 else math.inf
    m_cap = min(F / a_max, m0) if math.isfinite(a_max) else 0.0      # mass at which the cap is reached
    dv_free = ve * math.log(m0 / m_cap) if m_cap > 0 else math.inf
    if dv <= dv_free:
        return (m0 - m0 * math.exp(-dv / ve)) / mdot
    return (m0 - m_cap) / mdot + (dv - dv_free) / a_max


HOLD_TGO_MIN = 15.0   # s: shortest time-to-go the terminal law uses (_steer)
COAST_S = 30.0   # the flight ends this long after insertion: an orbit's coast adds nothing to see


class OrbitCutoff:
    key = "guidance"
    terminated = False

    def __init__(self, perigee_km: float, apogee_km: float, cmd: dict | None = None):
        self.cmd = cmd                          # steering command shared with scenario.gravity_turn
        self.a_target = R_EARTH + 0.5 * (perigee_km + max(apogee_km, perigee_km)) * 1e3
        self.target = (perigee_km, max(apogee_km, perigee_km))
        self.done = False
        self.orbit = None
        self.fine_step = False                  # simulator: back to the fine step, cutoff is near

    def on_events(self, sim, entries, y):
        pass

    def _steer(self, sim, t1, y1):
        """Climb shaping onto the target perigee altitude (last stage, above the air). Time to go
        t_go for the remaining Δv = v_p − v_h (v_p: horizontal speed of the target orbit at perigee) from
        the rocket equation, with the acceleration growing as the stage empties up to the max-g throttle
        cap (_time_to_go), and an explicit terminal law that arrives at the perigee altitude with zero
        vertical speed: a_r = 6(h_p − h)/t_go² − 4 v_r/t_go (constant jerk; a lagging v_r tracker overshot
        as the stage's acceleration grew); the thrust is pitched so that a·sinθ = a_r + g − v_h²/r.
        The energy cutoff then leaves the target apogee."""
        pr = sim.dyn.vehicle.propulsion
        if pr is not None and pr.stage < pr.n_stages:
            return
        r, v = y1[0:3], y1[3:6]
        rn = float(np.linalg.norm(r))
        h = rn - R_EARTH
        if h < 60e3:
            return
        _, d = sim.dyn.evaluate(t1, y1)
        a = d["thrust"] / float(y1[13])
        if a < 0.5:
            return
        up = r / rn
        vr = float(v @ up)
        vh = float(np.linalg.norm(v - vr * up))
        rp = R_EARTH + self.target[0] * 1e3
        v_p = math.sqrt(MU_EARTH * (2.0 / rp - 1.0 / self.a_target))
        t_go = max(_time_to_go(v_p - vh, float(y1[13]), d["thrust"], d.get("mdot", 0.0),
                               getattr(pr, "max_g", math.inf) if pr is not None else math.inf), HOLD_TGO_MIN)
        # explicit terminal law: the vertical acceleration (linear in time) that brings the climb to the
        # perigee altitude with zero vertical speed in t_go: a_r = 6 Δh / t_go² − 4 v_r / t_go
        ar = 6.0 * (rp - rn) / (t_go * t_go) - 4.0 * vr / t_go
        need = ar + MU_EARTH / rn ** 2 - vh * vh / rn
        self.cmd["sin_pitch"] = float(np.clip(need / a, -0.6, 0.9))

    def after_step(self, sim, t0, y0, t1, y1):
        if not self.done and self.cmd is not None:
            self._steer(sim, t1, y1)
        if self.done:
            sep = sim.monitor("separation")
            hold = sep.busy_until() if sep is not None else 0.0     # deployment still to come / observe
            if self.orbit["orbit"] == "orbit" and t1 >= max(self.orbit["t"] + COAST_S, hold):
                self.terminated = True
            return
        pr = sim.dyn.vehicle.propulsion
        if pr is not None and pr.stage < pr.n_stages:      # only the last stage inserts
            return
        # The cutoff can only fire at a step's end: within ~3 steps of the target energy ask for the
        # fine step (physics.simulator space_dt), so a coarse vacuum step does not overshoot it.
        eps = lambda r, v: 0.5 * float(v @ v) - MU_EARTH / float(np.linalg.norm(r))
        e1, e_tgt = eps(y1[0:3], y1[3:6]), -MU_EARTH / (2.0 * self.a_target)
        self.fine_step = e_tgt - e1 < 3.0 * max(e1 - eps(y0[0:3], y0[3:6]), 0.0)
        hp, ha, e, inc, a = elements(y1[0:3], y1[3:6])
        if a >= self.a_target:
            self.done = True
            sim.dyn = replace(sim.dyn, engine_cutoff=True)
            sim.history.append((t1, sim.dyn))
            self.orbit = {"t": float(t1), "perigee_km": hp / 1e3, "apogee_km": ha / 1e3, "eccentricity": e,
                          "inclination_deg": inc, "target_perigee_km": self.target[0], "target_apogee_km": self.target[1],
                          "propellant_left": float(pr.usable(y1)) if pr is not None else None,
                          "orbit": "orbit" if hp > 100e3 else "suborbital"}
            sim.log.append({"kind": "cutoff", "t": float(t1), "label": "orbit insertion", "part": "engine",
                            "propellant_left": self.orbit["propellant_left"] or 0.0})
            sim.log.append({"kind": "orbit", **self.orbit})

    def summary(self):
        return self.orbit
