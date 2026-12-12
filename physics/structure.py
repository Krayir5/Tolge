"""In-flight structural limits: fins torn off by aerodynamic load, nose cone snapped by bending.

Fin overload (any weather, calm included): each fin's normal force from its local air velocity
(including the body rotation, ω × r) is compared with its joint strength. A fin whose load
exceeds it is detached (simulator.apply_detachment): mass, CM and inertia are recomputed and
the fin's lift is gone, so an unstable rocket tumbles further.

Nose bending (designs whose ``geometry`` gives ``nose_length`` and ``nose_moment_max``, which
config/visual_design.py derives from the nose wall and material): the nose carries the
slender-body normal force N = q·A·2·|sin α| at 0.534·L_nose from its root, so

    M_root = N · 0.534 · L_nose

(the same load model as diagnostics/design_check.py, without the design safety factor). When
M_root exceeds the allowable moment the vehicle breaks up: a ``breakup`` entry is logged and the
flight ends there. No safety factors here: this is failure, not design margin.
"""
from __future__ import annotations

import math

import numpy as np

from .constants import OMEGA_EARTH, R_EARTH
from .frames import quat_to_dcm

_OMEGA_E = np.array([0.0, 0.0, OMEGA_EARTH])
NOSE_ARM = 0.534                 # nose normal-force centroid from its root, fraction of the nose length
ALPHA_MIN_Q = 500.0              # Pa: angle of attack counted in the exposure from this dynamic pressure


def fin_overload(sim, t, v_air_B, rho, exp: dict | None = None):
    """Detach the first fin whose aerodynamic normal load exceeds its joint strength.
    Returns the ``aero_overload`` log entry, or None. ``exp`` collects ``max_aero_load_fraction``."""
    from .aero import surface_force
    from .impact import check_fracture
    from .simulator import apply_detachment
    if rho <= 0:
        return None
    dyn, y = sim.dyn, sim.y
    veh = dyn.vehicle
    cm = dyn.mass_props(y).cm
    w = y[10:13]
    for s in veh.surfaces:
        f, _ = surface_force(s, v_air_B + np.cross(w, s.cp - cm), rho)
        load = abs(float(f @ s.normal))
        try:
            strength = veh.assembly.part(s.part).joint_strength
        except KeyError:
            continue
        if not np.isfinite(strength):
            continue
        if exp is not None:
            exp["max_aero_load_fraction"] = max(exp.get("max_aero_load_fraction", 0.0), load / strength)
        fr = check_fracture(load, strength)
        if fr.fractured:
            entry = {"kind": "aero_overload", "t": float(t), "part": s.part, "load_N": load,
                     "joint_strength_N": float(strength), "margin": float(fr.margin)}
            dyn2, y2, dlog = apply_detachment(dyn, y, s.part)
            dlog["t"] = float(t)
            dlog["cause"] = "aero_overload"
            sim.dyn, sim.y = dyn2, y2
            sim.history.append((t, dyn2))
            sim.log.extend([entry, dlog])
            return entry                         # one fracture per step; the next step re-checks the rest
    return None


def air_relative(dyn, t, y):
    """(alt, rho, v_air_B) at state ``y``: the air velocity in the body frame (Earth rotation and
    the weather's wind removed), or None where there is no air worth a load."""
    r = y[0:3]
    alt = float(np.linalg.norm(r) - R_EARTH)
    if alt > 150e3 or alt < -10.0:           # no air worth a load (and under the ground: ground.py ends it)
        return None
    rho = dyn.air(alt, t)[2]
    if rho <= 0:
        return None
    C = quat_to_dcm(y[6:10])
    v_air_I = y[3:6] - (np.cross(_OMEGA_E, r) if dyn.earth_rotation else 0.0)
    if dyn.weather is not None:
        v_air_I = v_air_I - dyn.weather.at(t).wind_inertial(r)
    return alt, rho, C.T @ v_air_I


def load_fractions(dyn, t, y, nose_length: float = 0.0, nose_max: float = 0.0) -> dict:
    """Live structural load of each part as a fraction of what breaks it (1 = failure), with the
    same load models as the checks that detach a fin or break up the nose, but without acting:
    ``{"fins": {part: aero normal load / joint strength}, "nose_bending": M_root / M_allow or
    None, "alpha_deg", "q_pa"}``. For the UI (visuals/server.py); costs one fin-force evaluation."""
    from .aero import surface_force
    out = {"fins": {}, "nose_bending": None, "alpha_deg": 0.0, "q_pa": 0.0}
    air = air_relative(dyn, t, y)
    veh = dyn.vehicle
    if air is None:
        out["fins"] = {s.part: 0.0 for s in veh.surfaces}
        out["nose_bending"] = 0.0 if nose_max > 0 and nose_length > 0 else None
        return out
    _, rho, v_air_B = air
    V = float(np.linalg.norm(v_air_B))
    alpha = math.acos(max(-1.0, min(1.0, float(v_air_B[0]) / V))) if V > 1.0 else 0.0
    q = 0.5 * rho * V * V
    out["alpha_deg"], out["q_pa"] = math.degrees(alpha), q
    if nose_max > 0 and nose_length > 0 and veh.body is not None:
        out["nose_bending"] = nose_moment(q, veh.body.ref_area, alpha, nose_length) / nose_max
    cm = dyn.mass_props(y).cm
    w = y[10:13]
    for s in veh.surfaces:
        try:
            strength = veh.assembly.part(s.part).joint_strength
        except KeyError:
            continue
        if not np.isfinite(strength) or strength <= 0:
            continue
        f, _ = surface_force(s, v_air_B + np.cross(w, s.cp - cm), rho)
        out["fins"][s.part] = abs(float(f @ s.normal)) / strength
    return out


def nose_moment(q, area, alpha, nose_length):
    """Root bending moment of the nose cone, N·m (see the module docstring)."""
    return q * area * 2.0 * abs(math.sin(alpha)) * NOSE_ARM * nose_length


class StructureMonitor:
    """Fin overload (when no weather monitor already checks it) and nose breakup."""
    key = "structure"

    def __init__(self, geometry: dict | None = None, fins: bool = True):
        g = geometry or {}
        self.fins = fins
        self.nose_length = float(g.get("nose_length", 0.0) or 0.0)
        self.nose_max = float(g.get("nose_moment_max", 0.0) or 0.0)
        self.terminated = False
        self.exp = {"max_aero_load_fraction": 0.0, "max_nose_moment_fraction": 0.0, "max_alpha_deg": 0.0}
        self.breakup = None

    def on_events(self, sim, entries, y):
        pass

    def after_step(self, sim, t0, y0, t1, y1):
        if self.terminated:
            return
        dyn = sim.dyn
        air = air_relative(dyn, t1, y1)
        if air is None:
            return
        alt, rho, v_air_B = air
        V = float(np.linalg.norm(v_air_B))
        if V < 1.0:
            return
        alpha = math.acos(max(-1.0, min(1.0, float(v_air_B[0]) / V)))
        q = 0.5 * rho * V * V
        if q >= ALPHA_MIN_Q:                     # at lift-off a breeze alone reads as a huge, harmless α
            self.exp["max_alpha_deg"] = max(self.exp["max_alpha_deg"], math.degrees(alpha))
        if self.nose_max > 0 and self.nose_length > 0 and dyn.vehicle.body is not None:
            M = nose_moment(q, dyn.vehicle.body.ref_area, alpha, self.nose_length)
            frac = M / self.nose_max
            self.exp["max_nose_moment_fraction"] = max(self.exp["max_nose_moment_fraction"], frac)
            if frac > 1.0:
                self.breakup = {"kind": "breakup", "t": float(t1), "cause": "nose_bending", "part": "nose",
                                "moment_Nm": M, "allowable_Nm": self.nose_max, "q_pa": q,
                                "alpha_deg": math.degrees(alpha), "alt": alt}
                sim.log.append(self.breakup)
                self.terminated = True
                return
        if self.fins:
            fin_overload(sim, t1, v_air_B, rho, self.exp)

    def summary(self):
        return {"exposure": dict(self.exp), "breakup": self.breakup}
