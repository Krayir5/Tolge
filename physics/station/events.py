"""Discrete station events. Each ``apply(model, t, y)`` returns
(new StationModel, new state, [log dicts]).

Impact / graze (MMOD): impulse from physics.impact.resolve_impact (restitution,
Coulomb friction, effective mass at the contact point); Δv = J/m, Δω = I⁻¹(ρ × J).
The microsecond contact peak is a local (cratering) load; the attachment joint of
a flexible appendage sees the impulse spread over its first-mode half period:
    F_joint ≈ (π/2) |J| / τ_s,   τ_s = 1/(2 f₁)   (rigid modules: τ_s = contact time)
F_joint vs. joint strength → fracture → detachment. A non-fracturing hit on a
solar wing or radiator removes a fraction of its function (``damage``).

Detachment: the remaining body keeps ω; its CM jumps by Δr_cm, so
    r' = r + C Δr_cm,  v' = v + C (ω × Δr_cm)
(linear and angular momentum of station + part are conserved exactly). An optional
separation impulse J = μ_eff Δv_sep n acts at the attachment point.

Docking (perfectly inelastic capture at a port), body-axis quantities:
    V  = (M V_s + m_v V_v)/(M + m_v)
    H  = I_s ω + I_v ω + M (c_s − c) × (V_s − V) + m_v (c_v − c) × (V_v − V)   (about new CM c)
    ω' = I'⁻¹ H,   I' from the parallel axis theorem (Assembly.attach)
Capture load: constant-deceleration stroke s → contact time τ = 2s/|v_close|,
mean force |J|/τ, peak ≈ 2|J|/τ, checked against the port strength.

Undocking: detachment + separation impulse with effective mass
    1/μ = 1/m_v + 1/M + n · ((I⁻¹(ρ × n)) × ρ)   so the port opens at exactly Δv_sep.

Reboost: adds a thrust window [t, t + duration) to the model.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ..frames import quat_to_dcm
from ..impact import check_fracture, resolve_impact
from ..mass_properties import Part, cylinder_inertia
from .config import layout
from .state import M, Q, R, V, W


def _perp(n):
    a = np.array([0.0, 0.0, 1.0]) if abs(n[2]) < 0.9 else np.array([0.0, 1.0, 0.0])
    t = np.cross(n, a)
    return t / np.linalg.norm(t)


def _apply_impulse(model, y, J_B, point_B):
    mp = model.props(y[M])
    C = quat_to_dcm(y[Q])
    y = y.copy()
    y[V] = y[V] + C @ (J_B / mp.mass)
    y[W] = y[W] + mp.inertia_inv @ np.cross(point_B - mp.cm, J_B)
    return y


def detach(model, y, name, sep_speed=0.0):
    """Remove part ``name``. Returns (model, y, log)."""
    m_before = y[M]
    before = model.props(m_before)
    prop = model.propellant(m_before)
    asm, part, delta = model.assembly.detach(name, prop)
    C = quat_to_dcm(y[Q])
    w = y[W].copy()
    y = y.copy()
    part_v = y[V] + C @ np.cross(w, part.cm - before.cm)
    y[R] = y[R] + C @ delta.dcm
    y[V] = y[V] + C @ np.cross(w, delta.dcm)
    y[M] = y[M] + delta.dm
    damage = {k: v for k, v in model.damage.items() if k != name}
    docked = {k: v for k, v in model.docked.items() if k != name}
    new = model.replace(assembly=asm, damage=damage, docked=docked)
    log = {"kind": "detach", "part": name, "dm": delta.dm, "dcm_B": delta.dcm, "dI_B": delta.dI,
           "part_mass": part.mass, "part_velocity_I": part_v}
    if sep_speed:
        after = new.props(y[M])
        n = part.cm - after.cm
        n = n / np.linalg.norm(n)
        rho = part.cm - after.cm
        inv = 1.0 / part.mass + 1.0 / after.mass + float(n @ np.cross(after.inertia_inv @ np.cross(rho, n), rho))
        J = (sep_speed / inv) * n                      # on the part, outward
        y = _apply_impulse(new, y, -J, part.cm)
        log["part_velocity_I"] = part_v + C @ (J / part.mass)
        log["separation_impulse_B"] = -J
    return new, y, log


@dataclass(frozen=True)
class Impact:
    """Micrometeoroid/debris strike. ``angle_deg`` is the grazing angle between the
    impactor path and the struck surface (90 = head-on, small = graze)."""
    t: float
    part: str
    mass: float = 0.005            # kg
    speed: float = 10e3            # m/s relative
    angle_deg: float = 45.0
    normal_B: tuple = (1.0, 0.0, 0.0)   # ram face
    diameter: float = 0.02         # m (contact time = d / v)
    damage: float | None = None    # function lost if not fractured (None: string-loss model)
    safety_factor: float = 1.0
    label: str = "MMOD"

    def apply(self, model, t, y):
        if self.part not in model.part_names:
            return model, y, [{"kind": "impact", "label": self.label, "part": self.part, "missed": True}]
        part = model.assembly.part(self.part)
        n = np.asarray(self.normal_B, float)
        n = n / np.linalg.norm(n)
        a = np.radians(self.angle_deg)
        v_rel = self.speed * (-np.cos(a) * _perp(n) - np.sin(a) * n)
        point = part.cm + 0.0 * n
        res = resolve_impact(model.props(y[M]), self.mass, v_rel, point, n, restitution=0.0,
                             friction=0.3, impactor_length=self.diameter)
        y = _apply_impulse(model, y, res.impulse, point)
        flexible = self.part in layout(model.design).flexible
        tau_s = 0.5 / model.design.appendage_mode_hz if flexible else res.contact_time
        joint_load = 0.5 * np.pi * float(np.linalg.norm(res.impulse)) / max(tau_s, res.contact_time)
        frac = check_fracture(joint_load, part.joint_strength, self.safety_factor) if res.occurred else None
        logs = [{"kind": "impact", "label": self.label, "part": self.part, "result": res, "fracture": frac,
                 "joint_load": joint_load, "impulse_B": res.impulse,
                 "energy_J": 0.5 * self.mass * self.speed**2}]
        if frac is not None and frac.fractured:
            model, y, lg = detach(model, y, self.part)
            lg["cause"] = self.label
            logs.append(lg)
        elif flexible:
            # string-loss model: each hit above 1 kJ opens one of ~80 strings (≈1/80 of the wing)
            d = self.damage if self.damage is not None else (1.0 / 80.0 if logs[0]["energy_J"] > 1e3 else 0.0)
            if d > 0:
                dmg = dict(model.damage)
                dmg[self.part] = min(1.0, dmg.get(self.part, 0.0) + d)
                model = model.replace(damage=dmg)
                logs.append({"kind": "damage", "part": self.part, "fraction": dmg[self.part]})
        return model, y, logs


@dataclass(frozen=True)
class Detach:
    t: float
    part: str
    sep_speed: float = 0.0
    label: str = "detach"

    def apply(self, model, t, y):
        model, y, log = detach(model, y, self.part, self.sep_speed)
        log["label"] = self.label
        return model, y, [log]


@dataclass(frozen=True)
class Dock:
    """Visiting vehicle capture at a port. ``offset_B``: lateral miss of the vehicle
    axis (m); ``v_rel_B``: extra relative velocity besides the closing speed."""
    t: float
    name: str = "visitor"
    mass: float = 7000.0
    length: float = 7.0
    radius: float = 1.3
    port: str = "fwd"
    closing_speed: float = 0.05
    v_rel_B: tuple = (0.0, 0.0, 0.0)
    offset_B: tuple = (0.0, 0.0, 0.0)
    stroke: float = 0.3

    def vehicle_part(self, strength=np.inf, design=None):
        p, n = layout(design).ports[self.port]
        I_axis = cylinder_inertia(self.mass, self.radius, self.length)   # symmetry axis = x
        k = int(np.argmax(np.abs(n)))
        P = np.eye(3)[[k, (k + 1) % 3, (k + 2) % 3]].T if k else np.eye(3)
        I = P @ I_axis @ P.T
        return Part(self.name, self.mass, p + n * (0.5 * self.length) + np.asarray(self.offset_B, float), I,
                    joint_strength=strength)

    def apply(self, model, t, y):
        p, n = layout(model.design).ports[self.port]
        if any(port == self.port for port in model.docked.values()):
            return model, y, [{"kind": "dock", "name": self.name, "port": self.port, "rejected": "port occupied"}]
        s = model.props(y[M])
        veh = self.vehicle_part(model.design.port_strength, model.design)
        C = quat_to_dcm(y[Q])
        w = y[W]
        V_s = C.T @ y[V]
        v_rel = -self.closing_speed * n + np.asarray(self.v_rel_B, float)
        V_v = V_s + np.cross(w, veh.cm - s.cm) + v_rel
        Mt = s.mass + veh.mass
        c = (s.mass * s.cm + veh.mass * veh.cm) / Mt
        Vc = (s.mass * V_s + veh.mass * V_v) / Mt
        Hc = (s.inertia @ w + veh.inertia_cm @ w + s.mass * np.cross(s.cm - c, V_s - Vc)
              + veh.mass * np.cross(veh.cm - c, V_v - Vc))
        asm, delta = model.assembly.attach(veh, model.propellant(y[M]))
        new = model.replace(assembly=asm, docked={**model.docked, self.name: self.port})
        after = new.props(y[M] + veh.mass)
        y = y.copy()
        ke0 = 0.5 * (s.mass * V_s @ V_s + veh.mass * V_v @ V_v + w @ s.inertia @ w + w @ veh.inertia_cm @ w)
        y[R] = y[R] + C @ (after.cm - s.cm)
        y[V] = C @ Vc
        y[M] = y[M] + veh.mass
        y[W] = after.inertia_inv @ Hc
        w2 = y[W]
        ke1 = 0.5 * (Mt * Vc @ Vc + w2 @ after.inertia @ w2)
        J = s.mass * np.linalg.norm(Vc - V_s)            # impulse on the station
        tau = 2.0 * self.stroke / max(np.linalg.norm(v_rel), 1e-6)
        peak = 2.0 * J / tau
        frac = check_fracture(peak, model.design.port_strength)
        return new, y, [{"kind": "dock", "name": self.name, "port": self.port, "dm": delta.dm, "dcm_B": delta.dcm,
                         "dI_B": delta.dI, "impulse": J, "peak_force": peak, "port_overload": frac.fractured,
                         "port_margin": frac.margin, "absorbed_energy": ke0 - ke1}]


@dataclass(frozen=True)
class Undock:
    t: float
    name: str = "visitor"
    sep_speed: float = 0.1

    def apply(self, model, t, y):
        if self.name not in model.docked:
            return model, y, [{"kind": "undock", "name": self.name, "rejected": "not docked"}]
        model, y, log = detach(model, y, self.name, self.sep_speed)
        log.update(kind="undock", name=self.name)
        return model, y, [log]


@dataclass(frozen=True)
class Reboost:
    t: float
    duration: float = 600.0

    def apply(self, model, t, y):
        burns = tuple(b for b in model.burns if b[1] > t) + ((t, t + self.duration),)
        return model.replace(burns=burns), y, [{"kind": "reboost", "start": t, "duration": self.duration,
                                                "propellant_kg": model.propellant(y[M])}]
