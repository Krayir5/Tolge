"""Separations: stage separation, fairing jettison and satellite deployment, plus the
lightweight tracking of everything that comes off.

Design section (all optional; without it staging keeps its plain, impulse-free behaviour)::

    "separation": {
      "stage_dv_mps": 1.0,          # relative opening speed from the separation springs / retro motors
      "ignition_delay_s": 2.0,      # separation → upper-stage ignition (coast, settling)
      "fairing": {"parts": ["fairing"], "alt_km": 110, "q_max_kpa": 0.1, "dv_mps": 2.0, "pieces": 2},
      "payload": {"parts": ["satellite"], "delay_s": 10, "dv_mps": 0.6, "observe_s": 20},
      "entity_dt_s": 2.0,           # step of the tracked pieces once clear of the vehicle
      "limits": {...}               # diagnostics thresholds, see SeparationLimits
    }

Mechanics of one separation (``jettison``), exact for rigid bodies:

* the parts leave the assembly (tank contents are zeroed), m, r_cm and I are recomputed
  (I about the new CM through the parallel axis theorem, ``Assembly.properties``);
* every material point keeps its velocity: the remaining CM moves by Δr_cm with
  v' = v + ω × Δr_cm, the piece starts at its own CM with v + ω × (r_piece − r_cm);
* the springs give an equal and opposite impulse J = μ·Δv_rel along each piece's push
  direction (μ = m_v m_p / (m_v + m_p)); acting off the CM it also gives the vehicle
  Δω = I⁻¹ (ρ × J), the tip-off rate that an asymmetric separation leaves behind.

After the payload is deployed the 6-DOF state *is the satellite* (free attitude, no
launcher control); the spent upper stage becomes a tracked piece. Each piece is a point
mass [r, v] with a ballistic coefficient, stepped together (vectorised RK4, J2 gravity,
drag) at the flight step while it is close to the vehicle and at ``entity_dt_s`` after
that: a few floats per piece and no rendering. Clearance to the vehicle is measured at
upper-stage ignition and over the first seconds (recontact); at the end of the flight
every suborbital piece is propagated to its impact point.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field, replace

import numpy as np

from . import atmosphere
from .constants import MU_EARTH, OMEGA_EARTH, R_EARTH
from .frames import quat_to_dcm
from .gravity import accel_gravity, orbit_lifetime_days
from .vehicle import M, Q, R, V, W

_OMEGA_E = np.array([0.0, 0.0, OMEGA_EARTH])
NEAR_S = 20.0           # a piece is "near" the vehicle (stepped with it, clearance logged) this long
IMPACT_HORIZON_S = 3600.0


# ------------------------------------------------------------------ configuration

@dataclass(frozen=True)
class SeparationLimits:
    """Thresholds the separation diagnosis checks against."""
    min_stage_dv_mps: float = 0.5          # opening speed below this: recontact / plume impingement risk
    min_clearance_m: float = 1.5           # distance gained between separation and upper-stage ignition
    max_tipoff_dps: float = 1.0            # body rate added by a separation
    max_lateral_cg_m: float = 0.05         # lateral CG jump at a separation
    max_sep_delay_s: float = 6.0           # burnout → separation (gravity loss while coasting)
    max_premature_prop_frac: float = 0.01  # propellant still in the jettisoned stage / its load
    fairing_max_q_kpa: float = 1.0         # fairing off with more dynamic pressure: payload heating/loads
    fairing_min_alt_km: float = 80.0
    fairing_late_alt_km: float = 200.0     # carried far above the air: dead mass
    payload_min_dv_mps: float = 0.2
    payload_max_tipoff_dps: float = 2.0    # satellite acquisition capability (rate gyros / wheels)
    insertion_tol_km: float = 30.0         # perigee/apogee error vs target
    min_perigee_km: float = 150.0          # below: short-lived orbit

    @classmethod
    def from_dict(cls, d):
        return cls(**{k: float(v) for k, v in (d or {}).items() if k in cls.__dataclass_fields__})


@dataclass(frozen=True)
class FairingSpec:
    parts: tuple
    alt_km: float = 110.0
    q_max_kpa: float = 0.1
    dv_mps: float = 2.0
    pieces: int = 2


@dataclass(frozen=True)
class PayloadSpec:
    parts: tuple
    delay_s: float = 10.0
    dv_mps: float = 0.6
    observe_s: float = 20.0


@dataclass(frozen=True)
class SeparationConfig:
    stage_dv: float = 0.0
    ignition_delay: float = 0.0
    fairing: FairingSpec | None = None
    payload: PayloadSpec | None = None
    entity_dt: float = 2.0
    limits: SeparationLimits = SeparationLimits()
    # fault injection (DesignParams)
    impulse_scale: float = 1.0
    offset: float = 0.0
    fairing_asymmetry: float = 0.0
    stage_extra_delay: float = 0.0
    stage_timer: float = 0.0
    fairing_alt_override_km: float = 0.0
    radius: float = 0.5

    @classmethod
    def from_design(cls, design, params=None):
        s = design.section("separation") or {}
        g = (lambda k, d: float(getattr(params, k, d))) if params is not None else (lambda k, d: d)
        fs, ps = s.get("fairing"), s.get("payload")
        fairing = None if not fs else FairingSpec(tuple(fs["parts"]), float(fs.get("alt_km", 110.0)),
                                                   float(fs.get("q_max_kpa", 0.1)), float(fs.get("dv_mps", 2.0)),
                                                   int(fs.get("pieces", 2)))
        payload = None if not ps else PayloadSpec(tuple(ps["parts"]), float(ps.get("delay_s", 10.0)),
                                                   float(ps.get("dv_mps", 0.6)), float(ps.get("observe_s", 20.0)))
        ref = float((design.section("aero") or {}).get("ref_area", math.pi * 0.25))
        return cls(float(s.get("stage_dv_mps", 0.0)), float(s.get("ignition_delay_s", 0.0)), fairing, payload,
                   float(s.get("entity_dt_s", 2.0)), SeparationLimits.from_dict(s.get("limits")),
                   g("sep_impulse_scale", 1.0), g("sep_offset_m", 0.0), g("fairing_asymmetry", 0.0),
                   g("stage_sep_extra_delay_s", 0.0), g("stage_sep_timer_s", 0.0), g("fairing_alt_km", 0.0),
                   math.sqrt(ref / math.pi))

    @property
    def fairing_alt_km(self):
        return self.fairing_alt_override_km or (self.fairing.alt_km if self.fairing else 0.0)


# ------------------------------------------------------------------ mechanics

@dataclass(frozen=True)
class Push:
    """One separating piece: share of the jettisoned mass, push direction (body, unit, the
    piece moves along it) and the body point where the spring force acts."""
    fraction: float
    direction: tuple
    point: tuple | None = None          # None: through the CMs (no torque)
    dv: float = 0.0                     # relative opening speed of this piece [m/s]
    name: str = ""
    point_from_cm: bool = False         # ``point`` is measured from the remaining vehicle's CM


def remove_parts(veh, y, names, *, keep_body=True):
    """Vehicle without ``names`` (tanks zeroed, dry parts removed, their aero surfaces dropped),
    the new state (mass reduced) and the jettisoned mass."""
    pr = veh.propulsion
    y = y.copy()
    dropped = 0.0
    asm, surfaces = veh.assembly, veh.surfaces
    tank_names = {t.name for t in pr.tanks} if pr is not None else set()
    gone = []
    for name in names:
        if name in tank_names:
            i = pr.tank_index(name)
            dropped += float(y[pr.base + i])
            y[pr.base + i] = 0.0
            if i in pr._slosh_idx:
                j = pr._slosh_idx.index(i)
                k = pr.base + pr.n_tanks + 4 * j
                y[k:k + 4] = 0.0
            gone.append(name)
        try:
            part = asm.part(name)
        except KeyError:
            continue
        if not part.propellant:
            dropped += part.mass
            asm = type(asm)(p for p in asm.parts if p.name != name)
            surfaces = tuple(s for s in surfaces if s.part != name)
            if name not in gone:
                gone.append(name)
    y[M] -= dropped
    return replace(veh, assembly=asm, surfaces=surfaces, body=veh.body if keep_body else None), y, dropped, gone


def jettison(dyn, y, names, pushes, *, kind, label, vehicle_update=None, keep_body=True, extra=None):
    """Separate ``names`` from the vehicle. Returns (new Dynamics, new state, [log entry]).
    The log entry carries the mass-property jumps (dm, dcm_B, dI_B, d_omega_B), the impulse and
    the separated pieces (``entities``: name, kind, mass, r, v, ballistic C_d·A)."""
    veh = dyn.vehicle
    before = veh.mass_props(y)
    new_veh, y2, dropped, gone = remove_parts(veh, y, names, keep_body=keep_body)
    if dropped <= 0.0 or not gone:
        return dyn, y, [{"kind": "noop", "part": label, "reason": f"nothing left to separate ({label})"}]
    if vehicle_update is not None:
        new_veh = vehicle_update(new_veh)
    after = new_veh.mass_props(y2)
    C = quat_to_dcm(y[Q])
    w = y[W].copy()
    r0, v0 = y[R].copy(), y[V].copy()
    dcm = after.cm - before.cm
    cm_piece = (before.mass * before.cm - after.mass * after.cm) / dropped
    y2[R] = r0 + C @ dcm
    y2[V] = v0 + C @ np.cross(w, dcm)
    v_piece0 = v0 + C @ np.cross(w, cm_piece - before.cm)
    r_piece0 = r0 + C @ (cm_piece - before.cm)
    m_v = after.mass
    dv_veh_B = np.zeros(3)
    L_B = np.zeros(3)
    ref = veh.body.ref_area if veh.body is not None else math.pi * 0.25
    entities, impulse = [], 0.0
    for k, p in enumerate(pushes):
        m_p = dropped * p.fraction
        n = np.asarray(p.direction, float)
        n = n / np.linalg.norm(n)
        mu = m_v * m_p / (m_v + m_p)
        J = mu * max(p.dv, 0.0)
        impulse += J
        dv_veh_B -= J * n / m_v                       # the vehicle is pushed the other way
        if p.point is not None:                       # off-CM line of action → tip-off torque
            arm = np.asarray(p.point, float) - (0.0 if p.point_from_cm else after.cm)
            L_B += np.cross(arm, -J * n)
        # each piece starts from the common jettisoned CM (pieces of a fairing spread at their own
        # CM offsets: within a radius, irrelevant for tracking) with its push velocity
        v_p = v_piece0 + C @ (J * n / m_p)
        cda = {"stage": 1.0, "fairing": 2.0, "upper_stage": 1.0}.get(kind, 1.0) * ref * (1.0 if len(pushes) == 1 else 0.5)
        entities.append({"name": p.name or (label if len(pushes) == 1 else f"{label} {k + 1}"), "kind": kind,
                         "mass": m_p, "r": r_piece0.copy(), "v": v_p, "cd_area": cda})
    y2[V] = y2[V] + C @ dv_veh_B
    d_omega = np.linalg.solve(after.inertia, L_B)
    y2[W] = w + d_omega
    new = dyn.with_vehicle(new_veh)
    entry = {"kind": "separation", "sep": kind, "label": label, "part": label, "parts": list(gone),
             "dm": -dropped, "mass_before": before.mass, "mass_after": after.mass,
             "cm_before_B": before.cm, "cm_after_B": after.cm, "dcm_B": dcm,
             "inertia_before_B": before.inertia, "inertia_after_B": after.inertia, "dI_B": after.inertia - before.inertia,
             "d_omega_B": d_omega, "impulse_Ns": impulse, "dv_vehicle_mps": float(np.linalg.norm(dv_veh_B)),
             "sep_dv_mps": float(max((p.dv for p in pushes), default=0.0)),
             "lateral_cg_m": float(math.hypot(dcm[1], dcm[2])), "entities": entities}
    if extra:
        entry.update(extra)
    return new, y2, [entry]


# ------------------------------------------------------------------ events

@dataclass(frozen=True)
class IgnitionEvent:
    """Upper-stage ignition after the separation coast."""
    t: float
    stage: int = 2
    label: str = "ignition"

    def apply(self, dyn, y):
        if not dyn.ignition_hold:
            return dyn, y, [{"kind": "noop", "part": f"stage {self.stage}", "reason": "engine not on hold"}]
        return replace(dyn, ignition_hold=False), y, [{"kind": "ignition", "part": f"stage {self.stage}",
                                                      "stage": self.stage}]


@dataclass(frozen=True)
class FairingJettisonEvent:
    t: float
    parts: tuple = ()
    dv_mps: float = 2.0
    pieces: int = 2
    asymmetry: float = 0.0              # 0..1: the last half gets (1 − a) of the spring speed
    radius: float = 0.5
    label: str = "fairing jettison"

    def apply(self, dyn, y):
        n = max(int(self.pieces), 1)
        pushes = []
        props = dyn.vehicle.mass_props(y)
        # the fairing CM (before the jettison) is where the halves hinge
        try:
            xs = [dyn.vehicle.assembly.part(p).cm[0] for p in self.parts]
            x_f = float(np.mean(xs))
        except KeyError:
            x_f = float(props.cm[0])
        for k in range(n):
            a = 2 * math.pi * k / n
            d = (0.0, math.cos(a), math.sin(a))
            dv = self.dv_mps * ((1.0 - self.asymmetry) if (k == n - 1 and n > 1) else 1.0)
            pt = (x_f, self.radius * d[1], self.radius * d[2])
            pushes.append(Push(1.0 / n, d, pt, dv, f"fairing half {k + 1}" if n == 2 else f"fairing piece {k + 1}"))
        return jettison(dyn, y, self.parts, pushes, kind="fairing", label=self.label)


@dataclass(frozen=True)
class PayloadDeployEvent:
    """Release the satellite: everything that is not a payload part leaves as the spent upper
    stage; the state continues as the free satellite (no engine, no launcher control)."""
    t: float
    parts: tuple = ()
    dv_mps: float = 0.6
    offset_m: float = 0.0
    label: str = "payload deployment"

    def apply(self, dyn, y):
        keep = set(self.parts)
        names = [p.name for p in dyn.vehicle.assembly.parts if p.name not in keep]
        pr = dyn.vehicle.propulsion
        if pr is not None:                       # tanks of stages already gone are empty: not listed
            names = [n for n in names if not (n in {t.name for t in pr.tanks}
                                              and pr.tanks[pr.tank_index(n)].stage < pr.stage)]
            names += [t.name for t in pr.tanks if t.name not in names and t.name not in keep
                      and t.stage >= pr.stage]
        if not keep or not any(p.name in keep for p in dyn.vehicle.assembly.parts):
            return dyn, y, [{"kind": "noop", "part": "payload", "reason": "no payload part on board"}]
        push = Push(1.0, (-1.0, 0.0, 0.0), (None if self.offset_m == 0 else (0.0, self.offset_m, 0.0)),
                    self.dv_mps, "upper stage", point_from_cm=True)
        new_dyn, y2, entries = jettison(
            dyn, y, names, [push], kind="upper_stage", label=self.label,
            vehicle_update=lambda v: replace(v, engine=None), keep_body=False)
        e = entries[0]
        if e["kind"] == "noop":
            return new_dyn, y2, entries
        new_dyn = replace(new_dyn, control_torque=None, engine_cutoff=True, ignition_hold=False)
        e["kind"] = "deploy"
        e["handoff"] = handoff_state(self.t, y2, new_dyn.vehicle.mass_props(y2))
        return new_dyn, y2, [e]


def handoff_state(t, y, props):
    """The deployed satellite's state for orbital / verification follow-up."""
    from .guidance import elements
    hp, ha, e, inc, a = elements(y[R], y[V])
    return {"t": float(t), "r": y[R].copy(), "v": y[V].copy(), "q": y[Q].copy(), "omega_B": y[W].copy(),
            "mass": float(props.mass), "cm_B": props.cm.copy(), "inertia_B": props.inertia.copy(),
            "perigee_km": hp / 1e3, "apogee_km": ha / 1e3, "eccentricity": e, "inclination_deg": inc,
            "escape": not np.isfinite(ha),                 # hyperbolic: leaving Earth, no apogee
            "tipoff_dps": float(np.degrees(np.linalg.norm(y[W])))}


def stage_separation_event(cfg: SeparationConfig, t, stage):
    from .propulsion import StageSeparationEvent
    return StageSeparationEvent(t, stage, dv_mps=cfg.stage_dv * cfg.impulse_scale, offset_m=cfg.offset,
                                ignition_delay_s=cfg.ignition_delay)


# ------------------------------------------------------------------ tracked pieces

class Entities:
    """Lightweight point-mass pieces (spent stages, fairing halves, upper stage after deployment).
    Arrays of N×3; stepped together with vectorised RK4: J2 gravity + drag in the full five-layer
    atmosphere (physics.atmosphere, with the run's solar activity ``t_inf``: thermospheric drag decays
    the orbits of spent upper stages)."""

    def __init__(self, t_inf: float = atmosphere.T_INF_REF):
        self.t_inf = t_inf
        self.meta: list = []                  # dicts: name, kind, mass, cd_area, t_sep, status, …
        self.r = np.zeros((0, 3))
        self.v = np.zeros((0, 3))
        self.t = np.zeros(0)                  # each piece's own time

    def __len__(self):
        return len(self.meta)

    def add(self, t, e):
        self.meta.append({"name": e["name"], "kind": e["kind"], "mass": float(e["mass"]),
                          "cd_area": float(e["cd_area"]), "t_sep": float(t), "status": "flying",
                          "d0": None, "clearance": [], "min_opening_m": math.inf})
        self.r = np.vstack([self.r, e["r"]])
        self.v = np.vstack([self.v, e["v"]])
        self.t = np.append(self.t, float(t))

    def active(self):
        return np.array([m["status"] == "flying" for m in self.meta], bool)

    def _rho(self, h):
        return np.array([atmosphere.properties(float(x), t_inf=self.t_inf)[2] for x in h])

    def _rhs(self, r, v, beta):
        rho = self._rho(np.linalg.norm(r, axis=1) - R_EARTH)
        v_rel = v - np.cross(_OMEGA_E, r)
        a = accel_gravity(r) - (0.5 * rho * beta * np.linalg.norm(v_rel, axis=1))[:, None] * v_rel
        return a

    def step(self, idx, h):
        """One RK4 step of length h for the pieces ``idx``; ground hits are interpolated."""
        if not len(idx):
            return
        beta = np.array([self.meta[i]["cd_area"] / self.meta[i]["mass"] for i in idx])
        r, v = self.r[idx], self.v[idx]
        k1r, k1v = v, self._rhs(r, v, beta)
        k2r, k2v = v + 0.5 * h * k1v, self._rhs(r + 0.5 * h * k1r, v + 0.5 * h * k1v, beta)
        k3r, k3v = v + 0.5 * h * k2v, self._rhs(r + 0.5 * h * k2r, v + 0.5 * h * k2v, beta)
        k4r, k4v = v + h * k3v, self._rhs(r + h * k3r, v + h * k3v, beta)
        r1 = r + h / 6 * (k1r + 2 * k2r + 2 * k3r + k4r)
        v1 = v + h / 6 * (k1v + 2 * k2v + 2 * k3v + k4v)
        alt0 = np.linalg.norm(r, axis=1) - R_EARTH
        alt1 = np.linalg.norm(r1, axis=1) - R_EARTH
        for j, i in enumerate(idx):
            if alt1[j] <= 0.0 and alt0[j] > 0.0:
                s = alt0[j] / (alt0[j] - alt1[j])
                rr, vv = r[j] + s * (r1[j] - r[j]), v[j] + s * (v1[j] - v[j])
                t_hit = self.t[i] + s * h
                self.r[i], self.v[i], self.t[i] = rr, vv, t_hit
                self._impact(i, t_hit, rr, vv)
            else:
                self.r[i], self.v[i] = r1[j], v1[j]
                self.t[i] += h

    def _impact(self, i, t, r, v):
        th = OMEGA_EARTH * t
        c, s = math.cos(th), math.sin(th)
        x, y, z = c * r[0] + s * r[1], -s * r[0] + c * r[1], r[2]        # ECI → ECEF
        v_rel = v - np.cross(_OMEGA_E, r)
        self.meta[i].update(status="impacted", impact_t=float(t),
                            impact_lat_deg=math.degrees(math.asin(z / np.linalg.norm(r))),
                            impact_lon_deg=math.degrees(math.atan2(y, x)),
                            impact_speed_mps=float(np.linalg.norm(v_rel)))

    def h_limit(self, i, h):
        """Step bound for piece i: a fraction of its drag time constant 1/(ρ β |v_rel|) — a light
        piece low in the air settles to terminal speed within seconds, explicit RK4 needs h ≲ τ."""
        r, v = self.r[i], self.v[i]
        alt = float(np.linalg.norm(r)) - R_EARTH
        if alt > 150e3:
            return h
        rho = atmosphere.properties(alt, t_inf=self.t_inf)[2]
        beta = self.meta[i]["cd_area"] / self.meta[i]["mass"]
        rate = rho * beta * float(np.linalg.norm(v - np.cross(_OMEGA_E, r)))
        return min(h, max(0.5 / rate, 0.01)) if rate > 0 else h

    def advance_to(self, t, idx, h_max):
        for i in idx:
            while self.meta[i]["status"] == "flying" and self.t[i] < t - 1e-9:
                self.step([i], min(self.h_limit(i, h_max), t - self.t[i]))

    def advance_all(self, t, h):
        """Step every flying piece to time t in lockstep chunks of h (vectorised)."""
        while True:
            act = [i for i in range(len(self)) if self.meta[i]["status"] == "flying" and self.t[i] < t - 1e-9]
            if not act:
                return
            hs = [min(self.h_limit(i, h), t - self.t[i]) for i in act]
            hmin = min(hs)
            same = [i for i, hh in zip(act, hs) if abs(hh - hmin) < 1e-12]
            self.step(same, hmin)

    def orbit_of(self, i):
        from .guidance import elements
        hp, ha, e, inc, a = elements(self.r[i], self.v[i])
        return hp / 1e3, ha / 1e3


# ------------------------------------------------------------------ monitor

DEPLOY_COAST_S = 30.0     # the flight ends this long after a deployment in space


class SeparationMonitor:
    """Schedules fairing jettison and payload deployment, adds the upper-stage ignition delay,
    tracks the separated pieces and keeps the separation record for diagnostics
    (``SimResult.separation``)."""
    key = "separation"
    terminated = False

    def __init__(self, cfg: SeparationConfig, target=None):
        self.cfg = cfg
        self.target = target                    # (perigee_km, apogee_km) or None
        self.entities = Entities()
        self.records: list = []                 # one per separation
        self.fairing_done = cfg.fairing is None
        self.max_q = 0.0
        self.deploy_t = None
        self.deployed = None
        self.handoff = None
        self.burnouts = {}                      # stage -> burnout t
        self.ignitions = {}                     # stage -> ignition t
        self.loads = {}                         # stage -> loaded propellant (kg)
        self.insertion = None
        self.final_burnout_t = None
        self._timer_done = False
        self._pending_clearance = {}            # stage -> record awaiting its ignition
        self._finished = False

    def busy_until(self):
        """The flight must go on at least until then (deployment and its observation)."""
        if self.cfg.payload is None or self.deploy_t is None:
            return 0.0
        return self.deploy_t + self.cfg.payload.observe_s

    # -- helpers
    def _rec(self, e, sim, y):
        _, d = sim.dyn.evaluate(sim.t, sim.y)
        rec = {k: e[k] for k in ("sep", "label", "parts", "dm", "mass_before", "mass_after", "impulse_Ns",
                                  "dv_vehicle_mps", "sep_dv_mps", "lateral_cg_m") if k in e}
        rec.update(t=float(e["t"]), kind=e["kind"], dcm_B=np.asarray(e["dcm_B"]).tolist(),
                   d_omega_dps=float(np.degrees(np.linalg.norm(e["d_omega_B"]))),
                   d_omega_B=np.asarray(e["d_omega_B"]).tolist(),
                   alt_km=float(d["alt"]) / 1e3, q_kpa=float(d["q_dyn"]) / 1e3, speed_mps=float(np.linalg.norm(sim.y[V])),
                   fpa_deg=float(np.degrees(np.arcsin(np.clip(sim.y[V] @ sim.y[R] / (np.linalg.norm(sim.y[V])
                                                                                     * np.linalg.norm(sim.y[R])), -1, 1)))),
                   entity_ids=list(range(len(self.entities) - len(e["entities"]), len(self.entities))))
        for k in ("stage", "propellant_jettisoned", "propellant_jettisoned_frac", "burnout_t", "firing_at_sep"):
            if k in e:
                rec[k] = e[k]
        return rec

    def on_events(self, sim, entries, y):
        self.entities.t_inf = sim.dyn.atm_t_inf
        for e in entries:
            k = e["kind"]
            if k in ("staging", "separation", "deploy") and e.get("entities"):
                for ent in e["entities"]:
                    self.entities.add(e["t"], ent)
                rec = self._rec(e, sim, y)
                if k == "staging":
                    rec["sep"] = "stage"
                    rec["burnout_t"] = self.burnouts.get(e["stage"])
                    rec["ignition_delay_s"] = self.cfg.ignition_delay
                    self._pending_clearance[e["stage"] + 1] = rec
                    if self.cfg.ignition_delay > 0:
                        from .separation import IgnitionEvent
                        sim.schedule(IgnitionEvent(e["t"] + self.cfg.ignition_delay, e["stage"] + 1))
                    else:
                        self._clearance(rec, sim)
                if k == "separation" and e.get("sep") == "fairing":
                    self.fairing_done = True
                if k == "deploy":
                    self.deployed = e["t"]
                    self.handoff = e["handoff"]
                    if self.handoff["perigee_km"] > 120.0 and not self.handoff["escape"]:   # bare satellite: C_D 2.2 on the vehicle cross-section
                        beta = 2.2 * math.pi * self.cfg.radius ** 2 / self.handoff["mass"]
                        self.handoff["lifetime_days"] = orbit_lifetime_days(
                            self.handoff["perigee_km"], self.handoff["apogee_km"], beta, sim.dyn.atm_t_inf)
                        self.handoff["t_inf"] = sim.dyn.atm_t_inf
                    rec["handoff"] = {kk: (vv.tolist() if isinstance(vv, np.ndarray) else vv)
                                      for kk, vv in e["handoff"].items()}
                self.records.append(rec)
            elif k == "ignition":
                self.ignitions[e["stage"]] = e["t"]
                rec = self._pending_clearance.get(e["stage"])
                if rec is not None:
                    self._clearance(rec, sim)

    def _clearance(self, rec, sim):
        """Distance gained by the spent stage between separation and ignition."""
        i = rec["entity_ids"][0] if rec["entity_ids"] else None
        if i is None:
            return
        self.entities.advance_to(sim.t, [i], sim.dt)
        d = float(np.linalg.norm(self.entities.r[i] - sim.y[R]))
        d0 = self.entities.meta[i]["d0"] or 0.0
        rec["clearance_at_ignition_m"] = d - d0
        rec["ignition_t"] = float(sim.t)

    def _schedule_deploy(self, sim, t):
        if self.cfg.payload is None or self.deploy_t is not None:
            return
        from .separation import PayloadDeployEvent
        self.deploy_t = t + self.cfg.payload.delay_s
        sim.schedule(PayloadDeployEvent(self.deploy_t, self.cfg.payload.parts,
                                        self.cfg.payload.dv_mps * self.cfg.impulse_scale, self.cfg.offset))

    def after_step(self, sim, t0, y0, t1, y1):
        cfg = self.cfg
        ho = self.handoff
        if ho is not None and ho["perigee_km"] > 120.0 and t1 >= self.deployed + DEPLOY_COAST_S:
            # payload released in space (orbit or escape): the coast adds nothing to see, and flying it
            # at the ascent step for minutes cost the live run its 30 s wall budget. Same rule as the
            # guidance's COAST_S after insertion; the separated pieces are followed analytically.
            self.terminated = True
            return
        g = sim.monitor("guidance")
        if g is not None and g.orbit is not None and self.insertion is None:
            self.insertion = dict(g.orbit)          # orbit insertion (engine cut at the target energy)
            self._schedule_deploy(sim, g.orbit["t"])
        _, d = sim.dyn.evaluate(t1, y1)
        q = float(d["q_dyn"])
        self.max_q = max(self.max_q, q)
        pr = sim.dyn.vehicle.propulsion
        if pr is not None and "propulsion" in d:
            info = d["propulsion"]
            st = pr.stage
            if info["firing"] and st not in self.ignitions:
                self.ignitions[st] = float(t0)
                if st not in self.loads:
                    ms = pr.masses(y1)
                    self.loads[st] = float(sum(ms[i] for i in pr.feed))
            if not info["firing"] and st in self.ignitions and st not in self.burnouts \
                    and not sim.dyn.ignition_hold and self.ignitions[st] < t1:
                self.burnouts[st] = float(t1)
                if st == pr.n_stages and self.final_burnout_t is None:
                    self.final_burnout_t = float(t1)
                    if self.insertion is None and self.target is None:
                        self._schedule_deploy(sim, t1)      # no guidance: deploy after the last burn
            # sequencer fault: a timer separates stage 1 regardless of burnout (premature if short)
            if cfg.stage_timer > 0 and not self._timer_done and pr.stage == 1 and 1 in self.ignitions \
                    and t1 >= self.ignitions[1] + cfg.stage_timer and pr.n_stages > 1:
                self._timer_done = True
                sim.schedule(stage_separation_event(cfg, t1, 1))
        if not self.fairing_done and d["alt"] >= cfg.fairing_alt_km * 1e3 \
                and q <= cfg.fairing.q_max_kpa * 1e3 and self.max_q > q:
            self.fairing_done = True
            sim.schedule(FairingJettisonEvent(t1, cfg.fairing.parts, cfg.fairing.dv_mps * cfg.impulse_scale,
                                              cfg.fairing.pieces, cfg.fairing_asymmetry, cfg.radius))
        # pieces near the vehicle: stepped with it, opening distance logged
        ents = self.entities
        near = [i for i, m in enumerate(ents.meta) if m["status"] == "flying" and t1 - m["t_sep"] <= NEAR_S]
        if near:
            ents.advance_to(t1, near, max(t1 - t0, 1e-3))
            axis = quat_to_dcm(y1[Q])[:, 0]
            for i in near:
                m = ents.meta[i]
                d_vec = ents.r[i] - y1[R]
                if m["kind"] == "fairing":                # halves open sideways: lateral clearance
                    d_vec = d_vec - (d_vec @ axis) * axis
                dist = float(np.linalg.norm(d_vec))
                if m["d0"] is None:
                    m["d0"] = dist
                opening = dist - m["d0"]
                m["min_opening_m"] = min(m["min_opening_m"], opening) if t1 - m["t_sep"] > 0.5 else m["min_opening_m"]
                m["clearance"].append((float(t1), opening))
        far = [i for i, m in enumerate(ents.meta) if m["status"] == "flying" and t1 - m["t_sep"] > NEAR_S
               and ents.t[i] + cfg.entity_dt <= t1]
        if far:
            ents.advance_all(t1, cfg.entity_dt)

    def finish(self, t_end):
        """Propagate the pieces still flying to impact (suborbital) or classify their orbit."""
        if self._finished:
            return
        self._finished = True
        ents = self.entities
        for i, m in enumerate(ents.meta):
            if m["status"] != "flying":
                continue
            ents.advance_to(t_end, [i], self.cfg.entity_dt)
            if m["status"] != "flying":
                continue
            hp, ha = ents.orbit_of(i)
            m.update(perigee_km=hp, apogee_km=ha)
            if hp > 120.0 and not math.isfinite(ha):
                m["status"] = "escaping"                  # hyperbolic: leaves Earth, never decays
            elif hp > 120.0:
                m["status"] = "orbiting"
                m["lifetime_days"] = orbit_lifetime_days(hp, ha, m["cd_area"] / m["mass"], ents.t_inf)
            else:
                ents.advance_to(ents.t[i] + IMPACT_HORIZON_S, [i], 5.0)
                if m["status"] == "flying":
                    m["status"] = "reentering"

    def summary(self):
        ents = []
        for i, m in enumerate(self.entities.meta):
            e = {k: v for k, v in m.items() if k not in ("clearance", "d0")}
            if not math.isfinite(e["min_opening_m"]):
                e["min_opening_m"] = None
            e["r"] = self.entities.r[i].tolist()
            e["v"] = self.entities.v[i].tolist()
            e["t"] = float(self.entities.t[i])
            ents.append(e)
        return {"records": self.records, "entities": ents, "handoff": self.handoff, "deploy_t": self.deploy_t,
                "deployed_t": self.deployed, "insertion": self.insertion, "target": self.target,
                "burnouts": self.burnouts, "ignitions": self.ignitions, "loads": self.loads,
                "max_q_kpa": self.max_q / 1e3, "fairing_planned": self.cfg.fairing is not None,
                "payload_planned": self.cfg.payload is not None,
                "limits": self.cfg.limits.__dict__, "config": {
                    "stage_dv_mps": self.cfg.stage_dv, "ignition_delay_s": self.cfg.ignition_delay,
                    "impulse_scale": self.cfg.impulse_scale, "offset_m": self.cfg.offset,
                    "fairing_alt_km": self.cfg.fairing_alt_km, "stage_timer_s": self.cfg.stage_timer,
                    "stage_extra_delay_s": self.cfg.stage_extra_delay}}


# ------------------------------------------------------------------ satellite handoff

def handoff_orbital_event(handoff, design=None, events=(), t_end=60.0, dt=0.5):
    """Continue the deployed satellite in the HST-style orbital event engine: its own assembly
    (physics.satellite) starting from the deployment position, velocity, attitude and tip-off rates."""
    from .satellite.campaign import orbital_event
    from .satellite.model import SatDesign
    design = design or SatDesign()
    return orbital_event(design, events, t_end, dt, initial=handoff)


def handoff_verification(handoff, design=None, **kw):
    """HST-style verification (thermal, power, pointing, optics) of the deployed satellite at the
    orbit it was actually put in (mean altitude, inclination) and with its tip-off rates as the
    pointing test's initial rates."""
    from .satellite.campaign import run_verification
    from .satellite.model import SatDesign
    design = (design or SatDesign()).with_(
        altitude=max(0.5 * (handoff["perigee_km"] + handoff["apogee_km"]), 150.0) * 1e3,
        inclination_deg=float(handoff["inclination_deg"]))
    return run_verification(design, initial_rates=tuple(np.asarray(handoff["omega_B"], float)), **kw)
