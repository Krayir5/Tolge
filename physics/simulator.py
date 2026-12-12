"""Event-driven fixed-step RK4 simulation with impulsive impacts and
structural detachment.

Events are hit exactly (the step is shortened to land on the event time, and
on propellant burnout). Events can also be injected while a run is stepping
(live UI triggers); they are applied before the next step.

Impact: impulse applied to v (inertial) and ω; the struck part's joint is
checked against the peak contact force; on fracture the part detaches.

Detachment is kinematically exact for a rigid body: every material point keeps
its velocity, so ω is unchanged and the remaining CM jumps by Δr_cm with
velocity v_cm' = v_cm + ω × Δr_cm (linear and angular momentum are conserved
with the separated part carrying v_cm + ω × (r_part − r_cm)).
"""
from __future__ import annotations

import threading
from dataclasses import dataclass, field, replace

import numpy as np

from .constants import OMEGA_EARTH, R_EARTH
from .frames import quat_to_dcm
from .guard import RunGuard
from .impact import check_fracture, resolve_impact
from .integrators import rk4_step
from .vehicle import M, Q, R, V, W, Dynamics

_OMEGA_E = np.array([0.0, 0.0, OMEGA_EARTH])


@dataclass(frozen=True)
class ImpactEvent:
    """Impactor velocity, by precedence: ``relative_velocity_B`` (relative to the
    struck point, body frame) > ``impactor_velocity_I`` (inertial) > at rest in
    the (co-rotating) air mass, e.g. a bird."""
    t: float
    part: str                       # part struck (its joint is checked)
    impactor_mass: float
    point_B: np.ndarray             # contact point, body frame
    normal_B: np.ndarray            # outward surface normal, body frame
    impactor_velocity_I: np.ndarray | None = None
    relative_velocity_B: np.ndarray | None = None
    restitution: float = 0.1
    friction: float = 0.3
    impactor_length: float = 0.2
    safety_factor: float = 1.0
    label: str = "impact"
    zone: str = ""                  # bird strikes: nose | body | fin | engine (physics/birds.py)


@dataclass(frozen=True)
class DetachEvent:
    t: float
    part: str
    label: str = "detach"


@dataclass
class SimResult:
    t: np.ndarray
    y: np.ndarray
    events: list = field(default_factory=list)
    dynamics: Dynamics | None = None
    dynamics_history: list = field(default_factory=list)   # [(t_from, Dynamics)]
    crew: dict | None = None        # CrewMonitor.summary() when a crew/hazard/recovery monitor ran
    environment: dict | None = None  # EnvironmentMonitor.summary() when the weather was not calm
    propulsion: dict | None = None   # PropulsionMonitor.summary() for designs with a propulsion section
    ground: dict | None = None       # touchdown {t, speed, vertical_speed, outcome, impact_energy_kJ} if it hit
    orbit: dict | None = None        # orbit insertion (physics.guidance) {perigee_km, apogee_km, …} if reached
    separation: dict | None = None   # physics.separation summary: separation records, tracked pieces, satellite handoff
    structure: dict | None = None    # physics.structure summary: peak load fractions, nose breakup if it happened
    soi: dict | None = None          # physics.soi summary: dominant body at the end, SOI transitions

    def dynamics_at(self, t: float) -> Dynamics:
        dyn = self.dynamics_history[0][1]
        for t0, d in self.dynamics_history:
            if t0 <= t + 1e-12:
                dyn = d
        return dyn

    def detached_mass_before(self, t: float) -> float:
        return sum(e["part_mass"] for e in self.events if e["kind"] == "detach" and e["t"] <= t + 1e-12)


def apply_detachment(dyn: Dynamics, y, part_name: str):
    """Return (new Dynamics, new state, log dict)."""
    mp = dyn.propellant(y)
    new_vehicle, part, delta = dyn.vehicle.detach(part_name, mp)
    C = quat_to_dcm(y[Q])
    w = y[W]
    before = dyn.vehicle.mass_props(y)
    if dyn.vehicle.propulsion is not None:          # tanks are not uniformly filled: Δ from the real fills
        y_after = y.copy()
        y_after[M] = y[M] - part.mass
        after = new_vehicle.mass_props(y_after)
        delta = type(delta)(after.mass - before.mass, after.cm - before.cm, after.inertia - before.inertia)
    v_old = y[V].copy()
    y = y.copy()
    y[R] = y[R] + C @ delta.dcm
    y[V] = y[V] + C @ np.cross(w, delta.dcm)
    y[M] = y[M] + delta.dm
    part_v_I = v_old + C @ np.cross(w, part.cm - before.cm)
    log = {"kind": "detach", "part": part_name, "dm": delta.dm, "dcm_B": delta.dcm,
           "dI_B": delta.dI, "part_mass": part.mass, "part_velocity_I": part_v_I}
    return dyn.with_vehicle(new_vehicle), y, log


def apply_impact(dyn: Dynamics, y, ev: ImpactEvent):
    y_pre = y
    props = dyn.vehicle.mass_props(y)
    C = quat_to_dcm(y[Q])
    rho = np.asarray(ev.point_B, float) - props.cm
    v_point_I = y[V] + C @ np.cross(y[W], rho)
    if ev.relative_velocity_B is not None:
        v_rel_B = np.asarray(ev.relative_velocity_B, float)
    else:
        if ev.impactor_velocity_I is not None:
            v_imp_I = np.asarray(ev.impactor_velocity_I, float)
        else:
            v_imp_I = np.cross(_OMEGA_E, y[R]) if dyn.earth_rotation else np.zeros(3)
        v_rel_B = C.T @ (v_imp_I - v_point_I)
    res = resolve_impact(props, ev.impactor_mass, v_rel_B, ev.point_B, ev.normal_B,
                         restitution=ev.restitution, friction=ev.friction,
                         impactor_length=ev.impactor_length)
    y = y.copy()
    y[V] = y[V] + C @ res.delta_v
    y[W] = y[W] + res.delta_omega
    try:
        strength = dyn.vehicle.assembly.part(ev.part).joint_strength
    except KeyError:
        strength = np.inf  # part already gone
    frac = check_fracture(res.peak_force, strength, ev.safety_factor) if res.occurred else None
    logs = [{"kind": "impact", "label": ev.label, "part": ev.part, "result": res, "fracture": frac}]
    if ev.label == "bird strike":                # zone, energy, severity, cause (physics/birds.py)
        from .birds import annotate
        annotate(logs[0], ev, dyn, y_pre)
    if frac is not None and frac.fractured:
        dyn, y, dlog = apply_detachment(dyn, y, ev.part)
        logs.append(dlog)
    return dyn, y, logs


SPACE_ALT_M = 100e3      # above this the step may grow to space_dt


class Simulation:
    """Steppable simulation. ``inject`` is thread-safe (for live triggers)."""

    def __init__(self, dyn: Dynamics, y0, t0: float, dt: float, *, events=(),
                 guard: RunGuard | None = None, record_every: int = 1, monitors=(), space_dt: float | None = None):
        self.monitors = list(monitors)     # per-step observers: on_events(sim, entries, y), after_step(sim, t0, y0, t1, y1)
        self.dyn = dyn
        self.y = np.array(y0, dtype=float)
        self.t = t0
        self.dt = dt
        # Above SPACE_ALT_M nothing aerodynamic needs the fine step (no wind, gusts or structural load):
        # an orbital ascent's vacuum burn and coast run at space_dt (None: dt throughout).
        self.space_dt = space_dt if space_dt and space_dt > dt else None
        self.pending = sorted(events, key=lambda e: e.t)
        self.guard = (guard if guard is not None else RunGuard()).start()
        self.record_every = record_every
        self.ts, self.ys, self.log = [t0], [self.y.copy()], []
        self.history = [(t0, dyn)]
        self._inbox: list = []
        self._lock = threading.Lock()
        self._i = 0

    def inject(self, event):
        with self._lock:
            self._inbox.append(event)

    def schedule(self, event):
        """Queue an event at its own time ``event.t`` (e.g. a stage separation after burnout)."""
        with self._lock:
            self.pending.append(event)

    def _apply_due_events(self):
        with self._lock:
            for ev in self._inbox:
                self.pending.append(replace(ev, t=self.t))
            self._inbox.clear()
        self.pending.sort(key=lambda e: e.t)
        new_entries = []
        while self.pending and self.pending[0].t <= self.t + 1e-12:
            ev = self.pending.pop(0)
            if isinstance(ev, ImpactEvent):
                dyn, self.y, entries = apply_impact(self.dyn, self.y, ev)
            elif hasattr(ev, "apply"):          # generic event: apply(dyn, y) -> (dyn, y, [log entries])
                dyn, self.y, entries = ev.apply(self.dyn, self.y)
            else:
                try:
                    dyn, self.y, entry = apply_detachment(self.dyn, self.y, ev.part)
                    entries = [entry]
                except KeyError:
                    dyn, entries = self.dyn, [{"kind": "noop", "part": ev.part, "reason": "part already detached"}]
            if dyn is not self.dyn:
                self.dyn = dyn
                self.history.append((self.t, dyn))
            for e in entries:
                e["t"] = self.t
            new_entries.extend(entries)
        self.log.extend(new_entries)
        return new_entries

    def step(self, t_end: float = np.inf):
        """Advance one (possibly shortened) RK4 step. Returns events applied before it."""
        y_pre = self.y
        applied = self._apply_due_events()
        if applied:
            for m in self.monitors:
                m.on_events(self, applied, y_pre)
        t0, y0 = self.t, self.y
        h = self.dt
        if self.space_dt is not None and np.linalg.norm(self.y[R]) - R_EARTH > SPACE_ALT_M \
                and not any(getattr(m, "fine_step", False) for m in self.monitors):
            h = self.space_dt
        t_next = min(self.t + h, t_end, self.pending[0].t if self.pending else np.inf)
        ttb = self.dyn.time_to_burnout(self.t, self.y)
        if 1e-9 < ttb < t_next - self.t:
            t_next = self.t + ttb
        self.y = self.dyn.project(t_next, rk4_step(self.dyn, self.t, self.y, t_next - self.t))
        self.t = t_next
        self._i += 1
        self.guard.check(self.t, self.y)
        for m in self.monitors:
            m.after_step(self, t0, y0, self.t, self.y)
        if self._i % self.record_every == 0 or self.t >= t_end - 1e-12 or self.stopped:
            self.ts.append(self.t)
            self.ys.append(self.y.copy())
        return applied

    @property
    def stopped(self) -> bool:
        """A monitor ended the flight (touchdown or collision)."""
        return any(getattr(m, "terminated", False) for m in self.monitors)

    def monitor(self, key):
        for m in self.monitors:
            if getattr(m, "key", None) == key:
                return m
        return None

    @property
    def crew(self):
        return self.monitor("crew")

    def run_until(self, t_end: float) -> SimResult:
        while self.t < t_end - 1e-12 and not self.stopped:
            self.step(t_end)
        return self.result()

    def result(self) -> SimResult:
        c, e, p = self.crew, self.monitor("environment"), self.monitor("propulsion")
        g = c.landing if c is not None else (self.monitor("ground").summary() if self.monitor("ground") else None)
        return SimResult(np.asarray(self.ts), np.asarray(self.ys), list(self.log), self.dyn, list(self.history),
                         c.summary() if c is not None else None, e.summary() if e is not None else None,
                         p.summary() if p is not None else None, g,
                         self.monitor("guidance").summary() if self.monitor("guidance") else None,
                         self._separation(),
                         self.monitor("structure").summary() if self.monitor("structure") else None,
                         self.monitor("soi").summary() if self.monitor("soi") else None)

    def _separation(self):
        s = self.monitor("separation")
        if s is None:
            return None
        s.finish(self.t)                         # pieces still flying → impact point / orbit
        return s.summary()


def simulate(dyn: Dynamics, y0, t0: float, t_end: float, dt: float, *, events=(),
             guard: RunGuard | None = None, record_every: int = 1) -> SimResult:
    return Simulation(dyn, y0, t0, dt, events=events, guard=guard, record_every=record_every).run_until(t_end)
