"""Crew G-load exposure, proximity / collision tracking and recovery deployment.

Everything here runs once per RK4 step on the step's own result: no extra
right-hand-side evaluations, so a crewed run costs about the same as an
uncrewed one.

Felt load (what a seat-mounted accelerometer reads) at passenger p, body frame::

    f   = Δv/Δt − ½(g(r₀) + g(r₁))               specific force at the CM, step mean
    a_p = Cᵀf + ω̇ × ρ + ω × (ω × ρ),  ρ = r_seat − r_cm   (ω̇ = Δω/Δt, ω step mean)
    n_G = |a_p| / g₀,  axial n_x = a_p·x̂ / g₀ (+ = eyeballs-in for a seat facing the nose),
    lateral n_⊥ = |a_p × x̂| / g₀

The step mean is the physically meaningful quantity at dt ≈ 0.02–0.05 s (it
filters single-sample numerical spikes); impulsive impacts do not appear in Δv
(they are applied between steps) and are handled as pulses: the seat Δv from
the impulse (Δv + Δω × ρ) over the contact time.

Cumulative dose D = ∫ max(0, n_G − 1) dt (g·s above 1 g). Severity per passenger
only rises (ok → injury → fatal); every rise is logged with the interpolated
crossing time and its cause: ``g_peak``, ``g_dose``, ``impact_pulse``,
``ground_impact`` or ``collision``.

Proximity: hazards are spheres fixed to the Earth (or moving at a constant ENU
velocity) given in the pad ENU frame; each step the closest approach of the
straight segment between step end points is found exactly, so a fast pass
between two samples is not missed. ``near_miss`` when the closest approach is
inside ``near_miss_m``, ``collision`` when the sphere is entered (terminal). The
surface is a hazard too: touchdown below ``impact_injury_mps`` is a landing;
faster is an injury or a fatality (terminal either way).

Recovery stages (parachutes) deploy at apogee or below an altitude after
apogee; drag area ramps linearly over the inflation time (opening load).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from .constants import G0, OMEGA_EARTH, R_EARTH
from .frames import quat_to_dcm
from .gravity import accel_gravity
from .vec import cross
from .vehicle import M, Q, R, V, W

_OMEGA_E = np.array([0.0, 0.0, OMEGA_EARTH])
SEVERITY = {"ok": 0, "injury": 1, "fatal": 2}
INJURY_FRACTION = 0.7       # default injury threshold as a fraction of the fatal one
AIRBORNE_M = 2.0            # altitude above the pad that counts as having left the ground


@dataclass(frozen=True)
class Passenger:
    name: str
    mass_kg: float
    pos_m: tuple
    g_tol_max: float
    g_dose_limit: float
    g_injury: float | None = None
    dose_injury: float | None = None
    g_pulse_max: float = 40.0

    @property
    def g_injury_eff(self):
        return self.g_injury if self.g_injury is not None else INJURY_FRACTION * self.g_tol_max

    @property
    def dose_injury_eff(self):
        return self.dose_injury if self.dose_injury is not None else INJURY_FRACTION * self.g_dose_limit


@dataclass(frozen=True)
class Hazard:
    name: str
    center_enu: tuple
    radius_m: float
    near_miss_m: float = 50.0
    velocity_enu: tuple = (0.0, 0.0, 0.0)

    def center(self, t):
        return np.asarray(self.center_enu, float) + t * np.asarray(self.velocity_enu, float)


@dataclass(frozen=True)
class RecoveryStage:
    name: str
    cd_area_m2: float
    deploy_alt_m: float | None = None     # None: at apogee
    inflation_s: float = 1.0


@dataclass(frozen=True)
class CrewSpec:
    passengers: tuple = ()
    hazards: tuple = ()
    recovery: tuple = ()
    impact_injury_mps: float = 9.0
    impact_fatal_mps: float = 15.0

    @property
    def active(self) -> bool:
        return bool(self.passengers or self.hazards or self.recovery)

    @classmethod
    def from_design(cls, design, params=None, hazards=None) -> "CrewSpec":
        """From a rocket design file; ``params`` (DesignParams) applies crew/recovery fault parameters."""
        c = design.section("crew")
        extra = float(getattr(params, "crew_mass_kg", 0.0) or 0.0)
        pax = tuple(Passenger(p["name"], float(p["mass_kg"]) + extra, tuple(float(x) for x in p["pos_m"]),
                              float(p["g_tol_max"]), float(p["g_dose_limit"]), p.get("g_injury"), p.get("dose_injury"),
                              float(p.get("g_pulse_max", 40.0))) for p in design.passengers())
        hz = hazards if hazards is not None else tuple(
            Hazard(h["name"], tuple(h["center_enu"]), float(h["radius_m"]), float(h.get("near_miss_m", 50.0)),
                   tuple(h.get("velocity_enu", (0.0, 0.0, 0.0)))) for h in design.section("mission").get("hazards", []))
        a_s = float(getattr(params, "chute_area_scale", 1.0))
        i_s = float(getattr(params, "chute_inflation_scale", 1.0))
        rec = tuple(RecoveryStage(s["name"], float(s["cd_area_m2"]) * a_s,
                                  None if s.get("deploy", "apogee") == "apogee" else float(s["deploy"]["altitude_m"]),
                                  float(s.get("inflation_s", 1.0)) * i_s)
                    for s in (design.section("recovery").get("stages") or []))
        return cls(pax, tuple(hz), rec, float(c.get("impact_injury_mps", 9.0)), float(c.get("impact_fatal_mps", 15.0)))


@dataclass
class _PaxState:
    peak_g: float = 0.0
    peak_axial: float = 0.0          # signed, largest |n_x|
    peak_lateral: float = 0.0
    peak_t: float = 0.0
    peak_y: np.ndarray | None = None  # state at the peak (for term decomposition in diagnostics)
    peak_pulse: float = 0.0
    dose: float = 0.0
    severity: str = "ok"
    cause: str | None = None
    t_status: float | None = None
    last_g: float = 0.0
    last_t: float = 0.0


@dataclass
class _HazState:
    min_d: float = math.inf
    t_min: float | None = None
    reported: bool = False
    hit: bool = False


@dataclass
class CrewMonitor:
    """Per-step observer attached to a ``Simulation`` (see ``Simulation.monitors``)."""
    key = "crew"
    spec: CrewSpec
    r_pad0: np.ndarray
    pad_up: np.ndarray
    pax: dict = field(default_factory=dict)
    haz: dict = field(default_factory=dict)
    airborne: bool = False
    apogee_t: float | None = None
    max_alt: float = 0.0
    landing: dict | None = None
    deployed: list = field(default_factory=list)
    events: list = field(default_factory=list)
    terminated: bool = False
    _enu_cache: tuple | None = None
    _g_cache: tuple | None = None

    def __post_init__(self):
        self.pax = {p.name: _PaxState() for p in self.spec.passengers}
        self.r_pad0 = np.asarray(self.r_pad0, float)
        up = self.r_pad0 / np.linalg.norm(self.r_pad0)
        east = np.cross([0, 0, 1.0], up)
        self._east = east / np.linalg.norm(east)
        self._north = np.cross(up, self._east)
        self._seats = {p.name: np.asarray(p.pos_m, float) for p in self.spec.passengers}
        self.haz = {h.name: _HazState() for h in self.spec.hazards}

    # -------------------------------------------------------------- helpers
    def _log(self, sim, entry):
        self.events.append(entry)
        sim.log.append(entry)

    def _escalate(self, sim, p: Passenger, severity, cause, t, value, limit, **extra):
        st = self.pax[p.name]
        if SEVERITY[severity] <= SEVERITY[st.severity]:
            return
        t = float(t)
        st.severity, st.cause, st.t_status = severity, cause, t
        self._log(sim, {"kind": "crew", "t": t, "passenger": p.name, "severity": severity, "cause": cause,
                        "value": float(value), "limit": float(limit), **extra})

    def _enu(self, t, r):
        """Same as telemetry.enu_from_pad, with the pad basis precomputed (once per step)."""
        if self._enu_cache is not None and self._enu_cache[0] == t:
            return self._enu_cache[1]
        c, s = math.cos(OMEGA_EARTH * t), math.sin(OMEGA_EARTH * t)
        x, y, z = float(r[0]), float(r[1]), float(r[2])
        ecef = np.array([c * x + s * y, -s * x + c * y, z])
        d = ecef - self.r_pad0
        e = np.array([self._east @ d, self._north @ d, math.sqrt(x * x + y * y + z * z) - R_EARTH])
        self._enu_cache = (t, e)
        return e

    # -------------------------------------------------------------- impact pulses
    def on_events(self, sim, entries, y_before):
        """Called with the event log entries applied before a step (impacts give seat pulses)."""
        if not self.spec.passengers:
            return
        for e in entries:
            if e.get("kind") != "impact" or not e["result"].occurred:
                continue
            res = e["result"]
            props = sim.dyn.mass_props(y_before)
            tau = max(float(res.contact_time), 1e-4)
            for p in self.spec.passengers:
                rho = self._seats[p.name] - props.cm
                dv = np.asarray(res.delta_v) + cross(res.delta_omega, rho)
                g = float(np.linalg.norm(dv)) / tau / G0
                st = self.pax[p.name]
                st.peak_pulse = max(st.peak_pulse, g)
                st.dose += max(0.0, g - 1.0) * tau
                info = {"pulse_s": tau, "event": e.get("label"), "part": e.get("part")}
                if g > p.g_pulse_max:
                    self._escalate(sim, p, "fatal", "impact_pulse", e["t"], g, p.g_pulse_max, **info)
                elif g > INJURY_FRACTION * p.g_pulse_max:
                    self._escalate(sim, p, "injury", "impact_pulse", e["t"], g, INJURY_FRACTION * p.g_pulse_max, **info)

    # -------------------------------------------------------------- per step
    def after_step(self, sim, t0, y0, t1, y1):
        dt = t1 - t0
        if dt <= 0:
            return
        if self.spec.passengers:
            self._g_loads(sim, t0, y0, t1, y1, dt)
        alt0 = float(np.linalg.norm(y0[R]) - R_EARTH)
        alt1 = float(np.linalg.norm(y1[R]) - R_EARTH)
        self.max_alt = max(self.max_alt, alt1)
        from .ground import Hull                  # contact on the whole hull (physics/ground.py)
        veh = sim.dyn.vehicle
        if getattr(self, "_hull", None) is None:
            self._hull = Hull(veh, getattr(self, "hull_length", None), getattr(self, "terrain", None))
        h0 = self._hull.lowest(y0, veh, t0)
        h1 = self._hull.lowest(y1, veh, t1)
        if h1 > AIRBORNE_M:
            self.airborne = True
        vr1 = float(y1[V] @ y1[R]) / np.linalg.norm(y1[R])
        burning = sim.dyn.engine_on(t1, y1)
        if self.airborne and self.apogee_t is None and vr1 < 0 and not burning:   # avionics: apogee after burnout
            self.apogee_t = float(t1)
        self._recovery(sim, t1, y1, alt1)
        if self.spec.hazards:
            self._hazards(sim, t0, y0, t1, y1)
        from .ground import SINK_M
        if not self.terminated and ((self.airborne and h1 <= 0.0 < h0) or (not self.airborne and h1 < -SINK_M)):
            self._touchdown(sim, t0, y0, t1, y1, h0 / (h0 - h1), h0, h1)

    def _g_loads(self, sim, t0, y0, t1, y1, dt):
        g0 = self._g_cache[1] if self._g_cache is not None and self._g_cache[0] == t0 else accel_gravity(y0[R], j2=True)
        g1 = accel_gravity(y1[R], j2=True)
        self._g_cache = (t1, g1)
        g_mean = 0.5 * (g0 + g1)
        f_I = (y1[V] - y0[V]) / dt - g_mean
        C = quat_to_dcm(y1[Q])
        f_B = C.T @ f_I
        w = 0.5 * (y0[W] + y1[W])
        wdot = (y1[W] - y0[W]) / dt
        cm = sim.dyn.mass_props(y1).cm
        tm = 0.5 * (t0 + t1)
        for p in self.spec.passengers:
            rho = self._seats[p.name] - cm
            a = f_B + cross(wdot, rho) + cross(w, cross(w, rho))
            n = float(np.linalg.norm(a)) / G0
            nx = float(a[0]) / G0
            nl = float(math.hypot(a[1], a[2])) / G0
            st = self.pax[p.name]
            if n > st.peak_g:
                st.peak_g, st.peak_t, st.peak_y = n, tm, y1.copy()
            if abs(nx) > abs(st.peak_axial):
                st.peak_axial = nx
            st.peak_lateral = max(st.peak_lateral, nl)
            d0 = st.dose
            st.dose += max(0.0, n - 1.0) * dt

            def cross_t(limit):         # linear between the previous and this step mean
                if st.last_g >= limit or n <= st.last_g:
                    return tm
                return st.last_t + (limit - st.last_g) / (n - st.last_g) * (tm - st.last_t)

            def dose_t(limit):
                rate = (st.dose - d0) / dt
                return t0 + (limit - d0) / rate if rate > 0 else t1
            axis = "axial" if abs(nx) >= nl else "lateral"
            if n > p.g_tol_max:
                self._escalate(sim, p, "fatal", "g_peak", cross_t(p.g_tol_max), n, p.g_tol_max, axis=axis)
            elif st.dose > p.g_dose_limit:
                self._escalate(sim, p, "fatal", "g_dose", dose_t(p.g_dose_limit), st.dose, p.g_dose_limit)
            elif n > p.g_injury_eff:
                self._escalate(sim, p, "injury", "g_peak", cross_t(p.g_injury_eff), n, p.g_injury_eff, axis=axis)
            elif st.dose > p.dose_injury_eff:
                self._escalate(sim, p, "injury", "g_dose", dose_t(p.dose_injury_eff), st.dose, p.dose_injury_eff)
            st.last_g, st.last_t = n, tm

    def _recovery(self, sim, t, y, alt):
        if self.apogee_t is None or len(self.deployed) == len(self.spec.recovery):
            return
        for s in self.spec.recovery:
            if s.name in self.deployed:
                continue
            if s.deploy_alt_m is None or alt <= s.deploy_alt_m:
                self.deployed.append(s.name)
                sim.dyn = sim.dyn.with_chute(s.cd_area_m2, t, s.inflation_s)
                sim.history.append((t, sim.dyn))
                v_rel = y[V] - np.cross(_OMEGA_E, y[R])
                self._log(sim, {"kind": "recovery", "t": float(t), "stage": s.name, "alt": alt,
                                "speed": float(np.linalg.norm(v_rel)), "cd_area_m2": s.cd_area_m2})

    def _speed_rel(self, y):
        return float(np.linalg.norm(y[V] - cross(_OMEGA_E, y[R])))

    def _crew_impact(self, sim, t, speed, cause, **extra):
        sp = self.spec
        for p in sp.passengers:
            if speed > sp.impact_fatal_mps:
                self._escalate(sim, p, "fatal", cause, t, speed, sp.impact_fatal_mps, unit="m/s", **extra)
            elif speed > sp.impact_injury_mps:
                self._escalate(sim, p, "injury", cause, t, speed, sp.impact_injury_mps, unit="m/s", **extra)

    def _touchdown(self, sim, t0, y0, t1, y1, s, h0=None, h1=None):
        t = t0 + s * (t1 - t0)
        speed = (1 - s) * self._speed_rel(y0) + s * self._speed_rel(y1)
        up = y1[R] / np.linalg.norm(y1[R])
        v_vert = float(((1 - s) * y0[V] + s * y1[V]) @ up)
        sp = self.spec
        outcome = "landing" if speed <= sp.impact_injury_mps else "hard landing" if speed <= sp.impact_fatal_mps else "crash"
        t, speed = float(t), float(speed)
        self.landing = {"t": t, "speed": speed, "vertical_speed": v_vert, "outcome": outcome}
        self._log(sim, {"kind": "proximity", "t": t, "hazard": "surface", "event": "touchdown", "distance": 0.0,
                        "speed": speed, "outcome": outcome})
        self._crew_impact(sim, t, speed, "ground_impact")
        from .ground import touchdown_state       # the surface is solid: end the flight on it
        _, sim.t, sim.y, _, _ = touchdown_state(t0, y0, t1, y1, h0, h1, self._hull.ground)
        self.terminated = True

    def _hazards(self, sim, t0, y0, t1, y1):
        p0, p1 = self._enu(t0, y0[R]), self._enu(t1, y1[R])
        for h in self.spec.hazards:
            st = self.haz[h.name]
            if st.hit:
                continue
            d0, d1 = p0 - h.center(t0), p1 - h.center(t1)
            dd = d1 - d0
            L2 = float(dd @ dd)
            s = 0.0 if L2 == 0 else min(max(-float(d0 @ dd) / L2, 0.0), 1.0)
            dist = float(np.linalg.norm(d0 + s * dd)) - h.radius_m
            if dist < st.min_d:
                st.min_d, st.t_min = dist, float(t0 + s * (t1 - t0))
            if dist <= 0.0:
                # first entry: |d0 + s dd| = R  → a s² + b s + c = 0
                a, b, c = L2, 2 * float(d0 @ dd), float(d0 @ d0) - h.radius_m**2
                disc = max(b * b - 4 * a * c, 0.0)
                se = 0.0 if a == 0 or c <= 0 else (-b - math.sqrt(disc)) / (2 * a)
                t = t0 + min(max(se, 0.0), 1.0) * (t1 - t0)
                speed = math.sqrt(L2) / (t1 - t0)
                t = float(t)
                st.hit, st.min_d, st.t_min = True, 0.0, t
                self._log(sim, {"kind": "proximity", "t": t, "hazard": h.name, "event": "collision",
                                "distance": 0.0, "speed": speed})
                self._crew_impact(sim, t, speed, "collision", hazard=h.name)
                self.terminated = True
                return
            receding = float(np.linalg.norm(d1)) - h.radius_m > st.min_d + 1e-9
            if receding and not st.reported and st.min_d <= h.near_miss_m:
                st.reported = True
                self._log(sim, {"kind": "proximity", "t": st.t_min, "hazard": h.name, "event": "near_miss",
                                "distance": st.min_d, "limit": h.near_miss_m})

    # -------------------------------------------------------------- summary
    def summary(self) -> dict:
        pax = {}
        for p in self.spec.passengers:
            st = self.pax[p.name]
            pax[p.name] = {"severity": st.severity, "cause": st.cause, "t": st.t_status,
                           "peak_g": st.peak_g, "peak_g_t": st.peak_t, "peak_axial_g": st.peak_axial,
                           "peak_lateral_g": st.peak_lateral, "peak_pulse_g": st.peak_pulse, "dose_gs": st.dose,
                           "g_tol_max": p.g_tol_max, "g_dose_limit": p.g_dose_limit, "g_pulse_max": p.g_pulse_max,
                           "g_margin": p.g_tol_max / st.peak_g - 1 if st.peak_g > 0 else math.inf,
                           "dose_fraction": st.dose / p.g_dose_limit, "peak_state": st.peak_y}
            pax[p.name] = {k: (float(v) if isinstance(v, (np.floating, np.integer)) else v) for k, v in pax[p.name].items()}
        haz = {h.name: {"min_distance_m": self.haz[h.name].min_d, "t_min": self.haz[h.name].t_min,
                        "near_miss_m": h.near_miss_m, "collision": self.haz[h.name].hit} for h in self.spec.hazards}
        worst = max((v["severity"] for v in pax.values()), key=SEVERITY.get, default="ok")
        return {"crewed": bool(self.spec.passengers), "passengers": pax, "hazards": haz, "landing": self.landing,
                "max_altitude_m": self.max_alt, "apogee_t": self.apogee_t, "recovery_deployed": list(self.deployed),
                "worst": worst, "survived": worst != "fatal", "terminated": self.terminated,
                "limits": {"impact_injury_mps": self.spec.impact_injury_mps, "impact_fatal_mps": self.spec.impact_fatal_mps}}
