"""Coupled station model (orbit + attitude + actuators + power + thermal), a
steppable fixed-step RK4 simulation with discrete events, and telemetry."""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field, replace

import numpy as np

from ..constants import OMEGA_EARTH, R_EARTH
from ..frames import dcm_to_quat, quat_derivative, quat_to_dcm
from ..gravity import accel_gravity
from ..guard import RunGuard
from ..integrators import rk4_step
from ..satellite.environment import orbit_initial_state, orbital_period
from ..vec import cross
from ..atmosphere import density as atmosphere_density
from .attitude import actuate, attitude_error, control_torque, design_controller, gravity_gradient, lvlh_dcm
from .config import StationDesign, StationLimits, build_station, layout
from .orbit import drag_force, drag_geometry, thrust_load
from .power_thermal import array_power, battery_rates, illumination, station_network, sun_vector
from .state import E, H, M, Q, R, STATE_SIZE, T, U, V, W

_OMEGA_E = np.array([0.0, 0.0, OMEGA_EARTH])


@dataclass(frozen=True)
class StationModel:
    """Everything the right-hand side needs; replaced (not mutated) by events."""
    design: StationDesign
    assembly: object
    sun: np.ndarray
    ctrl: object                                  # designed on the NOMINAL station
    damage: dict = field(default_factory=dict)    # part → fraction of function lost
    docked: dict = field(default_factory=dict)    # vehicle part name → port name
    burns: tuple = ()                             # ((t_start, t_end), ...)
    cm_nominal_z: float = 0.0                     # thrust-line height (aligned at build)
    density_factor: object = None                 # t -> ρ factor on top of design.density_scale (space-weather timeline)

    # --- construction / replacement -----------------------------------------
    @classmethod
    def nominal(cls, design: StationDesign = StationDesign(), sun=None):
        asm = build_station(design)
        I0 = asm.properties().inertia
        ctrl = design_controller(I0, design.ctrl_bandwidth, design.ctrl_damping,
                                 design.wheel_torque_max, design.wheel_h_max)
        if sun is None:
            _, node, normal = orbit_initial_state(design.altitude, design.inclination_deg)
            sun = sun_vector(node, normal, design.beta_deg)
        return cls(design, asm, np.asarray(sun, float), ctrl, cm_nominal_z=float(asm.properties().cm[2]))

    def replace(self, **kw) -> "StationModel":
        return replace(self, **kw)

    def __post_init__(self):
        names = [p.name for p in self.assembly.parts]
        area, centroid = drag_geometry(self.design, names)
        lay = layout(self.design)
        wings = {n: self.damage.get(n, 0.0) for n in lay.arrays if n in names}
        rads = [n for n in lay.radiators if n in names]
        rad_dmg = sum(self.damage.get(n, 0.0) for n in rads) / max(len(rads), 1)
        object.__setattr__(self, "_area", area)
        object.__setattr__(self, "_centroid", centroid)
        object.__setattr__(self, "_wings", wings)
        object.__setattr__(self, "_net", station_network(self.design, len(rads), rad_dmg))
        object.__setattr__(self, "_dry", self.assembly.dry_mass)
        object.__setattr__(self, "_cache", {})

    @property
    def part_names(self):
        return tuple(p.name for p in self.assembly.parts)

    @property
    def network(self):
        return self._net

    @property
    def battery_capacity(self):
        return self.design.battery_kwh * 3.6e6

    def propellant(self, m):
        return max(m - self._dry, 0.0)

    def props(self, m):
        """Mass properties at total mass m (propellant = m − dry), cached."""
        c = self._cache
        p = c.get(m)
        if p is None:
            if len(c) > 8:
                c.clear()
            p = c[m] = self.assembly.properties(self.propellant(m))
        return p

    def burning(self, t, m):
        if self.propellant(m) <= 0.0:
            return False
        return any(a <= t < b for a, b in self.burns)

    # --- dynamics --------------------------------------------------------------
    def evaluate(self, t, y, burn=None):
        """``burn``: thrust on/off decided by the integrator for the whole step (steps
        land on burn boundaries, so this avoids switching between RK4 stages)."""
        d = self.design
        r, v, q, w, h, m = y[R], y[V], y[Q], y[W], y[H], y[M]
        C = quat_to_dcm(q)
        mp = self.props(m)
        cm, I = mp.cm, mp.inertia
        rn = math.sqrt(float(r @ r))
        alt = rn - R_EARTH
        rho = atmosphere_density(alt) * d.density_scale
        if self.density_factor is not None:
            rho *= self.density_factor(t)

        v_rel_B = C.T @ (v - cross(_OMEGA_E, r))
        F_drag, tau_aero = drag_force(rho, v_rel_B, d.cd, self._area, self._centroid, cm)
        F_B = F_drag
        tau_thr = np.zeros(3)
        mdot = 0.0
        if burn is None:
            burn = self.burning(t, m)
        if burn and m > self._dry:
            F_t, tau_thr, mdot = thrust_load(d, cm, self.cm_nominal_z)
            F_B = F_B + F_t

        C_t, w_t_I = lvlh_dcm(r, v)
        theta, angle = attitude_error(C, C_t)
        w_err = w - C.T @ w_t_I
        u_cmd = control_torque(self.ctrl, theta, w_err, w, h)
        u, hdot = actuate(u_cmd, h, self.ctrl.tau_max, self.ctrl.h_max)
        r_B = C.T @ r
        tau_gg = gravity_gradient(r_B, I)
        tau_ext = tau_gg + tau_aero + tau_thr
        wdot = mp.inertia_inv @ (tau_ext + u - cross(w, I @ w + h))

        nu = illumination(r, self.sun)
        cos_es = float(r @ self.sun) / rn
        Tn = y[T]
        dT, heater = self._net.rates(Tn, nu, cos_es)
        p_gen = array_power(d, nu, self._wings)
        p_load = d.base_load_w + float(heater.sum())
        dE, unmet = battery_rates(y[E], self.battery_capacity, p_gen, p_load)

        dy = np.empty(STATE_SIZE)
        dy[R] = v
        dy[V] = accel_gravity(r, j2=True) + C @ F_B / m
        dy[Q] = quat_derivative(q, w)
        dy[W] = wdot
        dy[H] = hdot
        dy[M] = mdot
        dy[E] = dE
        dy[U] = unmet
        dy[T] = dT
        net = self._net
        q_rad = float(net._rad[2] * Tn[2] ** 4)
        q_loop = float(-net.L[2, 1] * (Tn[1] - Tn[2]))
        diag = {"alt": alt, "rho": rho, "q_rad": q_rad, "q_loop": q_loop, "mdot": mdot,
                "F_thr_B": F_B - F_drag, "sat": float(np.max(np.abs(u - u_cmd))), "att_err": angle, "theta_B": theta, "w_err": w_err, "u": u,
                "tau_gg": tau_gg, "tau_aero": tau_aero, "tau_thr": tau_thr, "F_drag_B": F_drag,
                "burn": burn, "illum": nu, "p_gen": p_gen, "p_load": p_load, "heater": float(heater.sum()),
                "unmet_w": unmet, "mass": m, "cm": cm, "inertia": I, "H_body": I @ w + h}
        return dy, diag

    def __call__(self, t, y):
        return self.evaluate(t, y)[0]

    def project(self, y):
        y[Q] /= np.linalg.norm(y[Q])
        hm = self.ctrl.h_max
        y[H] = np.clip(y[H], -hm, hm)
        y[M] = max(y[M], self._dry)
        y[E] = min(max(y[E], 0.0), self.battery_capacity)
        return y

    # --- initial state ---------------------------------------------------------
    def initial_state(self, t0: float = 0.0):
        d = self.design
        y = np.zeros(STATE_SIZE)
        rv, _, _ = orbit_initial_state(d.altitude, d.inclination_deg)
        y[R], y[V] = rv[:3], rv[3:]
        C_t, w_t_I = lvlh_dcm(y[R], y[V])
        y[Q] = dcm_to_quat(C_t)
        y[W] = C_t.T @ w_t_I
        y[M] = self.assembly.properties().mass
        y[E] = self.battery_capacity
        # cyclic thermal start: steady state of orbit-averaged inputs
        from ..satellite.environment import eclipse_fraction_analytic
        f_ecl = eclipse_fraction_analytic(d.altitude, d.beta_deg)
        y[T] = self._net.steady_state(1.0 - f_ecl, math.cos(math.radians(d.beta_deg)) / math.pi,
                                      T0=[260.0, d.cabin_setpoint, 270.0])
        return y


@dataclass
class StationResult:
    t: np.ndarray
    y: np.ndarray
    events: list
    models: list                    # [(t_from, StationModel)]
    elapsed_s: float = 0.0
    inputs: dict = field(default_factory=dict)   # design, events, dt, t_end, record_every

    def model_at(self, t):
        mdl = self.models[0][1]
        for t0, mm in self.models:
            if t0 <= t + 1e-9:
                mdl = mm
        return mdl

    @property
    def model(self):
        return self.models[-1][1]

    def telemetry(self, every: int = 1):
        """Per-sample derived channels (arrays)."""
        keys = ("alt", "att_err", "illum", "p_gen", "p_load", "heater", "unmet_w", "rho")
        idx = range(0, len(self.t), every)
        out = {k: [] for k in keys}
        extra = {"wheel_frac": [], "soc": [], "T_shell": [], "T_cabin": [], "T_radiator": [],
                 "tau_gg": [], "tau_aero": [], "u": []}
        for i in idx:
            mdl = self.model_at(self.t[i])
            _, dg = mdl.evaluate(self.t[i], self.y[i])
            for k in keys:
                out[k].append(dg[k])
            extra["wheel_frac"].append(float(np.max(np.abs(self.y[i, H]))) / mdl.design.wheel_h_max)
            extra["soc"].append(self.y[i, E] / mdl.battery_capacity)
            extra["T_shell"].append(self.y[i, T][0])
            extra["T_cabin"].append(self.y[i, T][1])
            extra["T_radiator"].append(self.y[i, T][2])
            for k in ("tau_gg", "tau_aero", "u"):
                extra[k].append(dg[k])
        out.update(extra)
        res = {k: np.asarray(v) for k, v in out.items()}
        res["t"] = self.t[list(idx)]
        res["att_err_deg"] = np.degrees(res["att_err"])
        return res


class StationSim:
    """Steppable RK4 with exact landing on event and burn start/end times."""

    def __init__(self, model: StationModel, y0=None, t0: float = 0.0, dt: float = 2.0, *, events=(),
                 guard: RunGuard | None = None, record_every: int = 1):
        self.model = model
        self.t = float(t0)
        self.y = model.initial_state(t0) if y0 is None else np.array(y0, float)
        self.dt = dt
        self.events = sorted(events, key=lambda e: e.t)
        self.guard = (guard or RunGuard()).start()
        self.record_every = record_every
        self._n = 0
        self.ts, self.ys = [self.t], [self.y.copy()]
        self.logs = []
        self.models = [(self.t, model)]

    def inject(self, event):
        self.events = sorted(self.events + [event], key=lambda e: e.t)

    def _apply_due(self):
        while self.events and self.events[0].t <= self.t + 1e-9:
            ev = self.events.pop(0)
            self.model, self.y, logs = ev.apply(self.model, self.t, self.y)
            for lg in logs:
                lg.setdefault("t", self.t)
            self.logs.extend(logs)
            self.models.append((self.t, self.model))
            self.ts.append(self.t)
            self.ys.append(self.y.copy())

    def _next_break(self, t_end):
        nb = t_end
        if self.events:
            nb = min(nb, self.events[0].t)
        for a, b in self.model.burns:
            for x in (a, b):
                if x > self.t + 1e-9:
                    nb = min(nb, x)
        return nb

    def step(self, t_end=math.inf):
        self._apply_due()
        h = min(self.dt, self._next_break(t_end) - self.t)
        if h <= 1e-9:
            return False
        mdl = self.model
        burn = mdl.burning(self.t + 0.5 * h, self.y[M])
        self.y = mdl.project(rk4_step(lambda t, y: mdl.evaluate(t, y, burn)[0], self.t, self.y, h))
        self.t += h
        if abs(self.t - round(self.t / self.dt) * self.dt) < 1e-9:
            self.t = round(self.t / self.dt) * self.dt
        self.guard.check(self.t, self.y)
        self._n += 1
        if self._n % self.record_every == 0:
            self.ts.append(self.t)
            self.ys.append(self.y.copy())
        return True

    def run_until(self, t_end):
        t0 = time.perf_counter()
        while self.t < t_end - 1e-9:
            if not self.step(t_end):
                break
        self._apply_due()
        if self.ts[-1] != self.t:
            self.ts.append(self.t)
            self.ys.append(self.y.copy())
        return StationResult(np.array(self.ts), np.array(self.ys), list(self.logs), list(self.models),
                             time.perf_counter() - t0)


def run_station(design: StationDesign = StationDesign(), t_end: float | None = None, dt: float = 2.0, *,
                events=(), guard=None, record_every: int = 5, model: StationModel | None = None,
                space_weather=None, density_factor=None):
    """Simulate from the nominal initial state (default: one orbit). ``space_weather``
    (SpaceWeather, preset name or file) scales thermospheric density and solar flux; with a
    timeline the density follows it over the run (pre-computed once a minute, ``density_factor``:
    t -> factor relative to the start)."""
    if t_end is None:
        t_end = orbital_period(design.altitude)
    if space_weather is not None:
        from ..environment import load
        sw = load(space_weather, "space_weather")
        alt0 = design.altitude
        design = sw.apply_station(design)
        if sw.timeline:
            d0 = sw.density_scale(alt0)
            density_factor = sw.schedule(t_end, lambda s: s.density_scale(alt0) / d0)
    model = model or StationModel.nominal(design)
    if density_factor is not None:
        model = model.replace(density_factor=density_factor)
    res = StationSim(model, dt=dt, events=events, guard=guard, record_every=record_every).run_until(t_end)
    res.inputs = {"design": model.design, "events": tuple(events), "dt": dt, "t_end": t_end,
                  "record_every": record_every, "density_factor": density_factor}
    return res


def rerun(result: StationResult, design: StationDesign | None = None, events=None, guard=None,
          t_end: float | None = None):
    """Re-simulate with the same settings, optionally another design / event list
    or a shorter horizon."""
    i = result.inputs
    d = design or i["design"]
    # the space-weather schedule stays with the run, unless the density itself is being changed
    # (diagnostics' calm-space counterfactual resets density_scale)
    keep = i.get("density_factor") if d.density_scale == i["design"].density_scale else None
    return run_station(d, i["t_end"] if t_end is None else min(t_end, i["t_end"]), i["dt"],
                       record_every=i["record_every"], events=i["events"] if events is None else events,
                       guard=guard, density_factor=keep)


def replay_power_thermal(result: StationResult, design: StationDesign):
    """Re-integrate only battery / unmet-load / temperatures along the recorded
    trajectory of ``result`` with another (power/thermal-only) design. Exact
    decoupling: those states never feed back into orbit, attitude or mass.
    Returns y-like array (len(t), STATE_SIZE) with only E, U, T replaced."""
    ts, ys = result.t, result.y
    models = [(t0, m.replace(design=design)) for t0, m in result.models]
    out = ys.copy()
    k = 0
    y0 = models[0][1].initial_state(ts[0])          # same cyclic start as a full run of ``design``
    x = np.array([y0[E], 0.0, *y0[T]])
    for i in range(len(ts)):
        while k + 1 < len(models) and models[k + 1][0] <= ts[i] + 1e-9:
            k += 1
        mdl = models[k][1]
        if i > 0 and ts[i] > ts[i - 1]:
            r0, r1 = ys[i - 1, R], ys[i, R]
            t0, h = ts[i - 1], ts[i] - ts[i - 1]

            def f(t, x, r0=r0, r1=r1, t0=t0, h=h, mdl=mdl):
                r = r0 + (t - t0) / h * (r1 - r0)
                rn = math.sqrt(float(r @ r))
                nu = illumination(r, mdl.sun)
                dT, heater = mdl._net.rates(x[2:], nu, float(r @ mdl.sun) / rn)
                p_load = mdl.design.base_load_w + float(heater.sum())
                dE, unmet = battery_rates(x[0], mdl.battery_capacity, array_power(mdl.design, nu, mdl._wings), p_load)
                return np.concatenate([[dE, unmet], dT])

            x = rk4_step(f, t0, x, h)
            x[0] = min(max(x[0], 0.0), mdl.battery_capacity)
        out[i, E], out[i, U], out[i, T] = x[0], x[1], x[2:]
    return out


__all__ = ["StationModel", "StationResult", "StationSim", "run_station", "rerun", "replay_power_thermal",
           "trajectory_deviation", "StationLimits"]


def trajectory_deviation(result: StationResult, nominal: StationResult):
    """LVLH position deviation [radial, along-track, cross-track] of ``result`` from
    ``nominal`` at the result's sample times (nominal interpolated per component)."""
    from ..telemetry import deviation_lvlh
    t = result.t
    rn = np.column_stack([np.interp(t, nominal.t, nominal.y[:, k]) for k in range(6)])
    return t, np.array([deviation_lvlh(result.y[i, R], rn[i, :3], rn[i, 3:6]) for i in range(len(t))])
