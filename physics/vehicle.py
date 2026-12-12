"""6-DOF variable-mass vehicle dynamics in an Earth-centred inertial frame.

State y (14): r_I(3) v_I(3) q_BI(4, scalar-first, body→inertial) ω_B(3) m(1)

    ṙ = v
    v̇ = g(r) [two-body + J2] + R(q) (F_aero + F_thrust) / m
    q̇ = ½ q ⊗ [0, ω]
    ω̇ = I⁻¹ (M − ω × I ω)            (Euler; İω / jet-damping neglected)
    ṁ = −T / (Isp g0)

Designs with a ``propulsion`` section extend the state with per-tank masses
and slosh states and take thrust, mass flow, venting and slosh from
physics.propulsion (see there); y[13] stays the total mass.

Air-relative velocity uses a co-rotating atmosphere: v_air = v − Ω_E × r.
Mass, CM and inertia come from the Assembly at the current propellant mass,
so CM travel during the burn produces thrust-misalignment moments
M_T = (r_nozzle − r_cm) × F_T.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from typing import Callable

import numpy as np

from . import atmosphere
from .aero import AeroSurface, BodyAero, aero_loads
from .constants import G0, OMEGA_EARTH, R_EARTH
from .frames import quat_derivative, quat_normalize, quat_to_dcm
from .gravity import accel_gravity
from .soi import accel_patched
from .vec import cross
from .mass_properties import Assembly

R, V, Q, W, M = slice(0, 3), slice(3, 6), slice(6, 10), slice(10, 13), 13
STATE_SIZE = 14
_OMEGA_E = np.array([0.0, 0.0, OMEGA_EARTH])
CD_FREE_MOLECULAR = 2.2        # body drag coefficient in free-molecular flow (diffuse reflection)
SUTTON_GRAVES = 1.7415e-4      # kg^0.5/m: Earth-air stagnation convective heating constant (SI)
NOSE_RADIUS_FRACTION = 0.25    # nose radius as a fraction of the body diameter (blunted ogive)
_VACUUM = {"kn": float("inf"), "rarefaction": 1.0, "heat_flux": 0.0}


@dataclass(frozen=True)
class Engine:
    thrust: float                       # [N]
    isp: float                          # [s]
    nozzle: np.ndarray = field(default_factory=lambda: np.zeros(3))
    direction: np.ndarray = field(default_factory=lambda: np.array([1.0, 0.0, 0.0]))

    def __post_init__(self):
        d = np.asarray(self.direction, float)
        object.__setattr__(self, "nozzle", np.asarray(self.nozzle, float))
        object.__setattr__(self, "direction", d / np.linalg.norm(d))

    @property
    def mdot(self) -> float:
        return self.thrust / (self.isp * G0)


@dataclass(frozen=True)
class Vehicle:
    assembly: Assembly
    surfaces: tuple[AeroSurface, ...] = ()
    body: BodyAero | None = None
    engine: Engine | None = None
    propulsion: object | None = None    # physics.propulsion.PropulsionSystem (None = legacy lumped propellant)

    def mass_props(self, y):
        """Mass, CM and inertia at state y."""
        if self.propulsion is None:
            return self.assembly.properties(max(y[M] - self.assembly.dry_mass, 0.0))
        return self.propulsion.mass_properties(self.assembly.dry_moments, y)

    def detach(self, part_name: str, propellant_mass: float | None = None):
        asm, part, delta = self.assembly.detach(part_name, propellant_mass)
        surf = tuple(s for s in self.surfaces if s.part != part_name)
        return replace(self, assembly=asm, surfaces=surf), part, delta


@dataclass
class Dynamics:
    vehicle: Vehicle
    gravity: str = "j2"                 # "j2" | "two_body" | "none" | "patched" (physics.soi: SOI hand-offs + J2)
    third_body: bool = False            # "patched": add the Moon / Sun tidal pull inside the Earth's SOI
    epoch_days: float = 0.0             # "patched": days from J2000 at t = 0 (ephemeris phase)
    atmosphere_on: bool = True
    earth_rotation: bool = True
    throttle: Callable[[float], float] = lambda t: 1.0
    control_torque: Callable | None = None   # f(t, y, mass_props) -> M_B
    atm_delta_T: float = 0.0            # K, non-standard day (ISA + ΔT)
    atm_density_scale: float = 1.0      # 1 + δρ, density dispersion
    chute: tuple | None = None          # (area_from, area_to, t_deploy, inflation_s): recovery drag C_D·A, m²
    weather: object | None = None       # physics.environment.Weather (None = calm standard day)
    rail: tuple | None = None           # (length m, pad position ECEF = ECI at t=0, rail axis unit vector ECEF)
    leaks: tuple = ()                   # physics.propulsion.Leak, active propellant leaks
    engine_cutoff: bool = False         # commanded main-engine cutoff (MECO)
    ignition_hold: bool = False         # upper stage separated, not lit yet (physics.separation.IgnitionEvent)
    atm_t_inf: float = atmosphere.T_INF_REF   # K, exospheric temperature (solar activity, physics.atmosphere)
    elevation_m: float = 0.0            # pad height above mean sea level: the air is read at alt + this

    def air(self, alt, t: float = 0.0):
        """(T, p, ρ, a) at altitude ``alt`` and mission time ``t`` with this run's day, dispersion,
        weather (its timeline, physics.environment) and solar activity."""
        h = alt + self.elevation_m                  # height above sea level (alt is above the pad)
        if self.weather is None:
            return atmosphere.properties(h, self.atm_delta_T, self.atm_density_scale, self.atm_t_inf)
        return self.weather.at(t).properties(h, self.atm_delta_T, self.atm_density_scale, self.atm_t_inf)

    def rarefied(self, F_aero, M_aero, rho, alt, v_air_B):
        """Continuum → free-molecular bridge on the body (Knudsen number on the body diameter) and the
        stagnation heat flux. Returns (F, M, info): F = (1−b) F_continuum + b F_fm with
        F_fm = −½ ρ C_D,fm A |v| v (diffuse reflection, C_D,fm = 2.2), moments × (1−b);
        q̇ = (1−b) k_SG √(ρ/R_n) V³ (Sutton–Graves) + b · ½ α ρ V³ (free molecular, α = 1)."""
        body = self.vehicle.body
        if body is None or rho <= 0.0:
            return F_aero, M_aero, {"kn": float("inf") if rho <= 0.0 else 0.0, "rarefaction": 1.0 if rho <= 0.0 else 0.0,
                                    "heat_flux": 0.0}
        L = 2.0 * math.sqrt(body.ref_area / math.pi)
        kn = atmosphere.mean_free_path(rho, alt) / L
        b = atmosphere.bridge(kn)
        V = float(np.linalg.norm(v_air_B))
        if b > 0.0:
            F_aero = (1.0 - b) * F_aero - b * 0.5 * rho * CD_FREE_MOLECULAR * body.ref_area * V * v_air_B
            M_aero = (1.0 - b) * M_aero
        rn = NOSE_RADIUS_FRACTION * L
        heat = ((1.0 - b) * SUTTON_GRAVES * math.sqrt(rho / rn) + b * 0.5 * rho) * V ** 3
        return F_aero, M_aero, {"kn": kn, "rarefaction": b, "heat_flux": heat}

    def rail_travel(self, t, r) -> float:
        """Distance travelled along the launch rail (Earth-fixed frame); inf without a rail."""
        if self.rail is None:
            return np.inf
        L, r_pad, u = self.rail
        c, s = np.cos(OMEGA_EARTH * t), np.sin(OMEGA_EARTH * t)
        d = np.array([c * r[0] + s * r[1], -s * r[0] + c * r[1], r[2]]) - r_pad
        return float(d @ u)

    def with_chute(self, cd_area: float, t: float, inflation_s: float) -> "Dynamics":
        """Deploy a recovery stage at t; C_D·A ramps linearly from the current stage's
        value to ``cd_area`` over the inflation time (a later stage replaces the earlier)."""
        return replace(self, chute=(self.chute_area(t), float(cd_area), float(t), float(inflation_s)))

    def chute_area(self, t) -> float:
        if self.chute is None:
            return 0.0
        a0, a1, t0, tau = self.chute
        s = 1.0 if tau <= 0 else min(max((t - t0) / tau, 0.0), 1.0)
        return a0 + (a1 - a0) * s

    def with_vehicle(self, vehicle: Vehicle) -> "Dynamics":
        return replace(self, vehicle=vehicle)

    def propellant(self, y) -> float:
        pr = self.vehicle.propulsion
        if pr is not None:
            return float(np.sum(pr.masses(y)))
        return max(y[M] - self.vehicle.assembly.dry_mass, 0.0)

    def mass_props(self, y):
        return self.vehicle.mass_props(y)

    def engine_on(self, t, y) -> bool:
        """The main engine can produce thrust (propellant left, not cut off)."""
        pr = self.vehicle.propulsion
        if pr is not None:
            return (not (self.engine_cutoff or self.ignition_hold) and self.vehicle.engine is not None
                    and pr.feeding(pr.masses(y)))
        return self.vehicle.engine is not None and self.propellant(y) > 0

    def time_to_burnout(self, t, y) -> float:
        """Time until propellant hits zero at the current throttle (inf if not burning).
        Mass is linear in time for constant throttle, so landing a step here
        keeps RK4 from integrating across the thrust discontinuity."""
        pr = self.vehicle.propulsion
        if pr is not None:
            off = (self.engine_cutoff or self.ignition_hold or self.vehicle.engine is None
                   or float(self.throttle(t)) <= 0.0)
            return pr.time_to_event(y, self.leaks, off)
        eng = self.vehicle.engine
        mp = self.propellant(y)
        thr = float(np.clip(self.throttle(t), 0.0, 1.0))
        if eng is None or mp <= 0 or thr <= 0:
            return np.inf
        return mp / (eng.mdot * thr)

    def gravity_accel(self, t, r):
        """Gravitational acceleration at ECI position r [m] and time t [s] for the chosen model."""
        if self.gravity == "none":
            return np.zeros(3)
        if self.gravity == "patched":
            return accel_patched(r, t, j2=True, third_body=self.third_body, epoch_days=self.epoch_days)
        return accel_gravity(r, j2=self.gravity == "j2")

    def evaluate(self, t, y):
        """Return (dy, diagnostics dict) – diagnostics feed telemetry/residuals."""
        veh = self.vehicle
        if veh.propulsion is not None:
            return self._evaluate_propulsion(t, y)
        r, v, q, w, m = y[R], y[V], y[Q], y[W], y[M]
        mp_now = self.propellant(y)
        props = veh.assembly.properties(mp_now)
        C = quat_to_dcm(q / np.linalg.norm(q))

        g = self.gravity_accel(t, r)
        alt = float(np.linalg.norm(r) - R_EARTH)
        v_air_I = v - cross(_OMEGA_E, r) if self.earth_rotation else v
        wx = self.weather.at(t) if self.weather is not None else None      # weather at this time (timeline)
        if wx is not None and self.atmosphere_on:
            v_air_I = v_air_I - wx.wind_inertial(r)          # wind relative to the rotating Earth
        v_air_B = C.T @ v_air_I

        zero = np.zeros(3)
        F_aero, M_aero, rho, circ, sound = zero, zero, 0.0, {}, 0.0
        T_air, rare = 0.0, _VACUUM
        F_wx = zero
        if self.atmosphere_on:
            T_air, _, rho, sound = self.air(alt, t)
            loads = aero_loads(veh.surfaces, veh.body, v_air_B, w, props.cm, rho)
            F_aero, M_aero, rare = self.rarefied(loads.force, loads.moment, rho, alt, v_air_B)
            circ = loads.circulation
            if wx is not None and veh.body is not None:
                w_rain = wx.rain_water(alt)
                if w_rain > 0:      # swept-up drop momentum + wetted-surface roughness drag
                    k = w_rain + 0.5 * rho * veh.body.cd * wx.rain_cd_per_mmh * wx.rain_rate_mmh
                    F_wx = -k * veh.body.ref_area * np.linalg.norm(v_air_B) * v_air_B
        F_chute = zero
        if self.chute is not None and rho > 0:
            # canopy trails the vehicle: force along −v_air, through the CM (riser moments neglected)
            F_chute = -0.5 * rho * self.chute_area(t) * np.linalg.norm(v_air_B) * v_air_B

        thrust, mdot = 0.0, 0.0
        F_thr, M_thr = zero, zero
        if veh.engine is not None and mp_now > 0:
            thr = float(np.clip(self.throttle(t), 0.0, 1.0))
            thrust = veh.engine.thrust * thr
            mdot = veh.engine.mdot * thr
            F_thr = thrust * veh.engine.direction
            M_thr = cross(veh.engine.nozzle - props.cm, F_thr)

        M_ctrl = zero if self.control_torque is None else np.asarray(self.control_torque(t, y, props), float)

        I, Iinv = props.inertia, props.inertia_inv
        gyro = -cross(w, I @ w)
        F_B = F_aero + F_thr + F_chute + F_wx
        M_B = M_aero + M_thr + M_ctrl
        dy = np.empty(STATE_SIZE)
        dy[R] = v
        dy[V] = g + C @ F_B / m
        dy[Q] = quat_derivative(q, w)
        dy[W] = Iinv @ (M_B + gyro)
        dy[M] = -mdot
        if self.rail is not None:
            s_rail = self.rail_travel(t, r)
            if s_rail < self.rail[0]:
                # on the rail: no rotation, motion only along the (Earth-fixed) rail axis
                c, sn = np.cos(OMEGA_EARTH * t), np.sin(OMEGA_EARTH * t)
                u0 = self.rail[2]
                u = np.array([c * u0[0] - sn * u0[1], sn * u0[0] + c * u0[1], u0[2]])
                a_earth = cross(_OMEGA_E, cross(_OMEGA_E, r))
                a_along = float(dy[V] @ u)
                if s_rail <= 0.0 and a_along < 0.0:
                    a_along = 0.0                       # resting on the launcher until thrust > weight
                dy[V] = a_along * u + a_earth - float(a_earth @ u) * u
                dy[W] = 0.0
        speed = float(np.linalg.norm(v_air_B))
        diag = {
            "alt": alt, "rho": rho, "q_dyn": 0.5 * rho * speed**2, "airspeed": speed,
            "mach": speed / sound if sound > 0 else 0.0, "T_air": T_air, **rare,
            "v_air_B": v_air_B, "thrust": thrust, "mdot": mdot, "mass": m, "cm": props.cm,
            "force_B": F_B, "moment_B": M_B, "circulation": circ,
            # per-term contributions to the equations of motion (for fault attribution)
            "terms_trans": {"gravity": g, "aero": C @ F_aero / m, "thrust": C @ F_thr / m,
                            "recovery": C @ F_chute / m, "weather": C @ F_wx / m},
            "terms_rot": {"aero": Iinv @ M_aero, "thrust": Iinv @ M_thr,
                          "control": Iinv @ M_ctrl, "gyroscopic": Iinv @ gyro},
        }
        return dy, diag

    def _evaluate_propulsion(self, t, y):
        """``evaluate`` for designs with a detailed propulsion system (physics.propulsion)."""
        veh, pr = self.vehicle, self.vehicle.propulsion
        r, v, q, w, m = y[R], y[V], y[Q], y[W], y[M]
        props = pr.mass_properties(veh.assembly.dry_moments, y)
        C = quat_to_dcm(q / np.linalg.norm(q))
        g = self.gravity_accel(t, r)
        alt = float(np.linalg.norm(r) - R_EARTH)
        v_air_I = v - cross(_OMEGA_E, r) if self.earth_rotation else v
        wx = self.weather.at(t) if self.weather is not None else None      # weather at this time (timeline)
        if wx is not None and self.atmosphere_on:
            v_air_I = v_air_I - wx.wind_inertial(r)
        v_air_B = C.T @ v_air_I
        zero = np.zeros(3)
        F_aero, M_aero, rho, circ, sound, p_amb = zero, zero, 0.0, {}, 0.0, 0.0
        T_air, rare = 0.0, _VACUUM
        F_wx = zero
        if self.atmosphere_on:
            T_air, p_amb, rho, sound = self.air(alt, t)
            loads = aero_loads(veh.surfaces, veh.body, v_air_B, w, props.cm, rho)
            F_aero, M_aero, rare = self.rarefied(loads.force, loads.moment, rho, alt, v_air_B)
            circ = loads.circulation
            if wx is not None and veh.body is not None:
                w_rain = wx.rain_water(alt)
                if w_rain > 0:
                    k = w_rain + 0.5 * rho * veh.body.cd * wx.rain_cd_per_mmh * wx.rain_rate_mmh
                    F_wx = -k * veh.body.ref_area * np.linalg.norm(v_air_B) * v_air_B
        F_chute = zero
        if self.chute is not None and rho > 0:
            F_chute = -0.5 * rho * self.chute_area(t) * np.linalg.norm(v_air_B) * v_air_B
        speed = float(np.linalg.norm(v_air_B))
        q_dyn = 0.5 * rho * speed ** 2
        M_ctrl_req = zero if self.control_torque is None else np.asarray(self.control_torque(t, y, props), float)
        F_other = F_aero + F_chute + F_wx
        eng = veh.engine
        thr_cmd = float(np.clip(self.throttle(t), 0.0, 1.0)) if eng is not None else 0.0
        F_p, M_p, F_thr, M_thr, dy_x, thrust, info = pr.evaluate(
            t, y, p_amb=p_amb, q_dyn=q_dyn, mass=m, props=props, w=w, F_other_B=F_other, M_other_B=M_aero,
            M_ctrl_req=M_ctrl_req, nozzle=eng.nozzle if eng is not None else zero,
            direction=eng.direction if eng is not None else np.array([1.0, 0.0, 0.0]),
            throttle_cmd=thr_cmd, engine_off=self.engine_cutoff or self.ignition_hold or eng is None,
            leaks=self.leaks)
        M_ctrl = info["M_ctrl"]
        I, Iinv = props.inertia, props.inertia_inv
        gyro = -cross(w, I @ w)
        F_B = F_other + F_p
        M_B = M_aero + M_p + M_ctrl
        dy = np.empty(len(y))
        dy[R] = v
        dy[V] = g + C @ F_B / m
        dy[Q] = quat_derivative(q, w)
        dy[W] = Iinv @ (M_B + gyro)
        n = pr.n_tanks
        dy[pr.base:] = dy_x
        dy[M] = float(np.sum(dy_x[:n]))
        if self.rail is not None:
            s_rail = self.rail_travel(t, r)
            if s_rail < self.rail[0]:
                c, sn = np.cos(OMEGA_EARTH * t), np.sin(OMEGA_EARTH * t)
                u0 = self.rail[2]
                u = np.array([c * u0[0] - sn * u0[1], sn * u0[0] + c * u0[1], u0[2]])
                a_earth = cross(_OMEGA_E, cross(_OMEGA_E, r))
                a_along = float(dy[V] @ u)
                if s_rail <= 0.0 and a_along < 0.0:
                    a_along = 0.0
                dy[V] = a_along * u + a_earth - float(a_earth @ u) * u
                dy[W] = 0.0
        vent, slosh = info["forces"]["vent"], info["forces"]["slosh"]
        diag = {
            "alt": alt, "rho": rho, "q_dyn": q_dyn, "airspeed": speed, "p_amb": p_amb,
            "mach": speed / sound if sound > 0 else 0.0, "T_air": T_air, **rare,
            "v_air_B": v_air_B, "thrust": thrust, "mdot": -dy[M], "mass": m, "cm": props.cm,
            "force_B": F_B, "moment_B": M_B, "circulation": circ, "propulsion": info,
            "terms_trans": {"gravity": g, "aero": C @ F_aero / m, "thrust": C @ (F_thr + vent) / m,
                            "recovery": C @ F_chute / m, "weather": C @ F_wx / m, "slosh": C @ slosh / m},
            "terms_rot": {"aero": Iinv @ M_aero, "thrust": Iinv @ (M_thr + info["moments"]["vent"]),
                          "control": Iinv @ M_ctrl, "gyroscopic": Iinv @ gyro,
                          "slosh": Iinv @ info["moments"]["slosh"]},
        }
        return dy, diag

    def __call__(self, t, y):
        return self.evaluate(t, y)[0]

    def project(self, t, y):
        """Post-step projection: unit quaternion, mass not below dry (roundoff). With a propulsion
        system, tanks are clamped at zero and the total mass follows the same correction."""
        y = y.copy()
        y[Q] = quat_normalize(y[Q])
        pr = self.vehicle.propulsion
        if pr is None:
            y[M] = max(y[M], self.vehicle.assembly.dry_mass)
            return y
        y[M] += pr.project(y)
        return y
