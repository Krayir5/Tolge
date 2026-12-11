"""6-DOF variable-mass vehicle dynamics in an Earth-centred inertial frame.

State y (14): r_I(3) v_I(3) q_BI(4, scalar-first, body→inertial) ω_B(3) m(1)

    ṙ = v
    v̇ = g(r) [two-body + J2] + R(q) (F_aero + F_thrust) / m
    q̇ = ½ q ⊗ [0, ω]
    ω̇ = I⁻¹ (M − ω × I ω)            (Euler; İω / jet-damping neglected)
    ṁ = −T / (Isp g0)

Air-relative velocity uses a co-rotating atmosphere: v_air = v − Ω_E × r.
Mass, CM and inertia come from the Assembly at the current propellant mass,
so CM travel during the burn produces thrust-misalignment moments
M_T = (r_nozzle − r_cm) × F_T.
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace
from typing import Callable

import numpy as np

from . import atmosphere
from .aero import AeroSurface, BodyAero, aero_loads
from .constants import G0, OMEGA_EARTH, R_EARTH
from .frames import quat_derivative, quat_normalize, quat_to_dcm
from .gravity import accel_gravity
from .vec import cross
from .mass_properties import Assembly

R, V, Q, W, M = slice(0, 3), slice(3, 6), slice(6, 10), slice(10, 13), 13
STATE_SIZE = 14
_OMEGA_E = np.array([0.0, 0.0, OMEGA_EARTH])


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

    def detach(self, part_name: str, propellant_mass: float | None = None):
        asm, part, delta = self.assembly.detach(part_name, propellant_mass)
        surf = tuple(s for s in self.surfaces if s.part != part_name)
        return replace(self, assembly=asm, surfaces=surf), part, delta


@dataclass
class Dynamics:
    vehicle: Vehicle
    gravity: str = "j2"                 # "j2" | "two_body" | "none"
    atmosphere_on: bool = True
    earth_rotation: bool = True
    throttle: Callable[[float], float] = lambda t: 1.0
    control_torque: Callable | None = None   # f(t, y, mass_props) -> M_B
    atm_delta_T: float = 0.0            # K, non-standard day (ISA + ΔT)
    atm_density_scale: float = 1.0      # 1 + δρ, density dispersion
    chute: tuple | None = None          # (area_from, area_to, t_deploy, inflation_s): recovery drag C_D·A, m²
    weather: object | None = None       # physics.environment.Weather (None = calm standard day)
    rail: tuple | None = None           # (length m, pad position ECEF = ECI at t=0, rail axis unit vector ECEF)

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
        return max(y[M] - self.vehicle.assembly.dry_mass, 0.0)

    def time_to_burnout(self, t, y) -> float:
        """Time until propellant hits zero at the current throttle (inf if not burning).
        Mass is linear in time for constant throttle, so landing a step here
        keeps RK4 from integrating across the thrust discontinuity."""
        eng = self.vehicle.engine
        mp = self.propellant(y)
        thr = float(np.clip(self.throttle(t), 0.0, 1.0))
        if eng is None or mp <= 0 or thr <= 0:
            return np.inf
        return mp / (eng.mdot * thr)

    def evaluate(self, t, y):
        """Return (dy, diagnostics dict) – diagnostics feed telemetry/residuals."""
        veh = self.vehicle
        r, v, q, w, m = y[R], y[V], y[Q], y[W], y[M]
        mp_now = self.propellant(y)
        props = veh.assembly.properties(mp_now)
        C = quat_to_dcm(q / np.linalg.norm(q))

        g = np.zeros(3) if self.gravity == "none" else accel_gravity(r, j2=self.gravity == "j2")
        alt = float(np.linalg.norm(r) - R_EARTH)
        v_air_I = v - cross(_OMEGA_E, r) if self.earth_rotation else v
        wx = self.weather
        if wx is not None and self.atmosphere_on:
            v_air_I = v_air_I - wx.wind_inertial(r)          # wind relative to the rotating Earth
        v_air_B = C.T @ v_air_I

        zero = np.zeros(3)
        F_aero, M_aero, rho, circ, sound = zero, zero, 0.0, {}, 0.0
        F_wx = zero
        if self.atmosphere_on:
            if wx is None:
                _, _, rho, sound = atmosphere.properties(alt, self.atm_delta_T, self.atm_density_scale)
            else:
                _, _, rho, sound = wx.properties(alt, self.atm_delta_T, self.atm_density_scale)
            loads = aero_loads(veh.surfaces, veh.body, v_air_B, w, props.cm, rho)
            F_aero, M_aero, circ = loads.force, loads.moment, loads.circulation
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
            "mach": speed / sound if sound > 0 else 0.0,
            "v_air_B": v_air_B, "thrust": thrust, "mdot": mdot, "mass": m, "cm": props.cm,
            "force_B": F_B, "moment_B": M_B, "circulation": circ,
            # per-term contributions to the equations of motion (for fault attribution)
            "terms_trans": {"gravity": g, "aero": C @ F_aero / m, "thrust": C @ F_thr / m,
                            "recovery": C @ F_chute / m, "weather": C @ F_wx / m},
            "terms_rot": {"aero": Iinv @ M_aero, "thrust": Iinv @ M_thr,
                          "control": Iinv @ M_ctrl, "gyroscopic": Iinv @ gyro},
        }
        return dy, diag

    def __call__(self, t, y):
        return self.evaluate(t, y)[0]

    def project(self, t, y):
        """Post-step projection: unit quaternion, mass not below dry (roundoff)."""
        y = y.copy()
        y[Q] = quat_normalize(y[Q])
        y[M] = max(y[M], self.vehicle.assembly.dry_mass)
        return y
