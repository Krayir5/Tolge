"""HST-style verification campaign:

1. Orbital thermal cycling + power: orbit (two-body + J2, RK4), thermal network,
   heaters and battery integrated as one state y = [r, v, T₁..T₄, E, E_unmet].
2. Pointing stability: acquisition/settling + fine-pointing hold with
   gravity-gradient, solar-pressure and terminator-snap disturbances, using the
   ACTUAL mass properties (possibly inherited from flight/orbit events) against
   a controller designed on the NOMINAL ones.
3. Optical alignment: worst-case thermal despace/tilt + pointing jitter.
4. Limit checks per subsystem.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field

import numpy as np

from ..frames import quat_from_axis_angle
from ..gravity import accel_gravity
from ..guard import RunGuard
from ..integrators import rk4_step
from ..simulator import ImpactEvent, SimResult, simulate
from ..vehicle import STATE_SIZE, W, Dynamics, Vehicle
from . import environment as env
from .model import SatDesign, TestLimits, array_count, build_assembly, sun_surfaces
from .optics import alignment
from .pointing import design_controller, simulate_pointing
from .power import array_power, battery_rates
from .thermal import despace, hst_network, truss_tilt

WH = 3600.0
# design fields that only the pointing test reads, and those it shares with thermal/power
POINTING_ONLY = {"wheel_torque_max", "ctrl_bandwidth", "ctrl_damping", "snap_torque", "acq_error_deg"}
POINTING_SHARED = {"altitude", "array_area"}
THERMAL_FIELDS = set(SatDesign.__dataclass_fields__) - POINTING_ONLY


@dataclass
class Check:
    name: str
    subsystem: str
    value: float
    limit: str
    passed: bool
    unit: str = ""


@dataclass
class VerificationResult:
    design: SatDesign
    parts: tuple
    t: np.ndarray
    node_names: list
    T: np.ndarray
    soc: np.ndarray
    heater_w: np.ndarray
    illum: np.ndarray
    pointing: object
    optics: dict
    metrics: dict
    checks: list = field(default_factory=list)
    elapsed_s: float = 0.0
    assembly: object = None            # configuration actually tested
    initial_rates: np.ndarray = None
    settings: dict = field(default_factory=dict)   # to re-run identically (diagnostics)

    def failed(self):
        return [c for c in self.checks if not c.passed]

    def subsystems_failed(self):
        return sorted({c.subsystem for c in self.failed()})

    def summary(self):
        L = [f"Verification: {len(self.checks) - len(self.failed())}/{len(self.checks)} checks passed "
             f"({self.elapsed_s:.2f}s, parts: {', '.join(self.parts)})"]
        for c in self.checks:
            L.append(f"  [{'PASS' if c.passed else 'FAIL'}] {c.subsystem:<16} {c.name:<28} "
                     f"{c.value:.4g} {c.unit} (limit {c.limit})")
        return "\n".join(L)


def _thermal_power(design: SatDesign, assembly, n_orbits, dt, window, guard, sched=None):
    net = hst_network(design)
    y_orb, node, normal = env.orbit_initial_state(design.altitude, design.inclination_deg)
    sun = env.sun_vector(node, normal, design.beta_deg)
    period = env.orbital_period(design.altitude)
    ecl = env.eclipse_fraction_analytic(design.altitude, design.beta_deg)
    T0 = net.steady_state(1.0 - ecl, math.cos(math.radians(design.beta_deg)) / math.pi)
    E_cap = design.battery_wh * WH
    area = design.array_area * array_count(assembly, design)
    nT = len(net.nodes)
    flux = env.SOLAR_FLUX * design.solar_flux_scale

    def loads(t, T):
        ph = net.heaters(T)
        extra = design.test_window_load_w if window[0] <= t < window[1] else 0.0
        return ph, design.base_load_w + float(ph.sum()) + extra

    def f(t, y):
        r = y[0:3]
        T = y[6:6 + nT]
        nu = env.illumination(r, sun)
        cos_es = float(r @ sun) / math.sqrt(float(r @ r))
        dT, _ = net.rates(T, nu, cos_es)
        _, p_load = loads(t, T)
        if sched is None:
            p_gen = array_power(nu, area, design.array_eff * (1.0 - design.array_degradation), design.array_cos, flux)
        else:                        # space-weather timeline: flux and array damage follow mission time
            p_gen = array_power(nu, area, design.array_eff * (1.0 - sched["degradation"](t)), design.array_cos,
                                flux * sched["flux"](t))
        dE, unmet = battery_rates(y[6 + nT], E_cap, p_gen, p_load)
        dy = np.empty_like(y)
        dy[0:3] = y[3:6]
        dy[3:6] = accel_gravity(r, j2=True)
        dy[6:6 + nT] = dT
        dy[6 + nT] = dE
        dy[7 + nT] = unmet
        return dy

    y = np.concatenate([y_orb, T0, [E_cap, 0.0]])
    n = int(round(n_orbits * period / dt))
    ts = np.arange(n + 1) * dt
    Y = np.empty((n + 1, len(y)))
    Y[0] = y
    for k in range(n):
        y = rk4_step(f, ts[k], y, dt)
        y[6 + nT] = min(max(y[6 + nT], 0.0), E_cap)
        guard.check(ts[k + 1], y)
        Y[k + 1] = y
    illum = np.array([env.illumination(r, sun) for r in Y[:, 0:3]])
    heat = np.array([loads(t, T)[0].sum() for t, T in zip(ts, Y[:, 6:6 + nT])])
    return net, ts, Y[:, 6:6 + nT], Y[:, 6 + nT] / E_cap, Y[-1, 7 + nT] / WH, heat, illum, period


def orbit_decay_rate(design: SatDesign, assembly) -> float:
    """Circular-orbit decay from drag [m/day]: ȧ = −ρ √(μ a) C_D A / m, with A the mean
    projected area (half the summed sun-facing component areas) and C_D = 2.2."""
    from ..atmosphere import density
    from ..constants import MU_EARTH, R_EARTH
    a = R_EARTH + design.altitude
    area = 0.5 * sum(A for A, _, _ in sun_surfaces(assembly, design))
    m = assembly.properties().mass
    rho = density(design.altitude) * design.density_scale
    return rho * math.sqrt(MU_EARTH * a) * 2.2 * area / m * 86400.0


def run_verification(design: SatDesign = SatDesign(), assembly=None, initial_rates=(0.0, 0.0, 0.0),
                     limits: TestLimits = TestLimits(), *, n_orbits: float = 4.0, dt_thermal: float = 30.0,
                     test_window=None, point_duration: float = 400.0, dt_point: float = 0.1,
                     guard: RunGuard | None = None, reuse: "VerificationResult | None" = None,
                     space_weather=None, space_schedule=None) -> VerificationResult:
    """`reuse`: a previous result with the same settings, assembly and initial rates;
    the thermal/power or pointing sub-campaign is copied from it when no design field
    it reads has changed (diagnostics re-run one parameter at a time).
    `space_weather`: a physics.environment.SpaceWeather, preset name or file; its flux, albedo,
    Earth IR, array degradation and thermospheric density are applied to ``design``. With a
    timeline its start values go into ``design``; solar flux and array degradation then follow it
    through the thermal/power run and the decay rate uses the run's mean density
    (``space_schedule``, pre-computed once a minute)."""
    if space_weather is not None:
        from ..environment import load
        sw = load(space_weather, "space_weather")
        alt0 = design.altitude
        design = sw.apply_satellite(design)
        if sw.timeline:
            dur = n_orbits * env.orbital_period(alt0)
            f0, d0 = sw.flux_scale, sw.density_scale(alt0)
            dens = sw.schedule(dur, lambda s: s.density_scale(alt0) / d0)
            space_schedule = {"flux": sw.schedule(dur, lambda s: s.flux_scale / f0),
                              "degradation": sw.schedule(dur, lambda s: s.array_degradation),
                              "density_mean": float(np.mean([dens(t) for t in np.linspace(0.0, dur, 61)]))}
    t_start = time.perf_counter()
    guard = (guard or RunGuard(max_wall_s=30.0)).start()
    assembly = assembly if assembly is not None else build_assembly(design)
    period = env.orbital_period(design.altitude)
    window = test_window if test_window is not None else (2.4 * period, 2.9 * period)

    # 1. thermal cycling + power
    changed = set() if reuse is None else {k for k in SatDesign.__dataclass_fields__
                                           if getattr(reuse.design, k) != getattr(design, k)}
    if reuse is not None and not (changed & THERMAL_FIELDS):
        net, (ts, T, soc, unmet_wh, heat, illum) = hst_network(design), reuse._thermal
    else:
        net, ts, T, soc, unmet_wh, heat, illum, period = _thermal_power(design, assembly, n_orbits, dt_thermal, window,
                                                                        guard, space_schedule)
    ib, ia = net.index("bench_sun"), net.index("bench_anti")
    bench_mean = 0.5 * (T[:, ib] + T[:, ia])
    d_space = despace(bench_mean, design.bench_setpoint, design.truss_cte)
    tilt = truss_tilt(T[:, ib], T[:, ia], design.truss_cte)
    last = ts >= ts[-1] - period
    in_win = (ts >= window[0]) & (ts < window[1])

    # 2. pointing (actual plant, nominal-design controller)
    mp = assembly.properties()
    I_nominal = build_assembly(design).properties().inertia
    ctrl = design_controller(I_nominal, design.ctrl_bandwidth,
                             design.ctrl_damping, design.wheel_torque_max)
    if reuse is not None and not (changed & (POINTING_ONLY | POINTING_SHARED)):
        pr = reuse.pointing
    else:
        pr = simulate_pointing(mp, ctrl, surfaces=sun_surfaces(assembly, design), n_orbit=2 * math.pi / period,
                               sun_I=[0.0, 0.0, 1.0], w0=initial_rates, acq_error_deg=design.acq_error_deg,
                               snap_torque=design.snap_torque, n_arrays=array_count(assembly, design),
                               duration=point_duration, dt=dt_point, settle_tol_arcsec=limits.settle_tol_arcsec,
                               I_feedforward=I_nominal, guard=guard)

    # 3. optics: worst thermal state of the cycle + measured jitter
    k = int(np.argmax(np.abs(d_space)))
    opt = alignment(float(d_space[k]), float(np.max(np.abs(tilt))), pr.jitter_rms_arcsec)

    m = {"bench_T_min": float(min(T[:, ib].min(), T[:, ia].min())),
         "bench_T_max": float(max(T[:, ib].max(), T[:, ia].max())),
         "shell_T_min": float(T[:, :2].min()), "shell_T_max": float(T[:, :2].max()),
         "despace_um": float(d_space[k] * 1e6), "tilt_urad": opt["tilt_urad"],
         "min_soc": float(soc.min()), "max_dod": float(1 - soc.min()), "unmet_wh": float(unmet_wh),
         "orbit_balance_soc": float(soc[-1] - soc[last][0]),
         "window_min_soc": float(soc[in_win].min()) if in_win.any() else float(soc.min()),   # no window: whole run
         "heater_avg_w": float(heat.mean()), "eclipse_fraction": float(1 - illum.mean()),
         "settle_time_s": pr.settle_time, "snap_recovery_s": pr.snap_recovery, "settled": pr.settled,
         "recovered": pr.recovered, "jitter_rms_arcsec": pr.jitter_rms_arcsec,
         "jitter_peak_arcsec": pr.jitter_peak_arcsec, "bias_arcsec": pr.bias_arcsec,
         "wheel_jitter_arcsec": pr.wheel_jitter_arcsec, "saturation_frac": float(pr.saturated.mean()),
         "mass": mp.mass, "cm": mp.cm, "inertia_diag": np.diag(mp.inertia).copy(),
         "decay_m_per_day": orbit_decay_rate(design, assembly) * (space_schedule["density_mean"] if space_schedule else 1.0),
         **opt}

    L = limits
    chk = [
        Check("bench temperature min", "thermal", m["bench_T_min"], f"≥ {L.bench_T[0]}", m["bench_T_min"] >= L.bench_T[0], "K"),
        Check("bench temperature max", "thermal", m["bench_T_max"], f"≤ {L.bench_T[1]}", m["bench_T_max"] <= L.bench_T[1], "K"),
        Check("shell temperature range", "thermal", m["shell_T_min"], f"{L.shell_T[0]}–{L.shell_T[1]}",
              L.shell_T[0] <= m["shell_T_min"] and m["shell_T_max"] <= L.shell_T[1], "K"),
        Check("battery depth of discharge", "power", m["max_dod"], f"≤ {L.max_dod}", m["max_dod"] <= L.max_dod),
        Check("unmet load energy", "power", m["unmet_wh"], f"≤ {L.max_unmet_wh}", m["unmet_wh"] <= L.max_unmet_wh, "Wh"),
        Check("orbit energy balance", "power", m["orbit_balance_soc"], "≥ -0.005 SOC/orbit", m["orbit_balance_soc"] >= -0.005),
        Check("settling time", "ADCS", m["settle_time_s"], f"≤ {L.settle_time_s}" + ("" if m["settled"] else " (never settled)"),
              m["settled"] and m["settle_time_s"] <= L.settle_time_s, "s"),
        Check("snap recovery time", "ADCS", m["snap_recovery_s"], f"≤ {L.snap_recovery_s}" + ("" if m["recovered"] else " (never recovered)"),
              m["recovered"] and m["snap_recovery_s"] <= L.snap_recovery_s, "s"),
        Check("pointing jitter rms", "ADCS", m["jitter_rms_arcsec"], f"≤ {L.jitter_rms_arcsec}",
              m["jitter_rms_arcsec"] <= L.jitter_rms_arcsec, "arcsec"),
        Check("pointing jitter peak", "ADCS", m["jitter_peak_arcsec"], f"≤ {L.jitter_peak_arcsec}",
              m["jitter_peak_arcsec"] <= L.jitter_peak_arcsec, "arcsec"),
        Check("focus within depth of focus", "optics", m["focus_margin"], "≥ 0", m["focus_margin"] >= 0),
        Check("Strehl ratio", "optics", m["strehl"], f"≥ {L.min_strehl}", m["strehl"] >= L.min_strehl),
        Check("secondary tilt", "optics", m["tilt_urad"], f"≤ {L.max_tilt_urad}", abs(m["tilt_urad"]) <= L.max_tilt_urad, "µrad"),
        Check("orbit decay rate", "orbit", m["decay_m_per_day"], f"≤ {L.max_decay_m_per_day}",
              m["decay_m_per_day"] <= L.max_decay_m_per_day, "m/day"),
    ]
    settings = dict(limits=limits, n_orbits=n_orbits, dt_thermal=dt_thermal, test_window=window,
                    point_duration=point_duration, dt_point=dt_point, space_schedule=space_schedule)
    out = VerificationResult(design, tuple(p.name for p in assembly.parts), ts, net.names, T, soc, heat, illum,
                             pr, opt, m, chk, time.perf_counter() - t_start, assembly,
                             np.asarray(initial_rates, float), settings)
    out._thermal = (ts, T, soc, unmet_wh, heat, illum)
    return out


def rerun(result: VerificationResult, design: SatDesign | None = None, assembly=None, initial_rates=None):
    """Re-run a verification with identical settings, optionally changing inputs."""
    same_config = assembly is None and initial_rates is None
    d = design or result.design
    settings = dict(result.settings)
    env_fields = ("solar_flux_scale", "array_degradation", "density_scale")
    if any(getattr(d, k) != getattr(result.design, k) for k in env_fields):
        settings["space_schedule"] = None      # the environment itself is being changed (calm-space counterfactual)
    return run_verification(d, result.assembly if assembly is None else assembly,
                            result.initial_rates if initial_rates is None else initial_rates,
                            reuse=result if same_config else None, **settings)


# --- coupling to the flight / orbit event engine -----------------------------------

def satellite_vehicle(design: SatDesign = SatDesign(), joint_strength: float = 2e3) -> Vehicle:
    return Vehicle(build_assembly(design, joint_strength))


def debris_strike(t, part="solar_array_p", mass=0.002, speed=8000.0, angle_deg=15.0, diameter=0.01,
                  assembly=None):
    """Hypervelocity debris grazing a solar-array face (outward normal +z)."""
    asm = assembly or build_assembly()
    n = np.array([0.0, 0.0, 1.0])
    a = math.radians(angle_deg)
    v_rel = speed * (-math.cos(a) * np.array([1.0, 0, 0]) - math.sin(a) * n)
    return ImpactEvent(t, part, mass, asm.part(part).cm + 0.025 * n, n, relative_velocity_B=v_rel,
                       restitution=0.0, friction=0.3, impactor_length=diameter, label="orbital debris")


def orbital_event(design: SatDesign = SatDesign(), events=(), t_end: float = 60.0, dt: float = 0.5,
                  joint_strength: float = 2e3, initial: dict | None = None) -> SimResult:
    """Free-flying satellite with in-orbit impact/detachment events (reuses the
    flight simulator: exact Δm, Δr_cm, ΔI and momentum bookkeeping).
    ``initial``: a deployment handoff (physics.separation) — start from its r, v, attitude and
    tip-off rates instead of the design's circular orbit."""
    veh = satellite_vehicle(design, joint_strength)
    dyn = Dynamics(veh, gravity="j2", atmosphere_on=False, earth_rotation=False)
    y0 = np.zeros(STATE_SIZE)
    y0[0:6] = env.orbit_initial_state(design.altitude, design.inclination_deg)[0]
    y0[6:10] = quat_from_axis_angle([0, 0, 1.0], 0.0)
    if initial is not None:
        y0[0:3], y0[3:6] = np.asarray(initial["r"], float), np.asarray(initial["v"], float)
        y0[6:10] = np.asarray(initial["q"], float)
        y0[10:13] = np.asarray(initial["omega_B"], float)
    y0[13] = veh.assembly.properties().mass
    return simulate(dyn, y0, 0.0, t_end, dt, events=events)


def inherit_from(result: SimResult):
    """(assembly, body rates) after flight/orbit events → verification inputs."""
    return result.dynamics.vehicle.assembly, result.y[-1, W].copy()
