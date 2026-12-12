"""Mission scenario layer: tunable design parameters → vehicle, launch state,
and user-level disturbance events (bird strike, debris grazing, detachment).

The airframe (components, fins, engine, body aero) comes from a design file
(``designs/presets/*.json`` or a custom file, see ``config/``); ``DesignParams``
holds the tunable design/fault parameters and names the design in ``preset``.
Default: the reference single-stage sounding rocket (2.9 t, 60 kN, Isp 250 s,
4 cruciform fins), passive gravity turn with a 3-axis RCS rate damper.
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass, fields, replace

import numpy as np

from config import load_design

from .aero import AeroSurface, BodyAero
from .constants import OMEGA_EARTH, R_EARTH
from .frames import dcm_to_quat, quat_to_dcm
from .guard import RunGuard
from .simulator import DetachEvent, ImpactEvent, Simulation, SimResult
from .vehicle import STATE_SIZE, Dynamics, Engine, Vehicle

DEFAULT_PRESET = "sounding_rocket"


# physical domain of each parameter: (lower, upper, lower bound strict). Not the UI slider ranges.
_PARAM_DOMAIN = {
    **{k: (0.0, np.inf, False) for k in (
        "thrust_scale", "body_cd_scale", "fin_cn_alpha_scale", "control_torque_max", "geomag_ap",
        "target_perigee_km", "target_apogee_km", "chute_area_scale", "propellant_load_scale",
        "slosh_damping_scale", "sep_impulse_scale", "stage_sep_extra_delay_s", "stage_sep_timer_s",
        "fairing_alt_km", "nozzle_exit_pressure_scale", "atm_density_scale")},   # 0 air = vacuum test
    **{k: (0.0, np.inf, True) for k in (
        "isp_scale", "fin_strength", "chute_inflation_scale", "mixture_ratio_scale",
        "solar_f107")},
    "launch_lat_deg": (-90.0, 90.0, False),
    "pitch_kick_deg": (0.0, 90.0, False),
    "fairing_asymmetry": (0.0, 1.0, False),
    "atm_delta_T": (-150.0, 150.0, False),
}


@dataclass(frozen=True)
class DesignParams:
    thrust_scale: float = 1.0          # × 60 kN
    isp_scale: float = 1.0             # × 250 s
    fin_cant_deg: float = 0.0          # roll-cant misalignment of every fin
    cm_offset_y: float = 0.0           # m, lateral offset of the core mass (payload imbalance)
    thrust_misalign_deg: float = 0.0   # nozzle misalignment in the body x-y plane
    body_cd_scale: float = 1.0
    fin_cn_alpha_scale: float = 1.0
    fin_strength: float = 5e4          # N, fin root joint strength
    control_torque_max: float = 300.0  # N·m per axis, RCS rate damper authority
    pitch_kick_deg: float = 2.0
    launch_lat_deg: float = 28.5
    launch_azimuth_deg: float = 90.0   # deg from north: direction of the pitch kick (90 = due east)
    target_perigee_km: float = 0.0     # orbit-insertion cutoff (control.mode gravity_turn); 0 = burn to depletion
    target_apogee_km: float = 0.0
    # environment (not design) — lets diagnostics separate the two
    atm_density_scale: float = 1.0     # 1 + δρ
    atm_delta_T: float = 0.0           # K, non-standard day
    solar_f107: float = 150.0          # sfu, solar 10.7 cm flux: thermosphere temperature / density
    geomag_ap: float = 15.0            # geomagnetic planetary index
    # crew and recovery (used only by designs with a crew / recovery section)
    crew_mass_kg: float = 0.0          # kg added to every passenger (suit, seat, heavier person)
    chute_area_scale: float = 1.0      # × every recovery stage's C_D·A
    chute_inflation_scale: float = 1.0  # × inflation time (shorter = harder opening shock)
    # propulsion (used only by designs with a propulsion section)
    propellant_load_scale: float = 1.0  # × every engine tank's load (under-filled tanks)
    mixture_ratio_scale: float = 1.0    # × commanded oxidizer/fuel mixture ratio
    nozzle_exit_pressure_scale: float = 1.0  # × nozzle exit pressure (expansion regime labels)
    slosh_damping_scale: float = 1.0    # × slosh damping ratio (baffles)
    # separations (used only by designs with a separation section, physics.separation)
    sep_impulse_scale: float = 1.0      # × every separation spring's opening speed (0 = springs failed)
    sep_offset_m: float = 0.0           # lateral offset of the spring force line from the CM (tip-off)
    fairing_asymmetry: float = 0.0      # 0..1 weaker push of one fairing half
    stage_sep_extra_delay_s: float = 0.0  # extra burnout → separation delay (late separation)
    stage_sep_timer_s: float = 0.0      # > 0: a timer separates stage 1 this long after lift-off ignition
    fairing_alt_km: float = 0.0         # > 0: fairing jettison altitude instead of the design's
    preset: str = DEFAULT_PRESET       # design file (airframe) these parameters apply to

    def __post_init__(self):
        """Every parameter must be a finite number inside its physical domain: a NaN or a negative
        scale would otherwise surface later as a NaN state or an obscure index error."""
        probs = []
        for f in fields(self):
            if f.name == "preset":
                continue
            v = getattr(self, f.name)
            if isinstance(v, bool) or not isinstance(v, (int, float, np.floating, np.integer)):
                probs.append(f"{f.name}: must be a number (got {v!r})")
                continue
            if not np.isfinite(v):
                probs.append(f"{f.name}: must be finite (got {v!r})")
                continue
            lo, hi, strict = _PARAM_DOMAIN.get(f.name, (-np.inf, np.inf, False))
            if (v <= lo if strict else v < lo) or v > hi:
                rng = f"{'>' if strict else '≥'} {lo:g}" + (f" and ≤ {hi:g}" if np.isfinite(hi) else "")
                probs.append(f"{f.name}: must be {rng} (got {v:g})")
        if probs:
            from config import DesignError
            raise DesignError(f"parameters for '{self.preset}'", probs, what="parameters")

    def with_(self, **kw) -> "DesignParams":
        return replace(self, **kw)

    def to_dict(self):
        return asdict(self)

    @classmethod
    def from_dict(cls, d):
        """Values over the design's own defaults; ``preset`` selects the design file."""
        d = dict(d or {})
        base = cls.from_preset(d.pop("preset")) if d.get("preset") else cls()
        names = {f.name for f in fields(cls)} - {"preset"}
        return base.with_(**{k: float(v) for k, v in d.items() if k in names})

    @classmethod
    def from_preset(cls, name) -> "DesignParams":
        """The nominal parameters stored in a design file (built-in preset or custom)."""
        design = load_design(name, kind="rocket")
        params = design.params()
        sw = design.section("environment").get("space_weather")
        if sw is not None:                       # the design's space weather sets the solar defaults
            from .environment import load
            s = load(sw, "space_weather")
            params = {"solar_f107": s.f107, "geomag_ap": s.ap, **params}
        return cls(**params, preset=design.ref)

    @property
    def design(self):
        return load_design(self.preset, kind="rocket")


def fin_names(p: "DesignParams | None" = None) -> tuple:
    return (p or DesignParams()).design.names("fin")


def __getattr__(name):           # backward compatibility: module constants of the default rocket
    if name == "FINS":
        return fin_names()
    raise AttributeError(name)


# slider metadata: name -> (label, min, max, step, unit, finite-difference step or None)
PARAM_SPECS = {
    "thrust_scale": ("Thrust scale", 0.8, 1.2, 0.01, "×", 0.01),
    "isp_scale": ("Isp scale", 0.8, 1.2, 0.01, "×", 0.01),
    "fin_cant_deg": ("Fin cant misalignment", -2.0, 2.0, 0.05, "deg", 0.1),
    "cm_offset_y": ("Core lateral CM offset", -0.1, 0.1, 0.002, "m", 0.005),
    "thrust_misalign_deg": ("Thrust misalignment", -1.0, 1.0, 0.02, "deg", 0.05),
    "body_cd_scale": ("Body drag scale", 0.5, 2.0, 0.05, "×", 0.05),
    "fin_cn_alpha_scale": ("Fin lift slope scale", 0.5, 1.5, 0.05, "×", 0.05),
    "fin_strength": ("Fin joint strength", 5e3, 5e5, 5e3, "N", None),
    "control_torque_max": ("RCS torque authority", 0.0, 2000.0, 50.0, "N·m", None),
    "pitch_kick_deg": ("Pitch kick", 0.5, 5.0, 0.1, "deg", None),
    "atm_density_scale": ("Air density scale (environment)", 0.7, 1.3, 0.01, "×", 0.02),
    "atm_delta_T": ("ISA temperature offset (environment)", -30.0, 30.0, 1.0, "K", None),
    "solar_f107": ("Solar flux F10.7 (environment)", 60.0, 300.0, 5.0, "sfu", None),
    "geomag_ap": ("Geomagnetic index Ap (environment)", 0.0, 300.0, 5.0, "", None),
    "crew_mass_kg": ("Extra mass per passenger", -20.0, 60.0, 1.0, "kg", None),
    "chute_area_scale": ("Parachute area scale", 0.1, 1.5, 0.05, "×", None),
    "chute_inflation_scale": ("Parachute inflation time scale", 0.05, 2.0, 0.05, "×", None),
    "propellant_load_scale": ("Propellant load (tank fill)", 0.5, 1.0, 0.01, "×", None),
    "mixture_ratio_scale": ("Mixture ratio (O/F) scale", 0.8, 1.2, 0.01, "×", None),
    "nozzle_exit_pressure_scale": ("Nozzle exit pressure scale", 0.2, 3.0, 0.05, "×", None),
    "slosh_damping_scale": ("Slosh damping (baffles) scale", 0.1, 5.0, 0.1, "×", None),
    "sep_impulse_scale": ("Separation spring impulse scale", 0.0, 2.0, 0.05, "×", None),
    "sep_offset_m": ("Separation force lateral offset", -0.3, 0.3, 0.01, "m", None),
    "fairing_asymmetry": ("Fairing half push asymmetry", 0.0, 1.0, 0.05, "", None),
    "stage_sep_extra_delay_s": ("Extra stage separation delay", 0.0, 30.0, 0.5, "s", None),
    "stage_sep_timer_s": ("Stage-1 separation timer (0 = on burnout)", 0.0, 300.0, 1.0, "s", None),
    "fairing_alt_km": ("Fairing jettison altitude (0 = design)", 0.0, 250.0, 5.0, "km", None),
}
CREW_PARAMS = frozenset({"crew_mass_kg"})
PROPULSION_PARAMS = frozenset({"propellant_load_scale", "mixture_ratio_scale", "nozzle_exit_pressure_scale",
                               "slosh_damping_scale"})
RECOVERY_PARAMS = frozenset({"chute_area_scale", "chute_inflation_scale"})
SEPARATION_PARAMS = frozenset({"sep_impulse_scale", "sep_offset_m", "fairing_asymmetry", "stage_sep_extra_delay_s",
                               "stage_sep_timer_s", "fairing_alt_km"})
ENVIRONMENT_PARAMS = frozenset({"atm_density_scale", "atm_delta_T", "solar_f107", "geomag_ap"})

# ±3σ dispersions for linear-covariance fault significance. Aero values follow the
# C2 dispersion table in caganmakale docs (axial-force ×5.38 %, normal-force ×10 %);
# density ±10 % follows C2/C3; the rest are assumed manufacturing tolerances.
DISPERSION_3SIGMA = {
    "thrust_scale": 0.03, "isp_scale": 0.015, "fin_cant_deg": 0.15, "cm_offset_y": 0.006,
    "thrust_misalign_deg": 0.15, "body_cd_scale": 0.0538, "fin_cn_alpha_scale": 0.10,
    "atm_density_scale": 0.10,
}
REGRESSION_PARAMS = tuple(k for k, v in PARAM_SPECS.items() if v[5] is not None)
RATE_DAMPER_GAIN = 2000.0  # N·m per rad/s


def build_vehicle(p: DesignParams) -> Vehicle:
    """Vehicle from the design file named by ``p.preset`` with ``p``'s parameters applied:
    core CM offset, fin cant / lift slope, fin joint strength, thrust/Isp scale, thrust
    misalignment (rotation about body z) and body-drag scale."""
    d = p.design
    core = d.names("core")[0]
    asm = d.assembly(p, offsets={core: np.array([0.0, p.cm_offset_y, 0.0])})
    cant = np.radians(p.fin_cant_deg)
    surfaces = []
    for c in d.components("fin"):
        f = c["fin"]
        surfaces.append(AeroSurface(c["name"], c["name"], np.array(c["position"], float), f["normal"],
                                    chord=f["chord"], span=f["span"], cn_alpha=f["cn_alpha"] * p.fin_cn_alpha_scale,
                                    incidence=f["cant_sign"] * cant))
    e, a_ = d.section("engine"), d.section("aero")
    a = np.radians(p.thrust_misalign_deg)
    ex, ey, ez = (float(v) for v in e["direction"])
    direction = [np.cos(a) * ex - np.sin(a) * ey, np.sin(a) * ex + np.cos(a) * ey, ez]
    from .propulsion import PropulsionSystem
    return Vehicle(asm, tuple(surfaces),
                   BodyAero(ref_area=a_["ref_area"], cd=a_["cd"] * p.body_cd_scale, cp=a_["cp"]),
                   Engine(thrust=e["thrust"] * p.thrust_scale, isp=e["isp"] * p.isp_scale,
                          nozzle=e["nozzle"], direction=direction),
                   PropulsionSystem.from_design(d, p, e))


def rate_damper(max_torque: float, gain: float = RATE_DAMPER_GAIN):
    if max_torque <= 0 or gain <= 0:
        return None

    def ctrl(t, y, props):
        return np.clip(-gain * y[10:13], -max_torque, max_torque)
    return ctrl


VACUUM_STEER_KM = (60.0, 90.0)   # altitude band where steering blends from the velocity to the horizon


def gravity_turn(max_torque: float, wn: float = 0.8, zeta: float = 0.8, steer_after_mps: float = 40.0,
                 cmd: dict | None = None):
    """Zero-angle-of-attack steering (thrust-vector control, modelled as a torque): once the
    air-relative speed passes ``steer_after_mps`` the nose is driven onto the air-relative velocity,
    M = I·(ωn² e − 2ζωn ω), e = body-frame rotation from the nose to the target direction,
    |M| ≤ max_torque per axis. Below that speed only the rates are damped, so the pitch kick sets the
    turn and gravity bends the trajectory over (gravity turn). Until then the launch attitude
    (the pitch-kicked nose, held fixed to the Earth) is held: without it a crosswind at lift-off
    swings a statically unstable rocket off its kick while it is too slow to steer, and the gravity
    turn then amplifies that tilt into a trajectory flat enough to break the vehicle at max-q. Above the atmosphere (blend over
    VACUUM_STEER_KM) the target becomes the local horizon in the plane of motion, which builds orbital
    speed; physics.guidance cuts the engine at the target orbit. With a target orbit, physics.guidance
    also writes ``cmd["sin_pitch"]`` each step (held over the step): the vacuum target is then pitched
    above/below the horizon to steer the climb onto the target perigee altitude.
    The wind is not known to the controller."""
    if max_torque <= 0:
        return None
    w_e = np.array([0.0, 0.0, OMEGA_EARTH])
    hold = {}                                    # launch nose direction, Earth-fixed

    def ctrl(t, y, props):
        C = quat_to_dcm(y[6:10])
        v_rel = y[3:6] - np.cross(w_e, y[0:3])
        sp = float(np.linalg.norm(v_rel))
        e = np.zeros(3)
        if "n" not in hold:
            c, s_ = np.cos(OMEGA_EARTH * t), np.sin(OMEGA_EARTH * t)
            n = C[:, 0]
            hold["n"] = np.array([c * n[0] + s_ * n[1], -s_ * n[0] + c * n[1], n[2]])
        if sp <= steer_after_mps:
            c, s_ = np.cos(OMEGA_EARTH * t), np.sin(OMEGA_EARTH * t)
            n = hold["n"]
            target = np.array([c * n[0] - s_ * n[1], s_ * n[0] + c * n[1], n[2]])
            e = C.T @ np.cross(C[:, 0], target)
        else:
            target = v_rel / sp
            alt_km = (float(np.linalg.norm(y[0:3])) - R_EARTH) / 1e3
            lo, hi = VACUUM_STEER_KM
            if alt_km > lo:
                up = y[0:3] / np.linalg.norm(y[0:3])
                h = y[3:6] - (y[3:6] @ up) * up
                if np.linalg.norm(h) > 1.0:
                    s = min((alt_km - lo) / (hi - lo), 1.0)
                    vac = h / np.linalg.norm(h)
                    if cmd and "sin_pitch" in cmd:
                        sp_ = cmd["sin_pitch"]
                        vac = np.sqrt(1.0 - sp_ * sp_) * vac + sp_ * up
                    target = (1.0 - s) * target + s * vac
                    target /= np.linalg.norm(target)
            e = C.T @ np.cross(C[:, 0], target)
        return np.clip(props.inertia @ (wn * wn * e - 2.0 * zeta * wn * y[10:13]), -max_torque, max_torque)
    ctrl.cmd = cmd
    return ctrl


def make_dynamics(p: DesignParams, weather=None, rail: bool = False) -> Dynamics:
    """``weather``: a physics.environment.Weather; None or calm keeps the standard-atmosphere path.
    ``rail``: constrain the first ``geometry.rail_m`` (default: one vehicle length) of travel to the
    launcher axis — needed with wind, otherwise a vehicle at rest weathercocks into it."""
    ctl = p.design.section("control")
    gain = ctl.get("rate_damper_gain", RATE_DAMPER_GAIN)
    veh = build_vehicle(p)
    rail_spec = None
    if rail:
        geo = p.design.section("geometry")
        r0, up, east, north = pad_frame(p.launch_lat_deg)
        k = np.radians(p.pitch_kick_deg)
        head, _ = kick_axes(p, up, east, north)
        rail_spec = (float(geo.get("rail_m", geo.get("length", 10.0))), r0, np.cos(k) * up + np.sin(k) * head)
    law = (gravity_turn(p.control_torque_max, ctl.get("natural_frequency", 0.8), ctl.get("damping", 0.8),
                        ctl.get("steer_after_mps", 40.0), {}) if ctl.get("mode") == "gravity_turn"
           else rate_damper(p.control_torque_max, gain))
    from .atmosphere import exospheric_t_inf
    gm = gravity_model(p.design)
    return Dynamics(veh, gravity=gm["dyn"], third_body=gm["third_body"], epoch_days=gm["epoch_days"],
                    control_torque=law,
                    atm_delta_T=p.atm_delta_T, atm_density_scale=p.atm_density_scale,
                    atm_t_inf=exospheric_t_inf(p.solar_f107, p.geomag_ap),
                    weather=weather if weather is not None and weather.active else None, rail=rail_spec)


GRAVITY_MODELS = {"patched_conics": "patched", "j2": "j2", "two_body": "two_body"}


def gravity_model(design) -> dict:
    """environment.gravity of a design: {model, third_body, epoch_days}. The default is patched
    conics (physics.soi): exactly two-body + J2 near the Earth, SOI hand-offs to the Moon and the
    planets beyond 250,000 km, at no extra cost for ordinary flights."""
    g = dict(design.section("environment").get("gravity") or {})
    model = g.get("model", "patched_conics")
    return {"model": model, "dyn": GRAVITY_MODELS.get(model, "patched"),
            "third_body": bool(g.get("third_body", False)), "epoch_days": float(g.get("epoch_days", 0.0))}


def design_weather(design):
    """The weather a design file asks for (``environment.weather``), else calm."""
    from .environment import load
    return load(design.section("environment").get("weather"), "weather")


def pad_frame(lat_deg: float):
    """Pad position and local up/east/north unit vectors in ECI at t=0 (lon 0)."""
    lat = np.radians(lat_deg)
    up = np.array([np.cos(lat), 0.0, np.sin(lat)])
    east = np.array([0.0, 1.0, 0.0])
    north = np.cross(up, east)
    return R_EARTH * up, up, east, north


def kick_axes(p: DesignParams, up, east, north):
    """(heading of the pitch kick, body y axis) on the pad; due east keeps the exact legacy axes."""
    if p.launch_azimuth_deg == 90.0:
        return east, north
    a = np.radians(p.launch_azimuth_deg)
    h = np.sin(a) * east + np.cos(a) * north
    return h, np.cross(up, h)


def launch_state(p: DesignParams, vehicle: Vehicle) -> np.ndarray:
    r0, up, east, north = pad_frame(p.launch_lat_deg)
    k = np.radians(p.pitch_kick_deg)
    head, y_b = kick_axes(p, up, east, north)
    x_b = np.cos(k) * up + np.sin(k) * head           # nose tilted toward the launch azimuth (default east)
    z_b = np.cross(x_b, y_b)
    y = np.zeros(STATE_SIZE)
    y[0:3] = r0
    y[3:6] = np.cross([0, 0, OMEGA_EARTH], r0)         # at rest on the rotating pad
    y[6:10] = dcm_to_quat(np.column_stack([x_b, y_b, z_b]))
    y[13] = vehicle.assembly.properties().mass
    if vehicle.propulsion is not None:                 # per-tank masses (+ slosh states) after the 14
        y = vehicle.propulsion.initial_state(y)
        y[13] = vehicle.assembly.dry_mass + float(np.sum(vehicle.propulsion.masses(y)))
    return y


# --- user-level events -------------------------------------------------------

def _fin_or_nose(part, design=None):
    """Impact point and outward normal: a fin's leading edge, else the nose tip."""
    d = design or DesignParams().design
    if part in d.names("fin"):
        c = d.component(part)
        n = np.asarray(c["fin"]["normal"], float)
        return np.array(c["position"], float) + [0.5 * c["fin"]["chord"], 0.0, 0.0], n / np.linalg.norm(n)
    return np.array([d.section("geometry")["nose_x"], 0.0, 0.0]), np.array([1.0, 0.0, 0.0])


@dataclass(frozen=True)
class BirdStrike:
    """Player-triggered bird strike. ``zone`` (nose | body | fin | engine, physics/birds.py) picks
    where it hits; empty: a fin part's leading edge, else the nose tip (the former behaviour)."""
    t: float
    part: str = "fin_py"
    mass: float = 1.8          # kg (4 lb certification bird)
    length: float = 0.2        # m
    zone: str = ""

    def to_sim(self, design=None):
        from .birds import resolve_zone, zone_point
        d = design or DesignParams().design
        zone, part = resolve_zone(d, self.zone, self.part)
        point, normal = zone_point(d, zone, part)
        # bird at rest in the air, hit head-on by the climbing vehicle (outward normal +x)
        return ImpactEvent(self.t, part, self.mass, point, normal, restitution=0.0, friction=0.2,
                           impactor_length=self.length, label="bird strike", zone=zone)


@dataclass(frozen=True)
class DebrisGraze:
    t: float
    part: str = "fin_pz"
    mass: float = 0.005        # kg
    speed: float = 3000.0      # m/s relative
    angle_deg: float = 10.0    # grazing angle to the surface
    diameter: float = 0.02     # m

    def to_sim(self, design=None):
        point, n = _fin_or_nose(self.part, design)
        a = np.radians(self.angle_deg)
        v_rel = self.speed * (-np.cos(a) * np.array([1.0, 0, 0]) - np.sin(a) * n)
        return ImpactEvent(self.t, self.part, self.mass, point, n, relative_velocity_B=v_rel,
                           restitution=0.0, friction=0.3, impactor_length=self.diameter,
                           label="debris grazing")


@dataclass(frozen=True)
class Detach:
    t: float
    part: str = "fin_py"

    def to_sim(self, design=None):
        return DetachEvent(self.t, self.part, label="part detachment")


@dataclass(frozen=True)
class FuelLeak:
    """Propellant leak from a tank (designs with a propulsion section): mass loss without thrust
    plus the small push of the venting jet."""
    t: float
    tank: str = ""             # "" = first engine feed tank
    rate: float = 2.0          # kg/s
    v_vent: float = 30.0       # m/s
    angle_deg: float = 0.0     # hole position around the body axis (0 = +y side)

    def to_sim(self, design=None):
        from .propulsion import LeakEvent
        return LeakEvent(self.t, self.tank, self.rate, self.v_vent, self.angle_deg)


@dataclass(frozen=True)
class EngineCutoff:
    """Commanded main-engine cutoff (MECO)."""
    t: float

    def to_sim(self, design=None):
        from .propulsion import CutoffEvent
        return CutoffEvent(self.t)


@dataclass(frozen=True)
class ChuteDeploy:
    """Manual parachute command: the recovery monitor (physics/crew.py) opens the next stowed stage."""
    t: float

    def to_sim(self, design=None):
        return ChuteCommand(self.t)


@dataclass(frozen=True)
class ChuteCommand:
    t: float
    label: str = "parachute command"

    def apply(self, dyn, y):
        return dyn, y, [{"kind": "chute_command", "label": self.label, "part": "recovery"}]


EVENT_TYPES = {"bird": BirdStrike, "debris": DebrisGraze, "detach": Detach, "leak": FuelLeak,
               "cutoff": EngineCutoff, "chute": ChuteDeploy}
_TEXT_FIELDS = {"part", "tank", "zone"}


def event_from_dict(d: dict):
    d = dict(d)
    cls = EVENT_TYPES[d.pop("type")]
    names = {f.name for f in fields(cls)}
    return cls(**{k: (str(v) if k in _TEXT_FIELDS else float(v)) for k, v in d.items() if k in names})


@dataclass(frozen=True)
class Obstacle:
    """Extra proximity hazard for one scenario (sphere in the pad ENU frame, m)."""
    name: str = "obstacle"
    east: float = 0.0
    north: float = 0.0
    up: float = 1000.0
    radius_m: float = 20.0
    near_miss_m: float = 100.0
    v_east: float = 0.0
    v_north: float = 0.0
    v_up: float = 0.0

    def to_hazard(self):
        from .crew import Hazard
        return Hazard(self.name, (self.east, self.north, self.up), self.radius_m, self.near_miss_m,
                      (self.v_east, self.v_north, self.v_up))


SPACE_DT_FACTOR = 2.0    # step multiplier above 100 km (physics.simulator.SPACE_ALT_M); 1 = off


@dataclass(frozen=True)
class Scenario:
    params: DesignParams = DesignParams()
    events: tuple = ()
    t_end: float = 60.0
    dt: float = 0.02
    obstacles: tuple = ()           # Obstacle, in addition to the design's mission.hazards
    crew_monitor: bool = True       # attach the crew / proximity / recovery monitor when the design has any
    weather: object = None          # None: the design's environment.weather (else calm); or a preset name,
                                    # file path, dict or physics.environment.Weather
    launch_rail: bool | None = None  # None: on when the weather is not calm (calm keeps the legacy free launch)
    terrain: object = None          # None: flat ground at pad height; or physics.terrain.Terrain / its dict
    elevation_m: float = 0.0        # launch-site height above mean sea level (standard elevation): the ground
                                    # stays the pad-height sphere, the air is read at altitude + elevation

    def __post_init__(self):
        e = self.elevation_m
        if not (isinstance(e, (int, float)) and not isinstance(e, bool) and math.isfinite(e) and -500.0 <= e <= 9000.0):
            from config.schema import DesignError
            raise DesignError("elevation_m", [f"elevation_m: must be within -500–9000 m (got {e!r})"], what="scenario")

    @classmethod
    def for_design(cls, params: DesignParams, events=(), **kw) -> "Scenario":
        """Scenario with the design file's mission duration and step (``mission.t_end``/``dt``)."""
        m = params.design.section("mission")
        kw.setdefault("t_end", float(m.get("t_end", 60.0)))
        kw.setdefault("dt", float(m.get("dt", 0.02)))
        return cls(params, tuple(events), **kw)

    def nominal(self) -> "Scenario":
        return replace(self, events=())

    def calm(self) -> "Scenario":
        """Same flight in calm, standard-day air (the weather counterfactual)."""
        return replace(self, weather="calm", launch_rail=self.rail_on())

    def rail_on(self) -> bool:
        return self.resolved_weather().active if self.launch_rail is None else bool(self.launch_rail)

    def resolved_terrain(self):
        """physics.terrain.Terrain for the ground contact, or None (flat ground at pad height)."""
        from .terrain import Terrain
        return Terrain.from_dict(self.terrain)

    def resolved_weather(self):
        from .environment import load
        return design_weather(self.params.design) if self.weather is None else load(self.weather, "weather")

    def crew_spec(self):
        from .crew import CrewSpec
        design = self.params.design
        hz = CrewSpec.from_design(design, self.params).hazards + tuple(o.to_hazard() for o in self.obstacles)
        return CrewSpec.from_design(design, self.params, hazards=hz)

    def simulation(self, guard: RunGuard | None = None, record_every: int = 1) -> Simulation:
        wx = self.resolved_weather()
        dyn = make_dynamics(self.params, wx, rail=self.launch_rail if self.launch_rail is not None else wx.active)
        if self.elevation_m:
            dyn = replace(dyn, elevation_m=float(self.elevation_m))
        pr = dyn.vehicle.propulsion
        if pr is not None:                       # slosh oscillator stiffness bounded by the step (RK4 stability)
            dyn = dyn.with_vehicle(replace(dyn.vehicle, propulsion=pr.with_(omega_max=min(60.0, 1.2 / self.dt))))
        y0 = launch_state(self.params, dyn.vehicle)
        design = self.params.design
        terrain = self.resolved_terrain()
        monitors = []
        if wx.active:
            from .environment import EnvironmentMonitor
            monitors.append(EnvironmentMonitor(wx, design, design.section("environment").get("weather_limits"),
                                               self.params.atm_delta_T, self.params.atm_density_scale,
                                               elevation_m=float(self.elevation_m)))
        if dyn.vehicle.propulsion is not None:
            from .propulsion import PropulsionMonitor
            monitors.append(PropulsionMonitor(dyn.vehicle.propulsion))
        crew = False
        if self.crew_monitor:
            from .crew import CrewMonitor
            spec = self.crew_spec()
            if spec.active:
                r0, up, _, _ = pad_frame(self.params.launch_lat_deg)
                cm = CrewMonitor(spec, r0, up)
                cm.hull_length = design.section("geometry").get("length")
                cm.terrain = terrain
                monitors.append(cm)
                crew = True
        if not crew:                             # the crew monitor ends crewed flights at touchdown itself
            from .ground import GroundMonitor
            monitors.append(GroundMonitor(length=design.section("geometry").get("length"), terrain=terrain))
        if design.kind == "rocket":                # fins torn off in calm air too; nose breakup (physics/structure.py)
            from .structure import StructureMonitor
            monitors.append(StructureMonitor(design.section("geometry"), fins=not wx.active))
        if self.params.target_apogee_km > 0 and design.section("control").get("mode") == "gravity_turn":
            from .guidance import OrbitCutoff
            monitors.append(OrbitCutoff(self.params.target_perigee_km, self.params.target_apogee_km,
                                        getattr(dyn.control_torque, "cmd", None)))
        if design.section("separation"):
            from .separation import SeparationConfig, SeparationMonitor
            tgt = (self.params.target_perigee_km, self.params.target_apogee_km) if self.params.target_apogee_km > 0 else None
            monitors.append(SeparationMonitor(SeparationConfig.from_design(design, self.params), tgt))
        if dyn.gravity == "patched":             # logs SOI crossings (one norm per step near the Earth)
            from .soi import SoiMonitor
            monitors.append(SoiMonitor(dyn.epoch_days))
        return Simulation(dyn, y0, 0.0, self.dt, events=[e.to_sim(design) for e in self.events],
                          guard=guard, record_every=record_every, monitors=monitors,
                          space_dt=self.dt * SPACE_DT_FACTOR)

    def run(self, guard: RunGuard | None = None, record_every: int = 1) -> SimResult:
        return self.simulation(guard, record_every).run_until(self.t_end)
