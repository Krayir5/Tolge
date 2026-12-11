"""Mission scenario layer: tunable design parameters → vehicle, launch state,
and user-level disturbance events (bird strike, debris grazing, detachment).

The airframe (components, fins, engine, body aero) comes from a design file
(``designs/presets/*.json`` or a custom file, see ``config/``); ``DesignParams``
holds the tunable design/fault parameters and names the design in ``preset``.
Default: the reference single-stage sounding rocket (2.9 t, 60 kN, Isp 250 s,
4 cruciform fins), passive gravity turn with a 3-axis RCS rate damper.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, fields, replace

import numpy as np

from config import load_design

from .aero import AeroSurface, BodyAero
from .constants import OMEGA_EARTH, R_EARTH
from .frames import dcm_to_quat
from .guard import RunGuard
from .simulator import DetachEvent, ImpactEvent, Simulation, SimResult
from .vehicle import STATE_SIZE, Dynamics, Engine, Vehicle

DEFAULT_PRESET = "sounding_rocket"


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
    # environment (not design) — lets diagnostics separate the two
    atm_density_scale: float = 1.0     # 1 + δρ
    atm_delta_T: float = 0.0           # K, non-standard day
    # crew and recovery (used only by designs with a crew / recovery section)
    crew_mass_kg: float = 0.0          # kg added to every passenger (suit, seat, heavier person)
    chute_area_scale: float = 1.0      # × every recovery stage's C_D·A
    chute_inflation_scale: float = 1.0  # × inflation time (shorter = harder opening shock)
    preset: str = DEFAULT_PRESET       # design file (airframe) these parameters apply to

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
        return cls(**design.params(), preset=design.ref)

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
    "crew_mass_kg": ("Extra mass per passenger", -20.0, 60.0, 1.0, "kg", None),
    "chute_area_scale": ("Parachute area scale", 0.1, 1.5, 0.05, "×", None),
    "chute_inflation_scale": ("Parachute inflation time scale", 0.05, 2.0, 0.05, "×", None),
}
CREW_PARAMS = frozenset({"crew_mass_kg"})
RECOVERY_PARAMS = frozenset({"chute_area_scale", "chute_inflation_scale"})
ENVIRONMENT_PARAMS = frozenset({"atm_density_scale", "atm_delta_T"})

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
    return Vehicle(asm, tuple(surfaces),
                   BodyAero(ref_area=a_["ref_area"], cd=a_["cd"] * p.body_cd_scale, cp=a_["cp"]),
                   Engine(thrust=e["thrust"] * p.thrust_scale, isp=e["isp"] * p.isp_scale,
                          nozzle=e["nozzle"], direction=direction))


def rate_damper(max_torque: float, gain: float = RATE_DAMPER_GAIN):
    if max_torque <= 0 or gain <= 0:
        return None

    def ctrl(t, y, props):
        return np.clip(-gain * y[10:13], -max_torque, max_torque)
    return ctrl


def make_dynamics(p: DesignParams, weather=None, rail: bool = False) -> Dynamics:
    """``weather``: a physics.environment.Weather; None or calm keeps the standard-atmosphere path.
    ``rail``: constrain the first ``geometry.rail_m`` (default: one vehicle length) of travel to the
    launcher axis — needed with wind, otherwise a vehicle at rest weathercocks into it."""
    gain = p.design.section("control").get("rate_damper_gain", RATE_DAMPER_GAIN)
    veh = build_vehicle(p)
    rail_spec = None
    if rail:
        geo = p.design.section("geometry")
        r0, up, east, north = pad_frame(p.launch_lat_deg)
        k = np.radians(p.pitch_kick_deg)
        rail_spec = (float(geo.get("rail_m", geo.get("length", 10.0))), r0, np.cos(k) * up + np.sin(k) * east)
    return Dynamics(veh, gravity="j2", control_torque=rate_damper(p.control_torque_max, gain),
                    atm_delta_T=p.atm_delta_T, atm_density_scale=p.atm_density_scale,
                    weather=weather if weather is not None and weather.active else None, rail=rail_spec)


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


def launch_state(p: DesignParams, vehicle: Vehicle) -> np.ndarray:
    r0, up, east, north = pad_frame(p.launch_lat_deg)
    k = np.radians(p.pitch_kick_deg)
    x_b = np.cos(k) * up + np.sin(k) * east           # nose tilted east (pitch plane = up/east)
    y_b = north
    z_b = np.cross(x_b, y_b)
    y = np.zeros(STATE_SIZE)
    y[0:3] = r0
    y[3:6] = np.cross([0, 0, OMEGA_EARTH], r0)         # at rest on the rotating pad
    y[6:10] = dcm_to_quat(np.column_stack([x_b, y_b, z_b]))
    y[13] = vehicle.assembly.properties().mass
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
    t: float
    part: str = "fin_py"
    mass: float = 1.8          # kg (4 lb certification bird)
    length: float = 0.2        # m

    def to_sim(self, design=None):
        point, _ = _fin_or_nose(self.part, design)   # fin leading edge or nose tip
        # bird at rest in the air, hits the leading edge (outward normal +x)
        return ImpactEvent(self.t, self.part, self.mass, point, [1.0, 0, 0],
                           restitution=0.0, friction=0.2, impactor_length=self.length, label="bird strike")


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


EVENT_TYPES = {"bird": BirdStrike, "debris": DebrisGraze, "detach": Detach}


def event_from_dict(d: dict):
    d = dict(d)
    cls = EVENT_TYPES[d.pop("type")]
    names = {f.name for f in fields(cls)}
    return cls(**{k: (v if k == "part" else float(v)) for k, v in d.items() if k in names})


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
        y0 = launch_state(self.params, dyn.vehicle)
        design = self.params.design
        monitors = []
        if wx.active:
            from .environment import EnvironmentMonitor
            monitors.append(EnvironmentMonitor(wx, design, design.section("environment").get("weather_limits"),
                                               self.params.atm_delta_T, self.params.atm_density_scale))
        if self.crew_monitor:
            from .crew import CrewMonitor
            spec = self.crew_spec()
            if spec.active:
                r0, up, _, _ = pad_frame(self.params.launch_lat_deg)
                monitors.append(CrewMonitor(spec, r0, up))
        return Simulation(dyn, y0, 0.0, self.dt, events=[e.to_sim(design) for e in self.events],
                          guard=guard, record_every=record_every, monitors=monitors)

    def run(self, guard: RunGuard | None = None, record_every: int = 1) -> SimResult:
        return self.simulation(guard, record_every).run_until(self.t_end)
