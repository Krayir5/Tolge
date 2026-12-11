"""Station design parameters, limits and the layout read from its design file.

Default design file ``designs/presets/space_station.json`` (≈120 t, ISS-like but
smaller). Body axes (LVLH hold, "XVV"): x = flight direction (ram), z = nadir,
y = z × x (= −orbit normal). Modules lie along x, the truss along y.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, fields, replace

import numpy as np

from config import load_design

from ..mass_properties import Assembly

DEFAULT_PRESET = "space_station"


@dataclass(frozen=True)
class StationDesign:
    # orbit / environment
    altitude: float = 420e3            # m (initial, circular)
    inclination_deg: float = 51.6
    beta_deg: float = 20.0             # sun angle to orbit plane (environment)
    density_scale: float = 1.0         # thermospheric density / model (solar activity)
    # aerodynamics
    cd: float = 2.2
    # structure
    array_joint_strength: float = 4e3  # N, array mast/gimbal attachment
    radiator_joint_strength: float = 4e3
    port_strength: float = 2e4         # N, docking mechanism load limit
    appendage_mode_hz: float = 0.2     # first bending mode of wings/radiators (joint load time scale)
    # propulsion (service module main engines)
    reboost_thrust: float = 600.0      # N
    reboost_isp: float = 300.0         # s
    thruster_offset_z: float = 0.0     # m, thrust-line offset from the nominal CM height
    # attitude control (CMG / wheel cluster)
    wheel_torque_max: float = 250.0    # N·m per axis
    wheel_h_max: float = 6000.0        # N·m·s per axis
    ctrl_bandwidth: float = 0.03       # rad/s, designed on the NOMINAL inertia
    ctrl_damping: float = 0.8
    # power
    array_area: float = 80.0           # m² per wing (4 wings)
    array_eff: float = 0.14
    array_cos: float = 0.90            # mean sun-tracking incidence factor
    battery_kwh: float = 80.0
    base_load_w: float = 30e3          # W, also dissipated in the cabin
    # thermal
    radiator_area: float = 60.0        # m² effective radiating area per radiator
    radiator_eps: float = 0.88
    radiator_alpha: float = 0.20
    loop_conductance: float = 1500.0   # W/K pumped coolant loop cabin → radiators
    cabin_setpoint: float = 293.15     # K, cabin heater thermostat
    cabin_heater_max_w: float = 6000.0
    # space environment (physics.environment.SpaceWeather.apply_station); density_scale above too
    solar_flux_scale: float = 1.0      # × 1361 W/m²
    array_degradation: float = 0.0     # fractional array power loss (particle event)
    preset: str = DEFAULT_PRESET       # design file with the layout (parts, drag, ports, thruster)

    def with_(self, **kw) -> "StationDesign":
        return replace(self, **kw)

    def to_dict(self):
        return asdict(self)

    @classmethod
    def from_dict(cls, d):
        d = dict(d or {})
        base = cls.from_preset(d.pop("preset")) if d.get("preset") else cls()
        names = {f.name for f in fields(cls)} - {"preset"}
        return base.with_(**{k: float(v) for k, v in d.items() if k in names})

    @classmethod
    def from_preset(cls, name) -> "StationDesign":
        design = load_design(name, kind="station")
        return cls(**design.params(), preset=design.ref)

    @property
    def design(self):
        return load_design(self.preset, kind="station")


@dataclass(frozen=True)
class StationLimits:
    min_altitude: float = 380e3        # m
    max_attitude_err_deg: float = 2.0
    max_wheel_frac: float = 0.9        # of h_max
    max_dod: float = 0.35
    cabin_T: tuple = (291.15, 300.15)  # K (18–27 °C)
    radiator_T_min: float = 200.0      # K, coolant freeze margin
    shell_T: tuple = (150.0, 370.0)


@dataclass(frozen=True)
class Layout:
    """Named roles and geometry of a station design file."""
    arrays: tuple
    radiators: tuple
    propellant: str
    ports: dict                  # name -> (point, outward unit normal), body frame
    thruster_x: float            # aft thrust point (x); its height follows the nominal CM

    @property
    def flexible(self) -> tuple:
        return self.arrays + self.radiators


_LAYOUTS: dict = {}


def layout(design: StationDesign | None = None) -> Layout:
    d = (design or StationDesign()).design
    key = id(d)                       # Design objects are cached per file version
    if key not in _LAYOUTS:
        ports = {k: (np.array(v["point"], float), np.array(v["normal"], float) / np.linalg.norm(v["normal"]))
                 for k, v in d.section("ports").items()}
        _LAYOUTS[key] = Layout(d.names("array"), d.names("radiator"), d.names("propellant")[0], ports,
                               float(d.section("thruster")["x"]))
    return _LAYOUTS[key]


def drag_surfaces(d: StationDesign):
    """Ram-facing drag area and its centroid (body frame) per part, from ``drag_area``
    (sun-tracking arrays use their rotation-averaged area, 2/π × plate area)."""
    des = d.design
    return {c["name"]: (des.value(c["drag_area"], d), np.array(c.get("drag_centroid", c["position"]), float))
            for c in des.components() if c.get("drag_area") is not None}


def build_station(design: StationDesign | None = None) -> Assembly:
    design = design or StationDesign()
    return design.design.assembly(design)


def __getattr__(name):           # backward compatibility: constants of the default station
    getters = {"ARRAYS": lambda: layout().arrays, "RADIATORS": lambda: layout().radiators,
               "PROPELLANT": lambda: layout().propellant, "PORTS": lambda: layout().ports,
               "THRUSTER_POINT_X": lambda: layout().thruster_x,
               "XT": lambda: float(StationDesign().design.component("truss")["position"][0])}
    if name not in getters:
        raise AttributeError(name)
    return getters[name]()


# Design parameters for fault attribution:
# name -> (label, subsystem, unit, finite-difference step, ±3σ tolerance, (lo, hi), estimate in 1/x)
STATION_PARAM_SPECS = {
    "cd": ("Drag coefficient", "aero", "-", 0.05, 0.10, (1.0, 4.0), False),
    "density_scale": ("Thermospheric density", "environment", "-", 0.05, 0.30, (0.1, 5.0), False),
    "reboost_thrust": ("Reboost engine thrust", "propulsion", "N", 6.0, 18.0, (0.0, 3000.0), False),
    "reboost_isp": ("Reboost engine Isp", "propulsion", "s", 3.0, 9.0, (100.0, 500.0), True),
    "thruster_offset_z": ("Thrust-line offset from CM", "propulsion", "m", 0.005, 0.02, (-1.0, 1.0), False),
    "wheel_torque_max": ("CMG torque capacity", "ADCS", "N·m", 5.0, 10.0, (5.0, 2000.0), True),
    "wheel_h_max": ("CMG momentum capacity", "ADCS", "N·m·s", 100.0, 300.0, (200.0, 1e5), True),
    "ctrl_bandwidth": ("Attitude control bandwidth", "ADCS", "rad/s", 0.001, 0.003, (0.003, 0.5), False),
    "array_eff": ("Solar array efficiency", "power", "-", 0.002, 0.006, (0.02, 0.4), False),
    "battery_kwh": ("Battery capacity", "power", "kWh", 2.0, 4.0, (5.0, 500.0), True),
    "base_load_w": ("Base electrical load", "power/thermal", "W", 300.0, 1000.0, (0.0, 2e5), False),
    "radiator_area": ("Radiator area (each)", "thermal", "m²", 1.0, 3.0, (5.0, 500.0), False),
    "radiator_eps": ("Radiator emissivity", "thermal", "-", 0.01, 0.03, (0.3, 1.0), False),
    "loop_conductance": ("Coolant loop conductance", "thermal", "W/K", 25.0, 75.0, (10.0, 2e4), False),
    "cabin_heater_max_w": ("Cabin heater capacity", "thermal", "W", 100.0, 300.0, (0.0, 5e4), False),
    "beta_deg": ("Solar beta angle", "environment", "deg", 2.0, 15.0, (-75.0, 75.0), False),
}
ENVIRONMENT_PARAMS = {"density_scale", "beta_deg"}
# parameters that only enter the electrical / thermal equations (no feedback to orbit or attitude)
POWER_THERMAL_PARAMS = {"array_eff", "battery_kwh", "base_load_w", "radiator_area", "radiator_eps",
                        "loop_conductance", "cabin_heater_max_w"}
