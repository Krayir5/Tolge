"""Satellite design parameters, test limits and the mass layout from its design file.

Default design file ``designs/presets/hst_satellite.json`` (≈ 11 t): OTA +
support-systems module as one cylinder, two solar array wings, two high-gain
antennas and the aperture door. Body axes: x = telescope boresight, y = array
span, z = sun-facing side (arrays face +z).
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, fields, replace

import numpy as np

from config import load_design

from ..mass_properties import Assembly

DEFAULT_PRESET = "hst_satellite"


@dataclass(frozen=True)
class SatDesign:
    # orbit / environment
    altitude: float = 540e3            # m
    inclination_deg: float = 28.5
    beta_deg: float = 0.0              # sun angle to the orbit plane (environment)
    # thermal (lumped network)
    shell_alpha: float = 0.30          # solar absorptivity of outer shell / MLI
    shell_eps: float = 0.80
    mli_conductance: float = 2.0       # W/K shell ↔ optical bench (each side)
    bench_conductance: float = 15.0    # W/K across the metering truss
    heater_max_w: float = 150.0        # W per bench zone
    heater_gain: float = 200.0         # W/K proportional thermostat
    bench_setpoint: float = 294.15     # K (21 °C, OTA control temperature)
    instrument_dissipation_w: float = 50.0   # W per bench zone
    # structure / optics
    truss_cte: float = 0.3e-6          # 1/K metering truss (graphite-epoxy class)
    # power
    array_area: float = 17.75          # m² per wing
    array_eff: float = 0.12            # end-of-life conversion efficiency
    array_cos: float = 0.95            # sun-tracking incidence factor
    battery_wh: float = 15000.0
    base_load_w: float = 2600.0
    test_window_load_w: float = 600.0  # extra instrument power during the test window
    # attitude control (reaction wheels)
    wheel_torque_max: float = 0.8      # N·m per axis
    ctrl_bandwidth: float = 0.5        # rad/s (designed on the NOMINAL inertia)
    ctrl_damping: float = 0.7
    snap_torque: float = 0.02          # N·m terminator "thermal snap" per array wing
    acq_error_deg: float = 0.1         # initial acquisition error
    # space environment (set by physics.environment.SpaceWeather.apply_satellite; not design)
    solar_flux_scale: float = 1.0      # × 1361 W/m² (TSI variation / Sun distance)
    albedo: float = 0.30
    earth_ir_wm2: float = 237.0
    array_degradation: float = 0.0     # fractional array power loss (particle event)
    density_scale: float = 1.0         # thermospheric density / reference (orbit decay)
    preset: str = DEFAULT_PRESET       # design file with the mass layout

    def with_(self, **kw) -> "SatDesign":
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
    def from_preset(cls, name) -> "SatDesign":
        design = load_design(name, kind="satellite")
        return cls(**design.params(), preset=design.ref)

    @property
    def design(self):
        return load_design(self.preset, kind="satellite")


# name -> (label, subsystem, unit, finite-difference step, ±3σ tolerance)
SAT_PARAM_SPECS = {
    "shell_alpha": ("Shell solar absorptivity", "thermal", "-", 0.01, 0.03),
    "mli_conductance": ("MLI conductance", "thermal", "W/K", 0.1, 0.3),
    "heater_max_w": ("Bench heater capacity", "thermal", "W", 5.0, 15.0),
    "truss_cte": ("Metering truss CTE", "structure/optics", "1/K", 0.05e-6, 0.1e-6),
    "array_eff": ("Solar array efficiency", "power", "-", 0.003, 0.006),
    "battery_wh": ("Battery capacity", "power", "Wh", 300.0, 750.0),
    "base_load_w": ("Base electrical load", "power", "W", 50.0, 130.0),
    "wheel_torque_max": ("Reaction wheel torque", "ADCS", "N·m", 0.05, 0.08),
    "ctrl_bandwidth": ("Attitude control bandwidth", "ADCS", "rad/s", 0.02, 0.05),
    "snap_torque": ("Array thermal-snap torque", "structure/ADCS", "N·m", 0.005, 0.01),
    "beta_deg": ("Solar beta angle", "environment", "deg", 2.0, 15.0),
}
# physical bounds for parameter estimation
SAT_PARAM_BOUNDS = {
    "shell_alpha": (0.02, 1.0), "mli_conductance": (0.0, 50.0), "heater_max_w": (0.0, 1000.0),
    "truss_cte": (-5e-6, 30e-6), "array_eff": (0.01, 0.4), "battery_wh": (500.0, 1e5),
    "base_load_w": (0.0, 2e4), "wheel_torque_max": (0.01, 10.0), "ctrl_bandwidth": (0.02, 5.0),
    "snap_torque": (0.0, 5.0), "beta_deg": (-75.0, 75.0),
}
# responses ∝ 1/x (SOC swing ∝ 1/E_cap, slew/settle time ∝ 1/τ_max): estimate in u = 1/x
SAT_PARAM_INVERSE = {"battery_wh", "wheel_torque_max"}


@dataclass(frozen=True)
class TestLimits:
    bench_T: tuple = (293.15, 295.15)  # K, OTA metering structure ±1 K
    shell_T: tuple = (170.0, 330.0)    # K
    max_dod: float = 0.30              # battery depth of discharge (LEO cycle life)
    max_unmet_wh: float = 0.0
    settle_time_s: float = 200.0
    settle_tol_arcsec: float = 0.007   # fine-lock band
    snap_recovery_s: float = 30.0      # back in the band after a terminator snap
    jitter_rms_arcsec: float = 0.007   # HST fine-pointing stability requirement
    jitter_peak_arcsec: float = 0.05
    min_strehl: float = 0.80           # Maréchal: diffraction limited
    max_tilt_urad: float = 1.0         # secondary-mirror tilt from truss gradient
    max_decay_m_per_day: float = 100.0  # orbit decay rate from drag (reboost planning)


def build_assembly(design: SatDesign | None = None, joint_strength: float | None = None) -> Assembly:
    """Mass layout from the design file; ``joint_strength`` overrides every detachable joint."""
    design = design or SatDesign()
    return design.design.assembly(design, joint_strength=joint_strength)


def array_names(design: SatDesign | None = None) -> tuple:
    return (design or SatDesign()).design.names("array")


def sun_surfaces(assembly: Assembly, design: SatDesign):
    """Sun-facing surfaces (area m², centroid body, reflectivity) for SRP, from the
    components that declare ``sun_area`` and are still attached."""
    names = {p.name for p in assembly.parts}
    surf = []
    for c in design.design.components():
        if c.get("sun_area") is None or c["name"] not in names:
            continue
        centroid = np.array(c["sun_centroid"], float) if "sun_centroid" in c else assembly.part(c["name"]).cm
        surf.append((design.design.value(c["sun_area"], design), centroid, float(c.get("reflectivity", 0.3))))
    return surf


def array_count(assembly: Assembly, design: SatDesign | None = None) -> int:
    names = {p.name for p in assembly.parts}
    return sum(a in names for a in array_names(design))


def __getattr__(name):           # backward compatibility: ARRAYS of the default satellite
    if name == "ARRAYS":
        return array_names()
    raise AttributeError(name)
