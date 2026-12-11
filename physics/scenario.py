"""Mission scenario layer: tunable design parameters → vehicle, launch state,
and user-level disturbance events (bird strike, debris grazing, detachment).

Reference vehicle: single-stage sounding rocket (2.9 t, 60 kN, Isp 250 s,
4 cruciform fins) launched from a pad with a small pitch kick; the gravity
turn is passive (fin weathervaning) with a 3-axis RCS rate damper.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, fields, replace

import numpy as np

from .aero import AeroSurface, BodyAero
from .constants import OMEGA_EARTH, R_EARTH
from .frames import dcm_to_quat
from .guard import RunGuard
from .mass_properties import Assembly, Part, box_inertia, cylinder_inertia
from .simulator import DetachEvent, ImpactEvent, Simulation, SimResult
from .vehicle import STATE_SIZE, Dynamics, Engine, Vehicle

FIN_ARM = 0.9          # m, fin CP radius
FIN_X = -4.5           # m, fin CP station
NOSE_X = 5.5           # m
FINS = ("fin_py", "fin_my", "fin_pz", "fin_mz")
# fin name -> (CP y,z), normal, roll sign of a positive cant
_FIN_GEOM = {"fin_py": ((FIN_ARM, 0), (0, 0, 1), +1), "fin_my": ((-FIN_ARM, 0), (0, 0, 1), -1),
             "fin_pz": ((0, FIN_ARM), (0, 1, 0), -1), "fin_mz": ((0, -FIN_ARM), (0, 1, 0), +1)}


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

    def with_(self, **kw) -> "DesignParams":
        return replace(self, **kw)

    def to_dict(self):
        return asdict(self)

    @classmethod
    def from_dict(cls, d):
        names = {f.name for f in fields(cls)}
        return cls(**{k: float(v) for k, v in (d or {}).items() if k in names})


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
}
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
    parts = [Part("core", 800.0, [0.5, p.cm_offset_y, 0], cylinder_inertia(800.0, 0.6, 10.0)),
             Part("prop", 2000.0, [-1.0, 0, 0], cylinder_inertia(2000.0, 0.55, 5.0), propellant=True)]
    surfaces = []
    cant = np.radians(p.fin_cant_deg)
    for name in FINS:
        (yy, zz), nrm, sign = _FIN_GEOM[name]
        cp = np.array([FIN_X, yy, zz])
        parts.append(Part(name, 20.0, cp, box_inertia(20.0, 0.8, 0.6, 0.02), joint_strength=p.fin_strength))
        surfaces.append(AeroSurface(name, name, cp, nrm, chord=0.8, span=0.6,
                                    cn_alpha=4.0 * p.fin_cn_alpha_scale, incidence=sign * cant))
    a = np.radians(p.thrust_misalign_deg)
    return Vehicle(Assembly(parts), tuple(surfaces),
                   BodyAero(ref_area=np.pi * 0.6**2, cd=0.3 * p.body_cd_scale, cp=[1.0, 0, 0]),
                   Engine(thrust=60e3 * p.thrust_scale, isp=250.0 * p.isp_scale,
                          nozzle=[-5.0, 0, 0], direction=[np.cos(a), np.sin(a), 0.0]))


def rate_damper(max_torque: float):
    if max_torque <= 0:
        return None

    def ctrl(t, y, props):
        return np.clip(-RATE_DAMPER_GAIN * y[10:13], -max_torque, max_torque)
    return ctrl


def make_dynamics(p: DesignParams) -> Dynamics:
    return Dynamics(build_vehicle(p), gravity="j2", control_torque=rate_damper(p.control_torque_max),
                    atm_delta_T=p.atm_delta_T, atm_density_scale=p.atm_density_scale)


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

def _fin_or_nose(part):
    if part in _FIN_GEOM:
        (yy, zz), nrm, _ = _FIN_GEOM[part]
        return np.array([FIN_X + 0.4, yy, zz]), np.asarray(nrm, float)
    return np.array([NOSE_X, 0.0, 0.0]), np.array([1.0, 0.0, 0.0])


@dataclass(frozen=True)
class BirdStrike:
    t: float
    part: str = "fin_py"
    mass: float = 1.8          # kg (4 lb certification bird)
    length: float = 0.2        # m

    def to_sim(self):
        point, _ = _fin_or_nose(self.part)   # fin leading edge or nose tip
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

    def to_sim(self):
        point, n = _fin_or_nose(self.part)
        a = np.radians(self.angle_deg)
        v_rel = self.speed * (-np.cos(a) * np.array([1.0, 0, 0]) - np.sin(a) * n)
        return ImpactEvent(self.t, self.part, self.mass, point, n, relative_velocity_B=v_rel,
                           restitution=0.0, friction=0.3, impactor_length=self.diameter,
                           label="debris grazing")


@dataclass(frozen=True)
class Detach:
    t: float
    part: str = "fin_py"

    def to_sim(self):
        return DetachEvent(self.t, self.part, label="part detachment")


EVENT_TYPES = {"bird": BirdStrike, "debris": DebrisGraze, "detach": Detach}


def event_from_dict(d: dict):
    d = dict(d)
    cls = EVENT_TYPES[d.pop("type")]
    names = {f.name for f in fields(cls)}
    return cls(**{k: (v if k == "part" else float(v)) for k, v in d.items() if k in names})


@dataclass(frozen=True)
class Scenario:
    params: DesignParams = DesignParams()
    events: tuple = ()
    t_end: float = 60.0
    dt: float = 0.02

    def nominal(self) -> "Scenario":
        return replace(self, events=())

    def simulation(self, guard: RunGuard | None = None, record_every: int = 1) -> Simulation:
        dyn = make_dynamics(self.params)
        y0 = launch_state(self.params, dyn.vehicle)
        return Simulation(dyn, y0, 0.0, self.dt, events=[e.to_sim() for e in self.events],
                          guard=guard, record_every=record_every)

    def run(self, guard: RunGuard | None = None, record_every: int = 1) -> SimResult:
        return self.simulation(guard, record_every).run_until(self.t_end)
