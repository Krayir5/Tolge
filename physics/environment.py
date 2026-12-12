"""External environment: weather for atmospheric flight and space weather for orbit.

Everything is closed-form (no grids, no random state while integrating), cheap
enough to call inside every RK4 stage and smooth, so RK4 keeps its order.

Weather (``Weather``), wind in the local East/North/Up frame (m/s, "from" directions
in degrees clockwise from north, meteorological convention)::

    mean      U(h) = U₁₀ (h / 10 m)^α  up to the boundary-layer top, constant above
    jet       + U_j exp(−((h − h_j) / w_j)²)                       (jet stream)
    shear     + Σ ΔU_k ½(1 + tanh(2 (h − h_k) / δ_k))              (shear layers: steps of ΔU over δ)
    gusts     + Σ A_k ½(1 − cos(2π (h − h_k) / δ_k)),  h_k ≤ h ≤ h_k + δ_k   (discrete 1−cos gusts)
    turbul.   + σ Σᵢ aᵢ sin(2π h / λᵢ + φᵢ)  per axis, frozen in altitude (Taylor),
              aᵢ from the von Kármán spectrum at λᵢ = L/4 … 8L, normalised to RMS σ
              (vertical σ_w = 0.6 σ), fading above ``gust_top_m``.

Atmosphere: ISA with ΔT (pressure altitude kept), pressure × ``pressure_scale``,
density × ``density_scale`` × ``pressure_scale`` (ρ = p / R T).

Clouds and rain (``cloud_base_m``…``cloud_top_m``, ``lwc_gm3``; ``rain_rate_mmh``
below ``rain_top_m``; Marshall–Palmer rain water W = 0.072 R^0.88 g/m³):
* rain drag: the vehicle sweeps up the drops' momentum, F = −W A |v| v, plus wetted
  roughness ΔC_D = k R on the body drag;
* icing: supercooled water (233 K < T < 273.15 K) freezes on frontal areas at
  ṁ = E (W_cloud + W_rain) |v| A (collection efficiency E), adding mass (and
  shifting CM / inertia) and lowering fin lift slope (see ``EnvironmentMonitor``).

Space weather (``SpaceWeather``): exospheric temperature
T∞ = 379 + 3.24 F10.7 + 1.3 Ap K (Jacchia-type); the thermosphere density relative to the
reference (F10.7 = 150, Ap = 15) comes from physics.atmosphere (its temperature profile with
T∞ shifted by the same Jacchia sensitivities). Weather winds fade out above the stratopause. Solar flux = 1361 W/m² × TSI scale / d²
(d in AU), plus Earth albedo / long-wave IR and a solar-array degradation fraction
(proton event). ``apply_satellite`` / ``apply_station`` map these onto the
environment fields of the satellite and station designs.

Weather that changes during the flight (``timeline``): a list of keys
``{t_s, ramp_s, label?, preset?, <fields>}``. At ``t_s`` the weather starts to move from the
previous state to the key's state (the previous state with ``<fields>`` changed, or the named
``preset`` with them) and gets there ``ramp_s`` later (smoothstep, C¹: RK4 keeps its order).
``Weather.at(t)`` / ``SpaceWeather.at(t)`` give the weather at mission time t; a weather without a
timeline returns itself, so nothing changes for it. During a ramp the wind, gusts, rain, cloud
and icing are blended from the two states' own values and the atmosphere from blended ΔT /
density / pressure factors: two closed-form evaluations, no grids.

Presets and user files: ``designs/weather/*.json|yaml`` (``schema: mergen.weather/1``,
``kind: weather | space_weather``), selected by name or path from a scenario, the
UI or a design file's ``environment`` section.
"""
from __future__ import annotations

import copy
import math
import os
import threading
from dataclasses import dataclass, field, fields, replace
from pathlib import Path

import numpy as np

from . import atmosphere
from .constants import OMEGA_EARTH, R_EARTH
from .vec import cross

SCHEMA = "mergen.weather/1"
WEATHER_DIR = Path(__file__).resolve().parent.parent / "designs" / "weather"
SOLAR_FLUX = 1361.0
_OMEGA_E = np.array([0.0, 0.0, OMEGA_EARTH])
T_FREEZE, T_HOMOGENEOUS = 273.15, 233.15
RHO_ICE = 917.0
WIND_FADE_M = (50e3, 86e3)  # weather winds fade from the stratopause to the mesopause
SHEAR_FLOOR_M = 150.0      # shear is judged above the surface layer (the power-law profile is not "shear")
_TURB_SCALES = (0.25, 0.5, 1.0, 2.0, 4.0, 8.0)        # λ / L


def _smooth(x: float) -> float:
    x = min(max(x, 0.0), 1.0)
    return x * x * (3.0 - 2.0 * x)


def _timeline_at(obj, t, blend):
    """State of a weather with a timeline at time t: a key's weather, or ``blend(a, b, s)``."""
    prev = obj._static
    for t_s, ramp, w, _ in obj.timeline:
        if t < t_s:
            return prev
        if ramp > 0 and t < t_s + ramp:
            return blend(prev, w, _smooth((t - t_s) / ramp))
        prev = w
    return prev


def _enu_to_inertial(r_I, w):
    """A local East/North/Up vector at inertial position r_I, in inertial axes."""
    if not (w[0] or w[1] or w[2]):
        return w
    x, y, z = float(r_I[0]), float(r_I[1]), float(r_I[2])
    rn = math.sqrt(x * x + y * y + z * z)
    up = np.array([x, y, z]) / rn
    rh = math.hypot(x, y)
    east = np.array([-y / rh, x / rh, 0.0]) if rh > 1e-6 else np.array([0.0, 1.0, 0.0])
    north = cross(up, east)
    return w[0] * east + w[1] * north + w[2] * up


def _from_dir(deg):
    """Unit vector the wind blows TOWARD (East, North) for a 'from' direction."""
    a = math.radians(deg)
    return np.array([-math.sin(a), -math.cos(a), 0.0])


# ======================================================================= weather

@dataclass(frozen=True)
class Weather:
    name: str = "calm"
    label: str = "Calm, clear, standard day"
    # mean wind
    surface_wind_mps: float = 0.0
    wind_from_deg: float = 270.0
    shear_exponent: float = 1.0 / 7.0
    boundary_layer_m: float = 1000.0
    jet_mps: float = 0.0
    jet_alt_m: float = 11000.0
    jet_width_m: float = 3000.0
    jet_from_deg: float = 270.0
    shear_layers: tuple = ()          # ((alt_m, thickness_m, delta_mps, from_deg), ...)
    discrete_gusts: tuple = ()        # ((alt_m, thickness_m, amplitude_mps, from_deg), ...)
    # turbulence
    gust_sigma_mps: float = 0.0
    gust_length_m: float = 300.0
    gust_top_m: float = 3000.0
    seed: int = 1
    # atmosphere
    delta_T: float = 0.0
    density_scale: float = 1.0
    pressure_scale: float = 1.0
    # clouds / precipitation / icing
    cloud_base_m: float = 0.0
    cloud_top_m: float = 0.0
    lwc_gm3: float = 0.0
    rain_rate_mmh: float = 0.0
    rain_top_m: float = 0.0
    rain_cd_per_mmh: float = 0.002
    ice_collection_eff: float = 0.6
    timeline: tuple = ()              # ((t_s, ramp_s, Weather, label), ...) sorted, see the module docstring
    _turb: tuple = field(default=None, repr=False, compare=False)
    _static: object = field(default=None, init=False, repr=False, compare=False)

    def __post_init__(self):
        rng = np.random.default_rng(int(self.seed))
        L = self.gust_length_m
        lam = L * np.array(_TURB_SCALES)
        k = 2 * np.pi / lam
        phi = (1.0 + (1.339 * L * k) ** 2) ** (-5.0 / 6.0)         # von Kármán shape
        a = np.sqrt(phi * k)                                        # log-spaced bands: ΔΩ ∝ Ω
        a *= math.sqrt(2.0) / np.sqrt(np.sum(a * a))                # Σ a²/2 = 1 → unit RMS
        phases = rng.uniform(0, 2 * np.pi, size=(3, len(k)))
        object.__setattr__(self, "_turb", (k, a, phases))
        object.__setattr__(self, "shear_layers", tuple(tuple(float(x) for x in s) for s in self.shear_layers))
        object.__setattr__(self, "discrete_gusts", tuple(tuple(float(x) for x in g) for g in self.discrete_gusts))
        object.__setattr__(self, "_static", replace(self, timeline=()) if self.timeline else self)

    def at(self, t: float):
        """The weather at mission time t (this one when there is no timeline)."""
        return _timeline_at(self, t, _WeatherBlend) if self.timeline else self

    def changes(self) -> list[dict]:
        """The timeline as [{t_s, ramp_s, label}] (empty without one)."""
        return [{"t_s": t_s, "ramp_s": ramp, "label": label or w.label} for t_s, ramp, w, label in self.timeline]

    # ------------------------------------------------------------- state of the air
    @property
    def active(self) -> bool:
        """Anything other than a calm standard day."""
        return any(getattr(self, f.name) != f.default for f in fields(Weather)
                   if f.name not in ("name", "label", "seed", "_turb", "_static", "timeline", "wind_from_deg",
                                     "jet_from_deg", "shear_exponent", "boundary_layer_m", "jet_alt_m", "jet_width_m",
                                     "gust_length_m", "gust_top_m", "rain_cd_per_mmh", "ice_collection_eff")) \
            or any(w.active for _, _, w, _ in self.timeline)

    def mean_wind(self, h: float) -> np.ndarray:
        h = max(h, 0.0)
        w = np.zeros(3)
        if self.surface_wind_mps:
            z = min(max(h, 1.0), self.boundary_layer_m)
            w += self.surface_wind_mps * (z / 10.0) ** self.shear_exponent * _from_dir(self.wind_from_deg)
        if self.jet_mps:
            w += self.jet_mps * math.exp(-((h - self.jet_alt_m) / self.jet_width_m) ** 2) * _from_dir(self.jet_from_deg)
        for alt, thick, dv, frm in self.shear_layers:
            w += dv * 0.5 * (1.0 + math.tanh(2.0 * (h - alt) / max(thick, 1.0))) * _from_dir(frm)
        return w

    def gust(self, h: float) -> np.ndarray:
        h = max(h, 0.0)
        g = np.zeros(3)
        for alt, thick, amp, frm in self.discrete_gusts:
            if alt <= h <= alt + thick:
                g += amp * 0.5 * (1.0 - math.cos(2 * math.pi * (h - alt) / thick)) * _from_dir(frm)
        if self.gust_sigma_mps:
            k, a, ph = self._turb
            fade = 1.0 if h <= self.gust_top_m else math.exp(-(h - self.gust_top_m) / 1000.0)
            s = np.sin(k * h + ph) @ a                       # three axes at once
            g += self.gust_sigma_mps * fade * s * np.array([1.0, 1.0, 0.6])
        return g

    def wind_enu(self, h: float) -> np.ndarray:
        """Weather wind: tropospheric/stratospheric weather, faded out (C¹) between the stratopause
        and the mesopause (WIND_FADE_M) — the mesospheric/thermospheric neutral winds act on air too
        thin to matter and are not modelled."""
        w = self.mean_wind(h) + self.gust(h)
        lo, hi = WIND_FADE_M
        if h > lo:
            s = min((h - lo) / (hi - lo), 1.0)
            w = w * (1.0 - s * s * (3.0 - 2.0 * s))
        return w

    def wind_inertial(self, r_I) -> np.ndarray:
        """Wind relative to the rotating Earth at inertial position r_I, in inertial axes."""
        return _enu_to_inertial(r_I, self.wind_enu(float(np.linalg.norm(r_I)) - R_EARTH))

    def properties(self, h: float, delta_T: float = 0.0, density_scale: float = 1.0,
                   t_inf: float = atmosphere.T_INF_REF):
        """(T, p, ρ, a) with the weather's off-nominal atmosphere on top of the given dispersions."""
        T, p, rho, a = atmosphere.properties(h, self.delta_T + delta_T,
                                             self.density_scale * self.pressure_scale * density_scale, t_inf)
        return T, p * self.pressure_scale, rho, a

    def rain_water(self, h: float) -> float:
        """Rain water content [kg/m³] (Marshall–Palmer)."""
        top = self.rain_top_m or self.cloud_top_m
        if self.rain_rate_mmh <= 0 or h > top:
            return 0.0
        return 0.072e-3 * self.rain_rate_mmh ** 0.88

    def cloud_water(self, h: float) -> float:
        return self.lwc_gm3 * 1e-3 if self.cloud_base_m <= h <= self.cloud_top_m and self.lwc_gm3 > 0 else 0.0

    def rain_rate(self, h: float) -> float:
        return self.rain_rate_mmh if self.rain_water(h) > 0 else 0.0

    def icing_flux(self, h: float, T: float, speed: float) -> float:
        """Ice accretion per frontal area [kg/(m² s)] in supercooled cloud / freezing rain."""
        if not (T_HOMOGENEOUS < T < T_FREEZE):
            return 0.0
        w = self.cloud_water(h) + self.rain_water(h)
        return self.ice_collection_eff * w * speed if w > 0 else 0.0

    def to_dict(self):
        d = {f.name: getattr(self, f.name) for f in fields(Weather) if not f.name.startswith("_")}
        d["timeline"] = _timeline_docs(self.timeline)
        d["shear_layers"] = [dict(zip(("alt_m", "thickness_m", "delta_mps", "from_deg"), s)) for s in self.shear_layers]
        d["discrete_gusts"] = [dict(zip(("alt_m", "thickness_m", "amplitude_mps", "from_deg"), g))
                               for g in self.discrete_gusts]
        return d


CALM = Weather()


def _timeline_docs(timeline):
    out = []
    for t_s, ramp, w, label in timeline:
        k = {x: y for x, y in w.to_dict().items() if x not in ("timeline", "name")}
        out.append({"t_s": t_s, "ramp_s": ramp, **k, "label": label or w.label})
    return out


class _WeatherBlend:
    """The weather part-way through a timeline ramp: a → b at fraction s (0..1, smoothstep'd).
    Same interface as ``Weather`` for the physics; numeric fields read as blended values."""
    __slots__ = ("a", "b", "s")

    def __init__(self, a, b, s):
        self.a, self.b, self.s = a, b, s

    def _mix(self, x, y):
        return x + (y - x) * self.s

    @property
    def active(self):
        return self.a.active or self.b.active

    def at(self, t):
        return self

    def mean_wind(self, h):
        return self._mix(self.a.mean_wind(h), self.b.mean_wind(h))

    def gust(self, h):
        return self._mix(self.a.gust(h), self.b.gust(h))

    def wind_enu(self, h):
        return self._mix(self.a.wind_enu(h), self.b.wind_enu(h))

    def wind_inertial(self, r_I):
        return _enu_to_inertial(r_I, self.wind_enu(float(np.linalg.norm(r_I)) - R_EARTH))

    def properties(self, h, delta_T=0.0, density_scale=1.0, t_inf=atmosphere.T_INF_REF):
        a, b = self.a, self.b
        ps = self._mix(a.pressure_scale, b.pressure_scale)
        T, p, rho, snd = atmosphere.properties(h, self._mix(a.delta_T, b.delta_T) + delta_T,
                                               self._mix(a.density_scale, b.density_scale) * ps * density_scale, t_inf)
        return T, p * ps, rho, snd

    def rain_water(self, h):
        return self._mix(self.a.rain_water(h), self.b.rain_water(h))

    def cloud_water(self, h):
        return self._mix(self.a.cloud_water(h), self.b.cloud_water(h))

    def rain_rate(self, h):
        return self._mix(self.a.rain_rate(h), self.b.rain_rate(h))

    def icing_flux(self, h, T, speed):
        return self._mix(self.a.icing_flux(h, T, speed), self.b.icing_flux(h, T, speed))

    def __getattr__(self, key):
        va, vb = getattr(self.a, key), getattr(self.b, key)
        if isinstance(va, (int, float)) and not isinstance(va, bool) and isinstance(vb, (int, float)):
            return self._mix(float(va), float(vb))
        return vb if self.s >= 0.5 else va


# ======================================================================= space weather

def exospheric_temperature(f107: float, ap: float) -> float:
    return 379.0 + 3.24 * f107 + 1.3 * ap




@dataclass(frozen=True)
class SpaceWeather:
    name: str = "quiet"
    label: str = "Quiet sun, average activity (reference)"
    f107: float = 150.0                # solar 10.7 cm flux [sfu]
    ap: float = 15.0                   # geomagnetic planetary index
    sun_distance_au: float = 1.0
    tsi_scale: float = 1.0             # total solar irradiance variation
    albedo: float = 0.30
    earth_ir_wm2: float = 237.0
    array_degradation: float = 0.0     # fractional solar-array power loss (particle event)
    timeline: tuple = ()               # ((t_s, ramp_s, SpaceWeather, label), ...), see the module docstring
    _static: object = field(default=None, init=False, repr=False, compare=False)

    def __post_init__(self):
        object.__setattr__(self, "_static", replace(self, timeline=()) if self.timeline else self)

    def at(self, t: float):
        """The space weather at mission time t (this one when there is no timeline)."""
        return _timeline_at(self, t, _space_blend) if self.timeline else self

    def changes(self) -> list[dict]:
        return [{"t_s": t_s, "ramp_s": ramp, "label": label or w.label} for t_s, ramp, w, label in self.timeline]

    def states(self):
        """Every state the timeline passes through (this one first)."""
        return [self._static] + [w for _, _, w, _ in self.timeline]

    def schedule(self, t_end: float, quantity, dt: float = 60.0):
        """``quantity(state)`` pre-computed every ``dt`` up to ``t_end`` → f(t) (linear between
        samples, held outside). For long runs (station, satellite): one evaluation per minute of
        mission instead of one per integration stage."""
        if not self.timeline:
            v = float(quantity(self))
            return lambda t: v
        ts = np.arange(0.0, max(t_end, dt) + dt, dt)
        vs = np.array([float(quantity(self.at(t))) for t in ts])
        return lambda t: float(np.interp(t, ts, vs))

    @property
    def active(self) -> bool:
        return self != replace(QUIET, name=self.name, label=self.label)

    @property
    def exospheric_T(self) -> float:
        return exospheric_temperature(self.f107, self.ap)

    @property
    def t_inf(self) -> float:
        """Exospheric temperature of physics.atmosphere's thermosphere (US76-calibrated)."""
        return atmosphere.exospheric_t_inf(self.f107, self.ap)

    def density_scale(self, alt: float) -> float:
        """ρ / ρ_reference at ``alt`` (1 up to 120 km), from the hotter or cooler thermosphere."""
        return atmosphere.solar_density_ratio(alt, self.t_inf)

    @property
    def flux_scale(self) -> float:
        return self.tsi_scale / self.sun_distance_au ** 2

    @property
    def solar_flux(self) -> float:
        return SOLAR_FLUX * self.flux_scale

    def apply_satellite(self, d):
        return d.with_(solar_flux_scale=self.flux_scale, albedo=self.albedo, earth_ir_wm2=self.earth_ir_wm2,
                       array_degradation=self.array_degradation, density_scale=self.density_scale(d.altitude))

    def apply_station(self, d):
        return d.with_(density_scale=d.density_scale * self.density_scale(d.altitude),
                       solar_flux_scale=self.flux_scale, array_degradation=self.array_degradation)

    def to_dict(self):
        d = {f.name: getattr(self, f.name) for f in fields(SpaceWeather) if not f.name.startswith("_")}
        d["timeline"] = _timeline_docs(self.timeline)
        return d


_SW_NUM = ("f107", "ap", "sun_distance_au", "tsi_scale", "albedo", "earth_ir_wm2", "array_degradation")


def _space_blend(a, b, s):
    return replace(b, **{k: getattr(a, k) + (getattr(b, k) - getattr(a, k)) * s for k in _SW_NUM})


QUIET = SpaceWeather()

# ======================================================================= envelopes (design limits)

WEATHER_LIMITS = {"max_wind_mps": 25.0, "max_gust_mps": 10.0, "max_shear_mps_per_km": 20.0,
                  "max_rain_mmh": 10.0, "icing": False, "delta_T_K": [-25.0, 25.0], "density_scale": [0.9, 1.1]}
SPACE_WEATHER_LIMITS = {"max_ap": 100.0, "max_f107": 250.0, "max_density_scale": 3.0,
                        "max_array_degradation": 0.02, "flux_scale": [0.965, 1.035]}


def exceedances(exposure: dict, limits: dict, kind: str = "weather") -> list[dict]:
    """Encountered environment vs the design envelope → list of {quantity, value, limit, unit}."""
    lim = {**(WEATHER_LIMITS if kind == "weather" else SPACE_WEATHER_LIMITS), **(limits or {})}
    out = []

    def above(q, key, unit):
        v = exposure.get(q)
        if v is not None and v > lim[key] + 1e-9:
            out.append({"quantity": q, "value": float(v), "limit": float(lim[key]), "unit": unit,
                        "ratio": float(v / lim[key]) if lim[key] else math.inf})

    def outside(q, key, unit):
        v = exposure.get(q)
        lo, hi = lim[key]
        if v is not None and not (lo - 1e-9 <= v <= hi + 1e-9):
            out.append({"quantity": q, "value": float(v), "limit": [lo, hi], "unit": unit})
    if kind == "weather":
        above("max_wind_mps", "max_wind_mps", "m/s")
        above("max_gust_mps", "max_gust_mps", "m/s")
        above("max_shear_mps_per_km", "max_shear_mps_per_km", "m/s/km")
        above("max_rain_mmh", "max_rain_mmh", "mm/h")
        if exposure.get("ice_kg", 0.0) > 0 and not lim["icing"]:
            out.append({"quantity": "icing", "value": float(exposure["ice_kg"]), "limit": 0.0, "unit": "kg"})
        outside("delta_T_K", "delta_T_K", "K")
        outside("density_scale", "density_scale", "×")
    else:
        above("ap", "max_ap", "")
        above("f107", "max_f107", "sfu")
        above("density_scale", "max_density_scale", "×")
        above("array_degradation", "max_array_degradation", "")
        outside("flux_scale", "flux_scale", "×")
    return out


def space_exposure(sw: SpaceWeather, alt: float) -> dict:
    """Encountered space weather; with a timeline the worst state it passes through."""
    st = sw.states() if sw.timeline else [sw]
    return {"ap": max(x.ap for x in st), "f107": max(x.f107 for x in st),
            "density_scale": max(x.density_scale(alt) for x in st),
            "array_degradation": max(x.array_degradation for x in st),
            "flux_scale": max((x.flux_scale for x in st), key=lambda f: abs(f - 1.0))}


# ======================================================================= files

_W_KEYS = {f.name for f in fields(Weather) if not f.name.startswith("_")}
_S_KEYS = {f.name for f in fields(SpaceWeather) if not f.name.startswith("_")}
_TL_KEYS = {"t_s", "ramp_s", "label", "preset"}
MAX_TIMELINE = 12
_LOCK = threading.Lock()
_CACHE: dict = {}
_RANGES = {   # key -> (lo, hi) inclusive; None = open
    "surface_wind_mps": (0, 80), "jet_mps": (0, 150), "shear_exponent": (0, 0.6), "boundary_layer_m": (10, 5000),
    "jet_alt_m": (0, 30000), "jet_width_m": (100, 20000), "gust_sigma_mps": (0, 30), "gust_length_m": (10, 5000),
    "gust_top_m": (0, 30000), "delta_T": (-80, 80), "density_scale": (0.5, 1.5), "pressure_scale": (0.8, 1.2),
    "cloud_base_m": (0, 20000), "cloud_top_m": (0, 20000), "lwc_gm3": (0, 5), "rain_rate_mmh": (0, 300),
    "rain_top_m": (0, 20000), "rain_cd_per_mmh": (0, 0.05), "ice_collection_eff": (0, 1),
    "wind_from_deg": (0, 360), "jet_from_deg": (0, 360),
    "f107": (50, 400), "ap": (0, 400), "sun_distance_au": (0.95, 1.05), "tsi_scale": (0.98, 1.02),
    "albedo": (0, 1), "earth_ir_wm2": (150, 300), "array_degradation": (0, 0.9),
}
_LAYER_KEYS = {"shear_layers": ("alt_m", "thickness_m", "delta_mps", "from_deg"),
               "discrete_gusts": ("alt_m", "thickness_m", "amplitude_mps", "from_deg")}


# Editable quantities for user interfaces: (key, label, unit, min, max, step, group).
# Layer keys ("shear_layers.0.delta_mps") edit the first layer of that list (created if absent).
WEATHER_FIELDS = [
    ("surface_wind_mps", "Surface wind (10 m)", "m/s", 0, 40, 0.5, "Wind"),
    ("wind_from_deg", "Wind from", "°", 0, 360, 5, "Wind"),
    ("shear_exponent", "Boundary-layer exponent", "", 0, 0.6, 0.01, "Wind"),
    ("boundary_layer_m", "Boundary-layer top", "m", 10, 5000, 10, "Wind"),
    ("jet_mps", "Jet stream speed", "m/s", 0, 120, 1, "Jet & shear"),
    ("jet_alt_m", "Jet altitude", "m", 0, 20000, 100, "Jet & shear"),
    ("jet_width_m", "Jet half-width", "m", 100, 10000, 100, "Jet & shear"),
    ("jet_from_deg", "Jet from", "°", 0, 360, 5, "Jet & shear"),
    ("shear_layers.0.alt_m", "Shear layer altitude", "m", 0, 20000, 50, "Jet & shear"),
    ("shear_layers.0.thickness_m", "Shear layer thickness", "m", 10, 3000, 10, "Jet & shear"),
    ("shear_layers.0.delta_mps", "Shear layer Δ wind", "m/s", -60, 60, 0.5, "Jet & shear"),
    ("shear_layers.0.from_deg", "Shear layer from", "°", 0, 360, 5, "Jet & shear"),
    ("gust_sigma_mps", "Turbulence σ", "m/s", 0, 20, 0.25, "Gusts"),
    ("gust_length_m", "Turbulence scale", "m", 10, 3000, 10, "Gusts"),
    ("gust_top_m", "Turbulence top", "m", 0, 20000, 100, "Gusts"),
    ("discrete_gusts.0.alt_m", "Discrete gust altitude", "m", 0, 20000, 50, "Gusts"),
    ("discrete_gusts.0.thickness_m", "Discrete gust depth", "m", 10, 3000, 10, "Gusts"),
    ("discrete_gusts.0.amplitude_mps", "Discrete gust peak", "m/s", 0, 60, 0.5, "Gusts"),
    ("discrete_gusts.0.from_deg", "Discrete gust from", "°", 0, 360, 5, "Gusts"),
    ("seed", "Turbulence seed", "", 1, 9999, 1, "Gusts"),
    ("delta_T", "Temperature offset (ISA +)", "K", -60, 60, 1, "Atmosphere"),
    ("pressure_scale", "Pressure ×", "", 0.8, 1.2, 0.005, "Atmosphere"),
    ("density_scale", "Extra density ×", "", 0.5, 1.5, 0.01, "Atmosphere"),
    ("cloud_base_m", "Cloud base", "m", 0, 15000, 50, "Cloud, rain & icing"),
    ("cloud_top_m", "Cloud top", "m", 0, 15000, 50, "Cloud, rain & icing"),
    ("lwc_gm3", "Cloud liquid water", "g/m³", 0, 3, 0.05, "Cloud, rain & icing"),
    ("rain_rate_mmh", "Rain rate", "mm/h", 0, 150, 1, "Cloud, rain & icing"),
    ("rain_top_m", "Rain top", "m", 0, 15000, 50, "Cloud, rain & icing"),
    ("ice_collection_eff", "Ice collection efficiency", "", 0, 1, 0.05, "Cloud, rain & icing"),
]
SPACE_WEATHER_FIELDS = [
    ("f107", "Solar flux F10.7", "sfu", 50, 400, 5, "Sun & geomagnetism"),
    ("ap", "Geomagnetic Ap", "", 0, 400, 1, "Sun & geomagnetism"),
    ("sun_distance_au", "Sun distance", "AU", 0.98, 1.02, 0.001, "Radiation"),
    ("tsi_scale", "Solar irradiance ×", "", 0.98, 1.02, 0.0005, "Radiation"),
    ("albedo", "Earth albedo", "", 0.1, 0.6, 0.01, "Radiation"),
    ("earth_ir_wm2", "Earth IR", "W/m²", 150, 300, 1, "Radiation"),
    ("array_degradation", "Solar-array degradation", "", 0, 0.5, 0.005, "Radiation"),
]


def field_specs(kind: str = "weather") -> list[dict]:
    rows = WEATHER_FIELDS if kind == "weather" else SPACE_WEATHER_FIELDS
    return [dict(zip(("key", "label", "unit", "min", "max", "step", "group"), r)) for r in rows]


_REGISTRY: dict = {}          # (kind, name) -> resolved document (uploaded in the UI)
_MAX_EXTENDS = 8


def search_dirs() -> list[Path]:
    from config.loader import CUSTOM_DIR
    extra = [Path(p) for p in os.environ.get("MERGEN_DESIGN_PATH", "").split(os.pathsep) if p]
    return [WEATHER_DIR, WEATHER_DIR / "custom", CUSTOM_DIR, *extra]


def validate(doc: dict, source: str, kind: str | None = None) -> list[str]:
    """Problems with a weather / space-weather document (empty list = valid)."""
    from config.schema import Validator, hint, is_number
    v = Validator(doc)
    if not isinstance(doc, dict):
        return ["top level must be a mapping"]
    k = doc.get("kind", kind or "weather")
    if k not in ("weather", "space_weather"):
        v.err("kind", f"must be 'weather' or 'space_weather' (got {k!r})")
        return v.problems
    if kind and k != kind:
        v.err("kind", f"is {k!r}, but a {kind} is expected here")
    if "schema" in doc and doc["schema"] != SCHEMA:
        v.err("schema", f"must be {SCHEMA!r} (got {doc['schema']!r})")
    keys = (_W_KEYS if k == "weather" else _S_KEYS) | {"schema", "kind", "description", "extends"}
    for key in sorted(set(doc) - keys):
        v.err(key, "unknown key" + hint(key, keys - {"schema", "kind"}).replace("(known:", "(allowed:"))
    for key, val in doc.items():
        if key in ("schema", "kind", "description", "name", "label", "extends"):
            if key in ("name", "label", "extends") and not isinstance(val, str):
                v.err(key, "must be text")
            continue
        if key in _LAYER_KEYS and k == "weather":
            if not isinstance(val, list):
                v.err(key, "must be a list")
                continue
            for i, item in enumerate(val):
                p = f"{key}[{i}]"
                if v.mapping(p, item, set(_LAYER_KEYS[key])):
                    for f in _LAYER_KEYS[key]:
                        gt = 0 if f == "thickness_m" else None
                        ok = v.number(f"{p}.{f}", item.get(f), gt=gt, ge=None if gt is not None else
                                      (None if f == "delta_mps" else 0))
                        if ok and f == "from_deg" and not 0 <= item[f] <= 360:
                            v.err(f"{p}.{f}", f"must be within 0–360 (got {item[f]:g})")
            continue
        if key == "seed":
            if not isinstance(val, int) or isinstance(val, bool):
                v.err(key, f"must be an integer (got {val!r})")
            continue
        if key == "timeline":
            _validate_timeline(v, val, k)
            continue
        if key not in _RANGES:
            continue
        lo, hi = _RANGES[key]
        if v.number(key, val) and not lo <= val <= hi:
            v.err(key, f"must be within {lo:g}–{hi:g} (got {val:g})")
        if key in ("density_scale", "pressure_scale", "gust_length_m", "sun_distance_au", "tsi_scale") \
                and is_number(val) and val <= 0:
            pass
    if "extends" in doc:
        return v.problems           # cross-key rules are checked on the merged document (resolve)
    if k == "weather" and all(is_number(doc.get(x)) for x in ("cloud_base_m", "cloud_top_m")) \
            and doc["cloud_top_m"] < doc["cloud_base_m"]:
        v.err("cloud_top_m", f"must not be below cloud_base_m ({doc['cloud_base_m']:g})")
    if k == "weather" and is_number(doc.get("lwc_gm3")) and doc["lwc_gm3"] > 0 \
            and not (is_number(doc.get("cloud_top_m")) and doc["cloud_top_m"] > doc.get("cloud_base_m", 0)):
        v.err("lwc_gm3", "cloud liquid water needs a cloud layer (cloud_top_m above cloud_base_m)")
    return v.problems


def _validate_timeline(v, val, kind):
    """Shape of a ``timeline``: keys in time order, ramps that end before the next key starts,
    known fields in range. The merged state of every key is validated again when it is built."""
    from config.schema import hint, is_number
    if not isinstance(val, list) or len(val) > MAX_TIMELINE:
        v.err("timeline", f"must be a list of at most {MAX_TIMELINE} keys")
        return
    fields_ok = (_W_KEYS if kind == "weather" else _S_KEYS) - {"timeline", "name"}
    end = -math.inf
    for i, item in enumerate(val):
        p = f"timeline[{i}]"
        if not isinstance(item, dict):
            v.err(p, "must be a mapping")
            continue
        for key in sorted(set(item) - fields_ok - _TL_KEYS):
            v.err(f"{p}.{key}", "unknown key" + hint(key, fields_ok | _TL_KEYS).replace("(known:", "(allowed:"))
        t_s, ramp = item.get("t_s"), item.get("ramp_s", 30.0)
        if not (is_number(t_s) and t_s >= 0):
            v.err(f"{p}.t_s", f"must be a time ≥ 0 s (got {t_s!r})")
            continue
        if not (is_number(ramp) and ramp >= 0):
            v.err(f"{p}.ramp_s", f"must be ≥ 0 s (got {ramp!r})")
            continue
        if t_s < end - 1e-9:
            v.err(f"{p}.t_s", f"starts at {t_s:g} s, before the previous change has finished ({end:g} s)")
        end = t_s + ramp
        if "preset" in item and not isinstance(item["preset"], str):
            v.err(f"{p}.preset", "must be a weather name")
        if "label" in item and not isinstance(item["label"], str):
            v.err(f"{p}.label", "must be text")
        for key, x in item.items():
            if key in _RANGES and key in fields_ok:
                lo, hi = _RANGES[key]
                if v.number(f"{p}.{key}", x) and not lo <= x <= hi:
                    v.err(f"{p}.{key}", f"must be within {lo:g}–{hi:g} (got {x:g})")


def _build_timeline(items, base, kind, source, _depth):
    """Keys of a timeline → ((t_s, ramp_s, state, label), ...). Each state is the previous one
    (or the key's ``preset``) with the key's fields changed; it is validated like a file."""
    from config.schema import DesignError
    keys, prev = [], {x: y for x, y in _to_doc(base).items() if x not in ("timeline",)}
    for i, item in enumerate(items):
        start = prev
        if item.get("preset"):
            try:
                start = {x: y for x, y in _to_doc(load(item["preset"], kind, _depth=_depth + 1)).items() if x != "timeline"}
            except DesignError as exc:
                raise DesignError(source, [f"timeline[{i}].preset: {q}" for q in exc.problems], what=kind) from None
        doc = {**start, **{x: y for x, y in item.items() if x not in _TL_KEYS}}
        doc.update(name=f"{base.name}@{item['t_s']:g}s", kind=kind)
        doc.setdefault("label", base.label)
        if "label" in item:
            doc["label"] = item["label"]
        try:
            w = from_dict(doc, f"{source} timeline[{i}]", kind, _depth + 1)
        except DesignError as exc:
            raise DesignError(source, [f"timeline[{i}]: {q}" for q in exc.problems], what=kind) from None
        keys.append((float(item["t_s"]), float(item.get("ramp_s", 30.0)), w, item.get("label", "")))
        prev = {x: y for x, y in doc.items()}
    return tuple(keys)


def _to_doc(w) -> dict:
    """Full document of a Weather / SpaceWeather (what a file with every key would contain)."""
    d = w.to_dict()
    d["kind"] = "weather" if isinstance(w, Weather) else "space_weather"
    return d


def resolve(doc: dict, source: str = "<weather>", kind: str | None = None, _depth: int = 0) -> dict:
    """``doc`` with its ``extends`` chain merged in (base first; keys of ``doc`` override, lists
    replace). Validates ``doc`` itself first so problems point at the file that has them."""
    from config.schema import DesignError
    what = (kind or (doc.get("kind") if isinstance(doc, dict) else None) or "weather").replace("_", " ")
    probs = validate(doc, source, kind)
    if probs:
        raise DesignError(source, probs, what=what)
    base_ref = doc.get("extends")
    if base_ref is None:
        return doc
    if _depth >= _MAX_EXTENDS:
        raise DesignError(source, [f"extends: chain deeper than {_MAX_EXTENDS} (a cycle?)"], what=what)
    k = doc.get("kind", kind or "weather")
    try:
        base = _to_doc(load(base_ref, k, _depth=_depth + 1))
    except DesignError as exc:
        raise DesignError(source, [f"extends: {p}" for p in exc.problems], what=what) from None
    merged = {**base, **{x: y for x, y in doc.items() if x != "extends"}}
    merged.setdefault("description", "")
    if "label" not in doc and "name" in doc:
        merged["label"] = f"{doc['name']} (based on {base['label']})"
    probs = validate(merged, source, kind)          # cross-key rules on the merged result (cloud top < base …)
    if probs:
        raise DesignError(source, probs, what=what)
    return merged


def from_dict(doc: dict, source: str = "<weather>", kind: str | None = None, _depth: int = 0):
    doc = resolve(doc, source, kind, _depth)
    k = doc.get("kind", kind or "weather")
    d = {x: y for x, y in doc.items() if x not in ("schema", "kind", "description", "extends")}
    timeline = d.pop("timeline", None) or ()
    if k == "weather":
        for key, names in _LAYER_KEYS.items():
            if key in d:
                d[key] = tuple(tuple(float(item[n]) for n in names) for item in d[key])
        base = Weather(**d)
    else:
        base = SpaceWeather(**d)
    if not timeline:
        return base
    return replace(base, timeline=_build_timeline(timeline, base, k, source, _depth))


def _find(name: str) -> Path | None:
    for d in search_dirs():
        for ext in (".json", ".yaml", ".yml"):
            p = d / f"{name}{ext}"
            if p.is_file():
                return p
    return None


def register_weather(doc: dict, source: str = "<uploaded>", kind: str | None = None):
    """Validate an in-memory weather document (e.g. uploaded in the UI) and make it loadable by name."""
    from config.schema import DesignError
    if not isinstance(doc, dict) or not isinstance(doc.get("name"), str) or not doc["name"].strip():
        raise DesignError(source, ["name: an uploaded weather needs a name"], what="weather")
    if isinstance(doc.get("extends"), str) and any(c in doc["extends"] for c in "/\\"):
        raise DesignError(source, ["extends: an uploaded weather may only extend a weather by name"], what="weather")
    k = doc.get("kind", kind or "weather")
    if doc["name"] in ("calm", "quiet") or (WEATHER_DIR / f"{doc['name']}.json").is_file():
        raise DesignError(source, [f"name: {doc['name']!r} is a built-in preset; choose another name"], what="weather")
    w = from_dict(copy.deepcopy(doc), source, k)
    with _LOCK:
        _REGISTRY[(k, w.name)] = (w, doc.get("description", ""))
    return w


def load(ref, kind: str = "weather", _depth: int = 0):
    """Weather / SpaceWeather from None (calm / quiet), an instance, a dict (may ``extends`` a preset),
    a preset / custom / uploaded name or a file path."""
    from config.loader import read_file
    from config.schema import DesignError
    if ref is None or ref == "" or (isinstance(ref, str) and ref in ("calm", "quiet")):
        return CALM if kind == "weather" else QUIET
    if isinstance(ref, (Weather, SpaceWeather)):
        want = Weather if kind == "weather" else SpaceWeather
        if not isinstance(ref, want):
            raise DesignError(getattr(ref, "name", "?"), [f"kind: a {kind.replace('_', ' ')} is expected here"],
                              what=kind.replace("_", " "))
        return ref
    if isinstance(ref, dict):
        src = f"custom {kind.replace('_', ' ')} '{ref['name']}'" if isinstance(ref.get("name"), str) else "<inline>"
        return from_dict(copy.deepcopy(ref), src, kind, _depth)
    ref = str(ref)
    with _LOCK:
        hit = _REGISTRY.get((kind, ref))
    if hit is not None:
        return hit[0]
    path = Path(ref) if any(c in ref for c in "/\\") or ref.endswith((".json", ".yaml", ".yml")) else _find(ref)
    if path is None or not path.is_file():
        names = [x["name"] for x in list_weather(kind)]
        from config.schema import hint
        raise DesignError(ref, [f"no {kind.replace('_', ' ')} preset or file named {ref!r}{hint(ref, names)}"],
                          what=kind.replace("_", " "))
    key = (str(path.resolve()), path.stat().st_mtime, kind)
    with _LOCK:
        if key in _CACHE:
            return _CACHE[key]
    doc = read_file(path)
    doc.setdefault("name", path.stem)
    w = from_dict(doc, str(path), kind, _depth)
    with _LOCK:
        _CACHE[key] = w
    return w


def list_weather(kind: str | None = None) -> list[dict]:
    from config.loader import read_file
    from config.schema import DesignError
    out, seen = [], set()
    for d in search_dirs():
        if not d.is_dir():
            continue
        for p in sorted(d.iterdir()):
            if p.suffix.lower() not in (".json", ".yaml", ".yml") or p.stem in seen:
                continue
            try:
                doc = read_file(p)
            except DesignError:
                continue
            if doc.get("schema") != SCHEMA:
                continue                      # a vehicle design, not a weather file
            seen.add(p.stem)
            k = doc.get("kind", "weather")
            if kind and k != kind:
                continue
            item = {"name": p.stem, "kind": k, "label": doc.get("label", p.stem), "preset": d == WEATHER_DIR,
                    "description": doc.get("description", "")}
            if doc.get("extends"):
                item["extends"] = doc["extends"]
            try:
                item["values"] = _to_doc(load(str(p), k))
            except DesignError as exc:
                item["error"] = "; ".join(exc.problems)
            out.append(item)
    with _LOCK:
        reg = sorted(_REGISTRY.items())
    for (k, name), (w, desc) in reg:
        if (kind and k != kind) or name in seen:
            continue
        out.append({"name": name, "kind": k, "label": w.label, "preset": False, "uploaded": True,
                    "description": desc, "values": _to_doc(w)})
    return out


def is_weather_file(doc) -> bool:
    return isinstance(doc, dict) and doc.get("schema") == SCHEMA


def clear_cache(registry: bool = False):
    with _LOCK:
        _CACHE.clear()
        if registry:
            _REGISTRY.clear()


# ======================================================================= flight coupling

class EnvironmentMonitor:
    """Per-step weather effects that change the vehicle (attached by ``Scenario`` when the
    weather is not calm), plus the exposure record used by diagnostics:

    * ice accretion: added as parts ``ice_nose`` (nose tip) and ``ice_<fin>`` (fin leading
      edges), i.e. mass / CM / inertia through the assembly (parallel axis theorem); the
      droplets' momentum is captured inelastically (Δv, Δω); iced fins lose lift slope
      linearly with ice thickness (down to ``ICED_LIFT_MIN``);
    * aerodynamic overload: every lifting surface's normal force at the step end is
      checked against its joint strength — a gust that breaks a fin detaches it like
      an impact fracture would.

    With a weather timeline every step uses the weather of its end time; each change is logged
    when it starts (``{"kind": "weather", "t", "label", "ramp_s"}``), and the exposure keeps the
    extremes met along the way (ΔT furthest from 0, density furthest from 1).
    """
    key = "environment"
    APPLY_FRACTION = 2e-4            # apply accreted ice once it reaches this fraction of the mass
    ICE_LIFT_THICKNESS = 0.02        # m of leading-edge ice for the full lift-slope loss
    ICED_LIFT_MIN = 0.6
    FIN_STRIP = 0.03                 # m, frontal width of a fin leading edge that collects ice

    def __init__(self, weather: Weather, design=None, limits: dict | None = None, delta_T=0.0, density_scale=1.0,
                 elevation_m: float = 0.0):
        self.elevation_m = float(elevation_m)       # the air (T for icing) is read above sea level
        self.weather, self.design = weather, design
        self.limits = limits or {}
        self.dT, self.ds = delta_T, density_scale
        self.ice = {}                 # part name -> accreted kg (applied)
        self.pending = {}
        self.base_cn = None
        self.terminated = False
        self.exp = {"max_wind_mps": 0.0, "max_gust_mps": 0.0, "max_shear_mps_per_km": 0.0, "max_rain_mmh": 0.0,
                    "ice_kg": 0.0, "cloud_s": 0.0, "max_wind_alt_m": 0.0, "max_aero_load_fraction": 0.0,
                    "delta_T_K": weather.delta_T,
                    "density_scale": weather.density_scale * weather.pressure_scale}
        self.events = []
        self._prev = None
        self._ice_logged = False
        self._rail_done = False
        self._changes = list(weather.changes()) if hasattr(weather, "changes") else []
        if self._changes:
            self.exp["weather_changes"] = []

    def on_events(self, sim, entries, y):
        pass

    # ------------------------------------------------------------------ step
    def after_step(self, sim, t0, y0, t1, y1):
        from .frames import quat_to_dcm
        while self._changes and t1 >= self._changes[0]["t_s"]:
            ch = self._changes.pop(0)
            entry = {"kind": "weather", "t": float(ch["t_s"]), "label": ch["label"], "ramp_s": float(ch["ramp_s"])}
            sim.log.append(entry)
            self.events.append(entry)
            self.exp["weather_changes"].append({"t_s": entry["t"], "label": entry["label"]})
        w = self.weather.at(t1)
        if w is not self.weather:                      # timeline: the worst atmosphere met so far
            dT, ds = float(w.delta_T), float(w.density_scale * w.pressure_scale)
            if abs(dT) > abs(self.exp["delta_T_K"]):
                self.exp["delta_T_K"] = dT
            if abs(ds - 1.0) > abs(self.exp["density_scale"] - 1.0):
                self.exp["density_scale"] = ds
        r = y1[0:3]
        h = float(np.linalg.norm(r) - R_EARTH)
        mean, g = w.mean_wind(h), w.gust(h)
        wind = mean + g
        e = self.exp
        sp = float(np.linalg.norm(wind))
        if sp > e["max_wind_mps"]:
            e["max_wind_mps"], e["max_wind_alt_m"] = sp, h
        e["max_gust_mps"] = max(e["max_gust_mps"], float(np.linalg.norm(g)))
        if self._prev is not None and abs(h - self._prev[0]) > 1.0 and min(h, self._prev[0]) > SHEAR_FLOOR_M:
            e["max_shear_mps_per_km"] = max(e["max_shear_mps_per_km"],
                                            float(np.linalg.norm(mean - self._prev[1])) / abs(h - self._prev[0]) * 1e3)
        self._prev = (h, mean)
        e["max_rain_mmh"] = max(e["max_rain_mmh"], w.rain_rate(h))
        if w.cloud_water(h) > 0:
            e["cloud_s"] += t1 - t0
        T, _, rho, _ = w.properties(h + self.elevation_m, self.dT, self.ds)
        dyn = sim.dyn
        C = quat_to_dcm(y1[6:10])
        wind_I = w.wind_inertial(r)
        v_air_I = y1[3:6] - cross(_OMEGA_E, r) - wind_I
        V = float(np.linalg.norm(v_air_I))
        if not self._rail_done and dyn.rail is not None and dyn.rail_travel(t1, r) >= dyn.rail[0]:
            self._rail_done = True
            v_gnd = float(np.linalg.norm(y1[3:6] - cross(_OMEGA_E, r)))
            aoa = math.degrees(math.acos(max(-1.0, min(1.0, float(C[:, 0] @ v_air_I) / max(V, 1e-9)))))
            entry = {"kind": "rail_exit", "t": float(t1), "speed": v_gnd, "wind_mps": sp, "aoa_deg": aoa,
                     "rail_m": float(dyn.rail[0])}
            self.exp["rail_exit_speed"], self.exp["rail_exit_aoa_deg"] = v_gnd, aoa
            sim.log.append(entry)
            self.events.append(entry)
        if w.lwc_gm3 > 0 or w.rain_rate_mmh > 0:
            flux = w.icing_flux(h, T, V)
            if flux > 0:
                self._accrete(sim, flux * (t1 - t0), t1, wind_I)
        self._overload(sim, t1, C.T @ v_air_I, rho)

    def _collectors(self, veh):
        d = self.design
        out = {"ice_nose": (veh.body.ref_area if veh.body is not None else 0.0, None)}
        for s in veh.surfaces:
            out[f"ice_{s.part}"] = (s.span * self.FIN_STRIP, s)
        return out

    def _accrete(self, sim, flux_dt, t, wind_I):
        veh = sim.dyn.vehicle
        for name, (area, s) in self._collectors(veh).items():
            if area > 0:
                self.pending[name] = self.pending.get(name, 0.0) + flux_dt * area
        total = sum(self.pending.values())
        if total < self.APPLY_FRACTION * float(sim.y[13]):
            return
        self._apply_ice(sim, t, wind_I)

    def _apply_ice(self, sim, t, wind_I):
        from .aero import AeroSurface  # noqa: F401  (surfaces are replaced field-wise)
        from .frames import quat_to_dcm
        from .mass_properties import Assembly, Part
        dyn, y = sim.dyn, sim.y.copy()
        veh = dyn.vehicle
        asm = veh.assembly
        mp = dyn.propellant(y)
        before = asm.properties(mp) if veh.propulsion is None else veh.mass_props(y)
        nose_x = self.design.section("geometry")["nose_x"] if self.design is not None else max(
            p.cm[0] for p in asm.parts)
        if self.base_cn is None:
            self.base_cn = {s.part: s.cn_alpha for s in veh.surfaces}
        surf = {s.part: s for s in veh.surfaces}
        parts = {p.name: p for p in asm.parts}
        dm_total = 0.0
        momentum_arm = np.zeros(3)
        for name, dm in self.pending.items():
            if dm <= 0:
                continue
            fin = name[4:] if name != "ice_nose" else None
            if fin is not None and fin not in surf:
                continue                          # fin gone meanwhile
            m_new = self.ice.get(name, 0.0) + dm
            if fin is None:
                pos = np.array([nose_x, 0.0, 0.0])
            else:
                s = surf[fin]
                pos = s.cp + np.array([0.5 * s.chord, 0.0, 0.0])
            parts[name] = Part(name, m_new, pos, np.diag([1e-6, 1e-6, 1e-6]) * m_new)
            self.ice[name] = m_new
            dm_total += dm
            momentum_arm += dm * (pos - before.cm)
        self.pending = {}
        if dm_total <= 0:
            return
        new_asm = Assembly(tuple(parts.values()))
        surfaces = []
        for s in veh.surfaces:
            m_ice = self.ice.get(f"ice_{s.part}", 0.0)
            thick = m_ice / (RHO_ICE * s.span * self.FIN_STRIP) if m_ice else 0.0
            f = max(self.ICED_LIFT_MIN, 1.0 - (1.0 - self.ICED_LIFT_MIN) * thick / self.ICE_LIFT_THICKNESS)
            surfaces.append(replace(s, cn_alpha=self.base_cn[s.part] * f))
        if veh.propulsion is None:
            after = new_asm.properties(mp)
        else:
            y_after = y.copy()
            y_after[13] += dm_total
            after = replace(veh, assembly=new_asm).mass_props(y_after)
        C = quat_to_dcm(y[6:10])
        m0 = float(y[13])
        v_drop = cross(_OMEGA_E, y[0:3]) + wind_I
        # inelastic capture: linear momentum (whole body) and angular momentum about the new CM
        dcm = after.cm - before.cm
        v_cm = y[3:6] + C @ cross(y[10:13], dcm)          # new CM point of the old rigid body
        y[3:6] = (m0 * v_cm + dm_total * v_drop) / (m0 + dm_total)
        y[0:3] = y[0:3] + C @ dcm
        rel_B = C.T @ (v_drop - y[3:6])
        y[10:13] = y[10:13] + after.inertia_inv @ cross(momentum_arm / dm_total - dcm, dm_total * rel_B) \
            if np.linalg.norm(momentum_arm) > 0 else y[10:13]
        y[13] = m0 + dm_total
        sim.y = y
        sim.dyn = dyn.with_vehicle(replace(veh, assembly=new_asm, surfaces=tuple(surfaces)))
        sim.history.append((t, sim.dyn))
        self.exp["ice_kg"] = sum(self.ice.values())
        lift = min((s.cn_alpha / self.base_cn[s.part] for s in surfaces), default=1.0)
        self.exp["iced_lift_factor"] = lift
        entry = {"kind": "icing", "t": float(t), "ice_kg": self.exp["ice_kg"], "dm": dm_total,
                 "dcm_mm": (dcm * 1e3).tolist(), "lift_factor": lift}
        self.events.append(entry)
        if not self._ice_logged:                 # the log keeps the first accretion; the summary keeps the total
            sim.log.append(entry)
            self._ice_logged = True

    def _overload(self, sim, t, v_air_B, rho):
        from .structure import fin_overload          # shared with the calm-air StructureMonitor
        entry = fin_overload(sim, t, v_air_B, rho, self.exp)
        if entry is not None:
            entry["wind_mps"] = self.exp["max_wind_mps"]
            self.events.append(entry)

    def summary(self) -> dict:
        lim = {**WEATHER_LIMITS, **self.limits}
        return {"weather": self.weather.name, "label": self.weather.label, "exposure": dict(self.exp),
                "timeline": self.weather.changes() if hasattr(self.weather, "changes") else [],
                "limits": lim, "exceedances": exceedances(self.exp, lim, "weather"),
                "ice_parts": dict(self.ice), "events": list(self.events)}
