"""Propellant and propulsion physics (designs with a ``propulsion`` section).

Designs without that section keep the legacy model (one lumped propellant mass,
uniform depletion, constant thrust/Isp): nothing here runs for them.

State
-----
The 14-element vehicle state is extended by one mass per tank, then by four
slosh states (lateral displacement y, z and their rates, body frame) per
sloshing liquid tank:

    y = [r v q ω m | m_tank_1 … m_tank_n | d_y d_z ḋ_y ḋ_z (per slosh tank)]

``m`` stays the total mass: ṁ = Σ ṁ_tank, so the existing code that reads
``y[13]`` keeps working and mass is conserved by construction
(m − Σ m_tank = dry mass, which changes only through detachment / ice).

Engine
------
Choked chamber flow: the mass flow does not depend on the ambient pressure.

    ṁ        = ṁ_rated · throttle · grain_shape            (ṁ_rated = F_rated,SL / (g0 Isp_SL))
    F(p_a)   = ṁ g0 Isp_vac η − p_a A_e                     (A_e from Isp_SL and Isp_vac at p_SL)
    Isp(p_a) = F / (ṁ g0)                                   (sea level → vacuum)
    η        = efficiency · (1 − k_MR (MR/MR_opt − 1)²)     (mixture-ratio penalty)

Bipropellant flow splits ṁ_ox = ṁ MR/(1+MR) and ṁ_fuel = ṁ/(1+MR). Several tanks of
one role drain in proportion to their contents. The engine flames out when any
feed role reaches its unusable residual. In the band just above that residual,
and when the propellant is not settled at the outlet (axial specific force below
0.05 g), gas is ingested and thrust sputters (a deterministic 7 Hz oscillation,
so the run stays reproducible and RK4-smooth).

Throttle (liquids only): the command is the minimum of the legacy throttle
schedule, q_max/q above the Max-Q limit and the throttle that holds the axial
load at max_g, clipped to [min, 1]. Solid motors follow the grain's thrust
shape (thrust fraction against burned fraction) and cannot throttle or shut down
early (a commanded cutoff is logged and ignored).

Mass properties
---------------
Tanks are cylinders along body x, with the outlet at the aft end.
* Liquid: a column of height h = m / (ρ π R²) sits on the aft bulkhead, so the
  CM moves aft as it drains. Its transverse inertia is that of a solid cylinder
  of height h. Only ``roll_coupling`` (0.1) of its roll inertia turns with the
  tank, because inviscid liquid barely spins up.
* Solid grain: a hollow cylinder whose bore grows as it burns,
  r_b² = R² − (m/m_full)(R² − r_b0²). The CM is fixed and I = ½ m (R² + r_b²) about the axis.
The vehicle is the dry assembly plus every tank, combined with the parallel
axis theorem I_O = Σ I_cm + m(|d|² E − d dᵀ).
Off-axis tanks that drain unevenly (leaks, off-nominal loading or mixture
ratio) shift the CM sideways. The thrust then misses the CM and makes an
asymmetric-drain torque, M = (r_nozzle − r_cm) × F.

Slosh: first lateral mode of a cylindrical tank (equivalent spring-mass, after
Abramson, NASA SP-106), with ξ = 1.841:

    ω²  = (a_x / R) ξ tanh(ξ h / R)
    m_s = m_L · 2R tanh(ξ h/R) / (ξ (ξ² − 1) h)
    d̈   = −a_lat − ω² d − 2ζω ḋ          (a_lat: lateral specific force at the tank)
    F   = −m_s d̈                          (on the vehicle, applied at the slosh mass)

a_lat includes ω̇ × r + ω × (ω × r), so roll/yaw rate spikes and lateral gusts both excite slosh.
The vehicle's mass properties keep m_s at its undisplaced position, so only the relative
acceleration is a force on the rigid body: a quasi-static offset (d̈ = 0) adds nothing, which
avoids double-counting the liquid's inertia. The displacement is clamped at 0.9 R (liquid
against the wall, inelastic).

Leaks and venting: mass leaves a tank at a constant rate with no thrust, and the
escaping jet pushes back on the vehicle, F = −ṁ_leak v_vent n̂, applied at the hole.
Cryogenic tanks boil off (symmetric vent, no force). A monopropellant RCS tank
supplies the attitude-control torque: ṁ = Σ|M_i| / (arm g0 Isp_rcs); an empty
tank means no control torque.

Effect states (lightweight, for the UI): plume_intensity, plume_expansion_ratio and
exhaust_regime, one of off | nominal | overexpanded | underexpanded |
underexpanded_vacuum | sputtering_flameout | fuel_leak_vent | cutoff_meco.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field, replace

import numpy as np

from .constants import G0
from .mass_properties import MassProperties, parallel_axis
from .vec import cross

P_SL = 101325.0
XI = 1.841                     # first root of J1' (cylindrical tank, first lateral slosh mode)
SPUTTER_HZ = 7.0
SETTLE_G = 0.05                # axial specific force (g) needed to keep the outlet covered
OMEGA_SLOSH_MAX = 60.0         # rad/s, keeps RK4 stable for small tanks at high g
ROLL_COUPLING = 0.1
WALL = 0.9                     # slosh displacement limit / tank radius
REGIMES = ("off", "nominal", "overexpanded", "underexpanded", "underexpanded_vacuum",
           "sputtering_flameout", "fuel_leak_vent", "cutoff_meco")
TYPES = ("solid", "liquid_biprop", "cryogenic", "monoprop")

# ------------------------------------------------------------------ propellant catalogue
# densities kg/m³; Isp in s (typical, delivered); mixture ratio = oxidizer/fuel by mass;
# boil-off in % of capacity per hour; k_mr: Isp loss coefficient for off-ratio operation.
PROPELLANTS = {
    "apcp": dict(type="solid", label="APCP composite (AP/Al/HTPB)", density=1770.0, isp_sl=242.0, isp_vac=268.0),
    "kno3_sorbitol": dict(type="solid", label="KNO3/sorbitol (amateur 'candy')", density=1841.0,
                          isp_sl=125.0, isp_vac=140.0),
    "lox_rp1": dict(type="liquid_biprop", label="LOX / RP-1 (kerosene)", density_ox=1141.0, density_fuel=810.0,
                    mixture_ratio=2.56, isp_sl=282.0, isp_vac=311.0, k_mr=0.35, boiloff_ox=0.2),
    "nto_mmh": dict(type="liquid_biprop", label="NTO / MMH (storable hypergolic)", density_ox=1440.0,
                    density_fuel=880.0, mixture_ratio=1.65, isp_sl=255.0, isp_vac=316.0, k_mr=0.35),
    "lox_lh2": dict(type="cryogenic", label="LOX / LH2 (cryogenic)", density_ox=1141.0, density_fuel=71.0,
                    mixture_ratio=6.0, isp_sl=366.0, isp_vac=452.0, k_mr=0.25, boiloff_ox=0.3, boiloff_fuel=1.5),
    "lox_ch4": dict(type="cryogenic", label="LOX / methane (cryogenic)", density_ox=1141.0, density_fuel=423.0,
                    mixture_ratio=3.6, isp_sl=327.0, isp_vac=363.0, k_mr=0.3, boiloff_ox=0.3, boiloff_fuel=0.6),
    "hydrazine": dict(type="monoprop", label="Hydrazine (monopropellant)", density=1004.0, isp_sl=200.0,
                      isp_vac=230.0),
    "htp": dict(type="monoprop", label="90 % hydrogen peroxide (monopropellant)", density=1390.0, isp_sl=140.0,
                isp_vac=160.0),
}
PROPELLANT_KEYS = {"base", "type", "label", "density", "density_ox", "density_fuel", "mixture_ratio",
                   "isp_sl", "isp_vac", "k_mr", "boiloff_ox", "boiloff_fuel", "boiloff"}

GRAIN_SHAPES = {          # thrust fraction against burned fraction (mean ≈ 1)
    "neutral": ((0.0, 1.0), (1.0, 1.0)),
    "progressive": ((0.0, 0.7), (1.0, 1.3)),
    "regressive": ((0.0, 1.3), (1.0, 0.7)),
    "boost_sustain": ((0.0, 1.8), (0.25, 1.8), (0.32, 0.72), (1.0, 0.72)),
}


def propellant_props(spec) -> dict:
    """Catalogue entry for a name, or a mapping (optionally ``base``: catalogue name) merged over it."""
    if isinstance(spec, str):
        return {"name": spec, **PROPELLANTS[spec]}
    spec = dict(spec)
    base = spec.pop("base", None)
    out = {"name": base or "custom", **(PROPELLANTS[base] if base else {}), **spec}
    return out


# ------------------------------------------------------------------ tanks

@dataclass(frozen=True)
class Tank:
    name: str                    # = design component name
    role: str                    # fuel | oxidizer | propellant | rcs
    kind: str                    # liquid | solid
    capacity: float              # kg (component mass)
    load: float                  # kg at lift-off
    center: np.ndarray           # tank geometric centre, body frame
    radius: float
    length: float
    density: float = 0.0         # kg/m³ (liquid); 0 = fill the tank at capacity
    bore0: float = 0.3           # solid: initial bore radius / R
    slosh: bool = False
    damping: float = 0.02        # slosh damping ratio ζ
    boiloff: float = 0.0         # kg/s while not empty (cryogenic)
    stage: int = 1               # feeds stage `stage`'s engine; jettisoned when that stage separates

    @property
    def rho_eff(self) -> float:
        """Density used for the liquid height: at least enough to fit ``capacity`` in the tank."""
        return max(self.density, self.capacity / (math.pi * self.radius ** 2 * self.length))

    def height(self, m: float) -> float:
        return min(max(m, 0.0) / (self.rho_eff * math.pi * self.radius ** 2), self.length)

    def moments(self, m: float):
        """(mass, first moment about the body origin, inertia about the body origin)."""
        m = max(float(m), 0.0)
        R, L = self.radius, self.length
        if m <= 0.0:
            return 0.0, np.zeros(3), np.zeros((3, 3))
        if self.kind == "solid":
            rb2 = R * R - (m / self.capacity) * (R * R - (self.bore0 * R) ** 2)
            cm = self.center.copy()
            ia = 0.5 * m * (R * R + rb2)
            it = m * (3.0 * (R * R + rb2) + L * L) / 12.0
        else:
            h = self.height(m)
            cm = self.center + np.array([-0.5 * L + 0.5 * h, 0.0, 0.0])
            ia = ROLL_COUPLING * 0.5 * m * R * R
            it = m * (3.0 * R * R + h * h) / 12.0
        return m, m * cm, parallel_axis(np.diag([ia, it, it]), m, cm)

    def slosh_params(self, m: float, a_x: float, omega_max: float = OMEGA_SLOSH_MAX):
        """(slosh mass, ω, body-x position of the slosh mass) of the first lateral mode."""
        h = self.height(m)
        if m <= 1e-9 or h <= 1e-6:
            return 0.0, 1.0, float(self.center[0])
        R = self.radius
        th = math.tanh(XI * h / R)
        w2 = max(a_x, 0.01 * G0) / R * XI * th
        w = min(math.sqrt(w2), omega_max)
        ms = min(m * 2.0 * R * th / (XI * (XI * XI - 1.0) * h), m)
        x_aft = float(self.center[0]) - 0.5 * self.length
        xs = x_aft + h - min(R / XI * math.tanh(XI * h / (2.0 * R)), 0.5 * h)
        return ms, w, xs


@dataclass(frozen=True)
class Leak:
    tank: str
    rate: float                  # kg/s
    point_B: np.ndarray          # hole position
    normal_B: np.ndarray         # outward normal of the hole (jet direction)
    v_vent: float = 30.0         # m/s jet speed relative to the vehicle


# ------------------------------------------------------------------ system

@dataclass(frozen=True)
class PropulsionSystem:
    propellant: dict
    tanks: tuple                 # Tank, engine feed tanks first, RCS last
    mdot_rated: float            # kg/s at full throttle (from the rated sea-level thrust)
    isp_sl: float
    isp_vac: float
    exit_area: float             # m²
    exit_pressure: float         # Pa
    efficiency: float = 1.0
    mixture_ratio: float = 0.0   # commanded (biprop), 0 = n/a
    mixture_opt: float = 0.0
    k_mr: float = 0.3
    throttle_min: float = 1.0
    max_q: float = math.inf      # Pa
    max_g: float = math.inf
    grain: tuple = ((0.0, 1.0), (1.0, 1.0))
    residual_fraction: float = 0.005
    sputter_fraction: float = 0.01
    rcs_isp: float = 220.0
    rcs_arm: float = 0.5
    omega_max: float = OMEGA_SLOSH_MAX   # rad/s cap of the slosh oscillator (RK4 stability: ω·dt ≲ 1.2)
    stage: int = 1                       # active stage (its tanks feed the engine)
    upper: tuple = ()                    # engines of stages 2, 3, … (dicts, see from_design)
    stage_parts: tuple = ()              # ((stage, (component names…)), …): jettisoned at separation
    stage_delay: float = 1.0             # s from burnout to separation (next stage ignites then)
    base: int = 14
    _slosh_idx: tuple = field(default=(), repr=False)

    def __post_init__(self):
        object.__setattr__(self, "_slosh_idx", tuple(i for i, t in enumerate(self.tanks) if t.slosh))

    # ---------------------------------------------------------------- layout
    @property
    def kind(self) -> str:
        return self.propellant["type"]

    @property
    def solid(self) -> bool:
        return self.kind == "solid"

    @property
    def biprop(self) -> bool:
        return self.kind in ("liquid_biprop", "cryogenic")

    @property
    def n_tanks(self) -> int:
        return len(self.tanks)

    @property
    def size(self) -> int:
        return self.base + self.n_tanks + 4 * len(self._slosh_idx)

    def tank_index(self, name: str) -> int:
        for i, t in enumerate(self.tanks):
            if t.name == name:
                return i
        raise KeyError(name)

    def masses(self, y) -> np.ndarray:
        return np.asarray(y[self.base:self.base + self.n_tanks], float)

    def slosh_state(self, y, j):
        k = self.base + self.n_tanks + 4 * j
        return np.asarray(y[k:k + 4], float)

    @property
    def feed(self) -> tuple:
        return tuple(i for i, t in enumerate(self.tanks) if t.role != "rcs" and t.stage == self.stage)

    @property
    def n_stages(self) -> int:
        return 1 + len(self.upper)

    def parts_of_stage(self, k: int) -> tuple:
        for st, names in self.stage_parts:
            if st == k:
                return names
        return ()

    def next_stage(self):
        """(system with stage k+1 active, its engine dict) — None on the last stage."""
        for e in self.upper:
            if e["stage"] == self.stage + 1:
                kw = {k: e[k] for k in ("mdot_rated", "isp_sl", "isp_vac", "exit_area", "exit_pressure",
                                        "throttle_min", "max_q", "max_g")}
                return self.with_(stage=self.stage + 1, **kw), e
        return None

    @property
    def rcs(self) -> int | None:
        for i, t in enumerate(self.tanks):
            if t.role == "rcs":
                return i
        return None

    def roles(self) -> dict:
        out = {}
        for i in self.feed:
            out.setdefault(self.tanks[i].role, []).append(i)
        return out

    def initial_state(self, y14) -> np.ndarray:
        y = np.zeros(self.size)
        y[:self.base] = y14[:self.base]
        loads = np.array([t.load for t in self.tanks])
        y[self.base:self.base + self.n_tanks] = loads
        return y

    def residual(self, i) -> float:
        t = self.tanks[i]
        return 0.0 if t.role == "rcs" else self.residual_fraction * t.capacity

    def usable(self, y) -> float:
        m = self.masses(y)
        return float(sum(max(m[i] - self.residual(i), 0.0) for i in self.feed))

    def project(self, y):
        """Clamp tank masses at zero (returns the total-mass correction) and slosh at the wall."""
        sl = slice(self.base, self.base + self.n_tanks)
        neg = np.minimum(y[sl], 0.0)
        dm = 0.0
        if np.any(neg < 0):
            y[sl] -= neg
            dm = -float(np.sum(neg))
        for j, i in enumerate(self._slosh_idx):
            k = self.base + self.n_tanks + 4 * j
            d = y[k:k + 2]
            nd = float(np.hypot(*d))
            wall = WALL * self.tanks[i].radius
            if nd > wall:
                u = d / nd
                y[k:k + 2] = u * wall
                vr = float(y[k + 2:k + 4] @ u)
                if vr > 0:
                    y[k + 2:k + 4] -= vr * u           # inelastic stop
        return dm

    # ---------------------------------------------------------------- mass properties
    def mass_properties(self, dry_moments, y) -> MassProperties:
        md, sd, idd = dry_moments
        m_, s_, i_ = md, sd.copy(), idd.copy()
        ms = self.masses(y)
        for t, mt in zip(self.tanks, ms):
            a, b, c = t.moments(mt)
            m_ += a
            s_ += b
            i_ += c
        cm = s_ / m_
        inertia = i_ - m_ * (cm @ cm * np.eye(3) - np.outer(cm, cm))
        return MassProperties(m_, cm, 0.5 * (inertia + inertia.T))

    # ---------------------------------------------------------------- engine
    def role_fraction(self, ms) -> float:
        """Usable fraction (0 = at residual) of the emptiest feed role, relative to the sputter band."""
        f = math.inf
        for role, idx in self.roles().items():
            band = self.sputter_fraction * sum(self.tanks[i].capacity for i in idx)
            above = sum(ms[i] - self.residual(i) for i in idx)
            f = min(f, above / band if band > 0 else (math.inf if above > 0 else 0.0))
        return f

    def feeding(self, ms) -> bool:
        return all(sum(ms[i] - self.residual(i) for i in idx) > 1e-9 for idx in self.roles().values())

    def burned_fraction(self, ms) -> float:
        cap = sum(self.tanks[i].load for i in self.feed)
        return 1.0 - sum(ms[i] for i in self.feed) / cap if cap > 0 else 1.0

    def grain_shape(self, ms) -> float:
        if not self.solid:
            return 1.0
        b = min(max(self.burned_fraction(ms), 0.0), 1.0)
        xs, fs = zip(*self.grain)
        return float(np.interp(b, xs, fs))

    def eta(self) -> float:
        if not self.biprop or self.mixture_opt <= 0:
            return self.efficiency
        return self.efficiency * max(1.0 - self.k_mr * (self.mixture_ratio / self.mixture_opt - 1.0) ** 2, 0.2)

    def thrust_at(self, mdot: float, p_amb: float) -> float:
        return max(mdot * G0 * self.isp_vac * self.eta() - p_amb * self.exit_area, 0.0)

    def flows(self, mdot: float, ms) -> np.ndarray:
        """Per-tank engine draw for a total engine mass flow."""
        out = np.zeros(self.n_tanks)
        roles = self.roles()
        if self.biprop:
            mr = self.mixture_ratio
            split = {"oxidizer": mr / (1.0 + mr), "fuel": 1.0 / (1.0 + mr)}
        else:
            split = {"propellant": 1.0}
        for role, idx in roles.items():
            tot = sum(max(ms[i], 0.0) for i in idx)
            for i in idx:
                out[i] = mdot * split.get(role, 0.0) * (max(ms[i], 0.0) / tot if tot > 0 else 1.0 / len(idx))
        return out

    def max_drain(self, i, leaks) -> float:
        """Upper bound of tank i's drain rate (step landing)."""
        t = self.tanks[i]
        r = t.boiloff + sum(lk.rate for lk in leaks if lk.tank == t.name)
        if t.role == "rcs":
            return r + 3.0 * 5000.0 / (self.rcs_arm * G0 * self.rcs_isp)    # bounded by any sane damper
        mx = self.mdot_rated * (max(f for _, f in self.grain) if self.solid else 1.0)
        share = 1.0
        if self.biprop:
            mr = self.mixture_ratio
            share = mr / (1 + mr) if t.role == "oxidizer" else 1 / (1 + mr)
        return r + mx * share

    def time_to_event(self, y, leaks, engine_off: bool) -> float:
        """Lower bound of the time until a tank crosses its residual (engine flameout) or empties
        (leak, boil-off, RCS). Using the largest possible drain rate means a step never jumps over the
        crossing. Once the engine cannot fire any more (cut off or a feed role at its residual)
        only leaks, boil-off and the RCS drain the tanks, so no tiny-step loop can follow a flameout."""
        ms = self.masses(y)
        can_fire = not engine_off and self.feeding(ms)
        best = math.inf
        for i, t in enumerate(self.tanks):
            engine_draw = can_fire and t.role != "rcs"
            if engine_draw or t.role == "rcs":
                rate = self.max_drain(i, leaks)
            else:
                rate = t.boiloff + sum(lk.rate for lk in leaks if lk.tank == t.name)
            if rate <= 0:
                continue
            for level in ((self.residual(i), 0.0) if engine_draw else (0.0,)):
                if ms[i] > level + 1e-9:
                    best = min(best, (ms[i] - level) / rate)
                    break
        return best

    # ---------------------------------------------------------------- forces
    def evaluate(self, t, y, *, p_amb, q_dyn, mass, props, w, F_other_B, M_other_B, M_ctrl_req,
                 nozzle, direction, throttle_cmd, engine_off, leaks):
        """Propulsion forces/moments (body, about the CM), state derivatives of the extra states and
        an info dict (telemetry + effect states)."""
        ms = self.masses(y)
        n = self.n_tanks
        dy = np.zeros(self.size - self.base)
        cm = props.cm
        info = {}

        # ---- engine
        feeding = self.feeding(ms)
        firing = feeding and not engine_off and throttle_cmd > 0.0
        thr = 0.0
        thrust = 0.0
        mdot_e = 0.0
        sputter = 1.0
        ingest = 0.0
        limit = None
        if firing:
            shape = self.grain_shape(ms)
            F_full = self.thrust_at(self.mdot_rated * shape, p_amb)
            if self.solid:
                thr = 1.0
            else:
                thr = min(throttle_cmd, 1.0)
                if q_dyn > self.max_q and self.max_q / q_dyn < thr:
                    thr, limit = self.max_q / q_dyn, "max_q"
                if math.isfinite(self.max_g) and F_full > 0:
                    tg = (self.max_g * G0 * mass - F_other_B[0]) / F_full
                    if tg < thr:
                        thr, limit = tg, "max_g"
                if thr < self.throttle_min:
                    thr = self.throttle_min
                    limit = limit and limit + "_at_min"
                thr = min(thr, 1.0)
            mdot_e = self.mdot_rated * thr * shape
            F = self.thrust_at(mdot_e, p_amb)
            a_settle = (F + F_other_B[0]) / mass / G0
            f_band = self.role_fraction(ms)
            if f_band < 1.0:
                ingest = 1.0 - max(f_band, 0.0)
            if a_settle < SETTLE_G:
                ingest = max(ingest, 1.0 - max(a_settle, 0.0) / SETTLE_G)
            if ingest > 0.0:
                sputter = 1.0 - 0.7 * ingest * (0.5 + 0.5 * math.sin(2.0 * math.pi * SPUTTER_HZ * t))
            thrust = F * sputter
            dy[:n] -= self.flows(mdot_e, ms)
        F_thr = thrust * direction
        M_thr = cross(nozzle - cm, F_thr)

        # ---- leaks / boil-off
        F_vent = np.zeros(3)
        M_vent = np.zeros(3)
        leak_rate = 0.0
        for lk in leaks:
            i = self.tank_index(lk.tank)
            if ms[i] > 1e-9:
                dy[i] -= lk.rate
                leak_rate += lk.rate
                f = -lk.rate * lk.v_vent * lk.normal_B
                F_vent += f
                M_vent += cross(lk.point_B - cm, f)
        for i, tk in enumerate(self.tanks):
            if tk.boiloff > 0 and ms[i] > 1e-9:
                dy[i] -= tk.boiloff

        # ---- RCS (monopropellant attitude control)
        M_ctrl = M_ctrl_req
        i_rcs = self.rcs
        if i_rcs is not None:
            if ms[i_rcs] > 1e-9:
                dy[i_rcs] -= float(np.sum(np.abs(M_ctrl_req))) / (self.rcs_arm * G0 * self.rcs_isp)
            else:
                M_ctrl = np.zeros(3)

        # ---- slosh
        F_sl = np.zeros(3)
        M_sl = np.zeros(3)
        F_rest = F_other_B + F_thr + F_vent
        M_rest = M_other_B + M_thr + M_vent + M_ctrl
        I = props.inertia
        wdot = np.linalg.solve(I, M_rest - cross(w, I @ w)) if self._slosh_idx else None
        slosh_amp = 0.0
        for j, i in enumerate(self._slosh_idx):
            tk = self.tanks[i]
            d_y, d_z, v_y, v_z = self.slosh_state(y, j)
            a_x = F_rest[0] / mass
            m_s, om, xs = tk.slosh_params(ms[i], a_x, self.omega_max)
            zeta = tk.damping
            r = np.array([xs, tk.center[1] + d_y, tk.center[2] + d_z]) - cm
            a_pt = F_rest / mass + cross(wdot, r) + cross(w, cross(w, r))
            dd = np.array([d_y, d_z])
            vv = np.array([v_y, v_z])
            k2 = om * om
            nd = float(np.hypot(d_y, d_z))
            acc = -a_pt[1:] - k2 * dd - 2.0 * zeta * om * vv
            wall = WALL * tk.radius
            if nd >= wall - 1e-12:                 # pressed against the wall: no outward acceleration
                u = dd / nd
                out = float(acc @ u)
                if out > 0:
                    acc = acc - out * u
            k = n + 4 * j
            dy[k:k + 2] = vv
            dy[k + 2:k + 4] = acc
            if m_s > 0:
                f = np.array([0.0, *(-m_s * acc)])
                F_sl += f
                M_sl += cross(r, f)
                if ms[i] > 0.02 * tk.capacity:         # free-floating residuals after flameout don't count
                    slosh_amp = max(slosh_amp, nd / tk.radius)

        F_B = F_thr + F_vent + F_sl
        M_B = M_thr + M_vent + M_sl

        # ---- effect states (cheap, deterministic, for the UI)
        if firing and thrust > 0:
            pr = self.exit_pressure / p_amb if p_amb > 1.0 else math.inf
            if ingest > 0.0:
                regime = "sputtering_flameout"
            elif leak_rate > 0:
                regime = "fuel_leak_vent"
            elif not math.isfinite(pr) or pr > 50.0:
                regime = "underexpanded_vacuum"
            elif pr > 1.25:
                regime = "underexpanded"
            elif pr < 0.8:
                regime = "overexpanded"
            else:
                regime = "nominal"
            F_ref = self.thrust_at(self.mdot_rated * max(f for _, f in self.grain), 0.0)
            intensity = min(thrust / F_ref, 1.0) if F_ref > 0 else 0.0
            expansion = min(max(math.sqrt(pr), 0.3), 20.0) if math.isfinite(pr) else 20.0
        else:
            regime = "fuel_leak_vent" if leak_rate > 0 else ("cutoff_meco" if t > 0 else "off")
            intensity, expansion = 0.0, 0.0
        isp = thrust / (mdot_e * G0) if mdot_e > 0 else 0.0
        info = {"exhaust_regime": regime, "plume_intensity": intensity, "plume_expansion_ratio": expansion,
                "throttle": thr, "isp": isp, "mdot_engine": mdot_e, "leak_rate": leak_rate,
                "sputter": sputter, "ingest": ingest, "throttle_limit": limit, "p_exit": self.exit_pressure,
                "pressure_loss": p_amb * self.exit_area if firing else 0.0,
                "firing": bool(firing and thrust > 0), "slosh_amp": slosh_amp,
                "tanks": {tk.name: float(ms[i]) for i, tk in enumerate(self.tanks)},
                "forces": {"vent": F_vent, "slosh": F_sl}, "moments": {"vent": M_vent, "slosh": M_sl},
                "M_ctrl": M_ctrl}
        return F_B, M_B, F_thr, M_thr, dy, thrust, info

    # ---------------------------------------------------------------- construction
    @classmethod
    def from_design(cls, design, params, engine: dict) -> "PropulsionSystem | None":
        spec = design.section("propulsion")
        if not spec:
            return None
        prop = propellant_props(spec.get("propellant", "apcp"))
        kind = prop["type"]
        isp_scale = getattr(params, "isp_scale", 1.0)
        isp_sl = float(spec.get("isp_sl", engine["isp"])) * isp_scale
        ratio = prop["isp_vac"] / prop["isp_sl"]
        isp_vac = float(spec.get("isp_vac", isp_sl / isp_scale * ratio)) * isp_scale
        isp_vac = max(isp_vac, isp_sl)
        F_rated = engine["thrust"] * getattr(params, "thrust_scale", 1.0)      # sea-level rated thrust
        mdot = F_rated / (G0 * isp_sl)
        A_e = mdot * G0 * (isp_vac - isp_sl) / P_SL
        pe_default = 20.0 if ratio > 1.2 else 60.0
        p_e = float(spec.get("exit_pressure_kpa", pe_default)) * 1e3 * getattr(params, "nozzle_exit_pressure_scale", 1.0)
        thr = spec.get("throttle", {}) or {}
        load_scale = getattr(params, "propellant_load_scale", 1.0)
        damp_scale = getattr(params, "slosh_damping_scale", 1.0)
        slosh_default = bool(spec.get("slosh", kind != "solid"))
        tanks = []
        for ts in spec["tanks"]:
            c = design.component(ts["component"])
            role = ts.get("role", "propellant")
            cap = float(design.value(c["mass"], params))
            inert = c["inertia"]
            if role == "oxidizer":
                dens = prop.get("density_ox", 0.0)
                boil = prop.get("boiloff_ox", 0.0)
            elif role == "fuel":
                dens = prop.get("density_fuel", 0.0)
                boil = prop.get("boiloff_fuel", 0.0)
            elif role == "rcs":
                rp = propellant_props((spec.get("rcs") or {}).get("propellant", "hydrazine"))
                dens, boil = rp.get("density", 0.0), 0.0
            else:
                dens = prop.get("density", 0.0)
                boil = prop.get("boiloff", 0.0)
            dens = float(ts.get("density", dens))
            load = cap * float(ts.get("load_fraction", 1.0)) * (load_scale if role != "rcs" else 1.0)
            tkind = "solid" if kind == "solid" and role != "rcs" else "liquid"
            tanks.append(Tank(
                name=c["name"], role=role, kind=tkind, capacity=cap, load=min(load, cap),
                center=np.array(c["position"], float), radius=float(inert["radius"]),
                length=float(inert["length"]), density=dens, bore0=float((spec.get("grain") or {}).get("bore_fraction", 0.3)),
                slosh=bool(ts.get("slosh", slosh_default and role != "rcs")) and tkind == "liquid",  # RCS: diaphragm tank
                damping=float(ts.get("damping", spec.get("slosh_damping", 0.02))) * damp_scale,
                boiloff=float(boil) / 100.0 * cap / 3600.0, stage=int(c.get("stage", 1))))
        tanks.sort(key=lambda t: t.role == "rcs")
        g = spec.get("grain") or {}
        shape = g.get("shape", "neutral")
        grain = GRAIN_SHAPES[shape] if isinstance(shape, str) else tuple(tuple(map(float, p)) for p in shape)
        rcs = spec.get("rcs") or {}
        mr_opt = float(prop.get("mixture_ratio", 0.0))
        mr = float(spec.get("mixture_ratio", mr_opt)) * getattr(params, "mixture_ratio_scale", 1.0)
        res_default = 0.01 if kind == "solid" else 0.005
        upper = []
        for s in spec.get("stages", []) or []:                  # upper stages: vacuum-rated engines
            iv = float(s["isp_vac"]) * isp_scale
            isl = min(float(s.get("isp_sl", s["isp_vac"] / ratio)) * isp_scale, iv)
            md = float(s["thrust"]) * getattr(params, "thrust_scale", 1.0) / (G0 * iv)
            st = s.get("throttle", {}) or {}
            upper.append({"stage": int(s["stage"]), "thrust": float(s["thrust"]), "isp": iv, "mdot_rated": md,
                          "isp_sl": isl, "isp_vac": iv, "exit_area": md * G0 * (iv - isl) / P_SL,
                          "exit_pressure": float(s.get("exit_pressure_kpa", 5.0)) * 1e3,
                          "nozzle": np.array(s["nozzle"], float),
                          "direction": np.array(s.get("direction", [1.0, 0.0, 0.0]), float),
                          "throttle_min": 1.0 if kind == "solid" else float(st.get("min", thr.get("min", 1.0))),
                          "max_q": float(st.get("max_q_kpa", math.inf)) * 1e3,
                          "max_g": float(st.get("max_g", thr.get("max_g", math.inf)))})
        upper.sort(key=lambda e: e["stage"])
        parts = {}
        for c in design.components():
            if "stage" in c:
                parts.setdefault(int(c["stage"]), []).append(c["name"])
        return cls(propellant=prop, tanks=tuple(tanks), mdot_rated=mdot, isp_sl=isp_sl, isp_vac=isp_vac,
                   exit_area=A_e, exit_pressure=p_e, efficiency=float(spec.get("efficiency", 1.0)),
                   mixture_ratio=mr, mixture_opt=mr_opt, k_mr=float(prop.get("k_mr", 0.3)),
                   throttle_min=1.0 if kind == "solid" else float(thr.get("min", 1.0)),
                   max_q=float(thr.get("max_q_kpa", math.inf)) * 1e3, max_g=float(thr.get("max_g", math.inf)),
                   grain=grain, residual_fraction=float(spec.get("residual_fraction", res_default)),
                   sputter_fraction=float(spec.get("sputter_fraction", 0.01)),
                   rcs_isp=float(rcs.get("isp", 220.0)), rcs_arm=float(rcs.get("arm_m", 0.5)),
                   upper=tuple(upper), stage_parts=tuple((k, tuple(v)) for k, v in sorted(parts.items())),
                   stage_delay=float(spec.get("stage_delay_s", 1.0)))

    def with_(self, **kw) -> "PropulsionSystem":
        return replace(self, **kw)


# ------------------------------------------------------------------ events (simulator: ev.apply(dyn, y))

@dataclass(frozen=True)
class LeakEvent:
    """A propellant tank starts leaking: mass leaves at ``rate`` with no thrust, and the jet
    leaving the hole (wall at ``angle_deg`` around the body x axis, 0 = +y) pushes the vehicle."""
    t: float
    tank: str = ""               # "" = first engine feed tank
    rate: float = 2.0            # kg/s
    v_vent: float = 30.0         # m/s
    angle_deg: float = 0.0
    label: str = "fuel leak"

    def apply(self, dyn, y):
        pr = dyn.vehicle.propulsion
        if pr is None:
            return dyn, y, [{"kind": "noop", "part": self.tank or "propellant",
                             "reason": "this design has no propulsion section (lumped propellant)"}]
        name = self.tank or pr.tanks[pr.feed[0]].name
        try:
            tk = pr.tanks[pr.tank_index(name)]
        except KeyError:
            return dyn, y, [{"kind": "noop", "part": name, "reason": "no such tank"}]
        a = math.radians(self.angle_deg)
        n = np.array([0.0, math.cos(a), math.sin(a)])
        point = tk.center + tk.radius * n
        lk = Leak(name, float(self.rate), point, n, float(self.v_vent))
        return replace(dyn, leaks=dyn.leaks + (lk,)), y, [{
            "kind": "leak", "label": self.label, "part": name, "tank": name, "rate": lk.rate, "v_vent": lk.v_vent,
            "vent_force_N": lk.rate * lk.v_vent, "point_B": point, "tank_mass": float(pr.masses(y)[pr.tank_index(name)])}]


@dataclass(frozen=True)
class CutoffEvent:
    """Commanded main-engine cutoff (MECO). Solid motors cannot be shut down."""
    t: float
    label: str = "engine cutoff"

    def apply(self, dyn, y):
        pr = dyn.vehicle.propulsion
        if pr is not None and pr.solid:
            return dyn, y, [{"kind": "noop", "part": "engine", "reason": "a solid motor cannot be shut down"}]
        left = pr.usable(y) if pr is not None else dyn.propellant(y)
        if pr is None:
            new = replace(dyn, throttle=lambda t: 0.0)
        else:
            new = replace(dyn, engine_cutoff=True)
        return new, y, [{"kind": "cutoff", "label": self.label, "part": "engine", "propellant_left": float(left)}]


@dataclass(frozen=True)
class StageSeparationEvent:
    """Stage ``stage`` separates: its components (tanks with their residuals, engine, fins,
    interstage…) are jettisoned and stage+1's engine takes over. The CM jump is carried into the
    position/velocity of the remaining vehicle (as a detachment), so momentum is conserved.
    With physics.separation settings: separation springs give a relative opening speed
    ``dv_mps`` (an equal and opposite impulse; off the CM by ``offset_m`` it also leaves a tip-off
    rate) and the upper stage lights ``ignition_delay_s`` later (IgnitionEvent)."""
    t: float
    stage: int = 1
    dv_mps: float = 0.0
    offset_m: float = 0.0
    ignition_delay_s: float = 0.0
    label: str = "stage separation"

    def apply(self, dyn, y):
        from .separation import Push, jettison
        veh = dyn.vehicle
        pr = veh.propulsion
        if pr is None or pr.stage != self.stage or pr.next_stage() is None:
            return dyn, y, [{"kind": "noop", "part": f"stage {self.stage}", "reason": "no such stage to separate"}]
        new_pr, eng = pr.next_stage()
        names = pr.parts_of_stage(self.stage)
        ms = pr.masses(y)
        left = float(sum(ms[pr.tank_index(n)] - pr.residual(pr.tank_index(n))
                         for n in names if n in {t.name for t in pr.tanks}))
        load = float(sum(pr.tanks[pr.tank_index(n)].capacity
                         for n in names if n in {t.name for t in pr.tanks})) or 1.0
        firing = dyn.engine_on(self.t, y)
        engine = replace(veh.engine, thrust=eng["thrust"], isp=eng["isp"], nozzle=eng["nozzle"],
                         direction=eng["direction"])
        push = Push(1.0, (-1.0, 0.0, 0.0), None if self.offset_m == 0 else (0.0, self.offset_m, 0.0),
                    self.dv_mps, f"stage {self.stage}", point_from_cm=True)
        new, y, entries = jettison(dyn, y, names, [push], kind="stage", label=self.label,
                                   vehicle_update=lambda v: replace(v, engine=engine, propulsion=new_pr))
        e = entries[0]
        if e["kind"] == "noop":
            return dyn, y, entries
        new = replace(new, engine_cutoff=False, ignition_hold=self.ignition_delay_s > 0,
                      leaks=tuple(lk for lk in dyn.leaks if lk.tank not in names))
        e.update(kind="staging", part=f"stage {self.stage}", stage=self.stage, next_stage=self.stage + 1,
                 parts=list(names), propellant_jettisoned=max(left, 0.0),
                 propellant_jettisoned_frac=max(left, 0.0) / load, firing_at_sep=bool(firing))
        return new, y, entries


# ------------------------------------------------------------------ per-step monitor

class PropulsionMonitor:
    """Logs exhaust-regime transitions, flameout, throttle-downs and slosh peaks, and keeps
    the propulsion summary that diagnostics read (``SimResult.propulsion``)."""
    key = "propulsion"
    terminated = False

    def __init__(self, system: PropulsionSystem):
        self.sys = system
        self.regime = None
        self.timeline = []                      # [(t, regime)]
        self.ignition_t = None
        self.flameout = None                    # {t, cause, tanks}
        self.cutoff_t = None
        self.firing = False
        self.limit = None
        self.throttle_min_seen = 1.0
        self.throttle_down = []                 # [{t, reason, until}]
        self.leaked = 0.0
        self.pressure_impulse = 0.0             # ∫ p_a A_e dt  [N·s]
        self.pressure_dv = 0.0                  # ∫ p_a A_e / m dt [m/s]
        self.ideal_dv = 0.0                     # ∫ F_vac / m dt
        self.impulse = 0.0
        self.isp_first = None
        self.isp_last = None
        self.max_slosh = 0.0
        self.max_slosh_torque = 0.0
        self.slosh_peak_t = None
        self.max_cg_lateral = 0.0
        self.cg_x = [math.inf, -math.inf]
        self.sputter_s = 0.0
        self.burn_s = 0.0
        self.p_amb_int = 0.0                    # ∫ p_a dt while firing (→ best exit pressure)
        self.max_rate = 0.0                     # peak |ω| while firing [rad/s]
        self.stages = []                        # [{stage, ignition_t, burnout_t, separation_t}]
        self._last = None

    def on_events(self, sim, entries, y):
        for e in entries:
            if e["kind"] == "cutoff":
                self.cutoff_t = e["t"]
            elif e["kind"] == "staging":
                for s in self.stages:
                    if s["stage"] == e["stage"]:
                        s["separation_t"] = e["t"]
                self.sys = sim.dyn.vehicle.propulsion

    def after_step(self, sim, t0, y0, t1, y1):
        _, d = sim.dyn.evaluate(t1, y1)
        info = d["propulsion"]
        dt = t1 - t0
        m = float(y1[13])
        if info["firing"]:
            if self.ignition_t is None:
                self.ignition_t = t0
            st = sim.dyn.vehicle.propulsion.stage
            if not self.stages or self.stages[-1]["stage"] != st:
                self.stages.append({"stage": st, "ignition_t": float(t0), "burnout_t": None, "separation_t": None})
            self.throttle_min_seen = min(self.throttle_min_seen, info["throttle"])
            self.pressure_impulse += info["pressure_loss"] * dt
            self.pressure_dv += info["pressure_loss"] / m * dt
            self.ideal_dv += (d["thrust"] + info["pressure_loss"]) / m * dt
            self.impulse += d["thrust"] * dt
            if self.isp_first is None:
                self.isp_first = info["isp"]
            self.isp_last = info["isp"]
            if info["ingest"] > 0:
                self.sputter_s += dt
            self.burn_s += dt
            self.p_amb_int += d["p_amb"] * dt
            self.max_rate = max(self.max_rate, float(np.linalg.norm(y1[10:13])))
        self.leaked += info["leak_rate"] * dt
        if info["firing"]:                       # coasting liquid is unsettled: the spring model and the
            if info["slosh_amp"] > self.max_slosh:   # disturbance metric only mean something under thrust
                self.max_slosh = info["slosh_amp"]
            tq = float(np.linalg.norm(info["moments"]["slosh"]))
            if tq > self.max_slosh_torque:
                self.max_slosh_torque, self.slosh_peak_t = tq, float(t1)
        cm = d["cm"]
        self.max_cg_lateral = max(self.max_cg_lateral, float(math.hypot(cm[1], cm[2])))
        self.cg_x = [min(self.cg_x[0], float(cm[0])), max(self.cg_x[1], float(cm[0]))]
        lim = info["throttle_limit"] if info["firing"] else None
        if lim != self.limit:
            if lim is not None:
                ent = {"kind": "throttle", "t": float(t1), "reason": lim, "throttle": info["throttle"],
                       "q_kpa": d["q_dyn"] / 1e3}
                self.throttle_down.append({"t": float(t1), "reason": lim, "until": None,
                                           "min_throttle": info["throttle"]})
                sim.log.append(ent)
            elif self.throttle_down:
                self.throttle_down[-1]["until"] = float(t1)
            self.limit = lim
        elif lim is not None and self.throttle_down:
            td = self.throttle_down[-1]
            td["min_throttle"] = min(td["min_throttle"], info["throttle"])
        pr = sim.dyn.vehicle.propulsion
        if self.firing and not info["firing"] and self.stages and self.stages[-1]["burnout_t"] is None:
            self.stages[-1]["burnout_t"] = float(t1)
        if (self.firing and not info["firing"] and pr.stage < pr.n_stages and not sim.dyn.engine_cutoff
                and not pr.feeding(pr.masses(y1))):
            ms = pr.masses(y1)                  # burnout of a lower stage: separate, the next one lights
            sim.log.append({"kind": "flameout", "t": float(t1), "stage": pr.stage,
                            "empty": [tk.name for i, tk in enumerate(pr.tanks) if i in pr.feed
                                      and ms[i] <= pr.residual(i) + 1e-6],
                            "tanks": {tk.name: float(ms[i]) for i, tk in enumerate(pr.tanks) if i in pr.feed}})
            sep = sim.monitor("separation")
            if sep is not None:                  # springs, ignition delay, sequencer timing (physics.separation)
                from .separation import stage_separation_event
                sim.schedule(stage_separation_event(sep.cfg, float(t1) + pr.stage_delay + sep.cfg.stage_extra_delay,
                                                    pr.stage))
            else:
                sim.schedule(StageSeparationEvent(float(t1) + pr.stage_delay, pr.stage))
        elif self.firing and not info["firing"] and self.flameout is None and not sim.dyn.ignition_hold:
            self.sys = pr
            ms = self.sys.masses(y1)
            cause = "cutoff" if sim.dyn.engine_cutoff else (
                "depletion" if not self.sys.feeding(ms) else "throttle")
            self.flameout = {"t": float(t1), "cause": cause,
                             "tanks": {tk.name: float(ms[i]) for i, tk in enumerate(self.sys.tanks)}}
            if cause == "depletion":
                empty = [tk.name for i, tk in enumerate(self.sys.tanks) if i in self.sys.feed
                         and ms[i] <= self.sys.residual(i) + 1e-6]
                sim.log.append({"kind": "flameout", "t": float(t1), "empty": empty, "tanks": self.flameout["tanks"]})
        self.firing = info["firing"]
        if info["exhaust_regime"] != self.regime:
            self.timeline.append((float(t1), info["exhaust_regime"]))
            if self.regime is not None:
                sim.log.append({"kind": "exhaust", "t": float(t1), "regime": info["exhaust_regime"],
                                "from": self.regime})
            self.regime = info["exhaust_regime"]
        self._last = (float(t1), self.sys.masses(y1).copy())

    def summary(self) -> dict:
        ms = self._last[1] if self._last is not None else np.array([t.load for t in self.sys.tanks])
        tanks = {tk.name: {"role": tk.role, "load": tk.load, "capacity": tk.capacity, "left": float(ms[i]),
                           "residual": self.sys.residual(i)} for i, tk in enumerate(self.sys.tanks)}
        burn = None
        if self.ignition_t is not None:
            end = self.flameout["t"] if self.flameout else (self._last[0] if self._last else None)
            burn = None if end is None else end - self.ignition_t
        return {"propellant": self.sys.propellant.get("name"), "type": self.sys.kind,
                "isp_sl": self.sys.isp_sl, "isp_vac": self.sys.isp_vac, "exit_pressure_kpa": self.sys.exit_pressure / 1e3,
                "mixture_ratio": self.sys.mixture_ratio, "mixture_opt": self.sys.mixture_opt, "eta": self.sys.eta(),
                "ignition_t": self.ignition_t, "burn_time": burn, "flameout": self.flameout, "cutoff_t": self.cutoff_t,
                "still_firing": self.firing, "tanks": tanks, "leaked_kg": self.leaked,
                "total_impulse": self.impulse, "pressure_loss_impulse": self.pressure_impulse,
                "pressure_loss_dv": self.pressure_dv, "ideal_dv": self.ideal_dv,
                "isp_liftoff": self.isp_first, "isp_last": self.isp_last,
                "throttle_min": self.throttle_min_seen, "throttle_down": self.throttle_down,
                "sputter_s": self.sputter_s, "max_slosh_amp": self.max_slosh,
                "max_slosh_torque": self.max_slosh_torque, "slosh_peak_t": self.slosh_peak_t,
                "max_cg_lateral_m": self.max_cg_lateral, "max_rate_burn": self.max_rate,
                "p_amb_mean_kpa": self.p_amb_int / self.burn_s / 1e3 if self.burn_s > 0 else None,
                "cg_travel_m": (self.cg_x[1] - self.cg_x[0]) if math.isfinite(self.cg_x[0]) else 0.0,
                "stages": self.stages, "n_stages": self.sys.n_stages,
                "timeline": self.timeline}
