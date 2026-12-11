"""Lumped-parameter (nodal) spacecraft thermal model and structural expansion.

Node energy balance (i = 1..n):
    C_i dT_i/dt = α_i S A_sun,i ν                      direct sun (ν = illumination)
                + α_i a S F_e,i A_rad,i max(0, r̂·ŝ)      Earth albedo
                + ε_i q_IR F_e,i A_rad,i                 Earth IR
                − ε_i σ A_rad,i T_i⁴                     radiation to space
                − Σ_j G_ij (T_i − T_j)                   conduction / linearised MLI
                + Q_int,i + P_heater,i(T_i)              dissipation + thermostat heater
Heater: P = clip(K_h (T_set − T), 0, P_max)  (proportional thermostat).

Expansion of the metering truss (length L, CTE α_L):
    despace  Δd = α_L L (T̄_bench − T_ref)
    tilt     θ  = α_L L (T_a − T_b) / D_truss          (thermal bending across the truss)
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .environment import ALBEDO, EARTH_IR, SOLAR_FLUX

SIGMA_SB = 5.670374419e-8
TRUSS_L = 4.9       # m, primary–secondary separation (HST metering truss)
TRUSS_D = 2.9       # m, truss diameter


@dataclass(frozen=True)
class ThermalNode:
    name: str
    capacitance: float           # J/K
    alpha: float = 0.0
    eps: float = 0.0
    area_sun: float = 0.0        # m², projected toward the Sun
    area_rad: float = 0.0        # m², radiating to space
    f_earth: float = 0.0         # Earth view factor
    q_int: float = 0.0           # W
    heater_max: float = 0.0      # W
    setpoint: float = 0.0        # K


class ThermalNetwork:
    def __init__(self, nodes, conductances: dict, heater_gain: float = 200.0, *, solar_flux: float = SOLAR_FLUX,
                 albedo: float = ALBEDO, earth_ir: float = EARTH_IR):
        self.nodes = tuple(nodes)
        self.names = [n.name for n in self.nodes]
        n = len(self.nodes)
        idx = {name: i for i, name in enumerate(self.names)}
        L = np.zeros((n, n))
        for (a, b), g in conductances.items():
            i, j = idx[a], idx[b]
            L[i, i] += g
            L[j, j] += g
            L[i, j] -= g
            L[j, i] -= g
        self.L = L
        arr = lambda k: np.array([getattr(x, k) for x in self.nodes], float)
        self.C, self.alpha, self.eps = arr("capacitance"), arr("alpha"), arr("eps")
        self.a_sun, self.a_rad, self.f_e = arr("area_sun"), arr("area_rad"), arr("f_earth")
        self.q_int, self.h_max, self.t_set = arr("q_int"), arr("heater_max"), arr("setpoint")
        self.gain = heater_gain
        self._rad = self.eps * SIGMA_SB * self.a_rad
        self.solar_flux, self.albedo = solar_flux, albedo         # environment (space weather)
        self._ir = self.eps * earth_ir * self.f_e * self.a_rad

    def index(self, name):
        return self.names.index(name)

    def heaters(self, T):
        return np.clip(self.gain * (self.t_set - T), 0.0, self.h_max)

    def heat_flow(self, T, illum: float, cos_es: float):
        """Return (net heat into each node [W], heater power [W] per node)."""
        ph = self.heaters(T)
        S = self.solar_flux
        q = (self.alpha * S * self.a_sun * illum
             + self.alpha * self.albedo * S * self.f_e * self.a_rad * max(cos_es, 0.0)
             + self._ir - self._rad * T**4 - self.L @ T + self.q_int + ph)
        return q, ph

    def rates(self, T, illum, cos_es):
        q, ph = self.heat_flow(T, illum, cos_es)
        return q / self.C, ph

    def steady_state(self, illum: float, cos_es: float, T0=None, iters=60):
        """Newton solve of the energy balance for orbit-averaged inputs (fast cyclic
        start: avoids integrating ~day-long transients)."""
        T = np.full(len(self.nodes), 280.0) if T0 is None else np.array(T0, float)
        q, _ = self.heat_flow(T, illum, cos_es)
        for _ in range(iters):
            active = (self.gain * (self.t_set - T) > 0) & (self.gain * (self.t_set - T) < self.h_max)
            J = -np.diag(4.0 * self._rad * T**3 + self.gain * active) - self.L
            dT = np.clip(np.linalg.solve(J, -q), -50, 50)
            # backtracking line search: the thermostat is piecewise linear, so a full
            # Newton step can jump across its kinks and oscillate
            step, norm0 = 1.0, float(np.linalg.norm(q))
            while True:
                T_new = T + step * dT
                q_new, _ = self.heat_flow(T_new, illum, cos_es)
                if float(np.linalg.norm(q_new)) < norm0 or step < 1e-4:
                    break
                step *= 0.5
            T, q = T_new, q_new
            if float(np.linalg.norm(q)) < 1e-8:
                break
        return T


def hst_network(d) -> ThermalNetwork:
    """4-node HST-like network: sun/anti-sun halves of the light-shield shell and
    the two halves of the optical bench (metering truss) inside MLI."""
    shell = dict(capacitance=2.0e5, eps=d.shell_eps, area_rad=15.0, f_earth=0.25)
    bench = dict(capacitance=1.0e5, q_int=d.instrument_dissipation_w, heater_max=d.heater_max_w,
                 setpoint=d.bench_setpoint)
    nodes = [ThermalNode("shell_sun", alpha=d.shell_alpha, area_sun=12.0, **shell),
             ThermalNode("shell_anti", alpha=d.shell_alpha, **shell),
             ThermalNode("bench_sun", **bench),
             ThermalNode("bench_anti", **bench)]
    g = {("shell_sun", "bench_sun"): d.mli_conductance, ("shell_anti", "bench_anti"): d.mli_conductance,
         ("bench_sun", "bench_anti"): d.bench_conductance, ("shell_sun", "shell_anti"): 5.0}
    return ThermalNetwork(nodes, g, heater_gain=d.heater_gain, solar_flux=SOLAR_FLUX * d.solar_flux_scale,
                          albedo=d.albedo, earth_ir=d.earth_ir_wm2)


def despace(T_bench_mean, T_ref, cte, length=TRUSS_L):
    return cte * length * (T_bench_mean - T_ref)


def truss_tilt(T_a, T_b, cte, length=TRUSS_L, diameter=TRUSS_D):
    return cte * length * (T_a - T_b) / diameter
