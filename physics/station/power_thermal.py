"""Eclipse, electrical power and 3-node station thermal balance.

Illumination ν(t): cylindrical Earth shadow (smoothed), from physics.satellite.environment.
Array power:  P = S η cosθ ν Σ_k A_k (1 − d_k)   over attached wings, d_k = damage fraction.
Battery (physics.satellite.power): η_c on charge, 1/η_d on discharge, unmet load integrated.
Thermal network (physics.satellite.thermal.ThermalNetwork), nodes:
    shell     external MLI/structure: sun, albedo, Earth IR, radiation, leak to cabin
    cabin     pressurised volume: all electrical load dissipates here (+ thermostat heater)
    radiator  pumped loop G_loop (T_cabin − T_rad); radiates ε σ A_rad T⁴ (A_rad ∝ radiators left)
"""
from __future__ import annotations

from ..satellite.environment import SOLAR_FLUX, illumination, sun_vector  # noqa: F401
from ..satellite.power import battery_rates  # noqa: F401
from ..satellite.thermal import ThermalNetwork, ThermalNode

NODES = ("shell", "cabin", "radiator")


def array_power(design, illum, wings: dict):
    """wings: name → damage fraction for the wings still attached."""
    area = sum(design.array_area * (1.0 - d) for d in wings.values())
    return (SOLAR_FLUX * design.solar_flux_scale * design.array_eff * (1.0 - design.array_degradation)
            * design.array_cos * illum * area)


def station_network(design, n_radiators: int, radiator_damage: float = 0.0) -> ThermalNetwork:
    a_rad = max(n_radiators * design.radiator_area * (1.0 - radiator_damage), 1e-3)
    nodes = [
        ThermalNode("shell", 4.0e6, alpha=0.30, eps=0.80, area_sun=160.0, area_rad=650.0, f_earth=0.30),
        ThermalNode("cabin", 2.0e7, q_int=design.base_load_w, heater_max=design.cabin_heater_max_w,
                    setpoint=design.cabin_setpoint),
        ThermalNode("radiator", max(n_radiators, 0.05) * 1.2e6, alpha=design.radiator_alpha,
                    eps=design.radiator_eps, area_sun=0.1 * a_rad, area_rad=a_rad, f_earth=0.35),
    ]
    G = {("shell", "cabin"): 120.0, ("cabin", "radiator"): design.loop_conductance * (n_radiators > 0)}
    return ThermalNetwork(nodes, G, heater_gain=3000.0, solar_flux=SOLAR_FLUX * design.solar_flux_scale)
