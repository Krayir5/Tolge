"""Electrical power: solar array generation and battery energy balance.

    P_gen = S A_array η cosθ ν
    net = P_gen − P_load
    dE/dt = η_c net            (charging, E < E_cap)
          = net / η_d          (discharging, E > 0)
    unmet load accumulates when the battery is empty.
"""
from __future__ import annotations

from .environment import SOLAR_FLUX

ETA_CHARGE = 0.90
ETA_DISCHARGE = 0.95


def array_power(illum, area, eff, cos_inc, flux: float = SOLAR_FLUX):
    return flux * area * eff * cos_inc * illum


def battery_rates(E, E_cap, p_gen, p_load):
    """Return (dE/dt [W], unmet power [W])."""
    net = p_gen - p_load
    if net >= 0.0:
        return (ETA_CHARGE * net if E < E_cap else 0.0), 0.0
    if E > 0.0:
        return net / ETA_DISCHARGE, 0.0
    return 0.0, -net
