"""Player-triggered bird strike: where the bird hits and how bad it was.

Only the player starts one (the "Kuş çarpması" button → scenario.BirdStrike); nothing is
automatic, so nominal runs and existing results are unchanged. The impulse and the joint fracture
check are physics.impact's (bird at rest in the moving air, struck by the vehicle). This module
adds the zone of the hit and a short diagnosis on the impact log entry:

    zone    nose (nose tip) | body (forward shoulder) | fin (a fin's leading edge) | engine (aft skirt)
    energy  E = ½ m v_rel²  [kJ]
    severity CRIT: the struck joint failed, or E ≥ CRIT_KJ (a certification-class hit); else WARN
    cause   one line: height, bird mass, relative speed, energy, zone

A hit on the nose, body or engine bay strikes the core structure (the impulse kicks the vehicle);
a fin hit may tear that fin off.
"""
from __future__ import annotations

import numpy as np

from .constants import OMEGA_EARTH, R_EARTH

ZONES = ("nose", "body", "fin", "engine")
CRIT_KJ = 25.0          # ≈ 1.8 kg bird at 165 m/s (the certification case)
_OMEGA = np.array([0.0, 0.0, OMEGA_EARTH])


def core_part(design) -> str:
    """The structure a nose / body / engine hit loads: the design's core component."""
    if design is None:
        return "core"
    names = design.names("core")
    if names:
        return names[0]
    others = [c["name"] for c in design.doc.get("components", []) if c.get("type") not in ("fin", "propellant")]
    return others[0] if others else "core"


def resolve_zone(design, zone: str, part: str):
    """(zone, part) for a strike: an empty zone follows the part (fin → fin, else nose, as before);
    a nose / body / engine zone on a fin part moves to the core; a fin zone on a non-fin part takes
    the first fin."""
    fins = list(design.names("fin")) if design is not None else []
    if not zone:
        zone = "fin" if part in fins else "nose"
    if zone not in ZONES:
        raise ValueError(f"bird strike zone must be one of {', '.join(ZONES)} (got {zone!r})")
    if zone == "fin":
        if part not in fins:
            if not fins:
                return "body", core_part(design)
            part = fins[0]
    else:
        names = {c["name"] for c in design.doc.get("components", [])} if design is not None else set()
        if part in fins or part not in names:          # a fin, or no / unknown part: the core structure
            part = core_part(design)
    return zone, part


def zone_point(design, zone: str, part: str):
    """Contact point and outward normal (body frame, +x nose) of a zone."""
    geo = design.section("geometry") if design is not None else {}
    nose_x = float(geo.get("nose_x", 1.0))
    length = float(geo.get("length", 2.0 * nose_x))
    if zone == "fin" and design is not None and part in design.names("fin"):
        c = design.component(part)
        return np.array(c["position"], float) + [0.5 * c["fin"]["chord"], 0.0, 0.0], np.array([1.0, 0.0, 0.0])
    x = {"nose": nose_x, "body": nose_x - 0.25 * length, "engine": nose_x - 0.92 * length}.get(zone, nose_x)
    return np.array([x, 0.0, 0.0]), np.array([1.0, 0.0, 0.0])


def annotate(entry: dict, ev, dyn, y) -> dict:
    """Add zone, height, relative speed, energy, severity and cause to a bird impact log entry.
    y: the state just before the hit."""
    v_air = np.cross(_OMEGA, y[0:3]) if dyn.earth_rotation else np.zeros(3)
    v_rel = float(np.linalg.norm(y[3:6] - v_air))
    alt = float(np.linalg.norm(y[0:3]) - R_EARTH)
    frac = entry.get("fracture")
    fractured = bool(frac is not None and frac.fractured)
    energy = 0.5 * ev.impactor_mass * v_rel * v_rel / 1e3
    zone = ev.zone or "nose"
    entry.update(zone=zone, alt_m=alt, rel_speed=v_rel, energy_kJ=float(energy), bird_mass=float(ev.impactor_mass),
                 severity="CRIT" if fractured or energy >= CRIT_KJ else "WARN",
                 cause=(f"bird strike at {alt:.0f} m: {ev.impactor_mass:.1f} kg bird, {v_rel:.0f} m/s relative, "
                        f"{energy:.1f} kJ on the {zone}" + (f" ({ev.part} joint failed)" if fractured else "")))
    return entry
