"""Atmospheric-layer view of a flight: where the vehicle was, what the air did there, and which
layer-specific mechanism fits a deviation.

Per layer (physics.atmosphere.LAYERS) from the telemetry series: time spent, peak dynamic pressure,
peak stagnation heat flux and heat load, drag Δv, the flow regimes met (Knudsen number). A deviation's
onset is placed in its layer, and the mechanisms that can act there are named:

    troposphere   weather: wind, shear, gusts, rain, icing (diagnostics.weather judges them)
    stratosphere  max-q aerodynamic loads, jet-stream / shear winds, transonic–supersonic aero
    mesosphere    aerodynamic heating peak, fading fin/aero authority, slip flow
    thermosphere  rarefied (transitional / free-molecular) drag and heating; drag set by solar activity
    exosphere     collisionless: aerodynamic forces ≈ 0 — aero causes are ruled out

With a solar-activity off-reference run (F10.7 / Ap), the same scenario is re-flown at the reference
sun (budget permitting) to measure what the thermosphere's density change did.
"""
from __future__ import annotations

import time
from dataclasses import dataclass, field, replace

import numpy as np

from physics import atmosphere

MECHANISMS = {
    "troposphere": "weather (wind, shear, gusts, rain, icing) and low-speed / transonic aerodynamics",
    "stratosphere": "max-q aerodynamic loads, jet-stream and shear winds, transonic–supersonic aerodynamics",
    "mesosphere": "aerodynamic heating near its peak, fading aerodynamic authority, slip flow",
    "thermosphere": "rarefied (transitional / free-molecular) drag and heating; density set by solar activity",
    "exosphere": "none aerodynamic: the air is collisionless (drag ≈ 0), so gravity, propulsion or "
                 "separation events must explain it",
}
AERO_TERMS = {"aero", "weather", "recovery"}
HEAT_REPORT_KW = 1.0          # kW/m²: below this the heating is not worth a line


def _trapz(y, x):
    return float(np.sum(0.5 * (y[1:] + y[:-1]) * np.diff(x))) if len(x) > 1 else 0.0


def layer_exposure(tel: dict, times) -> dict:
    """Per-layer summary of one flight's telemetry series (physics.telemetry.series)."""
    times = np.asarray(times, float)
    lay = np.asarray(tel["layer"], int)
    out = {}
    for k, name in enumerate(atmosphere.LAYERS):
        m = lay == k
        if not m.any():
            continue
        idx = np.flatnonzero(m)
        w = m.astype(float)
        kn = tel["kn"][m]
        out[name] = {
            "time_s": _trapz(w, times),
            "t_first": float(times[idx[0]]), "t_last": float(times[idx[-1]]),
            "alt_km": [max(float(tel["alt"][m].min() / 1e3), 0.0), float(tel["alt"][m].max() / 1e3)],
            "max_q_kpa": float(tel["q_dyn"][m].max() / 1e3),
            "max_heat_kw_m2": float(tel["heat_flux"][m].max() / 1e3),
            "heat_load_mj_m2": _trapz(tel["heat_flux"] * w, times) / 1e6,
            "drag_dv_mps": _trapz(tel["drag_accel"] * w, times),
            "max_mach": float(tel["mach"][m].max()),
            "regimes": sorted({atmosphere.flow_regime(x) for x in kn}, key=_REGIMES.index),
        }
    return out


_REGIMES = ["continuum", "slip", "transitional", "free molecular"]


@dataclass
class AtmosphereReport:
    layers: dict                            # actual flight: layer -> exposure
    nominal_layers: dict
    onset_layer: str | None = None
    mechanism: str | None = None
    notes: list = field(default_factory=list)
    solar: dict | None = None               # counterfactual at the reference sun
    t_inf: float = atmosphere.T_INF_REF

    def peak(self, key):
        if not self.layers:
            return None, 0.0
        name = max(self.layers, key=lambda k: self.layers[k][key])
        return name, self.layers[name][key]

    def text(self):
        L = ["ATMOSPHERE LAYERS: " + "; ".join(
            f"{k} {v['time_s']:.0f} s ({v['alt_km'][0]:.0f}–{v['alt_km'][1]:.0f} km, "
            f"q≤{v['max_q_kpa']:.1f} kPa, {'/'.join(v['regimes'])})" for k, v in self.layers.items())]
        lq, q = self.peak("max_q_kpa")
        lh, h = self.peak("max_heat_kw_m2")
        if lq:
            L.append(f"  max-q {q:.1f} kPa in the {lq}; peak heating {h:.0f} kW/m² in the {lh} "
                     f"(heat load {sum(v['heat_load_mj_m2'] for v in self.layers.values()):.1f} MJ/m²).")
        if self.onset_layer:
            L.append(f"  deviation onset in the {self.onset_layer}: {self.mechanism}.")
        L += [f"  {n}" for n in self.notes]
        if self.solar:
            s = self.solar
            L.append(f"  solar activity: T∞ {self.t_inf:.0f} K (reference {atmosphere.T_INF_REF:.0f} K) → thermosphere "
                     f"drag Δv {s['drag_dv_mps']:.2f} m/s vs {s['drag_dv_ref_mps']:.2f} m/s at the reference sun"
                     + (f"; orbit perigee {s['perigee_km']:.1f} km vs {s['perigee_ref_km']:.1f} km"
                        if s.get("perigee_ref_km") is not None else "")
                     + (f"; satellite orbit lifetime {s['lifetime_days']:.0f} d vs {s['lifetime_ref_days']:.0f} d"
                        if s.get("lifetime_ref_days") is not None else "") + ".")
        return "\n".join(L)

    def to_dict(self):
        return {"layers": self.layers, "nominal_layers": self.nominal_layers, "onset_layer": self.onset_layer,
                "mechanism": self.mechanism, "notes": self.notes, "solar": self.solar, "t_inf": self.t_inf,
                "text": self.text()}


def onset_layer(tel, times, onset_t) -> str | None:
    if onset_t is None:
        return None
    i = min(int(np.searchsorted(times, onset_t)), len(times) - 1)
    return atmosphere.LAYERS[int(tel["layer"][i])]


def assess(res, onset_t, terms: dict | None, t_inf: float = atmosphere.T_INF_REF,
           weather_active: bool = False) -> AtmosphereReport:
    """Layer exposure of both flights and the layer-specific reading of the onset."""
    rep = AtmosphereReport(layer_exposure(res.actual_tel, res.times), layer_exposure(res.nominal_tel, res.times),
                           t_inf=t_inf)
    layer = onset_layer(res.actual_tel, res.times, onset_t)
    if layer is None:
        return rep
    rep.onset_layer, rep.mechanism = layer, MECHANISMS[layer]
    if layer == "troposphere" and not weather_active:
        rep.mechanism = "low-speed / transonic aerodynamics, liftoff and engine effects (calm air: weather ruled out)"
    tr = (terms or {}).get("dominant_translational")
    ro = (terms or {}).get("dominant_rotational")
    if layer == "exosphere" and (tr in AERO_TERMS or ro in AERO_TERMS):
        rep.notes.append(f"the dominant term is aerodynamic ({tr or ro}) yet the onset is in the exosphere: "
                         "it was set up lower down and only crossed the detection threshold here.")
    a, n = rep.layers.get(layer, {}), rep.nominal_layers.get(layer, {})
    if a and n:
        if a["max_heat_kw_m2"] > HEAT_REPORT_KW and a["max_heat_kw_m2"] > 1.2 * n["max_heat_kw_m2"]:
            rep.notes.append(f"heating in the {layer} {a['max_heat_kw_m2']:.0f} kW/m² vs nominal "
                             f"{n['max_heat_kw_m2']:.0f} kW/m².")
        if n["max_q_kpa"] > 0.1 and a["max_q_kpa"] > 1.2 * n["max_q_kpa"]:
            rep.notes.append(f"dynamic pressure in the {layer} {a['max_q_kpa']:.1f} kPa vs nominal "
                             f"{n['max_q_kpa']:.1f} kPa.")
        if a["drag_dv_mps"] > 1.0 and abs(a["drag_dv_mps"] - n["drag_dv_mps"]) > 0.2 * max(n["drag_dv_mps"], 1.0):
            rep.notes.append(f"drag loss in the {layer} {a['drag_dv_mps']:.1f} m/s vs nominal {n['drag_dv_mps']:.1f} m/s.")
    return rep


def solar_counterfactual(scenario, actual, rep: AtmosphereReport, budget_s: float = 20.0):
    """Re-fly at the reference sun when the run's solar activity differs and it reached the thermosphere."""
    p = scenario.params
    if rep.t_inf == atmosphere.T_INF_REF or "thermosphere" not in rep.layers:
        return None
    t0 = time.perf_counter()
    ref = replace(scenario, params=p.with_(solar_f107=150.0, geomag_ap=15.0))
    try:
        r = ref.run()
    except Exception:                       # noqa: BLE001 — a failed re-run leaves the report without it
        return None
    if time.perf_counter() - t0 > budget_s:
        return None

    def thermo_drag(result):
        from physics.telemetry import sample_states, series
        ts = np.arange(result.t[0], result.t[-1], 1.0)
        tel = series(ts, sample_states(result, ts), result.dynamics_at)
        m = tel["layer"] >= atmosphere.LAYERS.index("thermosphere")
        return _trapz(tel["drag_accel"] * m, ts)

    out = {"drag_dv_mps": thermo_drag(actual), "drag_dv_ref_mps": thermo_drag(r),
           "f107": p.solar_f107, "ap": p.geomag_ap}
    ha, hr = (actual.separation or {}).get("handoff") or {}, (r.separation or {}).get("handoff") or {}
    if ha.get("lifetime_days") is not None and hr.get("lifetime_days") is not None:
        out.update(lifetime_days=ha["lifetime_days"], lifetime_ref_days=hr["lifetime_days"])
    if actual.orbit and r.orbit:
        out.update(perigee_km=actual.orbit["perigee_km"], perigee_ref_km=r.orbit["perigee_km"],
                   apogee_km=actual.orbit["apogee_km"], apogee_ref_km=r.orbit["apogee_km"])
    rep.solar = out
    return out
