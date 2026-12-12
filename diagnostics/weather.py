"""Weather vs design margin.

A weather-driven failure has two very different readings:

* **external weather severity** — the encountered conditions were outside the
  design's declared envelope (``environment.weather_limits`` /
  ``space_weather_limits`` in the design file, defaults in physics.environment):
  the vehicle was flown in weather it was never meant for (a launch-commit /
  operations issue, not a design fault);
* **design margin** — the conditions were inside the envelope, yet they caused
  the failure: the design does not meet its own environmental requirement.

Both need the counterfactual "would it have happened in calm / quiet conditions?":
the same scenario (same events, parameters and launch rail) is re-flown with the
weather replaced by calm air (rockets) or the space environment reset to the
reference (satellite, station). Effects that disappear are weather-driven; the
envelope check then decides which reading applies.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field

import numpy as np

from physics.constants import R_EARTH
from physics.environment import SPACE_WEATHER_LIMITS, WEATHER_LIMITS, exceedances


_NAMES = {"max_wind_mps": "wind", "max_gust_mps": "gust", "max_shear_mps_per_km": "wind shear", "max_rain_mmh": "rain",
          "icing": "icing", "delta_T_K": "ΔT", "density_scale": "density", "ap": "Ap", "f107": "F10.7",
          "array_degradation": "array degradation", "flux_scale": "solar flux"}


def _fmt_exc(e):
    lim = e["limit"]
    lim = f"{lim[0]:g}–{lim[1]:g}" if isinstance(lim, list) else f"{lim:g}"
    name = _NAMES.get(e["quantity"], e["quantity"])
    return f"{name} {e['value']:.3g}{(' ' + e['unit']) if e['unit'] else ''} (envelope {lim})"


def verdict(exc: list, harmful: bool, what: str = "weather") -> dict:
    """Classification of a weather-driven effect against the design envelope."""
    if not harmful:
        return {"kind": "tolerated", "domain": f"{what} tolerated",
                "summary": f"the {what} changed the run but the design tolerated it"
                           + (f" (although outside its envelope: {'; '.join(_fmt_exc(e) for e in exc)})" if exc else ".")}
    if exc:
        worst = max(exc, key=lambda e: e.get("ratio", 1.0))
        return {"kind": "weather", "domain": f"external {what} severity",
                "exceedances": exc, "worst": worst["quantity"],
                "summary": f"external {what} beyond the design envelope: {'; '.join(_fmt_exc(e) for e in exc)}. "
                           f"Not a design fault — the vehicle was flown outside its {what} limits."}
    return {"kind": "design_margin", "domain": "design margin",
            "summary": f"the {what} stayed inside the design envelope, yet it caused the failure: "
                       f"the design lacks margin for its own {what} requirement."}


# =============================================================== rockets

@dataclass
class WeatherReport:
    weather: str
    label: str
    exposure: dict
    exceedances: list
    effects: list                 # [{effect, actual, calm, harmful}]
    verdict: dict
    recommendations: list = field(default_factory=list)
    elapsed_s: float = 0.0

    @property
    def harmful(self):
        return any(e["harmful"] for e in self.effects)

    def text(self):
        x = self.exposure
        L = [f"WEATHER [{self.verdict['domain']}]: {self.verdict['summary']}",
             f"Encountered '{self.label}': wind ≤ {x['max_wind_mps']:.1f} m/s (at {x['max_wind_alt_m']:.0f} m), "
             f"gust ≤ {x['max_gust_mps']:.1f} m/s, shear ≤ {x['max_shear_mps_per_km']:.1f} m/s/km, "
             f"rain ≤ {x['max_rain_mmh']:.0f} mm/h, ice {x['ice_kg']:.2f} kg, ΔT {x['delta_T_K']:+.0f} K, "
             f"ρ×{x['density_scale']:.2f}."]
        if x.get("weather_changes"):
            L.append("Weather changed during the flight: " + "; ".join(
                f"t={c['t_s']:.0f} s → {c['label']}" for c in x["weather_changes"]) + ".")
        if "rail_exit_speed" in x:
            L.append(f"Rail exit at {x['rail_exit_speed']:.1f} m/s with {x['rail_exit_aoa_deg']:.1f}° angle of attack.")
        if self.effects:
            L.append("Versus the same flight in calm air: " + "; ".join(
                f"{e['effect']} {e['text']}" for e in self.effects) + ".")
        L += [f"→ {r}" for r in self.recommendations]
        return "\n".join(L)

    def to_dict(self):
        return {"weather": self.weather, "label": self.label, "exposure": self.exposure,
                "exceedances": self.exceedances, "effects": self.effects, "verdict": self.verdict,
                "recommendations": self.recommendations, "elapsed_s": self.elapsed_s, "text": self.text()}


def _apogee(r):
    return float(np.max(np.linalg.norm(r.y[:, 0:3], axis=1)) - R_EARTH)


def diagnose_weather(scenario, actual=None, calm=None) -> WeatherReport | None:
    """Weather report for a rocket scenario; None when the weather is calm."""
    t0 = time.perf_counter()
    wx = scenario.resolved_weather()
    if not wx.active:
        return None
    actual = actual if actual is not None else scenario.run()
    calm = calm if calm is not None else scenario.calm().run()
    env = actual.environment or {}
    exp = env.get("exposure", {})
    lim = {**WEATHER_LIMITS, **(scenario.params.design.section("environment").get("weather_limits") or {})}
    exc = exceedances(exp, lim, "weather")
    effects, recs = [], []

    a0, a1 = _apogee(calm), _apogee(actual)
    if a0 > 0:
        d = (a1 - a0) / a0
        effects.append({"effect": "apogee", "actual": a1, "calm": a0, "harmful": d < -0.10,
                        "text": f"{a1 / 1e3:.2f} km vs {a0 / 1e3:.2f} km ({d:+.0%})"})
    over = [e for e in actual.events if e["kind"] == "aero_overload"]
    over_calm = {e["part"] for e in calm.events if e["kind"] in ("aero_overload", "detach")}
    over = [e for e in over if e["part"] not in over_calm]
    if over:
        e = over[0]
        effects.append({"effect": "structure", "harmful": True, "actual": [x["part"] for x in over], "calm": [],
                        "text": f"{', '.join(x['part'] for x in over)} torn off by aerodynamic load at t={e['t']:.1f}s "
                                f"({e['load_N'] / 1e3:.1f} kN vs joint {e['joint_strength_N'] / 1e3:.1f} kN)"})
        recs.append(f"Raise the {e['part']} joint strength to ≥ {1.5 * max(x['load_N'] for x in over) / 1e3:.1f} kN "
                    f"(1.5 × the peak weather load) or restrict launch to the envelope.")
    if actual.crew is not None and calm.crew is not None:
        from physics.crew import SEVERITY
        sa, sc = actual.crew["worst"], calm.crew["worst"]
        if SEVERITY[sa] != SEVERITY[sc] or sa != "ok":
            effects.append({"effect": "crew", "actual": sa, "calm": sc, "harmful": SEVERITY[sa] > SEVERITY[sc],
                            "text": f"crew {sa} vs {sc} in calm air"})
        la, lc = actual.crew.get("landing"), calm.crew.get("landing")
        if la and lc and la["speed"] > lc["speed"] + 0.5:
            effects.append({"effect": "touchdown", "actual": la["speed"], "calm": lc["speed"],
                            "harmful": la["outcome"] != "landing" and lc["outcome"] == "landing",
                            "text": f"touchdown {la['speed']:.1f} m/s vs {lc['speed']:.1f} m/s (wind drift)"})
    ice = exp.get("ice_kg", 0.0)
    if ice > 0:
        effects.append({"effect": "icing", "actual": ice, "calm": 0.0, "harmful": exp.get("iced_lift_factor", 1.0) < 0.8,
                        "text": f"{ice:.2f} kg of ice (fin lift × {exp.get('iced_lift_factor', 1.0):.2f})"})
    harmful = any(e["harmful"] for e in effects)
    v = verdict(exc, harmful)
    if harmful:
        if exc:
            wind = [e for e in exc if e["quantity"] in ("max_wind_mps", "max_gust_mps", "max_shear_mps_per_km")]
            if wind:
                recs.append(f"Launch-commit criterion: hold while {', '.join(_fmt_exc(e) for e in wind)}.")
            if any(e["quantity"] == "icing" for e in exc):
                recs.append("Do not launch through supercooled cloud (icing is outside the design envelope).")
        else:
            aoa = exp.get("rail_exit_aoa_deg")
            if aoa is not None and aoa > 5 and any(e["effect"] in ("apogee", "crew") and e["harmful"] for e in effects):
                recs.append(f"Weathercocking: {aoa:.0f}° angle of attack at rail exit ({exp['rail_exit_speed']:.0f} m/s). "
                            f"Add wind weighting of the launcher, a longer rail / faster lift-off, or active attitude control; "
                            f"otherwise tighten the envelope.")
    if harmful and exp.get("weather_changes"):
        ch = exp["weather_changes"][0]
        recs.append(f"The weather changed in flight (from t={ch['t_s']:.0f} s: {ch['label']}): judge the launch "
                    f"window against the worst state of the forecast, not only the weather at lift-off.")
    rep = WeatherReport(wx.name, wx.label, exp, exc, effects, v, recs)
    rep.elapsed_s = time.perf_counter() - t0
    return rep


# =============================================================== satellite / station

SAT_ENV_FIELDS = ("solar_flux_scale", "albedo", "earth_ir_wm2", "array_degradation", "density_scale")
STATION_ENV_FIELDS = ("density_scale", "solar_flux_scale", "array_degradation")


def space_exposure_of(design, fields_) -> dict:
    out = {}
    if "density_scale" in fields_:
        out["density_scale"] = design.density_scale
    if "solar_flux_scale" in fields_:
        out["flux_scale"] = design.solar_flux_scale
    if "array_degradation" in fields_:
        out["array_degradation"] = design.array_degradation
    return out


def space_weather_verdict(nominal_design, actual_design, fields_, fails_actual, fails_reference, share,
                          limits=None) -> dict | None:
    """Verdict when the space environment of ``actual_design`` differs from the reference one.
    ``fails_*``: failing check names with the actual environment / with the reference environment."""
    changed = [k for k in fields_ if getattr(actual_design, k) != getattr(nominal_design, k)]
    if not changed:
        return None
    lim = {**SPACE_WEATHER_LIMITS, **(limits or {})}
    exc = exceedances(space_exposure_of(actual_design, fields_), lim, "space_weather")
    caused = sorted(set(fails_actual) - set(fails_reference))
    harmful = bool(caused) or share >= 0.5
    v = verdict(exc, harmful, "space weather")
    v.update(changed={k: (getattr(nominal_design, k), getattr(actual_design, k)) for k in changed},
             failures_caused=caused, residual_share=share)
    if harmful:
        v["summary"] = (f"space weather ({', '.join(f'{k} {getattr(nominal_design, k):g}→{getattr(actual_design, k):.3g}' for k in changed)}) "
                        f"causes {', '.join(caused) or f'{share:.0%} of the residual'}; " + v["summary"])
    return v
