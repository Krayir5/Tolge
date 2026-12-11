"""Crew survival diagnosis: which design parameter or flight event caused a crew
G-limit exceedance, a proximity / impact hazard or a fatality.

1. **Finding**: the first, most severe crew or proximity entry of the run
   (fatal > injury > collision > near miss), with its exact time and cause.
2. **Mechanism** (physics, no extra simulation): for G findings the felt load at
   the passenger's peak is split into equation terms (thrust, aero, recovery
   drag, rotation ω̇×ρ + ω×(ω×ρ)), projected on the felt-load direction, so
   "13 g, 97 % recovery drag" says *what* pushed. For touchdowns the required
   parachute C_D·A follows from v = √(2mg / ρ C_D A).
3. **Counterfactual attribution** (cause): re-fly the scenario once per suspect,
   with each injected flight event removed and each design parameter that
   differs from the design file reset to its nominal. A suspect is the cause when
   removing it makes the outcome less severe. The ranking is by severity, then by
   the margin it restores. No suspect at all, or none that helps → the nominal
   design itself violates the limit: a short bisection on the governing
   parameter gives the value that restores the margin.

Costs one run per suspect (plus ≤ 6 for the design recommendation), within
``budget_s``.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field, replace

import numpy as np

from physics import atmosphere
from physics.constants import G0
from physics.crew import SEVERITY
from physics.frames import quat_to_dcm
from physics.scenario import PARAM_SPECS, DesignParams
from physics.vehicle import W

CAUSE_TEXT = {"g_peak": "felt G-load above the tolerance", "g_dose": "cumulative G-dose above the limit",
              "impact_pulse": "impact pulse through the seat", "ground_impact": "touchdown too fast",
              "collision": "collision with a hazard", "near_miss": "near miss with a hazard"}
# design knobs that govern each kind of finding, with the direction that helps
REMEDIES = {
    "thrust": [("thrust_scale", -1)],
    "recovery": [("chute_inflation_scale", +1)],
    "aero": [("body_cd_scale", -1)],
    "rotation": [("control_torque_max", +1)],
    "ground_impact": [("chute_area_scale", +1)],
    "collision": [("pitch_kick_deg", -1)],
    "near_miss": [("pitch_kick_deg", -1)],
}


def rank(summary) -> int:
    """Outcome severity: 3 fatal, 2 injury, 1 near miss / collision without crew harm, 0 safe."""
    if summary is None:
        return 0
    worst = SEVERITY[summary["worst"]]
    if worst:
        return worst + 1
    hz = summary["hazards"].values()
    return 1 if any(h["collision"] or h["min_distance_m"] <= h["near_miss_m"] for h in hz) else 0


def finding_of(result) -> dict | None:
    """First entry of the worst outcome class (crew harm first, then proximity)."""
    crew = [e for e in result.events if e["kind"] == "crew"]
    if crew:
        top = max(SEVERITY[e["severity"]] for e in crew)
        return dict(min((e for e in crew if SEVERITY[e["severity"]] == top), key=lambda e: e["t"]))
    prox = [e for e in result.events if e["kind"] == "proximity" and e["event"] in ("collision", "near_miss")]
    if prox:
        e = min(prox, key=lambda e: (e["event"] != "collision", e["t"]))
        return {"kind": "proximity", "t": e["t"], "severity": "hazard", "cause": e["event"], "hazard": e["hazard"],
                "value": e["distance"], "limit": e.get("limit", 0.0)}
    return None


def margin(summary, finding) -> float:
    """Signed margin of the finding's quantity in its own units' fraction (< 0 = limit exceeded)."""
    if summary is None or finding is None:
        return math.inf
    cause = finding["cause"]
    pax = summary["passengers"]
    who, lim = finding.get("passenger"), finding.get("limit")
    if who in pax and lim:              # the finding's own passenger and threshold (injury or fatal)
        p = pax[who]
        if cause == "g_peak":
            return lim / p["peak_g"] - 1 if p["peak_g"] else math.inf
        if cause == "g_dose":
            return 1 - p["dose_gs"] / lim
        if cause == "impact_pulse":
            return lim / p["peak_pulse_g"] - 1 if p["peak_pulse_g"] else math.inf
        if cause == "ground_impact":
            land = summary["landing"]
            return math.inf if land is None else lim / max(land["speed"], 1e-9) - 1
    if cause == "g_peak":
        return min(p["g_tol_max"] / p["peak_g"] - 1 if p["peak_g"] else math.inf for p in pax.values())
    if cause == "g_dose":
        return min(1 - p["dose_fraction"] for p in pax.values())
    if cause == "impact_pulse":
        return min(p["g_pulse_max"] / p["peak_pulse_g"] - 1 if p["peak_pulse_g"] else math.inf for p in pax.values())
    if cause == "ground_impact":
        land = summary["landing"]
        return math.inf if land is None else summary["limits"]["impact_fatal_mps"] / max(land["speed"], 1e-9) - 1
    hz = summary["hazards"].get(finding.get("hazard"))
    if hz is None:
        return math.inf
    return (hz["min_distance_m"] - hz["near_miss_m"]) / hz["near_miss_m"]


def load_terms(dyn, t, y, seat) -> dict:
    """Felt load at a seat split by equation term, each projected on the total (g)."""
    dy, d = dyn.evaluate(t, y)
    C = quat_to_dcm(y[6:10])
    rho = np.asarray(seat, float) - d["cm"]
    w, wdot = y[W], dy[W]
    parts = {k: C.T @ d["terms_trans"][k] for k in ("thrust", "aero", "recovery")}
    parts["rotation"] = np.cross(wdot, rho) + np.cross(w, np.cross(w, rho))
    total = sum(parts.values())
    n = float(np.linalg.norm(total))
    u = total / n if n > 0 else total
    g = {k: float(v @ u) / G0 for k, v in parts.items()}
    return {"total_g": n / G0, "terms_g": g, "dominant": max(g, key=g.get) if n > 0 else None,
            "share": {k: (v / (n / G0) if n > 0 else 0.0) for k, v in g.items()}}


@dataclass
class CrewReport:
    status: str                         # "safe" | "near_miss" | "collision" | "injury" | "fatal"
    finding: dict | None
    summary: dict
    mechanism: dict = field(default_factory=dict)
    cause: dict = field(default_factory=dict)
    counterfactuals: list = field(default_factory=list)
    recommendations: list = field(default_factory=list)
    elapsed_s: float = 0.0

    def to_dict(self):
        s = {k: v for k, v in self.summary.items()}
        s["passengers"] = {n: {k: v for k, v in p.items() if k != "peak_state"} for n, p in s["passengers"].items()}
        return {"status": self.status, "finding": self.finding, "summary": s, "mechanism": self.mechanism,
                "cause": self.cause, "counterfactuals": self.counterfactuals,
                "recommendations": self.recommendations, "elapsed_s": self.elapsed_s, "text": self.text()}

    def text(self):
        s = self.summary
        pax = ", ".join(f"{n}: peak {p['peak_g']:.1f} g (limit {p['g_tol_max']:g}), dose {p['dose_gs']:.0f}/"
                        f"{p['g_dose_limit']:g} g·s" for n, p in s["passengers"].items())
        if self.finding is None:
            L = [f"CREW SAFE: {pax or 'no passengers'}."]
            if s["landing"]:
                L.append(f"Touchdown {s['landing']['speed']:.1f} m/s ({s['landing']['outcome']}).")
            for n, h in s["hazards"].items():
                L.append(f"Closest approach to {n}: {h['min_distance_m']:.0f} m (near-miss radius {h['near_miss_m']:g} m).")
            return "\n".join(L)
        f = self.finding
        who = f" ({f['passenger']})" if f.get("passenger") else ""
        L = [f"CREW {self.status.upper()}{who}: {CAUSE_TEXT.get(f['cause'], f['cause'])} at t={f['t']:.2f}s "
             f"({_fmt(f)})."]
        if self.cause.get("summary"):
            L.append(f"ROOT CAUSE: {self.cause['summary']}")
        m = self.mechanism
        if m.get("terms_g"):
            parts = ", ".join(f"{k} {v:+.1f} g" for k, v in sorted(m["terms_g"].items(), key=lambda kv: -abs(kv[1])) if abs(v) > 0.05)
            L.append(f"Mechanism: instantaneous felt load {m['total_g']:.1f} g at the peak step (t={m['t']:.2f}s) = {parts} "
                     f"(dominant: {m['dominant']})"
                     + (f"; {m['summary']}." if m.get("summary") else "."))
        elif m.get("summary"):
            L.append(f"Mechanism: {m['summary']}")
        L.append(f"Crew: {pax}.")
        L += [f"→ {r}" for r in self.recommendations]
        return "\n".join(L)


def _fmt(f):
    if f["cause"] in ("ground_impact", "collision") and f.get("unit") == "m/s":
        return f"{f['value']:.1f} m/s vs {f['limit']:g} m/s" + (f" into {f['hazard']}" if f.get("hazard") else "")
    if f["cause"] in ("collision", "near_miss"):
        return f"{f['hazard']}, closest {f['value']:.0f} m (near-miss radius {f['limit']:g} m)"
    unit = "g·s" if f["cause"] == "g_dose" else "g"
    ax = f", mostly {f['axis']}" if f.get("axis") else ""
    ev = f", from {f['event']} on {f['part']}" if f.get("event") else ""
    return f"{f['value']:.1f} {unit} vs limit {f['limit']:.3g} {unit}{ax}{ev}"


def _status(summary, finding):
    if finding is None:
        return "safe"
    if finding["kind"] == "crew":
        return finding["severity"]
    return finding["cause"]


def _event_label(e):
    name = type(e).__name__
    return f"{name}(t={e.t:g}s, {getattr(e, 'part', '')})".replace(", )", ")")


def diagnose_crew(scenario, actual=None, *, budget_s: float = 30.0, recommend: bool = True,
                  calm=None) -> CrewReport | None:
    """Crew diagnosis of ``scenario`` (its run ``actual`` is reused when given).
    None when the design has no crew, hazards or recovery to judge."""
    t0 = time.perf_counter()
    if actual is None:
        actual = scenario.run()
    s = actual.crew
    if s is None:
        return None
    finding = finding_of(actual)
    rep = CrewReport(_status(s, finding), finding, s)
    if finding is None:
        rep.elapsed_s = time.perf_counter() - t0
        return rep
    rep.mechanism = _mechanism(actual, scenario, finding)

    base_rank, base_margin = rank(s), margin(s, finding)
    over = lambda: time.perf_counter() - t0 > budget_s
    nominal = DesignParams.from_preset(scenario.params.preset)
    p = scenario.params
    suspects = []
    wx = scenario.resolved_weather()
    if wx.active:                                   # the weather is a suspect too (calm-air counterfactual)
        suspects.append(("weather", wx.name, scenario.calm(), calm))
    suspects += [("event", _event_label(e), replace(scenario, events=tuple(x for x in scenario.events if x is not e)))
                 for e in scenario.events]
    for k, v in p.to_dict().items():
        if k == "preset" or v == getattr(nominal, k):
            continue
        label = PARAM_SPECS.get(k, (k,))[0]
        suspects.append(("parameter", k, replace(scenario, params=p.with_(**{k: getattr(nominal, k)})), label, v,
                         getattr(nominal, k)))
    results = []
    for sus in suspects:
        if over():
            break
        res = sus[3] if sus[0] == "weather" and sus[3] is not None else sus[2].run()
        r_, m_ = rank(res.crew), margin(res.crew, finding)
        item = {"kind": sus[0], "name": sus[1], "rank": r_, "status": _status(res.crew, finding_of(res)),
                "margin": m_, "improves": (r_ < base_rank) or (r_ == base_rank and m_ > base_margin + 0.05)}
        if sus[0] == "parameter":
            item.update(label=sus[3], value=sus[4], nominal=sus[5])
        results.append(item)
    results.sort(key=lambda x: (x["rank"], -x["margin"]))
    rep.counterfactuals = results
    good = [x for x in results if x["improves"]]
    tested = len(results)
    if good:
        b = good[0]
        fixes = "makes the flight safe" if b["rank"] == 0 else f"reduces it to '{b['status']}'"
        if b["kind"] == "weather":
            from .weather import verdict
            exc = (actual.environment or {}).get("exceedances", [])
            v = verdict(exc, True)
            rep.cause = {"kind": v["kind"], "weather": b["name"], "design_parameter": None, "verdict": v,
                         "summary": f"weather '{wx.label}': the same flight in calm air {fixes} "
                                    f"(margin {base_margin:+.0%} → {b['margin']:+.0%}); {v['summary']}"}
        elif b["kind"] == "event":
            what = f"flight event {b['name']}"
            rep.cause = {"kind": "event", "event": b["name"], "design_parameter": None,
                         "summary": f"{what}: flying without it {fixes} (margin {base_margin:+.0%} → {b['margin']:+.0%})."}
        else:
            what = f"design parameter '{b['label']}' = {b['value']:g} (nominal {b['nominal']:g})"
            rep.cause = {"kind": "parameter", "design_parameter": b["name"], "value": b["value"], "nominal": b["nominal"],
                         "summary": f"{what}: resetting it {fixes} (margin {base_margin:+.0%} → {b['margin']:+.0%})."}
            rep.recommendations.append(f"Restore {b['label']} to {b['nominal']:g} (now {b['value']:g}).")
        others = [x["name"] for x in good[1:]]
        if others:
            rep.cause["summary"] += f" Also contributing: {', '.join(others)}."
    else:
        why = "no injected event or off-nominal parameter" if tested == 0 else f"none of {tested} suspects alone"
        rep.cause = {"kind": "design", "design_parameter": None,
                     "summary": f"{why} explains it: the nominal design violates the limit."}
    if recommend and (rep.cause["kind"] == "design" or not good or good[0]["rank"] > 0) and not over():
        rec = _recommend(scenario, finding, rep.mechanism, budget_s - (time.perf_counter() - t0))
        if rec:
            rep.recommendations.append(rec["text"])
            rep.cause.setdefault("required", rec)
            if rep.cause["kind"] == "design":
                rep.cause["design_parameter"] = rec["param"]
    if finding["cause"] == "ground_impact" and s["landing"]:
        rep.recommendations.append(_chute_requirement(actual, scenario, s))
    rep.elapsed_s = time.perf_counter() - t0
    return rep


def _mechanism(actual, scenario, f):
    s = actual.crew
    if f["cause"] in ("g_peak", "g_dose") and f.get("passenger"):
        p = s["passengers"][f["passenger"]]
        y = p["peak_state"]
        if y is not None:
            t = p["peak_g_t"]
            seat = next(x.pos_m for x in scenario.crew_spec().passengers if x.name == f["passenger"])
            m = load_terms(actual.dynamics_at(t), t, y, seat)
            m["t"] = t
            rec = [e for e in actual.events if e["kind"] == "recovery" and e["t"] <= t + 1e-9]
            if rec and m["dominant"] == "recovery":
                r = rec[-1]
                m["stage"] = r["stage"]
                m["summary"] = (f"{r['stage']} opened at {r['alt']:.0f} m, {r['speed']:.0f} m/s; "
                                f"opening shock {m['total_g']:.1f} g")
            return m
    if f["cause"] == "impact_pulse":
        return {"summary": f"{f.get('event')} on {f.get('part')}: seat Δv over {f.get('pulse_s', 0):.4f} s contact"}
    if f["cause"] == "ground_impact":
        land = s["landing"]
        dep = ", ".join(s["recovery_deployed"]) or "no recovery stage"
        return {"summary": f"touchdown {land['speed']:.1f} m/s (vertical {land['vertical_speed']:.1f}) under {dep}"}
    if f["cause"] in ("collision", "near_miss"):
        h = s["hazards"][f["hazard"]]
        return {"summary": f"closest approach to {f['hazard']} {h['min_distance_m']:.0f} m at t={h['t_min']:.2f}s"}
    return {}


def _chute_requirement(actual, scenario, s):
    y = actual.y[-1]
    m = float(y[13])
    rho = atmosphere.properties(0.0, scenario.params.atm_delta_T, scenario.params.atm_density_scale)[2]
    v = s["limits"]["impact_injury_mps"]
    area = 2 * m * G0 / (rho * v * v)
    have = actual.dynamics.chute_area(actual.t[-1])
    return (f"Final-stage parachute C_D·A {have:.0f} m² gives {s['landing']['speed']:.1f} m/s; ≥ {area:.0f} m² "
            f"is needed for {v:g} m/s at {m:.0f} kg (ρ={rho:.3f} kg/m³).")


def _recommend(scenario, f, mech, budget):
    """Bisection on the governing parameter until the finding's own threshold is cleared (≤ 6 runs)."""
    key = mech.get("dominant") if f["cause"] in ("g_peak", "g_dose") else f["cause"]
    knobs = REMEDIES.get(key)
    if not knobs:
        return None
    name, sign = knobs[0]
    lo_, hi_ = PARAM_SPECS[name][1:3]
    p = scenario.params
    x0 = getattr(p, name)
    bound = hi_ if sign > 0 else lo_
    t0 = time.perf_counter()

    def ok(x):
        r = replace(scenario, params=p.with_(**{name: x})).run()
        return margin(r.crew, f) > 0
    what = f"clear the {f['limit']:.3g} limit" if f.get("limit") else "clear the hazard"
    if not ok(bound):
        return {"param": name, "text": f"Changing {PARAM_SPECS[name][0]} alone (up to {bound:g}) does not {what}."}
    a, b = x0, bound
    for _ in range(5):
        if time.perf_counter() - t0 > budget:
            break
        mid = 0.5 * (a + b)
        a, b = (a, mid) if ok(mid) else (mid, b)
    label, unit = PARAM_SPECS[name][0], PARAM_SPECS[name][4]
    rel = "≥" if sign > 0 else "≤"
    return {"param": name, "value": b, "current": x0,
            "text": f"Set {label} {rel} {b:.3g} {unit} (now {x0:g}) to {what} (bisection)."}
