"""Flight-phase segmentation and the concise root-cause report."""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .atmosphere import assess as assess_atmosphere
from .atmosphere import solar_counterfactual
from .attribution import event_attribution, parameter_attribution, term_attribution
from .residuals import CHANNELS, ROTATIONAL, compute_residuals

PHASES = ("liftoff", "ascent", "max-q", "upper atmosphere", "coast")
R2_ACCEPT = 0.7
Z_TOLERANCE = 3.0       # |Δp| ≤ 3σ ⇒ within dispersion, not a fault


def phase_labels(tel):
    q = tel["q_dyn"]
    qmax = q.max() if q.size else 0.0
    labels = []
    for alt, qq, thr in zip(tel["alt"], q, tel["thrust"]):
        if thr <= 0:
            labels.append("coast")
        elif alt < 1000:
            labels.append("liftoff")
        elif qmax > 0 and qq >= 0.8 * qmax:
            labels.append("max-q")
        elif alt > 30e3:
            labels.append("upper atmosphere")
        else:
            labels.append("ascent")
    return labels


def phase_growth(res, labels):
    """Share of normalised-deviation growth accumulated in each phase."""
    D = np.sqrt(sum(res.normalized(c) ** 2 for c in CHANNELS))
    inc = np.maximum(np.diff(D), 0.0)
    out = {p: 0.0 for p in PHASES}
    for i, x in enumerate(inc):
        out[labels[i + 1]] += x
    tot = sum(out.values())
    return {k: (v / tot if tot > 0 else 0.0) for k, v in out.items() if v > 0}


@dataclass
class DiagnosisReport:
    anomaly: bool
    onset_t: float | None
    onset_channel: str | None
    onset_phase: str | None
    final: dict
    residual_summary: dict
    events: list
    terms: dict
    params: dict | None
    phase_share: dict
    root_cause: dict
    recommendations: list = field(default_factory=list)
    crew: object = None             # diagnostics.crew.CrewReport for crewed / hazard / recovery designs
    weather: object = None          # diagnostics.weather.WeatherReport when the weather was not calm
    propulsion: object = None       # diagnostics.propulsion.PropulsionReport for designs with a propulsion section
    separation: object = None       # diagnostics.separation.SeparationReport for designs with a separation section
    atmosphere: object = None       # diagnostics.atmosphere.AtmosphereReport: layers flown, onset layer, solar effect
    soi: object = None              # diagnostics.soi.SoiReport: patched-conics SOI transitions (beyond the Earth only)

    def to_dict(self):
        t = {k: v for k, v in self.terms.items() if k != "series"}
        return {"anomaly": self.anomaly, "onset_t": self.onset_t, "onset_channel": self.onset_channel,
                "onset_phase": self.onset_phase, "final": self.final, "residuals": self.residual_summary,
                "events": self.events, "terms": t, "params": self.params, "phase_share": self.phase_share,
                "root_cause": self.root_cause, "recommendations": self.recommendations, "text": self.text(),
                "crew": self.crew.to_dict() if self.crew is not None else None,
                "weather": self.weather.to_dict() if self.weather is not None else None,
                "propulsion": self.propulsion.to_dict() if self.propulsion is not None else None,
                "separation": self.separation.to_dict() if self.separation is not None else None,
                "atmosphere": self.atmosphere.to_dict() if self.atmosphere is not None else None,
                "soi": self.soi.to_dict() if self.soi is not None else None}

    def text(self):
        parts = [x.text() for x in (self.crew, self.separation, self.propulsion, self.weather) if x is not None]
        tail = [self.atmosphere.text()] if self.atmosphere is not None else []
        if self.soi is not None and self.soi.left_earth:      # Earth-only flights: nothing to add
            tail.append(self.soi.text())
        return "\n\n".join(parts + [self._text()] + tail)

    def _text(self):
        if not self.anomaly:
            return "NO ANOMALY: all residual channels stayed below detection thresholds."
        f = self.final
        L = [f"ROOT CAUSE: {self.root_cause['summary']}",
             f"Onset t={self.onset_t:.2f}s in phase '{self.onset_phase}'"
             + (f", {self.root_cause['layer']}" if self.root_cause.get("layer") else "")
             + f" (first channel: {self.onset_channel}).",
             f"Final deviation: radial {f['pos_radial']:+.1f} m, along {f['pos_along']:+.1f} m, cross {f['pos_cross']:+.1f} m; "
             f"attitude {f['att_err']:.2f}°, roll {f['roll_angle']:+.1f}°, roll rate {f['roll_rate']:+.3f} rad/s."]
        tr, ro = self.terms["dominant_translational"], self.terms["dominant_rotational"]
        if ro:
            sh = self.terms["rotational_share"][ro]
            ax = self.terms["rotational_dw"][ro]
            axis = max(("roll", "pitch", "yaw"), key=lambda a: ax[a])
            L.append(f"Equation term (rotational): {ro} moment, {sh:.0%} of Δω̇ budget "
                     f"(∫|Δω̇|dt = {ax['total']:.3f} rad/s, mostly {axis}).")
        if tr:
            L.append(f"Equation term (translational): {tr} acceleration, "
                     f"{self.terms['translational_share'][tr]:.0%} of Δa budget "
                     f"(∫|Δa|dt = {self.terms['translational_dv'][tr]:.2f} m/s).")
        if self.params and self.params["ranking"]:
            b = self.params["ranking"][0]
            how = "nonlinear-refined" if b.get("refined") else "linear"
            z = f", {abs(b['z']):.1f}σ of ±3σ tolerance" if "z" in b and np.isfinite(b["z"]) else ""
            L.append(f"Best parametric fit ({how}): {b['label']} Δ={b['estimated_delta']:+.4g} {b['unit']} (R²={b['r2']:.2f}{z}).")
            d = self.params.get("dispersion")
            if d:
                L.append(f"Dispersion envelope (linear covariance): max exceedance {d['max_exceedance']:.1f}, "
                         f"{d['fraction_outside']:.0%} of samples outside ±3σ.")
        if self.phase_share:
            ps = ", ".join(f"{k} {v:.0%}" for k, v in sorted(self.phase_share.items(), key=lambda kv: -kv[1]))
            L.append(f"Deviation growth by phase: {ps}.")
        L += [f"→ {r}" for r in self.recommendations]
        return "\n".join(L)


def diagnose(nominal, actual, scenario=None, *, parametric: bool = True, sample_dt: float = 0.2,
             param_dt: float = 0.05, budget_s: float = 25.0, crew: bool = True) -> DiagnosisReport:
    """Residual diagnosis of ``actual`` against ``nominal``; for designs with a crew,
    hazards or recovery stages a crew survival diagnosis is attached (``report.crew``)."""
    rep = _diagnose(nominal, actual, scenario, parametric=parametric, sample_dt=sample_dt,
                    param_dt=param_dt, budget_s=budget_s)
    calm = None
    if scenario is not None and actual.environment is not None:
        from .weather import diagnose_weather
        calm = scenario.calm().run()
        rep.weather = diagnose_weather(scenario, actual, calm)
    if scenario is not None and actual.propulsion is not None:
        from .propulsion import _nominal_params, diagnose_propulsion
        same = scenario.params == _nominal_params(scenario.params)
        rep.propulsion = diagnose_propulsion(scenario, actual, nominal if same and nominal.propulsion else None,
                                             budget_s=budget_s)
    if scenario is not None and actual.separation is not None:
        from .separation import diagnose_separation
        rep.separation = diagnose_separation(scenario, actual, budget_s=budget_s)
    if crew and scenario is not None and actual.crew is not None:
        from .crew import diagnose_crew
        rep.crew = diagnose_crew(scenario, actual, budget_s=budget_s, calm=calm)
    from .soi import diagnose_soi
    rep.soi = diagnose_soi(actual)
    if scenario is not None and rep.atmosphere is not None:
        solar_counterfactual(scenario, actual, rep.atmosphere, budget_s=budget_s)
    return rep


def _diagnose(nominal, actual, scenario=None, *, parametric: bool = True, sample_dt: float = 0.2,
              param_dt: float = 0.05, budget_s: float = 25.0) -> DiagnosisReport:
    res = compute_residuals(nominal, actual, sample_dt)
    onset_t, onset_ch = res.onset()
    labels = phase_labels(res.nominal_tel)
    final = {c: float(res.values[c][-1]) for c in CHANNELS}
    events = event_attribution(actual)
    dyn0 = actual.dynamics_at(0.0)
    t_inf = dyn0.atm_t_inf
    wx_on = dyn0.weather is not None and dyn0.weather.active
    if onset_t is None:
        rep = DiagnosisReport(False, None, None, None, final, res.summary(), events, {
            "dominant_translational": None, "dominant_rotational": None}, None, {},
            {"kind": "none", "summary": "no anomaly"})
        rep.atmosphere = assess_atmosphere(res, None, None, t_inf, wx_on)
        return rep

    onset_phase = labels[int(np.searchsorted(res.times, onset_t))]
    terms = term_attribution(nominal, actual, res.times)
    params = None
    if parametric and scenario is not None:
        params = parameter_attribution(scenario, res, dt=param_dt, budget_s=budget_s)

    def phase_at(t):
        return labels[min(int(np.searchsorted(res.times, t)), len(labels) - 1)]

    recs = []
    early = [e for e in events if e["t"] <= onset_t + 2 * sample_dt]
    fractures = [e for e in early if e["kind"] == "impact" and e.get("fractured")]
    detaches = [e for e in early if e["kind"] == "detach"]
    impacts = [e for e in early if e["kind"] == "impact" and e["occurred"]]
    # which physical path carries the deviation (mass channel excluded: a mass jump is trivially detected)
    peak = {c: float(np.max(np.abs(res.normalized(c)))) for c in CHANNELS if c != "mass"}
    rot_peak = max(v for c, v in peak.items() if c in ROTATIONAL)
    trans_peak = max(v for c, v in peak.items() if c not in ROTATIONAL)
    parts = []
    if terms["dominant_rotational"] and rot_peak > 1.0:
        parts.append(f"{terms['dominant_rotational']} moment (attitude)")
    tr = terms["dominant_translational"]
    if tr and trans_peak > 1.0 and terms["translational_dv"][tr] > 0.05:   # > 5 cm/s of Δv budget
        parts.append(f"{terms['dominant_translational']} acceleration (trajectory)")
    path = " + ".join(parts) or "no significant state deviation"

    if fractures:
        e = fractures[0]
        cause = {"kind": "event", "design_parameter": "fin_strength",
                 "summary": (f"{e['label']} at t={e['t']:.2f}s ({phase_at(e['t'])}) on {e['part']}: peak load "
                             f"{e['peak_force_N'] / 1e3:.1f} kN exceeded joint strength {e['joint_strength_N'] / 1e3:.1f} kN "
                             f"(margin {e['margin']:+.0%}) → detachment; model change acts via {path}.")}
        recs.append(f"Raise {e['part']} joint strength to ≥ {e['required_strength_N'] / 1e3:.1f} kN "
                    f"(× safety factor) or add leading-edge protection.")
    elif detaches:
        e = detaches[0]
        cause = {"kind": "event", "design_parameter": None,
                 "summary": (f"detachment of {e['part']} at t={e['t']:.2f}s ({phase_at(e['t'])}): "
                             f"Δm={e['dm_kg']:.1f} kg, Δr_cm={e['dcm_mm']} mm; model change acts via {path}.")}
        recs.append("Asymmetric surface loss: check attachment design and RCS roll authority.")
    elif impacts:
        e = impacts[0]
        cause = {"kind": "event", "design_parameter": None,
                 "summary": (f"{e['label']} at t={e['t']:.2f}s on {e['part']}: impulse {e['impulse_Ns']:.2f} N·s, "
                             f"Δω={e['delta_omega']:.4f} rad/s, Δv={e['delta_v']:.4f} m/s (no fracture).")}
    elif params and params["ranking"] and params["ranking"][0]["r2"] >= R2_ACCEPT:
        b = params["ranking"][0]
        z = abs(b.get("z", np.inf))
        delta = f"{b['estimated_delta']:+.4g} {b['unit']} (R²={b['r2']:.2f}, {z:.1f}σ)"
        if z <= Z_TOLERANCE:
            cause = {"kind": "dispersion", "design_parameter": b["param"], "confidence": b["r2"], "z": z,
                     "summary": (f"'{b['label']}' {delta} is within its ±3σ dispersion: expected "
                                 f"{'environment' if b.get('environment') else 'manufacturing'} variation, "
                                 f"not a design fault; acts via {path}.")}
        elif b.get("environment"):
            cause = {"kind": "environment", "design_parameter": b["param"], "confidence": b["r2"], "z": z,
                     "summary": f"environment off-nominal: '{b['label']}' {delta}; acts via {path}."}
            recs.append(f"Not a design fault; re-plan with measured atmosphere or widen margins for {b['label']}.")
        else:
            cause = {"kind": "parameter", "design_parameter": b["param"], "confidence": b["r2"], "z": z,
                     "summary": f"design parameter '{b['label']}' off nominal by {delta}; acts via {path}."}
            recs.append(f"Inspect/calibrate {b['label']} (estimated {b['nominal'] + b['estimated_delta']:.4g} {b['unit']} "
                        f"vs nominal {b['nominal']:.4g}; tolerance ±{3 * b['sigma']:.3g}).")
    else:
        cause = {"kind": "unexplained", "design_parameter": None,
                 "summary": f"no single parameter/event explains the residual; model change acts via {path}."}

    if abs(final["roll_rate"]) > 0.1 and actual.dynamics.control_torque is not None:
        recs.append("Residual roll rate > 0.1 rad/s: RCS roll authority is saturated; increase control torque.")
    atm = assess_atmosphere(res, onset_t, terms, t_inf, wx_on)
    cause["layer"] = atm.onset_layer
    cause["layer_mechanism"] = atm.mechanism
    rep = DiagnosisReport(True, onset_t, onset_ch, onset_phase, final, res.summary(), events, terms, params,
                          phase_growth(res, labels), cause, recs)
    rep.atmosphere = atm
    return rep
