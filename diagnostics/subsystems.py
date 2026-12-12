"""Satellite test/verification diagnostics and mission-level fault-domain
classification (launch/flight vs. satellite subsystem vs. inherited event vs.
environment).

Residuals r = actual − nominal on the verification channels (bench/shell
temperatures, battery SOC, heater power, pointing error, settling), each
normalised by a detection threshold. Then:

1. Event-only decomposition: if the tested configuration differs from the
   nominal one (parts lost or initial tumble inherited from flight/orbit
   events), re-run the NOMINAL design on the INHERITED configuration. The
   share of ‖r‖² it explains is attributed to the prior event
   (domain "flight/orbit event (inherited)").
2. The remainder is regressed on satellite design parameters (finite-difference
   sensitivities, single-parameter R², one secant refinement, z = Δp/σ against
   the ±3σ tolerance). Only parameters relevant to the channel groups that
   actually deviate are re-simulated (keeps low-end runtimes short).
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from physics.satellite.campaign import rerun
from physics.satellite.model import SAT_PARAM_BOUNDS, SAT_PARAM_INVERSE, SAT_PARAM_SPECS
from physics.satellite.thermal import despace, truss_tilt

from .fitting import Candidate, fit_parameters, strip_internal

# channel -> (group, unit, threshold)
SAT_CHANNELS = {
    "bench_mean_T": ("thermal", "K", 0.05),
    "bench_grad_T": ("thermal", "K", 0.02),
    "shell_sun_T": ("thermal", "K", 1.0),
    "shell_anti_T": ("thermal", "K", 1.0),
    "heater_w": ("thermal", "W", 5.0),
    "despace": ("optics", "µm", 0.05),
    "tilt": ("optics", "µrad", 0.05),
    "soc": ("power", "-", 0.005),
    "point_err": ("ADCS", "arcsec", 0.002),
    "settle_time": ("ADCS", "s", 2.0),
    "snap_recovery": ("ADCS", "s", 2.0),
}
# which parameter subsystems can explain a deviating channel group
RELEVANT = {
    "thermal": {"thermal", "structure/optics", "environment"},
    "power": {"power", "thermal", "environment"},
    "ADCS": {"ADCS", "structure/ADCS"},
    "optics": {"thermal", "structure/optics", "environment"},
}
R2_ACCEPT = 0.7
Z_TOLERANCE = 3.0
EVENT_SHARE = 0.5
POINT_SAMPLES = 200


def _channels(v):
    T = v.T
    ib, ia = v.node_names.index("bench_sun"), v.node_names.index("bench_anti")
    err = v.pointing.err_arcsec
    idx = np.linspace(0, len(err) - 1, POINT_SAMPLES).astype(int)
    cap = v.settings.get("point_duration", 400.0)
    return {
        "bench_mean_T": 0.5 * (T[:, ib] + T[:, ia]), "bench_grad_T": T[:, ib] - T[:, ia],
        "shell_sun_T": T[:, v.node_names.index("shell_sun")], "shell_anti_T": T[:, v.node_names.index("shell_anti")],
        "heater_w": v.heater_w, "soc": v.soc,
        "despace": despace(0.5 * (T[:, ib] + T[:, ia]), v.design.bench_setpoint, v.design.truss_cte) * 1e6,
        "tilt": truss_tilt(T[:, ib], T[:, ia], v.design.truss_cte) * 1e6, "point_err": err[idx],
        "settle_time": np.array([min(v.metrics["settle_time_s"], cap) if v.metrics.get("settled", True) else cap]),
        "snap_recovery": np.array([min(v.metrics["snap_recovery_s"], cap) if v.metrics.get("recovered", True) else cap]),
    }


def residuals(nominal, actual) -> dict:
    a, n = _channels(actual), _channels(nominal)
    return {k: (a[k] - n[k]) / SAT_CHANNELS[k][2] for k in SAT_CHANNELS}


def stack(res: dict) -> np.ndarray:
    return np.concatenate([res[k] for k in SAT_CHANNELS])


def deviating_groups(res: dict) -> list:
    return sorted({SAT_CHANNELS[k][0] for k, v in res.items() if np.max(np.abs(v)) > 1.0})


def _regress(base, r, candidates, budget_s, refine_top=6, max_iter=10):
    cands = [Candidate(name, *SAT_PARAM_SPECS[name][:5], nominal=getattr(base.design, name),
                       lo=SAT_PARAM_BOUNDS[name][0], hi=SAT_PARAM_BOUNDS[name][1],
                       inverse=name in SAT_PARAM_INVERSE, scan=name in SAT_PARAM_INVERSE) for name in candidates]

    def response(c, value):
        return stack(residuals(base, rerun(base, base.design.with_(**{c.name: value}))))

    ranking, skipped, elapsed = fit_parameters(response, r, cands, budget_s, refine_top, max_iter)
    return strip_internal(ranking), skipped, elapsed


@dataclass
class SubsystemReport:
    anomaly: bool
    domain: str
    root_cause: dict
    failed_checks: list
    new_failures: list
    groups: list
    event_share: float | None
    ranking: list
    channel_peaks: dict
    recommendations: list = field(default_factory=list)

    def text(self):
        if not self.anomaly:
            return "SATELLITE VERIFICATION: no anomaly (all channels within thresholds, no new check failures)."
        L = [f"SATELLITE VERIFICATION ROOT CAUSE [{self.domain}]: {self.root_cause['summary']}"]
        if self.new_failures:
            L.append("Failed checks: " + "; ".join(f"{c.subsystem}/{c.name} = {c.value:.4g} {c.unit} (limit {c.limit})"
                                                   for c in self.new_failures))
        L.append("Deviating channel groups: " + (", ".join(self.groups) or "none"))
        if self.event_share is not None:
            L.append(f"Inherited-event share of residual: {self.event_share:.0%}.")
        if self.ranking:
            b = self.ranking[0]
            L.append(f"Best subsystem-parameter fit: {b['label']} ({b['subsystem']}) Δ={b['estimated_delta']:+.4g} "
                     f"{b['unit']} (R²={b['r2']:.2f}, {abs(b['z']):.1f}σ).")
        L += [f"→ {r}" for r in self.recommendations]
        return "\n".join(L)

    def to_dict(self):
        return {"anomaly": self.anomaly, "domain": self.domain, "root_cause": self.root_cause,
                "failed_checks": [c.__dict__ for c in self.failed_checks],
                "new_failures": [c.__dict__ for c in self.new_failures], "groups": self.groups,
                "event_share": self.event_share, "ranking": self.ranking,
                "channel_peaks": self.channel_peaks, "recommendations": self.recommendations, "text": self.text()}


def diagnose_verification(nominal, actual, *, parametric: bool = True, budget_s: float = 20.0) -> SubsystemReport:
    res = residuals(nominal, actual)
    r = stack(res)
    peaks = {k: float(np.max(np.abs(v))) for k, v in res.items()}
    groups = deviating_groups(res)
    nominal_failed = {c.name for c in nominal.failed()}
    new_fail = [c for c in actual.failed() if c.name not in nominal_failed]
    if not groups and not new_fail:
        return SubsystemReport(False, "none", {"kind": "none", "summary": "no anomaly"}, actual.failed(), [],
                               [], None, [], peaks)

    recs = []
    # space weather: the actual run's environment differs from the reference → calm-space counterfactual
    from .weather import SAT_ENV_FIELDS, space_weather_verdict
    env_changed = {k: getattr(nominal.design, k) for k in SAT_ENV_FIELDS
                   if getattr(actual.design, k) != getattr(nominal.design, k)}
    if env_changed:
        ref = rerun(actual, design=actual.design.with_(**env_changed))
        r_ref = stack(residuals(nominal, ref))
        share = max(0.0, 1.0 - float(r_ref @ r_ref) / float(r @ r)) if float(r @ r) > 0 else 1.0
        limits = actual.design.design.section("environment").get("space_weather_limits")
        sw = space_weather_verdict(nominal.design, actual.design, SAT_ENV_FIELDS,
                                   [c.name for c in actual.failed()], [c.name for c in ref.failed()], share, limits)
        if sw and sw["kind"] != "tolerated" and (sw["failures_caused"] or share >= EVENT_SHARE):
            if sw["kind"] == "weather":
                recs.append("Operational: plan reboost / power margins for the forecast space weather; "
                            "the design is not at fault.")
            else:
                recs.append("Design margin: size the failing subsystem for the declared space-weather envelope "
                            f"({', '.join(sw['failures_caused']) or 'see residual'}).")
            cause = {"kind": "environment" if sw["kind"] == "weather" else "margin", "design_parameter": None,
                     "space_weather": sw, "summary": sw["summary"]}
            return SubsystemReport(True, sw["domain"], cause, actual.failed(), new_fail, groups, None, [], peaks, recs)
    config_changed = (actual.parts != nominal.parts) or float(np.linalg.norm(actual.initial_rates)) > 0
    event_share, base, r_rem = None, nominal, r
    if config_changed:
        ev = rerun(nominal, assembly=actual.assembly, initial_rates=actual.initial_rates)
        r_ev = stack(residuals(nominal, ev))
        r_rem = r - r_ev
        event_share = max(0.0, 1.0 - float(r_rem @ r_rem) / float(r @ r)) if float(r @ r) > 0 else 1.0
        base = ev

    ranking = []
    rem_groups = deviating_groups({k: v for k, v in zip(SAT_CHANNELS, _split(r_rem, res))})
    if parametric and float(r_rem @ r_rem) > 1.0 and rem_groups:
        cands = [p for p, spec in SAT_PARAM_SPECS.items() if any(spec[1] in RELEVANT[g] for g in rem_groups)]
        ranking, _, _ = _regress(base, r_rem, cands, budget_s)

    lost = sorted(set(nominal.parts) - set(actual.parts))
    if config_changed and event_share is not None and event_share >= EVENT_SHARE:
        dm = actual.metrics["mass"] - nominal.metrics["mass"]
        dcm = (np.asarray(actual.metrics["cm"]) - np.asarray(nominal.metrics["cm"])) * 1e3
        dI = actual.metrics["inertia_diag"] - nominal.metrics["inertia_diag"]
        what = f"lost {', '.join(lost)}" if lost else "inherited tumble"
        cause = {"kind": "inherited_event", "design_parameter": None,
                 "summary": (f"{what} before verification (Δm={dm:+.0f} kg, Δr_cm={np.round(dcm, 1).tolist()} mm, "
                             f"ΔI_diag={np.round(dI, 0).tolist()} kg·m², |ω₀|={np.linalg.norm(actual.initial_rates):.2e} rad/s) "
                             f"accounts for {_share(event_share)} of the normalised residual energy; affected: "
                             f"{', '.join(actual.subsystems_failed()) or ', '.join(groups)}.")}
        domain = "flight/orbit event (inherited)"
        if "power" in actual.subsystems_failed():
            recs.append("Re-plan the power budget for the reduced array area (load shedding / shorter test windows).")
        if ranking and ranking[0]["refined"] and ranking[0]["r2"] >= R2_ACCEPT and abs(ranking[0]["z"]) > Z_TOLERANCE \
                and ranking[0]["subsystem"] != "environment":
            b = ranking[0]
            sec_domain = f"satellite {b['subsystem']} design"
            cause["secondary"] = {"domain": sec_domain, "design_parameter": b["param"],
                                  "summary": (f"independent of the event, '{b['label']}' is off nominal by "
                                              f"{b['estimated_delta']:+.4g} {b['unit']} (R²={b['r2']:.2f} on the "
                                              f"remaining residual, {abs(b['z']):.1f}σ).")}
            cause["summary"] += " Additionally: " + cause["secondary"]["summary"]
            domain += " + " + sec_domain
            recs.append(f"Correct {b['label']}: estimated {b['nominal'] + b['estimated_delta']:.4g} {b['unit']} "
                        f"vs design {b['nominal']:.4g}.")
    elif ranking and ranking[0]["r2"] >= R2_ACCEPT and ranking[0]["refined"]:
        b = ranking[0]
        z = abs(b["z"])
        delta = f"{b['estimated_delta']:+.4g} {b['unit']} (R²={b['r2']:.2f}, {z:.1f}σ)"
        if b["subsystem"] == "environment":
            domain = "environment"
            cause = {"kind": "environment", "design_parameter": b["param"],
                     "summary": f"test environment off-nominal: {b['label']} {delta}; not a satellite design fault."}
        elif z <= Z_TOLERANCE:
            domain = "within tolerance"
            cause = {"kind": "dispersion", "design_parameter": b["param"],
                     "summary": f"{b['label']} {delta} is within its ±3σ tolerance: acceptable build scatter."}
        else:
            domain = f"satellite {b['subsystem']} design"
            cause = {"kind": "parameter", "design_parameter": b["param"],
                     "summary": (f"{b['subsystem']} design parameter '{b['label']}' off nominal by {delta}; "
                                 f"failing: {', '.join(c.name for c in new_fail) or 'residual only'}.")}
            recs.append(f"Correct {b['label']}: estimated {b['nominal'] + b['estimated_delta']:.4g} {b['unit']} vs "
                        f"design {b['nominal']:.4g} (tolerance ±{3 * b['sigma']:.3g}).")
    else:
        domain = "satellite subsystem (unexplained)"
        cause = {"kind": "unexplained", "design_parameter": None,
                 "summary": f"deviation in {', '.join(groups)} not explained by a single design parameter or event."}
    return SubsystemReport(True, domain, cause, actual.failed(), new_fail, groups, event_share, ranking, peaks, recs)


def _share(x):
    return ">99.9%" if x > 0.999 else f"{x:.1%}"


def _split(vec, like: dict):
    out, i = [], 0
    for k in SAT_CHANNELS:
        n = len(like[k])
        out.append(vec[i:i + n])
        i += n
    return out


# --- mission-level classification -----------------------------------------------

FLIGHT_DOMAIN = {"event": "launch/flight event", "parameter": "launch/flight design", "environment": "environment",
                 "dispersion": "within tolerance", "unexplained": "launch/flight (unexplained)", "none": "none"}


@dataclass
class MissionDiagnosis:
    findings: list            # [{phase, domain, summary}]

    @property
    def design_faults(self):
        return [f for f in self.findings if f["domain"].endswith("design")]

    def text(self):
        if not self.findings:
            return "MISSION: no anomaly in launch/flight or satellite verification."
        return "\n".join(f"[{f['phase']}] {f['domain']}: {f['summary']}" for f in self.findings)


def classify_mission(flight_report=None, verification_report: SubsystemReport | None = None) -> MissionDiagnosis:
    """Separate launch/flight design faults from satellite test/subsystem faults
    (and from inherited events / environment / tolerance-level scatter)."""
    findings = []
    if flight_report is not None and flight_report.anomaly:
        kind = flight_report.root_cause.get("kind", "unexplained")
        findings.append({"phase": "launch/flight", "domain": FLIGHT_DOMAIN.get(kind, kind),
                         "summary": flight_report.root_cause["summary"]})
    if verification_report is not None and verification_report.anomaly:
        f = {"phase": "satellite verification", "domain": verification_report.domain,
             "summary": verification_report.root_cause["summary"]}
        sec = verification_report.root_cause.get("secondary")
        if sec:
            f["domain"] = "flight/orbit event (inherited)"
            f["summary"] = f["summary"].split(" Additionally: ")[0]
        if f["domain"].startswith("flight/orbit event") and findings:
            f["summary"] += " (consequence of the launch/flight finding above)"
        findings.append(f)
        if sec:
            findings.append({"phase": "satellite verification", "domain": sec["domain"], "summary": sec["summary"]})
    return MissionDiagnosis(findings)
