"""Residual-based design-fault diagnostics for the space station.

Pipeline (same structure as the launch and satellite diagnostics):

1. Residuals: nominal and actual runs are sampled on a common grid. Channels:
   LVLH position deviation (radial / along / cross), mass, attitude error,
   CMG momentum, battery SOC, unmet energy and the three node temperatures,
   each divided by its detection threshold. First exceedance = onset.
2. Symptoms / limit checks on the actual run: altitude decay, attitude or
   pointing loss (error, CMG saturation), power shortfall, thermal violation.
3. Events: the actual run's events that the nominal run did not have are
   re-simulated on the NOMINAL design ("event-only" base). The share of ‖r‖²
   it reproduces is attributed to those events.
4. Equation terms: the actual and the event-only models are evaluated on the
   SAME actual states; the term whose value changed (drag, aero torque, thrust
   force/torque, mass flow, control law, CMG saturation, array power, electrical
   load, radiator rejection, coolant loop, heater) names the physical equation.
5. Parameters: the remaining residual is fitted one design parameter at a time
   (diagnostics.fitting). Candidates come from the changed equation terms (or,
   with no term evidence, from the deviating channel groups). Power/thermal-only
   parameters are re-simulated by replaying the recorded trajectory (exact
   decoupling, ~30× faster). Parameters with indistinguishable sensitivity
   directions (e.g. C_d vs. thermospheric density) are reported as such.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field

import numpy as np

from physics.station.config import (ENVIRONMENT_PARAMS, POWER_THERMAL_PARAMS, STATION_PARAM_SPECS,
                                    StationLimits)
from physics.station.sim import replay_power_thermal, rerun, run_station
from physics.station.state import E, H, M, R, T, U, V
from physics.telemetry import deviation_lvlh

from .fitting import Candidate, confusable, fit_parameters, strip_internal

# channel -> (group, unit, detection threshold)
STATION_CHANNELS = {
    "dev_radial": ("orbit", "m", 0.5),
    "dev_along": ("orbit", "m", 2.0),
    "dev_cross": ("orbit", "m", 0.5),
    "mass": ("orbit", "kg", 1.0),
    "att_err": ("attitude", "deg", 0.01),
    "h_x": ("attitude", "N·m·s", 50.0),
    "h_y": ("attitude", "N·m·s", 50.0),
    "h_z": ("attitude", "N·m·s", 50.0),
    "soc": ("power", "-", 0.002),
    "unmet": ("power", "kWh", 0.01),
    "T_shell": ("thermal", "K", 1.0),
    "T_cabin": ("thermal", "K", 0.1),
    "T_radiator": ("thermal", "K", 0.3),
}
GROUPS = ("orbit", "attitude", "power", "thermal")

# which channel groups each design parameter can move
PARAM_GROUPS = {
    "cd": {"orbit", "attitude"}, "density_scale": {"orbit", "attitude"},
    "reboost_thrust": {"orbit", "attitude"}, "reboost_isp": {"orbit"},
    "thruster_offset_z": {"orbit", "attitude"},
    "wheel_torque_max": {"attitude"}, "wheel_h_max": {"attitude"}, "ctrl_bandwidth": {"attitude"},
    "beta_deg": {"power", "thermal"},
    **{p: {"power", "thermal"} for p in POWER_THERMAL_PARAMS},
}

# equation term -> (diag key, floor for "changed", parameters entering that term)
TERMS = {
    "drag force": ("F_drag_B", 1e-4, ["cd", "density_scale"]),
    "aerodynamic torque": ("tau_aero", 1e-4, ["cd", "density_scale"]),
    "thrust force": ("F_thr_B", 0.5, ["reboost_thrust"]),
    "thrust torque": ("tau_thr", 0.05, ["thruster_offset_z", "reboost_thrust"]),
    "propellant mass flow": ("mdot", 1e-4, ["reboost_isp", "reboost_thrust"]),
    "control law": ("u", 0.05, ["ctrl_bandwidth", "wheel_torque_max", "wheel_h_max"]),
    "CMG saturation": ("sat", 0.05, ["wheel_torque_max", "wheel_h_max"]),
    "array power": ("p_gen", 50.0, ["array_eff", "beta_deg"]),
    "electrical load": ("p_load", 50.0, ["base_load_w", "cabin_heater_max_w"]),
    "radiator rejection": ("q_rad", 50.0, ["radiator_area", "radiator_eps"]),
    "coolant loop": ("q_loop", 50.0, ["loop_conductance"]),
    "cabin heater": ("heater", 50.0, ["cabin_heater_max_w"]),
}
# saturating capacities: the fault moves WHEN saturation happens (log-scan if probes fail)
CAPACITY_PARAMS = {"wheel_h_max", "wheel_torque_max"}
R2_ACCEPT = 0.7
ATT_WINDOW_DEG = 0.2      # end of the deterministic fit window after attitude loss
Z_TOLERANCE = 3.0
EVENT_SHARE = 0.5


# --- sampling -----------------------------------------------------------------------

def _att_err_deg(result):
    return np.array([math.degrees(result.model_at(t).evaluate(t, y)[1]["att_err"])
                     for t, y in zip(result.t, result.y)])


@dataclass
class Series:
    """What the residual needs from a run: times, states, attitude error."""
    t: np.ndarray
    y: np.ndarray
    att: np.ndarray
    result: object = None

    @classmethod
    def of(cls, result):
        return cls(result.t, result.y, _att_err_deg(result), result)


def _interp(series, grid):
    _, keep = np.unique(series.t, return_index=True)       # event instants are recorded twice
    keep = np.sort(len(series.t) - 1 - np.unique(series.t[::-1], return_index=True)[1])
    t = series.t[keep]
    ys = np.column_stack([np.interp(grid, t, series.y[keep, k]) for k in range(series.y.shape[1])])
    return ys, np.interp(grid, t, series.att[keep])


def channels(series, ref_y, grid):
    """Channel values of ``series`` on ``grid``; deviation measured from ``ref_y``
    (the nominal states on the same grid)."""
    ys, att = _interp(series, grid)
    dev = np.array([deviation_lvlh(ys[i, R], ref_y[i, R], ref_y[i, V]) for i in range(len(grid))])
    mdl = series.result.model_at(0.0) if series.result is not None else None
    cap = mdl.battery_capacity if mdl is not None else 1.0
    return {"dev_radial": dev[:, 0], "dev_along": dev[:, 1], "dev_cross": dev[:, 2], "mass": ys[:, M],
            "att_err": att, "h_x": ys[:, H][:, 0], "h_y": ys[:, H][:, 1], "h_z": ys[:, H][:, 2],
            "soc": ys[:, E] / cap, "unmet": ys[:, U] / 3.6e6,
            "T_shell": ys[:, T][:, 0], "T_cabin": ys[:, T][:, 1], "T_radiator": ys[:, T][:, 2]}


def residuals(ch_actual, ch_nominal):
    return {k: (ch_actual[k] - ch_nominal[k]) / STATION_CHANNELS[k][2] for k in STATION_CHANNELS}


def stack(res):
    return np.concatenate([res[k] for k in STATION_CHANNELS])


def unstack(vec, n):
    return {k: vec[i * n:(i + 1) * n] for i, k in enumerate(STATION_CHANNELS)}


def deviating_groups(res):
    return sorted({STATION_CHANNELS[k][0] for k, v in res.items() if np.max(np.abs(v)) > 1.0},
                  key=GROUPS.index)


def onset(res, grid):
    first = None
    for k, v in res.items():
        idx = np.flatnonzero(np.abs(v) > 1.0)
        if idx.size and (first is None or grid[idx[0]] < first[0]):
            first = (float(grid[idx[0]]), k)
    return first or (None, None)


# --- symptoms ---------------------------------------------------------------------

def symptoms(actual: Series, nominal: Series, limits: StationLimits = StationLimits()):
    res = actual.result
    tel = res.telemetry()
    cap = res.model_at(0.0).design.wheel_h_max
    soc = tel["soc"]
    ch, checks = [], []

    def check(name, symptom, value, limit, ok, unit=""):
        checks.append({"name": name, "symptom": symptom, "value": float(value), "limit": limit,
                       "passed": bool(ok), "unit": unit})

    check("minimum altitude", "altitude decay", tel["alt"].min() / 1e3, f"≥ {limits.min_altitude / 1e3:.0f}",
          tel["alt"].min() >= limits.min_altitude, "km")
    check("attitude error", "attitude/pointing loss", tel["att_err_deg"].max(), f"≤ {limits.max_attitude_err_deg}",
          tel["att_err_deg"].max() <= limits.max_attitude_err_deg, "deg")
    hfrac = float(np.max(np.abs(res.y[:, H]))) / cap
    check("CMG momentum", "attitude/pointing loss", hfrac, f"≤ {limits.max_wheel_frac}",
          hfrac <= limits.max_wheel_frac)
    check("battery depth of discharge", "power shortfall", 1 - soc.min(), f"≤ {limits.max_dod}",
          1 - soc.min() <= limits.max_dod)
    check("unmet load", "power shortfall", res.y[-1, U] / 3.6e6, "= 0", res.y[-1, U] == 0.0, "kWh")
    check("cabin temperature", "thermal violation", tel["T_cabin"].max() if tel["T_cabin"].max() > limits.cabin_T[1]
          else tel["T_cabin"].min(), f"{limits.cabin_T[0]}–{limits.cabin_T[1]}",
          limits.cabin_T[0] <= tel["T_cabin"].min() and tel["T_cabin"].max() <= limits.cabin_T[1], "K")
    check("radiator temperature", "thermal violation", tel["T_radiator"].min(), f"≥ {limits.radiator_T_min}",
          tel["T_radiator"].min() >= limits.radiator_T_min, "K")
    check("shell temperature", "thermal violation", tel["T_shell"].min(), f"{limits.shell_T[0]}–{limits.shell_T[1]}",
          limits.shell_T[0] <= tel["T_shell"].min() and tel["T_shell"].max() <= limits.shell_T[1], "K")
    for c in checks:
        if not c["passed"] and c["symptom"] not in ch:
            ch.append(c["symptom"])
    return ch, checks


# --- equation terms ------------------------------------------------------------------

def term_attribution(actual_result, base_result, every: int = 4):
    """Evaluate the actual and the event-only (nominal-design) models on the SAME
    actual states. Returns {term: {"rms_delta", "rms_nominal", "relative", "changed"}}."""
    acc = {k: [[], []] for k in TERMS}
    for t, y in list(zip(actual_result.t, actual_result.y))[::every]:
        _, da = actual_result.model_at(t).evaluate(t, y)
        _, db = base_result.model_at(t).evaluate(t, y, da["burn"])
        for name, (key, _, _) in TERMS.items():
            a, b = np.atleast_1d(da[key]).astype(float), np.atleast_1d(db[key]).astype(float)
            acc[name][0].append(float(np.linalg.norm(a - b)))
            acc[name][1].append(float(np.linalg.norm(b)))
    out = {}
    for name, (key, floor, _) in TERMS.items():
        d = math.sqrt(float(np.mean(np.square(acc[name][0]))))
        n = math.sqrt(float(np.mean(np.square(acc[name][1]))))
        out[name] = {"rms_delta": d, "rms_nominal": n, "relative": d / max(n, floor), "changed": d > floor}
    return out


def _dominant_term(terms):
    changed = [(v["relative"], k) for k, v in terms.items() if v["changed"]]
    return max(changed)[1] if changed else None


# --- report ---------------------------------------------------------------------------

@dataclass
class StationReport:
    anomaly: bool
    onset_t: float | None
    onset_channel: str | None
    symptoms: list
    checks: list
    groups: list
    events: list
    event_share: float | None
    terms: dict
    dominant_term: str | None
    ranking: list
    root_cause: dict
    channel_peaks: dict
    recommendations: list = field(default_factory=list)
    elapsed_s: float = 0.0
    space_weather: dict | None = None     # diagnostics.weather.space_weather_verdict when the environment differs

    @property
    def domain(self):
        return self.root_cause.get("domain", "none")

    def text(self):
        if not self.anomaly:
            return "STATION: no anomaly (all channels within thresholds, all limit checks passed)."
        L = [f"STATION ROOT CAUSE [{self.domain}]: {self.root_cause['summary']}"]
        if self.symptoms:
            failed = "; ".join(f"{c['name']} {c['value']:.4g} {c['unit']} (limit {c['limit']})"
                               for c in self.checks if not c["passed"])
            L.append(f"Symptoms: {', '.join(self.symptoms)} — {failed}")
        if self.onset_t is not None:
            L.append(f"Onset: t = {self.onset_t:.0f} s on '{self.onset_channel}'; deviating: {', '.join(self.groups)}.")
        if self.dominant_term:
            rel = self.terms[self.dominant_term]["relative"]
            size = f"{rel:.0f}× its nominal RMS" if rel >= 10 else f"{rel:.0%} of its nominal RMS"
            L.append(f"Physics: the '{self.dominant_term}' term changed most ({size}).")
        if self.event_share is not None:
            L.append(f"Events not in the nominal run account for {_share(self.event_share)} of the residual energy.")
        if self.space_weather:
            L.append(f"Space weather [{self.space_weather['domain']}]: {self.space_weather['summary']}")
        L += [f"→ {r}" for r in self.recommendations]
        return "\n".join(L)

    def to_dict(self):
        return {"anomaly": self.anomaly, "onset_t": self.onset_t, "onset_channel": self.onset_channel,
                "space_weather": self.space_weather,
                "symptoms": self.symptoms, "checks": self.checks, "groups": self.groups,
                "events": self.events, "event_share": self.event_share, "terms": self.terms,
                "dominant_term": self.dominant_term, "ranking": self.ranking, "root_cause": self.root_cause,
                "channel_peaks": self.channel_peaks, "recommendations": self.recommendations,
                "elapsed_s": self.elapsed_s, "text": self.text()}


def _share(x):
    return ">99.9%" if x > 0.999 else f"{x:.1%}"


def _event_summary(result, extra):
    """Short description of the extra (non-nominal) events from the run log."""
    keyed = {(type(e).__name__, e.t) for e in extra}
    parts = []
    for lg in result.events:
        kind = lg["kind"]
        t = lg.get("t", 0.0)
        if not any(abs(t - et) < 1e-6 for _, et in keyed):
            continue
        if kind in ("detach", "undock"):
            name = lg.get("part")
            parts.append(f"{kind} of {name} at t={t:.0f}s (Δm={lg['dm']:+.0f} kg, "
                         f"Δr_cm={np.round(np.asarray(lg['dcm_B']) * 1e3, 1).tolist()} mm)")
        elif kind == "dock":
            parts.append(f"docking of {lg['name']} at t={t:.0f}s (Δm={lg['dm']:+.0f} kg, "
                         f"port load {lg['peak_force']:.0f} N{', OVERLOAD' if lg['port_overload'] else ''})")
        elif kind == "impact" and not lg.get("missed"):
            parts.append(f"{lg['label']} impact on {lg['part']} at t={t:.0f}s (|J|={np.linalg.norm(lg['impulse_B']):.0f} N·s, "
                         f"joint load {lg['joint_load']:.0f} N)")
        elif kind == "damage":
            parts.append(f"{lg['part']} damaged ({lg['fraction']:.1%} of function lost)")
        elif kind == "reboost":
            parts.append(f"reboost at t={t:.0f}s for {lg['duration']:.0f}s")
    return "; ".join(parts)


def _seeds(actual, design, limits):
    """Data-driven starting values: a saturated CMG cluster plateaus at its momentum
    capacity, and its largest momentum rate is its torque capacity."""
    h = np.abs(actual.y[:, H])
    seeds = {}
    hmax = float(h.max())
    if hmax < 0.97 * design.wheel_h_max:
        # plateau: the largest |h| held for several samples
        top = np.sort(h.max(axis=1))[-5:]
        if top[-1] - top[0] < 0.01 * top[-1]:
            seeds["wheel_h_max"] = hmax
    dt = np.diff(actual.t)
    ok = dt > 1e-6
    if ok.sum() > 5:
        rate = np.abs(np.diff(actual.y[:, H], axis=0)[ok] / dt[ok, None]).max(axis=1)
        top = np.sort(rate)[-5:]
        if top[-1] < 0.97 * design.wheel_torque_max and top[-1] - top[0] < 0.01 * top[-1]:
            seeds["wheel_torque_max"] = float(top[-1])     # torque plateau = saturated actuators
    return seeds


def _candidates(groups, terms, design, seeds=None):
    flagged = []
    for name, v in sorted(terms.items(), key=lambda kv: -kv[1]["relative"]):
        if v["changed"]:
            flagged += [p for p in TERMS[name][2] if p not in flagged]
    if flagged:
        names = flagged
        # parameters that cannot change any equation term at the same state (none today) are not needed
    else:
        names = [p for p, g in PARAM_GROUPS.items() if g & set(groups)]
    out = []
    for p in names:
        label, sub, unit, step, tol3, (lo, hi), inv = STATION_PARAM_SPECS[p]
        out.append(Candidate(p, label, sub, unit, step, tol3, getattr(design, p), lo, hi, inv,
                             (seeds or {}).get(p), scan=p in CAPACITY_PARAMS))
    return out


def diagnose_station(nominal, actual, *, parametric: bool = True, sample_dt: float = 20.0,
                     budget_s: float = 25.0, limits: StationLimits = StationLimits()) -> StationReport:
    """Residual diagnosis; when the actual run's space environment differs from the nominal one, a
    reference-environment re-run separates space-weather severity from station design margin."""
    rep = _diagnose_station(nominal, actual, parametric=parametric, sample_dt=sample_dt, budget_s=budget_s,
                            limits=limits)
    from .weather import STATION_ENV_FIELDS, space_weather_verdict
    dn, da = nominal.inputs["design"], actual.inputs["design"]
    env = {k: getattr(dn, k) for k in STATION_ENV_FIELDS if getattr(da, k) != getattr(dn, k)}
    if env and rep.anomaly:
        ref = rerun(actual, design=da.with_(**env))
        sn = Series.of(nominal)
        fa = [c["name"] for c in symptoms(Series.of(actual), sn, limits)[1] if not c["passed"]]
        fr = [c["name"] for c in symptoms(Series.of(ref), sn, limits)[1] if not c["passed"]]
        share = 0.0
        if rep.root_cause.get("kind") == "environment" or rep.root_cause.get("design_parameter") in env:
            share = 1.0
        sw = space_weather_verdict(dn, da, STATION_ENV_FIELDS, fa, fr, share,
                                   da.design.section("environment").get("space_weather_limits"))
        rep.space_weather = sw
        if sw and sw["kind"] == "design_margin" and rep.root_cause.get("kind") == "environment":
            rep.root_cause = {**rep.root_cause, "kind": "margin", "domain": "station design margin",
                              "summary": rep.root_cause["summary"].replace("not a design fault", "inside the "
                                                                           "design envelope, so a design-margin issue")}
    return rep


def _diagnose_station(nominal, actual, *, parametric: bool = True, sample_dt: float = 20.0,
                      budget_s: float = 25.0, limits: StationLimits = StationLimits()) -> StationReport:
    t_start = time.perf_counter()
    t_end = min(nominal.t[-1], actual.t[-1])
    grid = np.arange(0.0, t_end + 1e-9, sample_dt)
    sn, sa = Series.of(nominal), Series.of(actual)
    ref_y, _ = _interp(sn, grid)
    ch_n = channels(sn, ref_y, grid)
    res = residuals(channels(sa, ref_y, grid), ch_n)
    r = stack(res)
    peaks = {k: float(np.max(np.abs(v))) for k, v in res.items()}
    groups = deviating_groups(res)
    on_t, on_ch = onset(res, grid)
    sym, checks = symptoms(sa, sn, limits)
    nominal_events = tuple(nominal.inputs.get("events", ()))
    extra = [e for e in actual.inputs.get("events", ()) if e not in nominal_events]
    if not groups and not sym:
        return StationReport(False, None, None, [], checks, [], [], None, {}, None, [],
                             {"kind": "none", "domain": "none", "summary": "no anomaly"}, peaks,
                             elapsed_s=time.perf_counter() - t_start)

    # 3. event-only base: nominal design with the actual event list
    design0 = nominal.inputs["design"]
    if extra:
        base = run_station(design0, actual.inputs["t_end"], actual.inputs["dt"], events=actual.inputs["events"],
                           record_every=actual.inputs["record_every"])
        sb = Series.of(base)
        r_ev = stack(residuals(channels(sb, ref_y, grid), ch_n))
        event_share = max(0.0, 1.0 - float((r - r_ev) @ (r - r_ev)) / float(r @ r)) if float(r @ r) > 0 else 1.0
    else:
        base, sb, r_ev, event_share = nominal, sn, np.zeros_like(r), None
    r_rem = r - r_ev
    ch_b = channels(sb, ref_y, grid)

    # 4. equation terms on the actual states
    terms = term_attribution(actual, base)
    dom = _dominant_term(terms)

    # 5. parameters on the residual not explained by events
    # After CMG saturation / attitude loss the motion is chaotic; fit only the
    # deterministic window before the CMGs reach 90 % of the NOMINAL capacity or the
    # error first exceeds ATT_WINDOW_DEG (that is where the mechanism shows).
    window = np.ones(len(grid), bool)
    t_loss = None
    if "attitude/pointing loss" in sym:
        ys_a, att_a = _interp(sa, grid)
        h_cap = limits.max_wheel_frac * design0.wheel_h_max
        idx = np.flatnonzero((att_a > ATT_WINDOW_DEG) | (np.max(np.abs(ys_a[:, H]), axis=1) >= h_cap))
        if idx.size and idx[0] > 3:
            window[idx[0]:] = False
            t_loss = float(grid[idx[0]])
    wmask = np.tile(window, len(STATION_CHANNELS))

    ranking, alts = [], []
    rem_groups = deviating_groups(unstack(r_rem, len(grid)))
    if parametric and rem_groups and float(r_rem @ r_rem) > 1.0:
        cands = _candidates(rem_groups, terms, design0,
                            _seeds(actual, design0, limits) if "attitude/pointing loss" in sym else None)

        wgrid, wref = grid[window], ref_y[window]
        ch_bw = {k: v[window] for k, v in ch_b.items()}
        t_fit = float(wgrid[-1]) + 2.0 * actual.inputs["dt"]      # simulate only what is fitted

        def response(c, value):
            d = design0.with_(**{c.name: value})
            if c.name in POWER_THERMAL_PARAMS:
                s = Series(base.t, replay_power_thermal(base, d), sb.att, base)
                s.result = _CapProxy(base, d)
            else:
                s = Series.of(rerun(base, design=d, t_end=t_fit))
            return stack(residuals(channels(s, wref, wgrid), ch_bw))

        ranking, _, _ = fit_parameters(response, r_rem[wmask], cands, budget_s=max(budget_s - (time.perf_counter() - t_start), 2.0),
                                       refine_top=3, max_iter=8)
        alts = confusable(ranking)
        strip_internal(ranking)

    root, recs = _root_cause(actual, extra, event_share, ranking, alts, dom, groups, sym)
    if t_loss is not None and ranking and (root["kind"] != "event" or "secondary" in root):
        root["fit_window_s"] = [0.0, t_loss]
        root["summary"] += f" (fitted on t < {t_loss:.0f} s, before CMG saturation / attitude loss)"
    return StationReport(True, on_t, on_ch, sym, checks, groups, [e.__class__.__name__ for e in extra], event_share,
                         terms, dom, ranking, root, peaks, recs, time.perf_counter() - t_start)


class _CapProxy:
    """Result stand-in for a replayed series: battery capacity of the replay design."""

    def __init__(self, base, design):
        self._m = base.model_at(0.0).replace(design=design)

    def model_at(self, t):
        return self._m


def _fault_text(b):
    return (f"'{b['label']}' off nominal by {b['estimated_delta']:+.4g} {b['unit']} "
            f"(R²={b['r2']:.2f}, {abs(b['z']):.1f}σ)")


def _root_cause(actual, extra, event_share, ranking, alts, dom, groups, sym):
    recs = []
    best = ranking[0] if ranking and ranking[0]["refined"] and ranking[0]["r2"] >= R2_ACCEPT else None
    eq = f" Equation: {dom}." if dom else ""
    alt_txt = ""
    if extra and event_share is not None and event_share >= EVENT_SHARE:
        cause = {"kind": "event", "domain": "orbital event", "design_parameter": None,
                 "summary": f"{_event_summary(actual, extra)} — accounts for {_share(event_share)} of the residual; "
                            f"affected: {', '.join(groups) or ', '.join(sym)}."}
        if best and abs(best["z"]) > Z_TOLERANCE and best["param"] not in ENVIRONMENT_PARAMS:
            dom2 = f"station {best['subsystem']} design"
            cause["secondary"] = {"domain": dom2, "design_parameter": best["param"],
                                  "summary": f"independent of the events, {_fault_text(best)}.{eq}"}
            cause["summary"] += " Additionally: " + cause["secondary"]["summary"]
            cause["domain"] += " + " + dom2
        if "attitude/pointing loss" in sym:
            recs.append("Momentum management: desaturate the CMGs (thrusters) or fly a torque-equilibrium attitude.")
        if "power shortfall" in sym:
            recs.append("Shed load / re-plan power for the reduced array area.")
        if "thermal violation" in sym:
            recs.append("Reduce heat load or restore radiator capacity.")
        return cause, recs
    if best and alts:
        group = [best] + [b for b in ranking if b["param"] in alts]
        domains = []
        for b in group:
            d = "environment" if b["param"] in ENVIRONMENT_PARAMS else f"station {b['subsystem']} design"
            if d not in domains:
                domains.append(d)
        readings = "; or ".join(
            f"{_fault_text(b)}{' — within natural variability' if b['param'] in ENVIRONMENT_PARAMS and abs(b['z']) <= Z_TOLERANCE else ''}"
            for b in sorted(group, key=lambda b: abs(b["z"])))
        cause = {"kind": "ambiguous", "domain": " | ".join(domains), "design_parameter": None,
                 "candidates": [b["param"] for b in group],
                 "summary": f"equally explained by: {readings}. These parameters enter the equations only as a "
                            f"product, so this residual cannot separate them; independent data are needed.{eq}"}
        recs.append("Separate them with an independent measurement (e.g. density from other spacecraft or an "
                    "accelerometer, or a drag-coefficient check in a different attitude).")
        return cause, recs
    if best:
        z = abs(best["z"])
        if best["param"] in ENVIRONMENT_PARAMS:
            cause = {"kind": "environment", "domain": "environment", "design_parameter": best["param"],
                     "summary": f"environment off-nominal: {_fault_text(best)}; not a design fault.{eq}{alt_txt}"}
        elif z <= Z_TOLERANCE and sym:
            cause = {"kind": "margin", "domain": "station design margin", "design_parameter": best["param"],
                     "summary": f"{_fault_text(best)} is within its ±3σ tolerance, yet it causes "
                                f"{', '.join(sym)}: the design has no margin for its own tolerance.{eq}"}
            recs.append(f"Tighten the {best['label']} tolerance or add capacity in the affected subsystem "
                        f"({', '.join(sym)}).")
        elif z <= Z_TOLERANCE:
            cause = {"kind": "dispersion", "domain": "within tolerance", "design_parameter": best["param"],
                     "summary": f"{_fault_text(best)} is within its ±3σ tolerance: build scatter.{eq}{alt_txt}"}
        else:
            cause = {"kind": "parameter", "domain": f"station {best['subsystem']} design",
                     "design_parameter": best["param"],
                     "summary": f"{best['subsystem']} design fault: {_fault_text(best)}; "
                                f"symptoms: {', '.join(sym) or 'residual only'}.{eq}{alt_txt}"}
            recs.append(f"Correct {best['label']}: estimated {best['nominal'] + best['estimated_delta']:.4g} "
                        f"{best['unit']} vs design {best['nominal']:.4g} (tolerance ±{3 * best['sigma']:.3g}).")
        if alts:
            cause["confusable_with"] = alts
        return cause, recs
    return ({"kind": "unexplained", "domain": "unexplained", "design_parameter": None,
             "summary": f"deviation in {', '.join(groups)} not explained by one design parameter or event.{eq}"},
            recs)
