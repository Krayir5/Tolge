"""Propellant / propulsion root cause (designs with a ``propulsion`` section).

The actual run's propulsion summary (physics.propulsion.PropulsionMonitor) is
compared with the nominal design flown without events. The findings:

* premature fuel depletion: a shorter burn or less total impulse. The lost
  propellant is split into a budget, ΔM = leaked + under-loaded + stranded
  (left in the other role's tanks when one role ran dry, i.e. an off-nominal
  mixture ratio or an uneven leak) + extra burned (higher thrust). The largest
  item is the cause. One counterfactual re-flight with that cause removed
  confirms that the burn comes back.
* fuel leak: leaked mass, the venting push and the torque it makes.
* slosh / CG-shift instability: peak slosh torque against the RCS authority,
  peak body rate during the burn, and the lateral CM offset from asymmetric
  draining. A counterfactual with 10× slosh damping (baffles) separates slosh
  from the rest.
* poor sea-level→vacuum Isp margin: the back-pressure loss ∫p_a A_e/m dt as a
  share of the ideal (vacuum) Δv. The nozzle exit pressure is compared with the
  burn-averaged ambient pressure (the optimum) and with the Summerfield
  separation limit p_e < 0.4 p_a at lift-off.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field, replace

import numpy as np

from physics.constants import R_EARTH

SEVERITY = {"info": 0, "warning": 1, "critical": 2}


def _apogee(r):
    return float(np.max(np.linalg.norm(r.y[:, 0:3], axis=1)) - R_EARTH)


@dataclass
class PropulsionReport:
    findings: list
    root_cause: dict | None
    actual: dict
    nominal: dict
    counterfactuals: list = field(default_factory=list)
    elapsed_s: float = 0.0

    @property
    def anomaly(self) -> bool:
        return any(SEVERITY[f["severity"]] >= 1 for f in self.findings)

    def text(self) -> str:
        a = self.actual
        L = []
        if self.root_cause:
            L.append(f"PROPULSION ROOT CAUSE [{self.root_cause['kind']}]: {self.root_cause['summary']}")
        else:
            L.append("PROPULSION: no propellant-related anomaly.")
        burn = a.get("burn_time")
        nb = self.nominal.get("burn_time")
        L.append(f"{a['propellant']} ({a['type']}): burn {burn:.1f} s (nominal {nb:.1f} s), "
                 f"Isp {a['isp_sl']:.0f}→{a['isp_vac']:.0f} s SL→vac, back-pressure loss "
                 f"{a['pressure_loss_dv']:.0f} of {a['ideal_dv']:.0f} m/s." if burn is not None and nb else
                 f"{a['propellant']} ({a['type']}).")
        for f in self.findings:
            L.append(f"- [{f['severity']}] {f['title']}: {f['summary']}")
        for c in self.counterfactuals:
            L.append(f"  counterfactual '{c['change']}': {c['result']}")
        for f in self.findings:
            if f.get("recommendation"):
                L.append(f"→ {f['recommendation']}")
        return "\n".join(L)

    def to_dict(self):
        return {"anomaly": self.anomaly, "findings": self.findings, "root_cause": self.root_cause,
                "actual": self.actual, "nominal": self.nominal, "counterfactuals": self.counterfactuals,
                "elapsed_s": self.elapsed_s, "text": self.text()}


def _consumed(s):
    return sum(t["load"] - t["left"] for t in s["tanks"].values() if t["role"] != "rcs")


def _stranded(s):
    """Usable propellant left in tanks above their residual after a depletion flameout."""
    if not s.get("flameout") or s["flameout"]["cause"] != "depletion":
        return 0.0
    return sum(max(t["left"] - t["residual"], 0.0) for t in s["tanks"].values() if t["role"] != "rcs")


# Mission settings, not perturbations: the reference flight keeps them (same site, azimuth, target orbit).
MISSION_PARAMS = ("launch_lat_deg", "launch_azimuth_deg", "target_perigee_km", "target_apogee_km")


def _nominal_params(params):
    from physics.scenario import DesignParams
    return DesignParams.from_preset(params.preset).with_(**{k: getattr(params, k) for k in MISSION_PARAMS})


def _nominal_scenario(scenario):
    return replace(scenario, params=_nominal_params(scenario.params), events=())


def diagnose_propulsion(scenario, actual=None, nominal=None, *, budget_s: float = 20.0,
                        counterfactuals: bool = True) -> PropulsionReport | None:
    t0 = time.perf_counter()
    if not scenario.params.design.section("propulsion"):
        return None
    actual = actual if actual is not None else scenario.run()
    nominal = nominal if nominal is not None else _nominal_scenario(scenario).run()
    A, N = actual.propulsion, nominal.propulsion
    if A is None or N is None:
        return None
    p, pn = scenario.params, _nominal_params(scenario.params)
    bN0 = N.get("burn_time") or 0.0
    t_cf = min(scenario.t_end, (N.get("ignition_t") or 0.0) + 1.15 * bN0 + 5.0) if bN0 > 0 else scenario.t_end

    def fly(s):                         # counterfactuals only need the burn (+ margin), not the coast
        from physics.guard import SimulationAborted
        try:
            return replace(s, t_end=t_cf).run()
        except SimulationAborted as exc:   # e.g. the counterfactual vehicle tumbles: report, don't crash
            cfs.append({"change": "(aborted)", "result": str(exc)})
            return None

    def v_end(r):
        return float(np.linalg.norm(r.y[-1, 3:6] - np.cross([0, 0, 7.2921159e-5], r.y[-1, 0:3])))
    leaks = [e for e in scenario.events if type(e).__name__ == "FuelLeak"]
    findings, cfs = [], []
    over = lambda: time.perf_counter() - t0 > budget_s                 # noqa: E731

    # ---------------------------------------------------------------- premature depletion
    bA, bN = A.get("burn_time") or 0.0, N.get("burn_time") or 0.0
    early = A["flameout"] is not None and A["flameout"]["cause"] == "depletion" and bN > 0 and bA < 0.97 * bN
    if early or (N["total_impulse"] > 0 and A["total_impulse"] < 0.97 * N["total_impulse"]
                 and not (A.get("cutoff_t") is not None)):
        loadA = sum(t["load"] for t in A["tanks"].values() if t["role"] != "rcs")
        loadN = sum(t["load"] for t in N["tanks"].values() if t["role"] != "rcs")
        stranded = max(_stranded(A) - _stranded(N), 0.0)
        mr_changed = abs(A["mixture_ratio"] / max(N["mixture_ratio"], 1e-12) - 1.0) > 1e-6 if N["mixture_ratio"] else False
        budget = {
            # propellant stranded when one role ran dry: from the commanded mixture ratio if it was
            # changed, else from whatever drained one role faster (a leak) or loaded it short
            "leak": A["leaked_kg"] + (0.0 if mr_changed else stranded * (A["leaked_kg"] > 0)),
            "under_loading": max(loadN - loadA, 0.0) + (0.0 if mr_changed or A["leaked_kg"] > 0 else stranded),
            "mixture_ratio": stranded if mr_changed else 0.0,
        }
        total_lost = max(_consumed(N) + _stranded(N) - (_consumed(A) - A["leaked_kg"]), 1e-9)
        cause = max(budget, key=budget.get)
        if budget[cause] <= 0.05 * total_lost:
            cause = "consumption"
        empty = (A["flameout"] or {}).get("tanks", {})
        dry = [n for n, t in A["tanks"].items() if t["role"] != "rcs" and t["left"] <= t["residual"] + 1e-6]
        txt = {"leak": f"{A['leaked_kg']:.0f} kg leaked overboard" + (
                   f", stranding {stranded:.0f} kg in the other tanks" if stranded > 1 and not mr_changed else ""),
               "under_loading": f"tanks loaded {budget['under_loading']:.0f} kg short "
                                f"(propellant_load_scale {p.propellant_load_scale:g})",
               "mixture_ratio": f"{budget['mixture_ratio']:.0f} kg stranded in the other tanks when "
                                f"{', '.join(dry)} ran dry (mixture ratio {A['mixture_ratio']:.2f} vs "
                                f"optimum {A['mixture_opt']:.2f})",
               "consumption": "higher consumption than nominal (thrust / Isp)"}[cause]
        rec = {"leak": "Find and fix the leak; a leaking stage should cut off and abort, not fly on.",
               "under_loading": "Load the tanks to the nominal level; add a load check to the launch-commit list.",
               "mixture_ratio": f"Run the engine at the loaded mixture ratio {A['mixture_opt']:.2f} (or load the tanks "
                                f"for the commanded one) so both run dry together.",
               "consumption": "Check thrust / Isp against the engine acceptance test."}[cause]
        findings.append({
            "kind": "premature_depletion", "severity": "critical" if bA < 0.9 * bN else "warning",
            "title": "premature fuel depletion",
            "summary": f"burn ended at {bA:.1f} s instead of {bN:.1f} s ({(bA / bN - 1) * 100:+.0f} %): {txt}. "
                       f"Tanks at flameout: " + ", ".join(f"{k} {v:.0f} kg" for k, v in empty.items()) + ".",
            "evidence": {"budget_kg": budget, "burn_time": bA, "nominal_burn_time": bN,
                         "impulse_ratio": A["total_impulse"] / max(N["total_impulse"], 1e-9)},
            "cause": cause, "recommendation": rec})

    # ---------------------------------------------------------------- leak
    if A["leaked_kg"] > 0:
        lk = [e for e in actual.events if e["kind"] == "leak"]
        f_vent = sum(e["vent_force_N"] for e in lk)
        findings.append({
            "kind": "fuel_leak", "severity": "critical",
            "title": "fuel leak",
            "summary": f"{A['leaked_kg']:.0f} kg vented from {', '.join(e['tank'] for e in lk)} "
                       f"(from t={lk[0]['t']:.1f} s; venting push {f_vent:.0f} N at the tank wall)." if lk else
                       f"{A['leaked_kg']:.0f} kg vented.",
            "evidence": {"leaked_kg": A["leaked_kg"], "vent_force_N": f_vent}, "cause": "leak",
            "recommendation": None})

    # ---------------------------------------------------------------- slosh / CG shift
    ctrl = max(p.control_torque_max, 1e-9)
    slosh_ratio = A["max_slosh_torque"] / ctrl
    rate_ratio = A["max_rate_burn"] / max(N["max_rate_burn"], 1e-3)
    cg_shift = A["max_cg_lateral_m"] - N["max_cg_lateral_m"]
    torque_ratio = A["max_slosh_torque"] / max(N["max_slosh_torque"], 1e-6)
    if slosh_ratio > 0.3 or (A["max_slosh_amp"] > 0.3 and rate_ratio > 1.5):
        sev = "critical" if slosh_ratio > 1.0 else "warning"
        if torque_ratio < 1.5 and rate_ratio < 1.3:
            sev = "info"                 # the nominal design sees the same slosh here: conditions, not a fault
        f = {"kind": "slosh", "severity": sev, "title": "propellant slosh",
             "summary": f"slosh torque peaked at {A['max_slosh_torque']:.0f} N·m (t={A['slosh_peak_t']:.1f} s), "
                        f"{slosh_ratio:.0%} of the {ctrl:.0f} N·m RCS authority; slosh amplitude "
                        f"{A['max_slosh_amp']:.0%} of the tank radius; peak rate {A['max_rate_burn']:.3f} rad/s "
                        f"(nominal {N['max_rate_burn']:.3f}).",
             "evidence": {"slosh_torque": A["max_slosh_torque"], "ratio": slosh_ratio, "rate_ratio": rate_ratio},
             "cause": "slosh", "recommendation": None}
        if sev == "info":
            f["summary"] += (f" The nominal design shows the same ({N['max_slosh_torque']:.0f} N·m, "
                             f"{N['max_rate_burn']:.3f} rad/s): driven by the flight conditions, not a propellant fault.")
        r = None
        if counterfactuals and not over() and sev != "info":
            r = fly(replace(scenario, params=p.with_(slosh_damping_scale=p.slosh_damping_scale * 10.0)))
        if r is not None:
            red = 1.0 - r.propulsion["max_rate_burn"] / max(A["max_rate_burn"], 1e-9)
            cfs.append({"change": "10× slosh damping (baffles)",
                        "result": f"peak rate {r.propulsion['max_rate_burn']:.3f} rad/s ({-red:+.0%}), slosh torque "
                                  f"{r.propulsion['max_slosh_torque']:.0f} N·m"})
            f["evidence"]["baffle_rate_reduction"] = red
            if red > 0.2:
                f["recommendation"] = (f"Add slosh baffles (damping ratio ≥ {0.1 * p.slosh_damping_scale:.2f}, "
                                       f"10× now): the peak rate drops {red:.0%}.")
            else:
                f["severity"] = "info" if sev == "warning" else sev
                f["summary"] += " Baffles hardly change the rates: slosh is a symptom, not the driver."
        findings.append(f)
    if cg_shift > 0.005:
        F = A.get("total_impulse", 0.0) / max(A.get("burn_time") or 1.0, 1e-9)
        arm_torque = F * cg_shift
        findings.append({
            "kind": "cg_shift", "severity": "critical" if arm_torque > ctrl else "warning",
            "title": "lateral CG shift (asymmetric drain)",
            "summary": f"the CM moved {cg_shift * 1e3:.0f} mm off the thrust line; at the mean thrust "
                       f"{F / 1e3:.1f} kN that is a {arm_torque:.0f} N·m disturbance vs {ctrl:.0f} N·m of RCS authority.",
            "evidence": {"cg_lateral_m": A["max_cg_lateral_m"], "nominal_m": N["max_cg_lateral_m"],
                         "torque": arm_torque},
            "cause": "leak" if A["leaked_kg"] > 0 else "cg_shift",
            "recommendation": "Drain side-by-side tanks evenly (cross-feed) or gimbal the engine through the CM."})

    # ---------------------------------------------------------------- Isp margin
    if A["ideal_dv"] > 0:
        loss = A["pressure_loss_dv"] / A["ideal_dv"]
        pe = A["exit_pressure_kpa"]
        pbest = A.get("p_amb_mean_kpa")
        sep = pe < 0.4 * 101.325
        if loss > 0.05 or sep:
            findings.append({
                "kind": "isp_margin", "severity": "warning" if loss > 0.08 or sep else "info",
                "title": "sea-level→vacuum Isp margin",
                "summary": f"back-pressure cost {A['pressure_loss_dv']:.0f} m/s ({loss:.0%} of the ideal "
                           f"{A['ideal_dv']:.0f} m/s); Isp at lift-off {A['isp_liftoff']:.0f} s vs vacuum "
                           f"{A['isp_vac']:.0f} s" + (f"; exit pressure {pe:.0f} kPa < 0.4·p_SL: flow separation "
                                                      f"risk at lift-off" if sep else "") + ".",
                "evidence": {"loss_fraction": loss, "exit_pressure_kpa": pe, "p_amb_mean_kpa": pbest},
                "cause": "nozzle",
                "recommendation": (f"Size the nozzle for ≈{pbest:.0f} kPa exit pressure (burn-averaged ambient)"
                                   f" or use an altitude-compensating nozzle." if pbest else None)})

    # ---------------------------------------------------------------- throttle
    for td in A["throttle_down"]:
        if td["reason"].endswith("_at_min"):
            findings.append({"kind": "throttle_floor", "severity": "warning", "title": "throttle at its floor",
                             "summary": f"the {td['reason'][:-7].replace('_', '-')} limit wanted less thrust than "
                                        f"the minimum throttle from t={td['t']:.1f} s: the limit was exceeded.",
                             "cause": "design", "recommendation": "Lower the minimum throttle or the ascent loads."})
            break

    # ---------------------------------------------------------------- root cause
    root = None
    ranked = sorted(findings, key=lambda f: -SEVERITY[f["severity"]])
    if ranked and SEVERITY[ranked[0]["severity"]] >= 1:
        f = ranked[0]
        kind = f.get("cause")
        root = {"kind": kind, "finding": f["kind"], "summary": f"{f['title']}: {f['summary']}"}
        if kind == "leak" and leaks:
            root["event"] = "fuel leak"
        elif kind in ("under_loading", "mixture_ratio"):
            root["design_parameter"] = "propellant_load_scale" if kind == "under_loading" else "mixture_ratio_scale"
        if counterfactuals and not over() and f["kind"] == "premature_depletion" and kind in (
                "leak", "under_loading", "mixture_ratio"):
            fix = (replace(scenario, events=tuple(e for e in scenario.events if e not in leaks)) if kind == "leak"
                   else replace(scenario, params=p.with_(**{root["design_parameter"]:
                                                            getattr(pn, root["design_parameter"])})))
            r = fly(fix)
            if r is None:
                return PropulsionReport(findings, root, A, N, cfs, time.perf_counter() - t0)
            b = r.propulsion.get("burn_time") or 0.0
            ia = int(np.searchsorted(actual.t, r.t[-1]))
            v_act = float(np.linalg.norm(actual.y[min(ia, len(actual.t) - 1), 3:6]
                                         - np.cross([0, 0, 7.2921159e-5], actual.y[min(ia, len(actual.t) - 1), 0:3])))
            cfs.append({"change": {"leak": "without the leak", "under_loading": "nominal tank load",
                                   "mixture_ratio": "nominal mixture ratio"}[kind],
                        "result": f"burn {b:.1f} s (nominal {bN:.1f} s); speed at t={r.t[-1]:.0f} s "
                                  f"{v_end(r):.0f} m/s (actual {v_act:.0f} m/s)"})
            root["confirmed"] = bool(bN > 0 and b > 0.97 * bN)
    return PropulsionReport(findings, root, A, N, cfs, time.perf_counter() - t0)
