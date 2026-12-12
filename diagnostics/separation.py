"""Separation and orbit-insertion diagnosis.

Reads ``SimResult.separation`` (physics.separation.SeparationMonitor) and checks every
separation against ``SeparationLimits``:

* stage separation — premature (propellant still in the jettisoned stage, engine still
  firing), late (burnout → separation coast: gravity loss g·sinγ·Δt), insufficient
  separation impulse (opening speed / distance gained before upper-stage ignition: recontact
  and plume impingement), asymmetric separation (tip-off rate Δω = I⁻¹(ρ × J), lateral CG jump);
* fairing — off too early (dynamic pressure / altitude: payload heating and loads), too late
  (dead mass carried), never jettisoned, halves closing on the vehicle, asymmetric push;
* payload deployment — not deployed, deployed under the fairing, too weak a push, tip-off
  rates above the satellite's acquisition capability;
* insertion — target orbit missed (perigee / apogee error), no insertion, short-lived orbit.

When a separation fault parameter is set (DesignParams sep_*, stage_sep_*, fairing_*), the
root cause is confirmed with a counterfactual flight without it (within ``budget_s``).
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field, replace

from physics.constants import G0

SEVERITY = {"info": 0, "warning": 1, "critical": 2}
FAULT_PARAMS = {"sep_impulse_scale": 1.0, "sep_offset_m": 0.0, "fairing_asymmetry": 0.0,
                "stage_sep_extra_delay_s": 0.0, "stage_sep_timer_s": 0.0, "fairing_alt_km": 0.0}
# which fault parameters can explain which finding kind
EXPLAINS = {"premature_separation": ("stage_sep_timer_s",), "late_separation": ("stage_sep_extra_delay_s",),
            "insufficient_separation": ("sep_impulse_scale",), "asymmetric_separation": ("sep_offset_m",),
            "fairing_early": ("fairing_alt_km",), "fairing_late": ("fairing_alt_km",),
            "fairing_never": ("fairing_alt_km",), "fairing_recontact": ("sep_impulse_scale", "fairing_asymmetry"),
            "fairing_asymmetric": ("fairing_asymmetry", "sep_offset_m"),
            "payload_weak": ("sep_impulse_scale",), "payload_tipoff": ("sep_offset_m",),
            "missed_insertion": tuple(FAULT_PARAMS), "no_insertion": tuple(FAULT_PARAMS),
            "short_lived_orbit": tuple(FAULT_PARAMS), "not_deployed": tuple(FAULT_PARAMS)}


@dataclass
class SeparationReport:
    findings: list
    root_cause: dict | None
    records: list
    entities: list
    insertion: dict | None
    target: tuple | None
    handoff: dict | None
    counterfactuals: list = field(default_factory=list)
    elapsed_s: float = 0.0

    @property
    def anomaly(self) -> bool:
        return any(SEVERITY[f["severity"]] >= 1 for f in self.findings)

    def text(self) -> str:
        L = []
        if self.root_cause:
            L.append(f"SEPARATION ROOT CAUSE [{self.root_cause['kind']}]: {self.root_cause['summary']}")
        else:
            L.append("SEPARATION: all separations and the insertion within limits.")
        for r in self.records:
            L.append(f"  {r['t']:7.1f} s  {r['label']:<20} alt {r['alt_km']:6.1f} km, q {r['q_kpa']:.3f} kPa, "
                     f"Δm {r['dm']:+.0f} kg, Δv_rel {r.get('sep_dv_mps', 0):.2f} m/s, tip-off {r['d_omega_dps']:.2f} °/s"
                     + (f", clearance at ignition {r['clearance_at_ignition_m']:.2f} m"
                        if r.get("clearance_at_ignition_m") is not None else ""))
        if self.insertion:
            o = self.insertion
            tgt = f" (target {self.target[0]:.0f} × {self.target[1]:.0f} km)" if self.target else ""
            L.append(f"  insertion: {o['perigee_km']:.0f} × {o['apogee_km']:.0f} km, i {o['inclination_deg']:.1f}°{tgt}")
        for e in self.entities:
            where = (f"impact t {e['impact_t']:.0f} s at {e['impact_lat_deg']:.2f}°, {e['impact_lon_deg']:.2f}°"
                     if e["status"] == "impacted" else
                     f"{e['status']} ({e.get('perigee_km', float('nan')):.0f} × {e.get('apogee_km', float('nan')):.0f} km)")
            L.append(f"  piece {e['name']} ({e['mass']:.0f} kg): {where}")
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
                "records": self.records, "entities": self.entities, "insertion": self.insertion,
                "target": self.target, "handoff": self.handoff, "counterfactuals": self.counterfactuals,
                "text": self.text()}


def _f(kind, severity, title, summary, recommendation=None, **data):
    return {"kind": kind, "severity": severity, "title": title, "summary": summary,
            "recommendation": recommendation, **data}


def check(sep: dict, isp: float = 300.0) -> list:
    """Findings from a separation summary (no re-runs)."""
    L = sep["limits"]
    out = []
    recs = sep["records"]
    for r in recs:
        if r["sep"] == "stage":
            k = r.get("stage", 1)
            frac = r.get("propellant_jettisoned_frac", 0.0)
            if r.get("firing_at_sep") or frac > L["max_premature_prop_frac"]:
                m_left = r.get("propellant_jettisoned", 0.0)
                m_b = r["mass_before"]
                dv = isp * G0 * math.log(m_b / max(m_b - m_left, 1e-9)) if m_left > 0 else 0.0
                out.append(_f("premature_separation", "critical", f"premature stage-{k} separation",
                              f"stage {k} separated at {r['t']:.1f} s with {m_left:.0f} kg ({frac:.0%}) of its propellant"
                              + (" while the engine was still firing" if r.get("firing_at_sep") else "")
                              + f": ≈{dv:.0f} m/s of Δv thrown away",
                              "Trigger separation on burnout (thrust decay / tank depletion sensing), not on a timer.",
                              t=r["t"], value=frac, limit=L["max_premature_prop_frac"], dv_lost_mps=dv))
            bo = r.get("burnout_t")
            if bo is not None and r["t"] - bo > L["max_sep_delay_s"]:
                coast = r["t"] - bo + r.get("ignition_delay_s", 0.0)
                loss = 9.81 * math.sin(math.radians(max(r.get("fpa_deg", 0.0), 0.0))) * coast
                out.append(_f("late_separation", "warning", f"late stage-{k} separation",
                              f"{r['t'] - bo:.1f} s from burnout to separation (limit {L['max_sep_delay_s']:.1f} s); "
                              f"{coast:.1f} s unpowered at γ = {r.get('fpa_deg', 0):.1f}°: ≈{loss:.0f} m/s gravity loss",
                              "Shorten the separation sequence (pyro timing after burnout detection).",
                              t=r["t"], value=r["t"] - bo, limit=L["max_sep_delay_s"], dv_lost_mps=loss))
            cl = r.get("clearance_at_ignition_m")
            if r.get("sep_dv_mps", 0.0) < L["min_stage_dv_mps"] or (cl is not None and cl < L["min_clearance_m"]):
                out.append(_f("insufficient_separation", "critical", f"insufficient stage-{k} separation impulse",
                              f"opening speed {r.get('sep_dv_mps', 0):.2f} m/s (≥ {L['min_stage_dv_mps']:.2f}), "
                              + (f"only {cl:.2f} m gained before stage-{k + 1} ignition (≥ {L['min_clearance_m']:.1f} m): "
                                 if cl is not None else "")
                              + "recontact / plume impingement on the spent stage",
                              "Stronger separation springs or retro motors on the spent stage, or a longer ignition delay.",
                              t=r["t"], value=r.get("sep_dv_mps", 0.0), limit=L["min_stage_dv_mps"], clearance_m=cl))
            if r["d_omega_dps"] > L["max_tipoff_dps"] or r["lateral_cg_m"] > L["max_lateral_cg_m"]:
                out.append(_f("asymmetric_separation", "warning", f"asymmetric stage-{k} separation",
                              f"tip-off {r['d_omega_dps']:.2f} °/s (≤ {L['max_tipoff_dps']:.1f}), lateral CG jump "
                              f"{r['lateral_cg_m'] * 100:.1f} cm (≤ {L['max_lateral_cg_m'] * 100:.0f} cm): the upper stage "
                              "lights with an attitude error",
                              "Balance the separation springs around the axis (force line through the CMs).",
                              t=r["t"], value=r["d_omega_dps"], limit=L["max_tipoff_dps"]))
        elif r["sep"] == "fairing":
            if r["q_kpa"] > L["fairing_max_q_kpa"] or r["alt_km"] < L["fairing_min_alt_km"]:
                out.append(_f("fairing_early", "critical", "fairing jettisoned too early",
                              f"off at {r['alt_km']:.1f} km with q = {r['q_kpa']:.2f} kPa (limits ≥ {L['fairing_min_alt_km']:.0f} km, "
                              f"≤ {L['fairing_max_q_kpa']:.1f} kPa): aerodynamic heating and loads on the bare payload",
                              "Jettison above ~100 km once the free-molecular heating flux is below ~1.1 kW/m².",
                              t=r["t"], value=r["q_kpa"], limit=L["fairing_max_q_kpa"]))
            elif r["alt_km"] > L["fairing_late_alt_km"]:
                out.append(_f("fairing_late", "warning", "fairing jettisoned late",
                              f"{-r['dm']:.0f} kg of fairing carried up to {r['alt_km']:.0f} km "
                              f"(no aerodynamic need above ~{L['fairing_min_alt_km'] + 30:.0f} km): payload mass lost",
                              "Jettison the fairing as soon as heating allows.", t=r["t"], value=r["alt_km"],
                              limit=L["fairing_late_alt_km"]))
            if r["d_omega_dps"] > L["max_tipoff_dps"] or r.get("dv_vehicle_mps", 0) > 0.05:
                out.append(_f("fairing_asymmetric", "warning", "asymmetric fairing jettison",
                              f"net push {r.get('dv_vehicle_mps', 0):.3f} m/s and tip-off {r['d_omega_dps']:.2f} °/s on the "
                              "vehicle: the halves did not open evenly",
                              "Check the fairing half springs / hinge release timing.",
                              t=r["t"], value=r["d_omega_dps"], limit=L["max_tipoff_dps"]))
        elif r["sep"] == "upper_stage":
            if r.get("sep_dv_mps", 0.0) < L["payload_min_dv_mps"]:
                out.append(_f("payload_weak", "critical", "payload pushed off too weakly",
                              f"satellite/upper-stage opening speed {r.get('sep_dv_mps', 0):.2f} m/s "
                              f"(≥ {L['payload_min_dv_mps']:.2f}): recontact risk before the collision-avoidance burn",
                              "Check the payload adapter springs (clamp band release).",
                              t=r["t"], value=r.get("sep_dv_mps", 0.0), limit=L["payload_min_dv_mps"]))
            tip = (r.get("handoff") or {}).get("tipoff_dps", r["d_omega_dps"])
            if tip > L["payload_max_tipoff_dps"]:
                out.append(_f("payload_tipoff", "warning", "high satellite tip-off rate",
                              f"satellite tumbling at {tip:.2f} °/s after release (acquisition capability "
                              f"{L['payload_max_tipoff_dps']:.1f} °/s)",
                              "Balance the adapter springs around the satellite's CM; null rates before release.",
                              t=r["t"], value=tip, limit=L["payload_max_tipoff_dps"]))
    # pieces closing on the vehicle in the first seconds
    for e in sep["entities"]:
        mo = e.get("min_opening_m")
        if mo is not None and mo < -0.5 and e["kind"] == "fairing":
            out.append(_f("fairing_recontact", "critical", f"{e['name']} closes on the vehicle",
                          f"lateral clearance fell {-mo:.2f} m below its value at release: recontact with the payload",
                          "Stronger / even fairing springs.", value=mo))
    kinds = [r["sep"] for r in recs]
    deployed = sep.get("deployed_t") is not None
    if sep.get("fairing_planned") and "fairing" not in kinds and (deployed or sep.get("insertion")):
        out.append(_f("fairing_never", "critical", "fairing never jettisoned",
                      f"the fairing was still on at {'deployment' if deployed else 'insertion'} "
                      f"(jettison altitude {sep['config']['fairing_alt_km']:.0f} km)"
                      + (": the satellite was released into it" if deployed else ""),
                      "Set the jettison altitude below the insertion altitude.", value=None))
    if sep.get("payload_planned") and not deployed:
        out.append(_f("not_deployed", "critical", "satellite not deployed",
                      "the flight ended without releasing the payload (no orbit insertion / last burn not finished)",
                      "Check the insertion and the deployment sequence.", value=None))
    tgt, ins = sep.get("target"), sep.get("insertion")
    if tgt:
        if not ins:
            out.append(_f("no_insertion", "critical", "target orbit not reached",
                          f"the upper stage never reached the energy of the {tgt[0]:.0f} × {tgt[1]:.0f} km orbit",
                          "More upper-stage Δv (propellant, Isp) or a lower target.", value=None))
        else:
            dp, da = ins["perigee_km"] - tgt[0], ins["apogee_km"] - tgt[1]
            if max(abs(dp), abs(da)) > L["insertion_tol_km"]:
                out.append(_f("missed_insertion", "warning" if ins["perigee_km"] > L["min_perigee_km"] else "critical",
                              "insertion orbit missed",
                              f"{ins['perigee_km']:.0f} × {ins['apogee_km']:.0f} km instead of {tgt[0]:.0f} × {tgt[1]:.0f} km "
                              f"(perigee {dp:+.0f} km, apogee {da:+.0f} km; tolerance ±{L['insertion_tol_km']:.0f} km): "
                              "the cutoff hit the energy with radial velocity left over",
                              "Closed-loop insertion guidance (target radius and flight-path angle, not just energy).",
                              value=max(abs(dp), abs(da)), limit=L["insertion_tol_km"], perigee_err_km=dp, apogee_err_km=da))
    if ins and ins["perigee_km"] < L["min_perigee_km"]:
        out.append(_f("short_lived_orbit", "critical" if ins["perigee_km"] < 120 else "warning", "short-lived orbit",
                      f"perigee {ins['perigee_km']:.0f} km (< {L['min_perigee_km']:.0f} km): drag brings the satellite "
                      "down within days to weeks", "Raise the perigee (circularisation burn).",
                      value=ins["perigee_km"], limit=L["min_perigee_km"]))
    return sorted(out, key=lambda f: -SEVERITY[f["severity"]])


def diagnose_separation(scenario, actual=None, *, budget_s: float = 20.0,
                        counterfactuals: bool = True) -> SeparationReport | None:
    t0 = time.perf_counter()
    actual = actual if actual is not None else scenario.run()
    t_cf = time.perf_counter()                  # the counterfactual budget starts after the actual flight
    sep = actual.separation
    if sep is None:
        return None
    eng = scenario.params.design.section("propulsion") or {}
    isp = float(eng.get("isp_vac", scenario.params.design.section("engine").get("isp", 300.0)))
    findings = check(sep, isp)
    root = None
    for f in findings:
        if SEVERITY[f["severity"]] >= 1:
            root = {"kind": f["kind"], "summary": f["summary"], "severity": f["severity"]}
            break
    cfs = []
    p = scenario.params
    if counterfactuals and root is not None:
        suspects = [k for k in EXPLAINS.get(root["kind"], ()) if getattr(p, k) != FAULT_PARAMS[k]]
        for k in suspects:
            if time.perf_counter() - t_cf > budget_s:
                break
            alt = replace(scenario, params=p.with_(**{k: FAULT_PARAMS[k]}))
            r = alt.run()
            still = [f for f in check(r.separation, isp) if f["kind"] == root["kind"]] if r.separation else []
            ins = r.separation.get("insertion") if r.separation else None
            res = ("finding gone" if not still else "finding remains") + (
                f"; insertion {ins['perigee_km']:.0f} × {ins['apogee_km']:.0f} km" if ins else "")
            cfs.append({"change": f"{k} = {FAULT_PARAMS[k]:g} (was {getattr(p, k):g})", "param": k,
                        "result": res, "resolved": not still})
            if not still:
                root["confirmed_by"] = k
                root["param"] = k
                break
    return SeparationReport(findings, root, sep["records"], sep["entities"], sep.get("insertion"),
                            tuple(sep["target"]) if sep.get("target") else None, sep.get("handoff"), cfs,
                            time.perf_counter() - t0)
