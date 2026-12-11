"""Root-cause attribution.

1. Equation-term attribution: evaluate the *actual* and *nominal* models on the
   same (actual) state. Because the state is identical, every difference in a
   term of the equations of motion is caused by the design/configuration
   change, not by trajectory divergence. Integrating |Δterm| over time gives a
   velocity (m/s) or body-rate (rad/s) budget per term.
2. Parameter attribution: finite-difference sensitivities S_j = ∂r/∂p_j of the
   normalised residual vector, then (a) single-parameter fits
   a_j = S_j·r / S_j·S_j with explained variance R²_j, and (b) a joint
   least-squares fit S Δp ≈ r.
3. Event attribution: impulses, fracture margins, mass-property jumps.
"""
from __future__ import annotations

import time

import numpy as np

from physics.guard import RunGuard
from physics.scenario import DISPERSION_3SIGMA, ENVIRONMENT_PARAMS, PARAM_SPECS, REGRESSION_PARAMS
from physics.vehicle import M

from .residuals import compute_residuals

TRANS_TERMS = ("gravity", "aero", "thrust", "weather")       # weather: rain momentum / roughness drag
ROT_TERMS = ("aero", "thrust", "control", "gyroscopic")
AXES = ("roll", "pitch", "yaw")


def term_attribution(nominal, actual, times):
    from physics.telemetry import sample_states
    ys = sample_states(actual, times)
    nom_dyn = nominal.dynamics_history[0][1]
    d_trans = {k: np.zeros(len(times)) for k in TRANS_TERMS}
    d_rot = {k: np.zeros((len(times), 3)) for k in ROT_TERMS}
    d_mdot = np.zeros(len(times))
    for i, (t, y) in enumerate(zip(times, ys)):
        y_nom = y.copy()
        y_nom[M] += actual.detached_mass_before(t)    # nominal model still carries lost parts
        _, da = actual.dynamics_at(t).evaluate(t, y)
        _, dn = nom_dyn.evaluate(t, y_nom)
        for k in TRANS_TERMS:
            d_trans[k][i] = np.linalg.norm(da["terms_trans"][k] - dn["terms_trans"][k])
        for k in ROT_TERMS:
            d_rot[k][i] = da["terms_rot"][k] - dn["terms_rot"][k]
        d_mdot[i] = da["mdot"] - dn["mdot"]

    trans = {k: float(np.trapezoid(v, times)) for k, v in d_trans.items()}
    rot = {k: {ax: float(np.trapezoid(np.abs(v[:, j]), times)) for j, ax in enumerate(AXES)} for k, v in d_rot.items()}
    for k in rot:
        rot[k]["total"] = float(np.trapezoid(np.linalg.norm(d_rot[k], axis=1), times))
    tt = sum(trans.values()) or 1.0
    rt = sum(r["total"] for r in rot.values()) or 1.0
    return {
        "translational_dv": trans,                                 # m/s
        "translational_share": {k: v / tt for k, v in trans.items()},
        "rotational_dw": rot,                                      # rad/s
        "rotational_share": {k: v["total"] / rt for k, v in rot.items()},
        "mass_flow_dm": float(np.trapezoid(d_mdot, times)),        # kg
        "dominant_translational": max(trans, key=trans.get) if sum(trans.values()) > 0 else None,
        "dominant_rotational": max(rot, key=lambda k: rot[k]["total"]) if rt != 1.0 or sum(r["total"] for r in rot.values()) > 0 else None,
        "series": {"t": times, "trans": d_trans, "rot": d_rot},
    }


def parameter_attribution(scenario, residuals, params=REGRESSION_PARAMS, dt: float = 0.05,
                          budget_s: float = 25.0):
    """Rank design parameters by how well their sensitivity explains the residual."""
    t0 = time.perf_counter()
    times = residuals.times
    base_scn = scenario.nominal()
    base_scn = type(base_scn)(base_scn.params, (), times[-1], dt)
    base = base_scn.run(guard=RunGuard(max_wall_s=budget_s))
    r = residuals.stacked()
    rr = float(r @ r)
    cols, used, skipped = [], [], []
    for name in params:
        if time.perf_counter() - t0 > budget_s:
            skipped.append(name)
            continue
        step = PARAM_SPECS[name][5]
        p = base_scn.params.with_(**{name: getattr(base_scn.params, name) + step})
        pert = type(base_scn)(p, (), times[-1], dt).run(guard=RunGuard(max_wall_s=budget_s))
        s = compute_residuals(base, pert, times=times).stacked() / step     # per unit parameter
        cols.append(s)
        used.append(name)
    ranking = []
    for name, s in zip(used, cols):
        ss = float(s @ s)
        a = float(s @ r) / ss if ss > 0 else 0.0
        resid = r - a * s
        r2 = 1.0 - float(resid @ resid) / rr if rr > 0 else 0.0
        ranking.append({"param": name, "label": PARAM_SPECS[name][0], "unit": PARAM_SPECS[name][4],
                        "estimated_delta": a, "nominal": getattr(base_scn.params, name),
                        "r2": r2})
    ranking.sort(key=lambda d: -d["r2"])
    if ranking and ranking[0]["r2"] > 0.3 and time.perf_counter() - t0 < budget_s:
        _refine(ranking[0], base_scn, base, r, times, budget_s - (time.perf_counter() - t0))
    joint = None
    if cols and rr > 0:
        S = np.column_stack(cols)
        scale = np.linalg.norm(S, axis=0)
        scale[scale == 0] = 1.0
        x, *_ = np.linalg.lstsq(S / scale, r, rcond=None)
        x = x / scale
        resid = r - S @ x
        joint = {"deltas": dict(zip(used, map(float, x))), "r2": 1.0 - float(resid @ resid) / rr}
    dispersion = dispersion_significance(dict(zip(used, cols)), r, ranking)
    return {"ranking": ranking, "joint": joint, "skipped": skipped, "dispersion": dispersion,
            "elapsed_s": time.perf_counter() - t0}


def dispersion_significance(sens: dict, r, ranking):
    """Linear covariance (replaces Monte Carlo on low-end PCs):
    σ_r,k² = Σ_j (S_jk σ_j)² with σ_j = 3σ_j / 3 from DISPERSION_3SIGMA.
    exceedance_k = |r_k| / sqrt((3σ_r,k)² + 1)   (1 = channel detection floor,
    residuals are already normalised by it). > 1 ⇒ outside the ±3σ envelope.
    Each ranked parameter also gets z = Δp / σ_p."""
    var = np.zeros_like(r)
    for name, s in sens.items():
        var += (s * DISPERSION_3SIGMA.get(name, 0.0) / 3.0) ** 2
    exceed = np.abs(r) / np.sqrt(9.0 * var + 1.0)
    for item in ranking:
        sig = DISPERSION_3SIGMA.get(item["param"], 0.0) / 3.0
        item["sigma"] = sig
        item["z"] = item["estimated_delta"] / sig if sig > 0 else np.inf
        item["environment"] = item["param"] in ENVIRONMENT_PARAMS
    return {"max_exceedance": float(np.max(exceed)) if exceed.size else 0.0,
            "fraction_outside": float(np.mean(exceed > 1.0)) if exceed.size else 0.0,
            "within_envelope": bool(exceed.size == 0 or np.max(exceed) <= 1.0)}


def _refine(best, base_scn, base, r, times, budget_s, iters=4):
    """Nonlinear 1-D secant/Gauss-Newton on the top parameter: minimise
    |r − g(a)|² where g(a) is the simulated residual for offset a."""
    t0 = time.perf_counter()
    name, p0 = best["param"], getattr(base_scn.params, best["param"])
    rr = float(r @ r)

    def g(a):
        p = base_scn.params.with_(**{name: p0 + a})
        res = type(base_scn)(p, (), times[-1], base_scn.dt).run(guard=RunGuard(max_wall_s=budget_s))
        return compute_residuals(base, res, times=times).stacked()

    a_prev, g_prev = 0.0, np.zeros_like(r)
    a = best["estimated_delta"]
    for _ in range(iters):
        if time.perf_counter() - t0 > budget_s or a == a_prev:
            break
        gk = g(a)
        J = (gk - g_prev) / (a - a_prev)
        e = r - gk
        r2 = 1.0 - float(e @ e) / rr
        if r2 > best.get("r2_refined", -np.inf):
            best.update(estimated_delta=float(a), r2_refined=r2, refined=True)
        jj = float(J @ J)
        if jj == 0 or float(e @ e) < 1e-6 * rr:
            break
        a_prev, g_prev, a = a, gk, a + float(J @ e) / jj
    if best.get("refined"):
        best["r2"] = max(best["r2"], best["r2_refined"])


def event_attribution(actual):
    out = []
    for e in actual.events:
        if e["kind"] == "impact":
            res, fr = e["result"], e["fracture"]
            item = {"kind": "impact", "label": e["label"], "t": e["t"], "part": e["part"],
                    "impulse_Ns": float(np.linalg.norm(res.impulse)),
                    "delta_v": float(np.linalg.norm(res.delta_v)),
                    "delta_omega": float(np.linalg.norm(res.delta_omega)),
                    "grazing_angle_deg": float(np.degrees(res.grazing_angle)),
                    "peak_force_N": float(res.peak_force), "occurred": res.occurred}
            if fr is not None:
                item.update(fractured=fr.fractured, joint_strength_N=float(fr.strength),
                            margin=float(fr.margin), required_strength_N=float(fr.load))
            out.append(item)
        elif e["kind"] == "detach":
            out.append({"kind": "detach", "t": e["t"], "part": e["part"], "dm_kg": float(e["dm"]),
                        "dcm_mm": (np.asarray(e["dcm_B"]) * 1e3).round(3).tolist(),
                        "dI_diag": np.diag(e["dI_B"]).round(3).tolist(),
                        "dI_offdiag_max": float(np.max(np.abs(e["dI_B"] - np.diag(np.diag(e["dI_B"])))))})
    return out
