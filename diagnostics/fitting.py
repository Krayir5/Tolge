"""Nonlinear single-parameter attribution shared by the satellite and station
diagnostics.

Given a normalised residual r and a simulator g(p) = residual produced by setting
one design parameter to p (others nominal):

1. Probe each candidate two-sided with a tolerance-sized step h = ±max(step, 3σ),
   widened ×4, ×16, ×64 (bound-clipped) through dead bands (thermostats, saturation). Per side fit
   Δ = (g·r)/(g·g) ≥ 0 along the probe; linear R² ranks the SHAPE match.
2. Refine the best candidates by a bounded 1-D secant/Gauss–Newton search on
   ‖r − g(p)‖², in u = 1/p for responses ∝ 1/p (battery, actuator limits),
   bisecting toward the best point after an overshoot and doubling steps that
   keep improving. Only simulated, bound-clipped points define the estimate.
   Capacity-type (1/p) parameters whose probes do not match get a log-spaced
   scan of the deficient side (they move WHEN saturation happens); a candidate
   may also carry a data-driven seed (e.g. the observed saturation plateau),
   which is simulated and kept only if it fits better.
3. z = Δ/σ against the ±3σ build tolerance.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Candidate:
    name: str
    label: str
    subsystem: str
    unit: str
    step: float
    tol3: float
    nominal: float
    lo: float = -math.inf
    hi: float = math.inf
    inverse: bool = False
    seed: float | None = None      # data-driven starting value (absolute), checked by simulation
    scan: bool = False             # capacity-type: log-scan the deficient side if probes do not match

    @property
    def sigma(self):
        return self.tol3 / 3.0


def fit_parameters(response, r, candidates, budget_s=25.0, refine_top=6, max_iter=10):
    """response(candidate, value) -> residual vector. Returns (ranking, skipped, elapsed_s)."""
    t0 = time.perf_counter()
    r = np.asarray(r, float)
    rr = float(r @ r)
    over = lambda: time.perf_counter() - t0 > budget_s

    def sim(c, delta):
        val = min(max(c.nominal + delta, c.lo), c.hi)
        return val - c.nominal, np.asarray(response(c, val), float)

    def r2_of(g):
        e = r - g
        return 1 - float(e @ e) / rr

    ranking, skipped = [], []
    # phase 0: data-driven seeds (each is one real simulation)
    seeded = {}
    for c in candidates:
        if c.seed is not None and not over():
            d, g = sim(c, c.seed - c.nominal)
            if d != 0.0:
                seeded[c.name] = {"delta": d, "r2": r2_of(g), "pts": [(0.0, 0 * g), (d, g)], "s": g / d,
                                  "simulated": True}
    exact = {n for n, f in seeded.items() if f["r2"] > 0.9999}

    # phase 1: two-sided probes (+ capacity scan), merged with the seed fits
    for c in candidates:
        if exact:                                 # a simulated exact fit: no need to probe the others
            if c.name in exact:
                ranking.append(_entry(c, seeded[c.name]))
            else:
                skipped.append(c.name)
            continue
        if over():
            skipped.append(c.name)
            continue
        h = max(c.step, c.tol3)
        best = None
        for sgn in (1.0, -1.0):
            for grow in (1.0, 4.0, 16.0, 64.0):
                d, g = sim(c, sgn * h * grow)
                if d == 0.0 or float(np.max(np.abs(g))) > 0.5:
                    break
            if d == 0.0:
                continue
            gg = float(g @ g)
            a = float(g @ r) / gg if gg > 0 else 0.0
            if a <= 0:
                continue
            e = r - a * g
            fit = {"delta": a * d, "r2": 1 - float(e @ e) / rr, "pts": [(0.0, 0 * g), (d, g)], "s": g / d}
            if best is None or fit["r2"] > best["r2"]:
                best = fit
            if fit["r2"] > 0.5:
                break                             # this side already explains it: skip the other
        f = seeded.get(c.name)
        if f is not None and (best is None or f["r2"] > best["r2"]):
            best = f
        if c.scan and (best is None or best["r2"] < 0.3) and not over():
            scan = _scan(c, sim, r2_of)            # capacity-type: probes cannot follow saturation timing
            if scan is not None and scan["r2"] > (best["r2"] if best else -math.inf):
                best = scan
        if best is None:
            continue
        ranking.append(_entry(c, best))
    ranking.sort(key=lambda d: -d["r2"])

    for b in ranking[:refine_top]:
        if b["r2"] < 0.05 or over() or any(c.get("refined") and c["r2"] > 0.999 for c in ranking):
            break
        c = b["_c"]
        pts = b["_pts"]
        x = b["estimated_delta"]
        p0 = c.nominal
        to_u = (lambda dx: 1.0 / (p0 + dx)) if c.inverse else (lambda dx: dx)
        from_u = (lambda u: 1.0 / u - p0 if u > 0 else c.hi - p0) if c.inverse else (lambda u: u)
        best_x, best_r2 = None, -math.inf
        last_du = 0.0
        for _ in range(max_iter):
            if over():
                break
            x, g = sim(c, x)
            r2 = r2_of(g)
            pts.append((x, g))
            if r2 > best_r2:
                best_x, best_r2 = x, r2
            if best_r2 > 0.9999:
                break
            if r2 < best_r2:                                # overshoot: bisect toward the best point
                u_new = 0.5 * (to_u(x) + to_u(best_x))
            else:
                (xa, ga), (xb, gb) = pts[-2], pts[-1]       # Gauss–Newton, secant Jacobian in u
                ua, ub = to_u(xa), to_u(xb)
                if ua == ub:
                    break
                J = (gb - ga) / (ub - ua)
                jj = float(J @ J)
                if jj == 0:
                    break
                du = float(J @ (r - g)) / jj
                if last_du and du * last_du > 0 and abs(du) < 2 * abs(last_du):
                    du = 2 * last_du                        # keep accelerating a monotone descent
                u_new = ub + du
            last_du = u_new - to_u(x)
            x_new = from_u(u_new)
            if abs(x_new - x) <= 1e-4 * max(abs(x), c.sigma):
                break
            x = x_new
        if best_x is not None:
            b.update(estimated_delta=best_x, r2=best_r2, refined=True)
    ranking.sort(key=lambda d: -d["r2"])
    for b in ranking:
        c = b["_c"]
        b["estimated_delta"] = min(max(b["estimated_delta"], c.lo - c.nominal), c.hi - c.nominal)
        b.pop("_pts", None)
        b.pop("_c", None)
        b["z"] = b["estimated_delta"] / b["sigma"] if b["sigma"] > 0 else math.inf
    return ranking, skipped, time.perf_counter() - t0


def _entry(c, best):
    return {"param": c.name, "label": c.label, "subsystem": c.subsystem, "unit": c.unit,
            "estimated_delta": best["delta"], "nominal": c.nominal, "r2": best["r2"],
            "sigma": c.sigma, "refined": bool(best.get("simulated")), "_pts": best["pts"], "_s": best["s"], "_c": c}


def _scan(c, sim, r2_of, n=6):
    """Simulated R² on a log-spaced scan from nominal toward the lower bound.
    Capacity-type parameters shift WHEN saturation happens, which a linear probe
    around nominal cannot follow."""
    best = None
    for val in np.geomspace(c.nominal, max(c.lo, 1e-9), n + 1)[1:]:
        d, g = sim(c, val - c.nominal)
        if d == 0.0:
            continue
        r2 = r2_of(g)
        if best is None or r2 > best["r2"]:
            best = {"delta": d, "r2": r2, "pts": [(0.0, 0 * g), (d, g)], "s": g / d, "simulated": True}
    return best


def confusable(ranking, r2_gap=0.01, min_corr=0.99):
    """Candidates whose fit is as good as the best AND whose sensitivity directions
    are (anti)parallel to it — not separable from this residual alone."""
    if not ranking or "_s" not in ranking[0]:
        return []
    b = ranking[0]
    sb = b["_s"]
    out = []
    for c in ranking[1:]:
        sc = c.get("_s")
        if sc is None or c["r2"] < b["r2"] - r2_gap:
            continue
        den = float(np.linalg.norm(sb) * np.linalg.norm(sc))
        if den > 0 and abs(float(sb @ sc)) / den >= min_corr:
            out.append(c["param"])
    return out


def strip_internal(ranking):
    for b in ranking:
        b.pop("_s", None)
    return ranking
