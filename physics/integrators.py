"""Classical 4th-order Runge-Kutta integration.

``rk4_step`` is array-module agnostic: it only uses ``+`` and ``*`` so it works
on NumPy arrays and (optionally) CuPy arrays for batched GPU runs.
"""
from __future__ import annotations

import math
from typing import Callable

import numpy as np

Deriv = Callable[[float, np.ndarray], np.ndarray]


def rk4_step(f: Deriv, t: float, y, dt: float):
    """One RK4 step: y(t+dt) with local error O(dt^5), global O(dt^4)."""
    k1 = f(t, y)
    k2 = f(t + 0.5 * dt, y + (0.5 * dt) * k1)
    k3 = f(t + 0.5 * dt, y + (0.5 * dt) * k2)
    k4 = f(t + dt, y + dt * k3)
    return y + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)


def integrate(f: Deriv, y0, t0: float, t1: float, dt: float, *,
              post_step: Callable[[float, np.ndarray], np.ndarray] | None = None,
              guard=None, record_every: int = 1):
    """Fixed-step RK4 from t0 to t1 (last step shortened to land on t1).

    post_step(t, y) -> y  : optional projection (e.g. quaternion normalisation).
    guard                  : optional ``physics.guard.RunGuard`` (time/memory/NaN).
    Returns (ts, ys) as NumPy arrays.
    """
    if dt <= 0:
        raise ValueError("dt must be positive")
    n = max(1, math.ceil((t1 - t0) / dt - 1e-12))
    y = np.array(y0, dtype=float)
    t = t0
    ts, ys = [t], [y.copy()]
    for i in range(1, n + 1):
        h = min(dt, t1 - t)
        y = rk4_step(f, t, y, h)
        t = t0 + i * dt if i < n else t1
        if post_step is not None:
            y = post_step(t, y)
        if guard is not None:
            guard.check(t, y)
        if i % record_every == 0 or i == n:
            ts.append(t)
            ys.append(y.copy())
    return np.asarray(ts), np.asarray(ys)
