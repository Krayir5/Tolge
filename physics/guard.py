"""Runtime kill-switch (see CLAUDE.md): abort when wall-clock time exceeds the
budget, peak memory crosses the low-end cap, or the state goes NaN/Inf or
diverges. The last state and error metrics are written to ``logs/``.
"""
from __future__ import annotations

import contextlib
import json
import os
import sys
import time
from pathlib import Path

import numpy as np


class SimulationAborted(RuntimeError):
    def __init__(self, reason: str, t: float, state, log_path: Path | None, metrics: dict):
        super().__init__(f"simulation aborted at t={t:.6g}s: {reason}")
        self.reason, self.t, self.state, self.log_path, self.metrics = reason, t, state, log_path, metrics


def peak_rss_mb() -> float | None:
    """Peak resident memory of this process in MB (None if unavailable, e.g. Windows)."""
    try:
        import resource
    except ImportError:
        return None
    rss = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    return rss / 2**20 if sys.platform == "darwin" else rss / 2**10


class RunGuard:
    def __init__(self, max_wall_s: float = 30.0, max_mem_mb: float | None = 1024.0,
                 divergence_limit: float = 1e12, log_dir: str | os.PathLike = "logs",
                 mem_check_every: int = 200):
        self.max_wall_s = max_wall_s
        self.max_mem_mb = max_mem_mb
        self.divergence_limit = divergence_limit
        self.log_dir = Path(log_dir)
        self.mem_check_every = mem_check_every
        self.metrics: dict = {}
        self._t0 = None
        self._n = 0
        self._paused = 0.0

    def start(self):
        self._t0 = time.perf_counter()
        self._n = 0
        self._paused = 0.0
        return self

    @property
    def elapsed(self) -> float:
        """Active compute time (time spent inside ``paused()`` is excluded)."""
        return 0.0 if self._t0 is None else time.perf_counter() - self._t0 - self._paused

    @contextlib.contextmanager
    def paused(self):
        """Exclude deliberate waits (real-time pacing in the UI) from the budget."""
        t = time.perf_counter()
        try:
            yield
        finally:
            self._paused += time.perf_counter() - t

    def check(self, t: float, y) -> None:
        if self._t0 is None:
            self.start()
        self._n += 1
        y = np.asarray(y)
        if not np.all(np.isfinite(y)):
            self._abort("NaN/Inf in state", t, y)
        if np.max(np.abs(y)) > self.divergence_limit:
            self._abort("numerical divergence", t, y)
        if self.elapsed > self.max_wall_s:
            self._abort(f"wall time > {self.max_wall_s}s", t, y)
        if self.max_mem_mb is not None and self._n % self.mem_check_every == 0:
            mem = peak_rss_mb()
            if mem is not None and mem > self.max_mem_mb:
                self._abort(f"memory {mem:.0f} MB > cap {self.max_mem_mb} MB", t, y)

    def _abort(self, reason: str, t: float, y):
        metrics = dict(self.metrics, elapsed_s=self.elapsed, steps=self._n,
                       peak_rss_mb=peak_rss_mb(),
                       max_abs_state=float(np.nanmax(np.abs(y))) if np.any(np.isfinite(y)) else None,
                       nonfinite_count=int(np.sum(~np.isfinite(y))))
        path = None
        try:
            self.log_dir.mkdir(parents=True, exist_ok=True)
            path = self.log_dir / f"abort_{time.strftime('%Y%m%d_%H%M%S')}_{os.getpid()}.json"
            path.write_text(json.dumps({"reason": reason, "t": t,
                                        "state": [None if not np.isfinite(v) else float(v) for v in y.ravel()],
                                        "metrics": metrics}, indent=2))
        except OSError:
            path = None
        raise SimulationAborted(reason, t, y, path, metrics)
