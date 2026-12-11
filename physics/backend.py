"""Array backend selection: CuPy on a capable GPU for batch runs, otherwise
NumPy limited to a few threads (low-end friendly). Set MERGEN_FORCE_CPU=1 to
skip GPU probing entirely.
"""
from __future__ import annotations

import os
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Backend:
    name: str          # "cupy" | "numpy"
    xp: object         # array module
    detail: str

    def asnumpy(self, a):
        return a.get() if self.name == "cupy" else np.asarray(a)


def limit_cpu_threads(n: int = 1) -> None:
    """Best-effort BLAS thread cap; effective when called before heavy linear algebra."""
    for var in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "VECLIB_MAXIMUM_THREADS"):
        os.environ.setdefault(var, str(n))


def select_backend(prefer_gpu: bool = True) -> Backend:
    if prefer_gpu and os.environ.get("MERGEN_FORCE_CPU") != "1":
        try:
            import cupy as cp  # optional dependency
            if cp.cuda.runtime.getDeviceCount() > 0:
                _ = (cp.arange(4, dtype=cp.float64) * 2).sum().item()  # smoke test
                return Backend("cupy", cp, f"{cp.cuda.runtime.getDeviceCount()} CUDA device(s)")
            reason = "no CUDA device"
        except Exception as exc:  # ImportError, CUDA driver errors, ...
            reason = f"GPU unavailable ({type(exc).__name__})"
    else:
        reason = "CPU requested"
    return Backend("numpy", np, f"CPU fallback: {reason}")
