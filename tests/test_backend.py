import numpy as np

from physics.backend import select_backend
from physics.constants import R_EARTH
from physics.gravity import circular_speed, orbit_rhs
from physics.integrators import rk4_step


def test_forced_cpu(monkeypatch):
    monkeypatch.setenv("MERGEN_FORCE_CPU", "1")
    b = select_backend()
    assert b.name == "numpy" and b.xp is np


def test_auto_selection_falls_back_cleanly():
    b = select_backend()
    assert b.name in ("numpy", "cupy")


def test_batched_rk4_matches_single_runs():
    b = select_backend()
    xp = b.xp
    r0 = R_EARTH + np.array([400e3, 600e3, 800e3])
    Y = np.zeros((3, 6))
    Y[:, 0] = r0
    Y[:, 4] = [circular_speed(r) for r in r0]
    f = orbit_rhs(j2=True)
    yb = b.asnumpy(rk4_step(f, 0.0, xp.asarray(Y), 10.0))
    for k in range(3):
        assert np.allclose(yb[k], rk4_step(f, 0.0, Y[k], 10.0))
