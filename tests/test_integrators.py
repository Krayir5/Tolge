import numpy as np

from physics.integrators import integrate, rk4_step


def test_rk4_exponential_fourth_order_convergence():
    f = lambda t, y: -y
    errs = []
    for dt in (0.2, 0.1, 0.05):
        _, ys = integrate(f, [1.0], 0.0, 2.0, dt)
        errs.append(abs(ys[-1, 0] - np.exp(-2.0)))
    # halving dt should cut the error ~16x (order 4)
    for a, b in zip(errs, errs[1:]):
        assert 12.0 < a / b < 20.0


def test_rk4_harmonic_oscillator_energy():
    f = lambda t, y: np.array([y[1], -y[0]])
    ts, ys = integrate(f, [1.0, 0.0], 0.0, 2 * np.pi * 10, 0.01)
    energy = 0.5 * (ys[:, 0] ** 2 + ys[:, 1] ** 2)
    assert np.max(np.abs(energy - 0.5)) < 1e-8
    assert ts[-1] == 2 * np.pi * 10


def test_rk4_exact_for_cubic_polynomial():
    f = lambda t, y: np.array([3 * t**2])
    y = rk4_step(f, 0.0, np.array([0.0]), 1.0)
    assert np.isclose(y[0], 1.0, atol=1e-14)


def test_last_step_lands_on_t1():
    ts, _ = integrate(lambda t, y: y * 0, [0.0], 0.0, 1.05, 0.1)
    assert np.isclose(ts[-1], 1.05)
