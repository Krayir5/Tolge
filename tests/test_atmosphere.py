import numpy as np

from physics.atmosphere import density, dynamic_pressure


def test_sea_level_and_monotonic():
    assert np.isclose(density(0.0), 1.225)
    h = np.linspace(0, 1_200e3, 2000)
    rho = density(h)
    assert np.all(np.diff(rho) <= 1e-15)
    assert np.all(rho > 0)


def test_reference_points():
    assert np.isclose(density(25e3), 3.899e-2, rtol=0.05)
    assert np.isclose(density(400e3), 3.725e-12, rtol=1e-6)


def test_negative_altitude_clamped():
    assert density(-100.0) == density(0.0)


def test_dynamic_pressure():
    assert np.isclose(dynamic_pressure(1.225, 100.0), 6125.0)
