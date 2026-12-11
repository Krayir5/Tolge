import numpy as np

from physics.constants import MU_EARTH, R_EARTH
from physics.gravity import (accel_gravity, accel_j2, circular_speed, inclination,
                             j2_potential_energy, j2_raan_rate, orbit_rhs, raan,
                             specific_energy)
from physics.integrators import integrate


def _leo_state(alt=500e3, inc_deg=51.6):
    r0 = R_EARTH + alt
    i = np.radians(inc_deg)
    v = circular_speed(r0)
    return np.array([r0, 0, 0, 0, v * np.cos(i), v * np.sin(i)]), r0, i


def test_j2_is_small_and_points_toward_equator_plane():
    r = np.array([R_EARTH + 500e3, 0.0, 0.0])
    a2 = np.linalg.norm(accel_gravity(r, j2=False))
    aj = accel_j2(r)
    assert 1e-4 < np.linalg.norm(aj) / a2 < 3e-3
    assert aj[0] < 0  # equator: J2 adds inward pull


def test_batch_shapes():
    r = np.tile([R_EARTH + 400e3, 1e5, 2e5], (5, 1))
    assert accel_gravity(r).shape == (5, 3)


def test_two_body_circular_orbit_closes_and_conserves_energy():
    y0, r0, _ = _leo_state()
    period = 2 * np.pi * np.sqrt(r0**3 / MU_EARTH)
    _, ys = integrate(orbit_rhs(j2=False), y0, 0.0, period, 5.0)
    e = specific_energy(ys[:, :3], ys[:, 3:])
    assert np.max(np.abs(e / e[0] - 1)) < 1e-9
    assert np.linalg.norm(ys[-1, :3] - y0[:3]) < 1.0  # closes to < 1 m


def test_j2_energy_conserved_with_j2_potential():
    y0, _, _ = _leo_state()
    _, ys = integrate(orbit_rhs(j2=True), y0, 0.0, 6000.0, 5.0)
    r, v = ys[:, :3], ys[:, 3:]
    e = specific_energy(r, v) + j2_potential_energy(r)
    assert np.max(np.abs(e / e[0] - 1)) < 1e-9


def test_j2_nodal_regression_matches_secular_theory():
    y0, r0, i = _leo_state()
    _, ys = integrate(orbit_rhs(j2=True), y0, 0.0, 86400.0, 10.0)
    ts = np.linspace(0, 86400.0, len(ys))
    om = np.unwrap(raan(ys[:, :3], ys[:, 3:]))
    rate = np.polyfit(ts, om, 1)[0]
    expected = j2_raan_rate(r0, 0.0, i)
    assert abs(rate / expected - 1) < 0.05
    # inclination stays bounded (no secular J2 drift)
    inc = inclination(ys[:, :3], ys[:, 3:])
    assert np.max(np.abs(inc - i)) < np.radians(0.1)
