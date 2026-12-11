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


# --- caganmakale §4.2 (J2 secular rates) and §5 (drag decay, C3) --------------------

from physics.atmosphere import density  # noqa: E402
from physics.gravity import (arg_perigee, circular_decay_rate, j2_argp_rate,  # noqa: E402
                             semi_major_axis)


def test_j2_apsidal_rotation_matches_secular_theory():
    a, e, i = R_EARTH + 1000e3, 0.05, np.radians(30.0)
    rp = a * (1 - e)
    vp = np.sqrt(MU_EARTH * (1 + e) / rp)
    y0 = np.array([rp, 0, 0, 0, vp * np.cos(i), vp * np.sin(i)])
    ts, ys = integrate(orbit_rhs(j2=True), y0, 0.0, 2 * 86400.0, 20.0)
    w = np.unwrap(arg_perigee(ys[:, :3], ys[:, 3:]))
    assert abs(np.polyfit(ts, w, 1)[0] / j2_argp_rate(a, e, i) - 1) < 0.02


def test_drag_decay_matches_gauss_equation_and_scales_with_ballistic_coefficient():
    r0 = R_EARTH + 250e3
    rates = []
    for B in (0.01, 0.02):
        y0 = np.array([r0, 0, 0, 0, circular_speed(r0), 0])
        ts, ys = integrate(orbit_rhs(j2=False, ballistic=B, earth_rotation=False), y0, 0.0, 3 * 5400.0, 10.0)
        rate = np.polyfit(ts, semi_major_axis(ys[:, :3], ys[:, 3:]), 1)[0]
        assert abs(rate / circular_decay_rate(r0, B, density(250e3)) - 1) < 0.03
        rates.append(rate)
    assert abs(rates[1] / rates[0] - 2.0) < 0.02        # lifetime ∝ 1 / C_b


def test_drag_never_adds_energy_and_vacuum_is_unchanged():
    r0 = R_EARTH + 300e3
    y0 = np.array([r0, 0, 0, 0, circular_speed(r0), 0])
    _, yd = integrate(orbit_rhs(j2=True, ballistic=0.02), y0, 0.0, 5400.0, 10.0)
    _, yv = integrate(orbit_rhs(j2=True), y0, 0.0, 5400.0, 10.0)
    e_d = specific_energy(yd[:, :3], yd[:, 3:]) + j2_potential_energy(yd[:, :3])
    assert np.all(np.diff(e_d) <= 1e-6)                # monotone energy loss
    _, yv2 = integrate(orbit_rhs(j2=True, ballistic=None), y0, 0.0, 5400.0, 10.0)
    assert np.array_equal(yv, yv2)
