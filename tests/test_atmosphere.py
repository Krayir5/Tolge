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


# --- ISA 1976 layered model (caganmakale docs/physics/denklemler.md §1.1, §1.3) -----

from physics.atmosphere import ISA_TOP, properties, speed_of_sound, viscosity  # noqa: E402


def test_isa_reference_values():
    # US Standard Atmosphere 1976 tabulated values
    for z, T_ref, p_ref, rho_ref in [(0.0, 288.15, 101325.0, 1.2250),
                                     (11019.1, 216.65, 22632.06, 0.36392),   # H = 11 km
                                     (20063.1, 216.65, 5474.889, 0.088035),  # H = 20 km
                                     (32161.9, 228.65, 868.0187, 0.013225)]:  # H = 32 km
        T, p, rho, _ = properties(z)
        assert abs(T - T_ref) < 0.01
        assert abs(p / p_ref - 1) < 1e-3
        assert abs(rho / rho_ref - 1) < 1e-3


def test_speed_of_sound_and_viscosity():
    assert abs(speed_of_sound(0.0) - 340.294) < 0.01
    assert abs(viscosity(288.15) - 1.7894e-5) < 1e-8


def test_density_continuous_across_all_layer_boundaries():
    for z in [11019.1, 20063.1, 32161.9, 47350.1, 51412.5, 71802.0, ISA_TOP, 150e3]:
        lo, hi = density(z - 0.01), density(z + 0.01)
        assert abs(hi / lo - 1) < 1e-4, z


def test_non_standard_day_and_density_dispersion():
    T0, p0, rho0, a0 = properties(5000.0)
    T1, p1, rho1, a1 = properties(5000.0, delta_T=20.0, density_scale=1.05)
    assert T1 == T0 + 20.0 and p1 == p0                 # pressure altitude preserved
    assert np.isclose(rho1, 1.05 * p0 / (287.05287 * T1))
    assert a1 > a0
