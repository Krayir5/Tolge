import numpy as np

from physics.impact import check_fracture, resolve_impact
from physics.mass_properties import Assembly, Part, cylinder_inertia


def _body(M=1000.0):
    return Assembly([Part("core", M, [0, 0, 0], cylinder_inertia(M, 0.6, 8.0))]).properties()


def test_momentum_conserved_and_angular_momentum_consistent():
    mp = _body()
    mb, vb = 2.0, np.array([-150.0, 30.0, -80.0])
    point, n = np.array([1.5, 0.0, 0.6]), np.array([0, 0, 1.0])
    r = resolve_impact(mp, mb, vb, point, n, restitution=0.3, friction=0.4)
    assert r.occurred
    assert np.allclose(mp.mass * r.delta_v + mb * r.impactor_delta_v, 0)
    # angular momentum about CM: I Δω = ρ × J
    assert np.allclose(mp.inertia @ r.delta_omega, np.cross(point - mp.cm, r.impulse))


def test_elastic_central_impact_conserves_energy():
    mp = _body(10.0)
    m, v = 2.0, np.array([0.0, 0.0, -5.0])
    r = resolve_impact(mp, m, v, mp.cm + [0, 0, 0.6], [0, 0, 1], restitution=1.0, friction=0.0)
    ke0 = 0.5 * m * v @ v
    v_imp = v + r.impactor_delta_v
    ke1 = 0.5 * m * v_imp @ v_imp + 0.5 * mp.mass * r.delta_v @ r.delta_v
    assert np.isclose(ke0, ke1)
    assert np.allclose(r.delta_omega, 0)
    assert r.absorbed_energy == 0


def test_grazing_transfers_less_normal_impulse_than_head_on():
    mp = _body()
    head = resolve_impact(mp, 1e-3, [0, 0, -7000.0], [0, 0, 0.6], [0, 0, 1])
    graze = resolve_impact(mp, 1e-3, [-7000 * np.cos(0.05), 0, -7000 * np.sin(0.05)],
                           [0, 0, 0.6], [0, 0, 1])
    assert graze.normal_impulse < 0.1 * head.normal_impulse
    assert np.isclose(np.degrees(graze.grazing_angle), np.degrees(0.05), rtol=1e-6)
    assert np.isclose(head.grazing_angle, np.pi / 2)


def test_receding_contact_is_no_impact():
    r = resolve_impact(_body(), 1.0, [0, 0, 5.0], [0, 0, 0.6], [0, 0, 1])
    assert not r.occurred and np.allclose(r.impulse, 0)


def test_friction_never_reverses_tangential_slip():
    mp = _body(1.0)
    r = resolve_impact(mp, 1.0, [10.0, 0, -1.0], mp.cm + [0, 0, 0.6], [0, 0, 1], friction=5.0)
    k_t = 1.0 / 1.0 + 1.0 / mp.mass + [1, 0, 0] @ np.cross(mp.inertia_inv @ np.cross([0, 0, 0.6], [1, 0, 0]), [0, 0, 0.6])
    assert r.tangential_impulse <= 10.0 / k_t + 1e-12


def test_bird_strike_fracture_threshold():
    # 1.8 kg bird (4 lb certification bird), 0.2 m long, 150 m/s on a fin
    mp = _body()
    r = resolve_impact(mp, 1.8, [-150.0, 0, -20.0], [-3.0, 0.8, 0.0], [0, 0, 1.0],
                       impactor_length=0.2, friction=0.0)
    assert np.isclose(r.contact_time, 0.2 / np.hypot(150, 20))
    weak = check_fracture(r.peak_force, joint_strength=1e4)
    strong = check_fracture(r.peak_force, joint_strength=1e6)
    assert weak.fractured and weak.margin < 0
    assert not strong.fractured and strong.margin > 0
