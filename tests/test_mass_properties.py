import numpy as np
import pytest

from physics.mass_properties import (Assembly, Part, box_inertia, cylinder_inertia,
                                     parallel_axis, validate_inertia)


def test_parallel_axis_point_mass():
    I = parallel_axis(np.zeros((3, 3)), 2.0, [0.0, 3.0, 0.0])
    assert np.allclose(I, np.diag([18.0, 0.0, 18.0]))


def test_two_point_masses_dumbbell():
    a = Assembly([Part("a", 1.0, [1, 0, 0]), Part("b", 1.0, [-1, 0, 0])])
    p = a.properties()
    assert p.mass == 2.0
    assert np.allclose(p.cm, 0)
    assert np.allclose(p.inertia, np.diag([0, 2, 2]))


def test_cm_independent_of_reference_origin():
    parts = [Part("core", 100, [0, 0, 0], cylinder_inertia(100, 0.5, 4)),
             Part("fin", 5, [-1.8, 0.6, 0], box_inertia(5, 0.4, 0.6, 0.02))]
    shift = np.array([3.0, -2.0, 1.0])
    p1 = Assembly(parts).properties()
    p2 = Assembly([Part(q.name, q.mass, q.cm + shift, q.inertia_cm) for q in parts]).properties()
    assert np.allclose(p2.cm - p1.cm, shift)
    assert np.allclose(p1.inertia, p2.inertia)


def test_detachment_deltas_consistent():
    core = Part("core", 100, [0, 0, 0], cylinder_inertia(100, 0.5, 4))
    fin_r = Part("fin_r", 5, [-1.8, 0.6, 0], box_inertia(5, 0.4, 0.6, 0.02), joint_strength=2e4)
    fin_l = Part("fin_l", 5, [-1.8, -0.6, 0], box_inertia(5, 0.4, 0.6, 0.02))
    asm = Assembly([core, fin_r, fin_l])
    before = asm.properties()
    rem, part, d = asm.detach("fin_r")
    after = rem.properties()
    assert part is fin_r
    assert np.isclose(d.dm, -5.0)
    # CM moves away from the lost part: Δr_cm = -m_p (r_p - r_cm) / (M - m_p)
    expected_dcm = -5.0 * (fin_r.cm - before.cm) / (before.mass - 5.0)
    assert np.allclose(d.dcm, expected_dcm)
    assert d.dcm[1] < 0
    # recomposition: I_before = I_rem(about new cm → old cm) + I_part(→ old cm)
    recomposed = (parallel_axis(after.inertia, after.mass, after.cm - before.cm)
                  + parallel_axis(part.inertia_cm, part.mass, part.cm - before.cm))
    assert np.allclose(recomposed, before.inertia)
    assert np.allclose(d.dI, after.inertia - before.inertia)
    # asymmetric loss creates products of inertia
    assert abs(after.inertia[0, 1]) > 1e-6
    validate_inertia(after.inertia)


def test_propellant_depletion_scales_mass_and_shifts_cm():
    asm = Assembly([Part("dry", 50, [1.0, 0, 0], cylinder_inertia(50, 0.5, 2)),
                    Part("lox", 200, [-1.0, 0, 0], cylinder_inertia(200, 0.45, 3), propellant=True)])
    full, half, empty = asm.properties(), asm.properties(100), asm.properties(0)
    assert np.isclose(full.mass, 250) and np.isclose(half.mass, 150) and np.isclose(empty.mass, 50)
    assert full.cm[0] < half.cm[0] < empty.cm[0]
    assert np.allclose(empty.cm, [1, 0, 0])
    assert np.allclose(empty.inertia, cylinder_inertia(50, 0.5, 2))


def test_invalid_parts_rejected():
    with pytest.raises(ValueError):
        Part("x", -1.0, [0, 0, 0])
    with pytest.raises(ValueError):
        Part("x", 1.0, [0, 0, 0], np.diag([1.0, 1.0, 5.0]))  # triangle inequality
    with pytest.raises(ValueError):
        Assembly([Part("a", 1, [0, 0, 0]), Part("a", 1, [1, 0, 0])])


def test_attach_is_exact_inverse_of_detach():
    from physics.mass_properties import Assembly, Part, box_inertia
    base = Assembly([Part("a", 100.0, [0, 0, 0], box_inertia(100.0, 2, 1, 1)),
                     Part("b", 40.0, [3.0, 0.5, 0], box_inertia(40.0, 1, 1, 1))])
    v = Part("visitor", 25.0, [-4.0, 0.0, 1.0], box_inertia(25.0, 1, 2, 1))
    docked, d_att = base.attach(v)
    back, part, d_det = docked.detach("visitor")
    assert part is v
    assert d_att.dm == pytest.approx(25.0)
    np.testing.assert_allclose(d_att.dcm, -d_det.dcm, atol=1e-12)
    np.testing.assert_allclose(d_att.dI, -d_det.dI, atol=1e-9)
    np.testing.assert_allclose(back.properties().inertia, base.properties().inertia, atol=1e-9)
    with pytest.raises(ValueError):
        docked.attach(v)
