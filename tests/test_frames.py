import numpy as np

from physics.frames import (attitude_nose_along, dcm_to_quat, quat_derivative,
                            quat_from_axis_angle, quat_mul, quat_to_dcm)
from physics.integrators import integrate


def test_dcm_quat_roundtrip_and_orthonormal():
    rng = np.random.default_rng(0)
    for _ in range(50):
        q = rng.normal(size=4)
        q /= np.linalg.norm(q)
        R = quat_to_dcm(q)
        assert np.allclose(R @ R.T, np.eye(3), atol=1e-12)
        assert np.isclose(np.linalg.det(R), 1.0)
        q2 = dcm_to_quat(R)
        assert np.allclose(q2, q if q[0] >= 0 else -q, atol=1e-10)


def test_quaternion_kinematics_constant_rate():
    w = np.array([0.0, 0.0, 0.3])
    _, ys = integrate(lambda t, q: quat_derivative(q, w), [1, 0, 0, 0], 0.0, 2.0, 0.01)
    assert np.allclose(ys[-1], quat_from_axis_angle([0, 0, 1], 0.6), atol=1e-9)


def test_quat_mul_composes_rotations():
    a = quat_from_axis_angle([1, 0, 0], 0.4)
    b = quat_from_axis_angle([0, 1, 0], -0.7)
    assert np.allclose(quat_to_dcm(quat_mul(a, b)), quat_to_dcm(a) @ quat_to_dcm(b))


def test_nose_along():
    d = np.array([1.0, 2.0, 3.0])
    R = quat_to_dcm(attitude_nose_along(d))
    assert np.allclose(R[:, 0], d / np.linalg.norm(d))
