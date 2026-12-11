import numpy as np

from physics.aero import AeroSurface, BodyAero, aero_loads, asymmetry, surface_force

RHO = 1.0


def _wings(incidence=np.radians(3)):
    # z is down: lift acts along -z
    return [AeroSurface("wing_r", "wing_r", [0, 2.0, 0], [0, 0, -1], 1.0, 3.0, incidence=incidence),
            AeroSurface("wing_l", "wing_l", [0, -2.0, 0], [0, 0, -1], 1.0, 3.0, incidence=incidence)]


def test_kutta_joukowski_consistency():
    s = _wings()[0]
    v = np.array([100.0, 0, 0])
    f, gamma = surface_force(s, v, RHO)
    q = 0.5 * RHO * 100**2
    cn = s.cn_alpha * s.incidence
    assert np.isclose(-f[2], q * s.area * cn)          # q S C_N
    assert np.isclose(-f[2], RHO * 100 * gamma * s.span)  # ρ V Γ b


def test_symmetric_wings_produce_no_roll_or_yaw():
    L = aero_loads(_wings(), None, np.array([100.0, 0, 0]), np.zeros(3), np.zeros(3), RHO)
    assert abs(L.roll) < 1e-9 and abs(L.yaw) < 1e-9
    assert L.force[2] < 0  # net lift (up = -z)


def test_right_wing_loss_rolls_right_and_yaws_left():
    v, w = np.array([100.0, 0, 0]), np.zeros(3)
    nom = aero_loads(_wings(), None, v, w, np.zeros(3), RHO)
    dmg = aero_loads(_wings()[1:], None, v, w, np.zeros(3), RHO)
    d = asymmetry(nom, dmg)
    lift_r = -surface_force(_wings()[0], v, RHO)[0][2]
    # left wing lift on -y arm with force -z: M_x = y*Fz... roll toward lost wing (+x moment)
    assert np.isclose(d["d_roll"], lift_r * 2.0)
    assert d["d_roll"] > 0
    assert d["d_yaw"] < 0  # remaining left-wing drag yaws nose left


def test_roll_rate_is_damped():
    v = np.array([100.0, 0, 0])
    L = aero_loads(_wings(0.0), None, v, np.array([0.5, 0, 0]), np.zeros(3), RHO)
    assert L.roll < 0  # opposes +p


def test_cm_shift_creates_moment_from_symmetric_lift():
    v = np.array([100.0, 0, 0])
    L = aero_loads(_wings(), None, v, np.zeros(3), np.array([0, -0.1, 0]), RHO)
    assert abs(L.roll) > 1.0


def test_body_aero_restoring_when_cp_aft():
    b = BodyAero(ref_area=1.0, cd=0.3, cp=[-2.0, 0, 0])
    v = np.array([100.0, 0, 10.0])  # +w → positive AoA
    L = aero_loads([], b, v, np.zeros(3), np.zeros(3), RHO)
    assert L.force[0] < 0 and L.force[2] < 0
    # +w = positive AoA; CP aft of CM gives a restoring nose-down moment (M_y < 0)
    assert L.pitch < 0
