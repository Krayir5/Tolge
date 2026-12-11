import numpy as np
import pytest

from physics.constants import G0, R_EARTH
from physics.frames import quat_from_axis_angle, quat_mul, quat_to_dcm, attitude_nose_along
from physics.guard import RunGuard, SimulationAborted
from physics.simulator import DetachEvent, ImpactEvent, apply_detachment, simulate
from physics.vehicle import M, Q, R, STATE_SIZE, V, W, Dynamics, Vehicle

from .conftest import make_rocket


def _state(vehicle, r=(R_EARTH + 5e3, 0, 0), v=(0, 0, 0), q=(1, 0, 0, 0), w=(0, 0, 0), m=None):
    y = np.zeros(STATE_SIZE)
    y[R], y[V], y[Q], y[W] = r, v, q, w
    y[M] = vehicle.assembly.properties().mass if m is None else m
    return y


def test_tsiolkovsky_in_vacuum(rocket):
    dyn = Dynamics(rocket, gravity="none", atmosphere_on=False, earth_rotation=False)
    y0 = _state(rocket)
    res = simulate(dyn, y0, 0.0, 40.0, 0.5)
    m0, mf = y0[M], res.y[-1, M]
    assert np.isclose(m0 - mf, rocket.engine.mdot * 40.0)
    dv = np.linalg.norm(res.y[-1, V])
    assert np.isclose(dv, rocket.engine.isp * G0 * np.log(m0 / mf), rtol=1e-9)
    assert np.allclose(res.y[:, W], 0, atol=1e-12)  # thrust through CM axis


def test_burnout_stops_mass_flow(rocket):
    dyn = Dynamics(rocket, gravity="none", atmosphere_on=False, earth_rotation=False)
    res = simulate(dyn, _state(rocket), 0.0, 120.0, 0.5)  # capacity burns in ~80 s
    assert res.y[-1, M] >= rocket.assembly.dry_mass - 1e-6
    assert np.isclose(res.y[-1, M], rocket.assembly.dry_mass, rtol=1e-12)


def test_torque_free_rigid_body_conserves_H_and_energy(rocket):
    veh = Vehicle(rocket.assembly)  # no aero, no engine
    dyn = Dynamics(veh, gravity="none", atmosphere_on=False, earth_rotation=False)
    w0 = np.array([0.3, 0.05, -0.02])
    res = simulate(dyn, _state(veh, w=w0), 0.0, 30.0, 0.01, record_every=50)
    I = veh.assembly.properties().inertia
    H = np.array([quat_to_dcm(y[Q]) @ I @ y[W] for y in res.y])
    T = np.array([0.5 * y[W] @ I @ y[W] for y in res.y])
    assert np.max(np.linalg.norm(H - H[0], axis=1)) / np.linalg.norm(H[0]) < 1e-8
    assert np.max(np.abs(T / T[0] - 1)) < 1e-8


def test_detachment_conserves_linear_momentum(rocket):
    dyn = Dynamics(rocket, gravity="none", atmosphere_on=False, earth_rotation=False)
    y = _state(rocket, v=(100.0, 20.0, 0.0), q=quat_from_axis_angle([1, 1, 0], 0.4), w=(0.8, 0.1, -0.3))
    p_before = y[M] * y[V]
    dyn2, y2, log = apply_detachment(dyn, y, "fin_py")
    p_after = y2[M] * y2[V] + log["part_mass"] * log["part_velocity_I"]
    assert np.allclose(p_before, p_after)
    assert np.allclose(y2[W], y[W])
    assert np.isclose(y2[M], y[M] - 20.0)
    assert all(s.part != "fin_py" for s in dyn2.vehicle.surfaces)
    assert log["dcm_B"][1] < 0  # CM shifts away from the lost +y fin


def _atm_flight(events=(), t_end=6.0):
    veh = make_rocket()
    dyn = Dynamics(veh, gravity="two_body", earth_rotation=False)
    up = np.array([1.0, 0, 0])
    q0 = attitude_nose_along(up)
    q0 = quat_mul(q0, quat_from_axis_angle([0, 1, 0], np.radians(3)))  # 3° AoA in pitch plane
    y0 = _state(veh, v=300 * up, q=q0)
    return simulate(dyn, y0, 0.0, t_end, 0.01, events=events)


def test_fin_loss_induces_roll_and_trajectory_deviation():
    nom = _atm_flight()
    dmg = _atm_flight([DetachEvent(0.5, "fin_py")])
    # symmetric vehicle in pure pitch: no roll
    assert np.max(np.abs(nom.y[:, W][:, 0])) < 1e-9
    roll = np.max(np.abs(dmg.y[:, W][:, 0]))
    assert roll > 0.05  # rad/s
    dev = np.linalg.norm(dmg.y[-1, R] - nom.y[-1, R])
    assert dev > 1.0
    assert np.all(np.isfinite(dmg.y))


def test_impact_fractures_weak_fin_only():
    def run(strength):
        veh = make_rocket(fin_strength=strength)
        dyn = Dynamics(veh, gravity="none", atmosphere_on=False, earth_rotation=False)
        bird = ImpactEvent(t=0.1, part="fin_py", impactor_mass=1.8,
                           impactor_velocity_I=[-150.0, 0, -30.0], point_B=[-4.5, 0.9, 0.0],
                           normal_B=[0, 0, 1], impactor_length=0.2, label="bird")
        return simulate(dyn, _state(veh), 0.0, 0.5, 0.01, events=[bird])

    weak, strong = run(1e4), run(1e7)
    kinds_w = [e["kind"] for e in weak.events]
    kinds_s = [e["kind"] for e in strong.events]
    assert kinds_w == ["impact", "detach"] and kinds_s == ["impact"]
    assert weak.events[0]["fracture"].fractured
    assert not strong.events[0]["fracture"].fractured
    assert np.linalg.norm(strong.y[-1, W]) > 0  # off-CM hit spins the vehicle


def test_guard_aborts_on_nan(tmp_path):
    f = lambda t, y: np.full_like(y, np.nan)
    class Bad(Dynamics):
        def __call__(self, t, y):
            return f(t, y)
    veh = make_rocket()
    g = RunGuard(log_dir=tmp_path)
    with pytest.raises(SimulationAborted) as ei:
        simulate(Bad(veh), _state(veh), 0.0, 1.0, 0.1, guard=g)
    assert "NaN" in ei.value.reason
    assert ei.value.log_path is not None and ei.value.log_path.exists()


def test_guard_aborts_on_wall_time(tmp_path):
    veh = make_rocket()
    with pytest.raises(SimulationAborted, match="wall time"):
        simulate(Dynamics(veh), _state(veh), 0.0, 10.0, 0.01,
                 guard=RunGuard(max_wall_s=0.0, log_dir=tmp_path))


def test_detachment_conserves_angular_momentum_about_inertial_origin(rocket):
    """Rigid separation: every material point keeps its velocity, so total
    H_O = Σ m r×v + C I ω must be identical before/after (remaining + part)."""
    dyn = Dynamics(rocket, gravity="none", atmosphere_on=False, earth_rotation=False)
    y = _state(rocket, r=(1e3, -2e3, 5e2), v=(100.0, 20.0, -5.0),
               q=quat_from_axis_angle([1, 2, 0.5], 0.7), w=(0.8, 0.1, -0.3))
    mp = dyn.propellant(y)
    C = quat_to_dcm(y[Q])
    before = rocket.assembly.properties(mp)
    H0 = y[M] * np.cross(y[R], y[V]) + C @ before.inertia @ y[W]
    dyn2, y2, log = apply_detachment(dyn, y, "fin_mz")
    after = dyn2.vehicle.assembly.properties(mp)
    part = rocket.assembly.part("fin_mz")
    r_part = y[R] + C @ (part.cm - before.cm)
    H1 = (y2[M] * np.cross(y2[R], y2[V]) + C @ after.inertia @ y2[W]
          + part.mass * np.cross(r_part, log["part_velocity_I"]) + C @ part.inertia_cm @ y2[W])
    assert np.allclose(H0, H1, rtol=1e-12, atol=1e-6)


def test_6dof_rk4_global_fourth_order_convergence():
    """Full nonlinear 6-DOF (aero + thrust + rotation): halving dt cuts error ~16x."""
    def final(dt):
        veh = make_rocket()
        dyn = Dynamics(veh, gravity="two_body", earth_rotation=False)
        q0 = quat_mul(attitude_nose_along([1.0, 0, 0]), quat_from_axis_angle([0, 1, 0], np.radians(3)))
        return simulate(dyn, _state(veh, v=(300.0, 0, 0), q=q0, w=(0.2, 0, 0)), 0.0, 2.0, dt).y[-1]
    ref = final(0.0025)
    e1 = np.linalg.norm(final(0.02)[R] - ref[R])
    e2 = np.linalg.norm(final(0.01)[R] - ref[R])
    assert 10.0 < e1 / e2 < 22.0


def test_guard_excludes_paused_time(tmp_path):
    import time as _time
    g = RunGuard(max_wall_s=0.05, log_dir=tmp_path).start()
    with g.paused():
        _time.sleep(0.1)          # deliberate UI pacing must not trip the 30 s budget
    g.check(0.0, np.zeros(3))
    assert g.elapsed < 0.05


def test_euler_axisymmetric_torque_free_matches_analytic_precession():
    """Murman et al. 2003 (caganmakale D2) validation case: for I1 = I_axial,
    I2 = I3 = I_t: ω1 constant, ω2 = A cos λt, ω3 = −A sin λt with
    λ = (I_t − I_a)/I_t · ω1  (from I3 ω̇3 = (I1 − I2) ω1 ω2)."""
    from physics.mass_properties import Assembly, Part, cylinder_inertia
    asm = Assembly([Part("body", 100.0, [0, 0, 0], cylinder_inertia(100.0, 0.5, 3.0))])
    veh = Vehicle(asm)
    dyn = Dynamics(veh, gravity="none", atmosphere_on=False, earth_rotation=False)
    w0 = np.array([2.0, 0.3, 0.0])
    res = simulate(dyn, _state(veh, w=w0), 0.0, 10.0, 0.005, record_every=20)
    I = asm.properties().inertia
    lam = (I[1, 1] - I[0, 0]) / I[1, 1] * w0[0]
    t = res.t
    expected = np.column_stack([np.full_like(t, w0[0]), 0.3 * np.cos(lam * t), -0.3 * np.sin(lam * t)])
    assert np.max(np.abs(res.y[:, W] - expected)) < 1e-8
    assert np.max(np.abs(np.linalg.norm(res.y[:, Q], axis=1) - 1)) < 1e-12
