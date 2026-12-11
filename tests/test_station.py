"""Space station core physics: orbit/drag/reboost, attitude + CMG saturation,
impact/detachment/docking mass-property and momentum bookkeeping, eclipse/power/thermal."""
import math

import numpy as np
import pytest

from physics import atmosphere
from physics.frames import quat_to_dcm
from physics.gravity import circular_decay_rate, semi_major_axis
from physics.guard import RunGuard, SimulationAborted
from physics.satellite.environment import eclipse_fraction_analytic, orbital_period
from physics.station import (Detach, Dock, Impact, Reboost, StationDesign, StationModel, StationSim, Undock,
                             build_station, run_station, trajectory_deviation)
from physics.station.attitude import actuate, attitude_error, lvlh_dcm
from physics.station.config import ARRAYS, PORTS
from physics.station.events import detach
from physics.station.orbit import drag_geometry, hohmann_like_da, ideal_reboost_dv
from physics.station.power_thermal import station_network
from physics.station.state import E, H, M, Q, R, V, W

D = StationDesign()
P = orbital_period(D.altitude)


@pytest.fixture(scope="module")
def nominal():
    return run_station(t_end=P)


def _momenta(model, y, extra=()):
    """Inertial linear momentum and angular momentum about the ECI origin."""
    mp = model.props(y[M])
    C = quat_to_dcm(y[Q])
    p = mp.mass * y[V]
    L = np.cross(y[R], p) + C @ (mp.inertia @ y[W] + y[H])
    for m, r, v, Iw in extra:
        p = p + m * v
        L = L + np.cross(r, m * v) + Iw
    return p, L


# --- configuration -------------------------------------------------------------

def test_nominal_station_is_trimmed_for_lvlh():
    mp = build_station().properties()
    assert mp.mass == pytest.approx(120000.0)
    assert abs(mp.inertia[0, 2]) < 1.0 and abs(mp.inertia[0, 1]) < 1e-6 and abs(mp.inertia[1, 2]) < 1e-6
    model = StationModel.nominal()
    _, dg = model.evaluate(0.0, model.initial_state())
    assert np.linalg.norm(dg["tau_gg"]) < 1e-3 and dg["att_err"] < 1e-9


# --- orbit ----------------------------------------------------------------------

def test_drag_decay_matches_circular_rate():
    a = run_station(D, t_end=P)
    b = run_station(D.with_(density_scale=0.0), t_end=P)   # identical J2 orbit without air
    da = semi_major_axis(a.y[-1, R], a.y[-1, V]) - semi_major_axis(b.y[-1, R], b.y[-1, V])
    A, _ = drag_geometry(D, [p.name for p in build_station().parts])
    rate = circular_decay_rate(6378137.0 + D.altitude, D.cd * A / 120000.0, atmosphere.density(D.altitude))
    assert da < 0 and da == pytest.approx(rate * P, rel=0.08)
    _, dev = trajectory_deviation(a, b)
    assert dev[-1, 1] > 0 and abs(dev[-1, 2]) < 1.0      # drag acts in-plane


def test_reboost_raises_orbit_by_rocket_equation():
    burn = 600.0
    a = run_station(D, t_end=1200.0, events=[Reboost(100.0, burn)])
    b = run_station(D, t_end=1200.0)
    da = semi_major_axis(a.y[-1, R], a.y[-1, V]) - semi_major_axis(b.y[-1, R], b.y[-1, V])
    dv = ideal_reboost_dv(D.reboost_thrust, D.reboost_isp, 120000.0, burn)
    assert da == pytest.approx(hohmann_like_da(6378137.0 + D.altitude, dv), rel=0.03)
    assert a.y[-1, M] == pytest.approx(120000.0 - burn * D.reboost_thrust / (D.reboost_isp * 9.80665), rel=1e-9)
    assert np.degrees(max(a.model_at(t).evaluate(t, y)[1]["att_err"] for t, y in zip(a.t, a.y))) < 0.05


# --- attitude ---------------------------------------------------------------------

def test_lvlh_frame_and_error_definitions():
    r, v = np.array([7e6, 0, 0.0]), np.array([0, 7.5e3, 0.0])
    C, w = lvlh_dcm(r, v)
    np.testing.assert_allclose(C @ [0, 0, 1], [-1, 0, 0])        # z nadir
    np.testing.assert_allclose(C @ [1, 0, 0], [0, 1, 0])         # x along velocity
    np.testing.assert_allclose(w, [0, 0, 7.5e3 / 7e6])
    from physics.frames import quat_from_axis_angle
    Ce = C @ quat_to_dcm(quat_from_axis_angle([0, 1, 0], 0.01))
    theta, ang = attitude_error(Ce, C)
    np.testing.assert_allclose(theta, [0, 0.01, 0], atol=2e-7)
    assert ang == pytest.approx(0.01)


def test_actuator_saturation_limits():
    tau, hm = 250.0, 6000.0
    u, hdot = actuate(np.array([1000.0, -10.0, 0.0]), np.zeros(3), tau, hm)
    np.testing.assert_allclose(u, [250, -10, 0])
    u, hdot = actuate(np.array([-100.0, 100.0, 0.0]), np.array([hm, hm, 0.0]), tau, hm)
    assert u[0] == 0.0 and hdot[0] == 0.0        # saturated: cannot push further
    assert u[1] == 100.0 and hdot[1] == -100.0   # desaturating direction is allowed


def test_momentum_exchange_conserves_total_angular_momentum():
    """I ω̇ + ḣ + ω × (I ω + h) must equal the EXTERNAL torque only."""
    model = StationModel.nominal()
    y = model.initial_state()
    y[W] += [2e-4, -1e-4, 3e-4]
    y[H] = [500.0, -300.0, 100.0]
    dy, dg = model.evaluate(0.0, y)
    I = dg["inertia"]
    lhs = I @ dy[W] + dy[H] + np.cross(y[W], I @ y[W] + y[H])
    np.testing.assert_allclose(lhs, dg["tau_gg"] + dg["tau_aero"] + dg["tau_thr"], atol=1e-9)
    assert np.linalg.norm(dg["u"]) > 1.0          # the actuators are working, internally


def test_lvlh_hold_over_one_orbit(nominal):
    tel = nominal.telemetry()
    assert tel["att_err_deg"].max() < 0.02
    assert 0 < tel["wheel_frac"].max() < 0.2      # secular aero torque slowly loads the CMGs
    assert nominal.elapsed_s < 5.0


def test_thrust_misalignment_saturates_cmgs_and_loses_attitude():
    r = run_station(D.with_(thruster_offset_z=0.3), t_end=1500.0, events=[Reboost(100.0, 900.0)])
    tel = r.telemetry()
    assert tel["wheel_frac"].max() == pytest.approx(1.0, abs=0.01)
    assert tel["att_err_deg"].max() > 5.0


# --- events: Δm, Δr_cm, ΔI and momentum -------------------------------------------

def test_detachment_with_separation_conserves_momentum():
    model = StationModel.nominal()
    y = model.initial_state()
    y[W] += [1e-4, -2e-4, 3e-4]
    p0, L0 = _momenta(model, y)
    mp = model.props(y[M])
    part = model.assembly.part("array_p2")
    C = quat_to_dcm(y[Q])
    new, y2, log = detach(model, y, "array_p2", sep_speed=0.2)
    r_part = y[R] + C @ (part.cm - mp.cm)
    p1, L1 = _momenta(new, y2, [(part.mass, r_part, log["part_velocity_I"], C @ (part.inertia_cm @ y[W]))])
    np.testing.assert_allclose(p1, p0, rtol=1e-12, atol=1e-6)
    np.testing.assert_allclose(L1, L0, rtol=1e-12)
    mp2 = new.props(y2[M])
    assert log["dm"] == -1100.0 and mp2.mass == pytest.approx(118900.0)
    np.testing.assert_allclose(mp2.cm - mp.cm, log["dcm_B"])
    assert log["dcm_B"][1] < 0                     # CM moves away from the lost +y wing
    assert log["dI_B"][1, 2] != 0                  # new product of inertia → GG torque in LVLH


def test_docking_is_perfectly_inelastic_and_conserves_momentum():
    model = StationModel.nominal()
    y = model.initial_state()
    y[W] += [1e-4, -2e-4, 3e-4]
    ev = Dock(0.0, mass=7000.0, port="fwd", closing_speed=0.08, v_rel_B=(0, 0.01, 0), offset_B=(0, 0.05, 0))
    veh = ev.vehicle_part()
    mp = model.props(y[M])
    C = quat_to_dcm(y[Q])
    v_rel = -0.08 * PORTS["fwd"][1] + np.array([0, 0.01, 0])
    v_veh = C @ (C.T @ y[V] + np.cross(y[W], veh.cm - mp.cm) + v_rel)
    p0, L0 = _momenta(model, y, [(veh.mass, y[R] + C @ (veh.cm - mp.cm), v_veh, C @ (veh.inertia_cm @ y[W]))])
    new, y2, (log,) = ev.apply(model, 0.0, y)
    p1, L1 = _momenta(new, y2)
    np.testing.assert_allclose(p1, p0, rtol=1e-12, atol=1e-5)
    np.testing.assert_allclose(L1, L0, rtol=1e-12)
    assert log["absorbed_energy"] > 0 and not log["port_overload"]
    mu = 7000.0 * 120000.0 / 127000.0
    assert log["absorbed_energy"] == pytest.approx(0.5 * mu * (0.08**2 + 0.01**2), rel=0.05)
    assert new.props(y2[M]).mass == pytest.approx(127000.0) and new.docked == {"visitor": "fwd"}
    # occupied port is rejected; undocking restores the original mass properties
    _, _, (rej,) = Dock(0.0, name="other", port="fwd").apply(new, 0.0, y2)
    assert rej["rejected"] == "port occupied"
    back, y3, (ul,) = Undock(0.0, sep_speed=0.1).apply(new, 0.0, y2)
    np.testing.assert_allclose(back.props(y3[M]).inertia, mp.inertia, atol=1e-6)


def test_hard_docking_overloads_port():
    model = StationModel.nominal()
    _, _, (log,) = Dock(0.0, mass=20000.0, closing_speed=1.0).apply(model, 0.0, model.initial_state())
    assert log["port_overload"] and log["port_margin"] < 0


@pytest.mark.parametrize("mass,speed,detached,saturates", [
    (0.005, 10e3, False, False),   # typical MMOD: one array string lost
    (0.05, 12e3, False, True),     # 3.6 MJ: ΔH ≈ 10⁴ N·m·s > h_max → attitude loss
    (2.0, 8e3, True, True),        # large debris: joint load > strength → wing torn off
])
def test_impact_outcomes_scale_with_momentum(mass, speed, detached, saturates):
    r = run_station(t_end=1500.0, events=[Impact(300.0, "array_p2", mass=mass, speed=speed, angle_deg=45)])
    kinds = [e["kind"] for e in r.events]
    assert ("detach" in kinds) == detached
    if not detached:
        assert r.model.damage["array_p2"] == pytest.approx(1 / 80)
    assert (r.telemetry()["wheel_frac"].max() > 0.99) == saturates


def test_grazing_hit_transfers_less_momentum_than_head_on():
    model = StationModel.nominal()
    y = model.initial_state()
    imp = lambda a: Impact(0.0, "lab", mass=0.01, speed=10e3, angle_deg=a).apply(model, 0.0, y)[2][0]
    graze, head = imp(5.0), imp(90.0)
    assert graze["result"].normal_impulse < 0.1 * head["result"].normal_impulse
    assert graze["result"].grazing_angle == pytest.approx(math.radians(5.0))


# --- eclipse, power, thermal -------------------------------------------------------

def test_eclipse_and_power_balance(nominal):
    tel = nominal.telemetry()
    f_ecl = 1.0 - tel["illum"][:-1].mean()
    assert f_ecl == pytest.approx(eclipse_fraction_analytic(D.altitude, D.beta_deg), abs=0.01)
    assert tel["p_gen"].max() == pytest.approx(1361.0 * D.array_eff * D.array_cos * 4 * D.array_area)
    assert 1 - tel["soc"].min() < 0.35
    # orbit energy balance: charge stored in sunlight exceeds eclipse discharge
    from physics.satellite.power import ETA_CHARGE, ETA_DISCHARGE
    dt = np.diff(tel["t"])
    net = (tel["p_gen"] - tel["p_load"])[:-1]
    stored = ETA_CHARGE * np.sum(np.clip(net, 0, None) * dt)
    drawn = np.sum(np.clip(-net, 0, None) * dt) / ETA_DISCHARGE
    assert stored > 1.1 * drawn
    assert nominal.y[-1, 18] == 0.0                    # no unmet load


def test_losing_two_wings_creates_power_shortfall(nominal):
    r = run_station(t_end=P, events=[Detach(10.0, "array_p1"), Detach(10.0, "array_p2")])
    tel = r.telemetry()
    assert tel["p_gen"][tel["t"] > 10.0].max() == pytest.approx(0.5 * nominal.telemetry()["p_gen"].max())
    assert tel["soc"][-1] < 0.85                        # negative orbit energy balance


def test_radiator_loss_raises_cabin_steady_state_above_limit():
    f = eclipse_fraction_analytic(D.altitude, D.beta_deg)
    args = (1.0 - f, math.cos(math.radians(D.beta_deg)) / math.pi)
    T2 = station_network(D, 2).steady_state(*args, T0=[260, 293, 270])
    T1 = station_network(D, 1).steady_state(*args, T0=[260, 293, 270])
    assert 292.0 < T2[1] < 295.0 and T1[1] > 300.15
    r = run_station(t_end=P, events=[Detach(10.0, "radiator_s")])
    assert r.y[-1, 20] > r.y[1, 20] + 1.0               # cabin heating up


# --- runtime guard --------------------------------------------------------------------

class _Poison:
    t = 50.0

    def apply(self, model, t, y):
        y = y.copy()
        y[W] = np.nan
        return model, y, [{"kind": "poison"}]


def test_guard_aborts_on_nan_and_logs_state(tmp_path):
    sim = StationSim(StationModel.nominal(), dt=2.0, events=[_Poison()], guard=RunGuard(log_dir=tmp_path))
    with pytest.raises(SimulationAborted) as e:
        sim.run_until(200.0)
    assert "NaN" in e.value.reason and e.value.log_path.exists()
