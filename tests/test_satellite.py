"""Satellite test & verification phase: closed-form checks per module + campaign."""
import math

import numpy as np
import pytest

from physics.integrators import integrate
from physics.satellite import SatDesign, build_assembly, inherit_from, orbital_event, run_verification
from physics.satellite import environment as env
from physics.satellite.campaign import debris_strike
from physics.satellite.optics import Telescope, alignment
from physics.satellite.pointing import ARCSEC, design_controller, simulate_pointing, wheel_jitter
from physics.satellite.power import ETA_CHARGE, ETA_DISCHARGE, array_power, battery_rates
from physics.satellite.thermal import (SIGMA_SB, ThermalNetwork, ThermalNode, despace, hst_network,
                                       truss_tilt)


# --- environment -------------------------------------------------------------------

def test_eclipse_fraction_matches_cylindrical_geometry():
    d = SatDesign()
    y0, node, normal = env.orbit_initial_state(d.altitude, d.inclination_deg)
    s = env.sun_vector(node, normal, 0.0)
    P = env.orbital_period(d.altitude)
    from physics.gravity import orbit_rhs
    _, ys = integrate(orbit_rhs(j2=False), y0, 0.0, P, 5.0)
    sim = 1.0 - np.mean([env.illumination(r, s) for r in ys[:-1, :3]])
    assert abs(sim - env.eclipse_fraction_analytic(d.altitude, 0.0)) < 0.005
    assert env.eclipse_fraction_analytic(d.altitude, 75.0) == 0.0   # beyond β* no eclipse


# --- thermal -----------------------------------------------------------------------

def test_single_node_radiative_equilibrium():
    node = ThermalNode("plate", 1e4, alpha=0.6, eps=0.8, area_sun=1.0, area_rad=1.0)
    net = ThermalNetwork([node], {})
    T = net.steady_state(1.0, 0.0)
    expected = (0.6 * env.SOLAR_FLUX / (0.8 * SIGMA_SB)) ** 0.25
    assert T[0] == pytest.approx(expected, rel=1e-9)


def test_conduction_conserves_energy_and_equalises():
    a = ThermalNode("a", 2e3)
    b = ThermalNode("b", 6e3)
    net = ThermalNetwork([a, b], {("a", "b"): 3.0})
    f = lambda t, T: net.rates(T, 0.0, 0.0)[0]
    _, Ts = integrate(f, [400.0, 200.0], 0.0, 20000.0, 20.0)
    E = Ts @ net.C
    assert np.max(np.abs(E - E[0])) / E[0] < 1e-12
    assert Ts[-1] == pytest.approx([250.0, 250.0], abs=1e-3)


def test_hst_network_steady_state_and_thermostat():
    net = hst_network(SatDesign())
    T = net.steady_state(0.63, 1 / math.pi)
    assert np.max(np.abs(net.heat_flow(T, 0.63, 1 / math.pi)[0])) < 1e-6
    ph = net.heaters(np.array([0, 0, 200.0, 294.15]))
    assert ph[2] == SatDesign().heater_max_w and ph[3] == 0.0


def test_truss_expansion_formulas():
    assert despace(295.15, 294.15, 1e-6, 5.0) == pytest.approx(5e-6)
    assert truss_tilt(295.0, 294.0, 1e-6, 5.0, 2.5) == pytest.approx(2e-6)


# --- power -------------------------------------------------------------------------

def test_battery_charge_discharge_and_shortfall():
    assert battery_rates(5.0, 10.0, 300.0, 100.0) == (pytest.approx(ETA_CHARGE * 200.0), 0.0)
    assert battery_rates(10.0, 10.0, 300.0, 100.0) == (0.0, 0.0)            # full
    assert battery_rates(5.0, 10.0, 0.0, 95.0) == (pytest.approx(-95.0 / ETA_DISCHARGE), 0.0)
    assert battery_rates(0.0, 10.0, 0.0, 95.0) == (0.0, 95.0)               # unmet load
    assert array_power(1.0, 2.0, 0.25, 1.0) == pytest.approx(2.0 * 0.25 * env.SOLAR_FLUX)


# --- optics ------------------------------------------------------------------------

def test_optics_reference_points():
    tel = Telescope()
    perfect = alignment(0.0, 0.0, 0.0, tel)
    assert perfect["strehl"] == 1.0 and perfect["focus_margin"] == 1.0
    # despace that puts the focus exactly at the λ/4 depth of focus
    d_edge = 2 * tel.wavelength * tel.f_number**2 / tel.secondary_mag**2
    assert alignment(d_edge, 0.0, 0.0, tel)["focus_margin"] == pytest.approx(0.0, abs=1e-12)
    # Maréchal: σ = λ/14 ⇒ S ≈ 0.80
    sigma = tel.wavelength / 14
    d = sigma * math.sqrt(12) * 8 * tel.f_number**2 / tel.secondary_mag**2
    assert alignment(d, 0.0, 0.0, tel)["strehl_wfe"] == pytest.approx(math.exp(-(2 * math.pi / 14) ** 2))


# --- pointing ----------------------------------------------------------------------

def test_wheel_jitter_matches_rigid_body_high_frequency_asymptote():
    I = build_assembly().properties().inertia
    ctrl = design_controller(I, 0.5, 0.7, 0.8)
    W = 3000 * 2 * math.pi / 60
    theta = wheel_jitter(I, ctrl, 3000.0, 5e-6) * ARCSEC
    tau = 5e-6 * W**2 / math.sqrt(2)
    Iinv = np.linalg.inv(I)
    asym = np.linalg.norm(Iinv @ np.array([tau, tau, 0.0])) / W**2 / math.sqrt(2)
    assert theta == pytest.approx(asym, rel=1e-3)


def _point(I_actual_asm, **kw):
    nominal = build_assembly()
    ctrl = design_controller(nominal.properties().inertia, 0.5, 0.7, 0.8)
    mp = I_actual_asm.properties()
    return simulate_pointing(mp, ctrl, surfaces=[], n_orbit=2 * math.pi / 5700, sun_I=[0, 0, 1.0],
                             snap_torque=0.0, duration=250.0, dt=0.1, I_feedforward=nominal.properties().inertia,
                             snap_time=1e9, **kw)


def test_pointing_converges_and_inherited_inertia_biases_feedforward():
    nominal = _point(build_assembly())
    assert nominal.settle_time < 200 and nominal.bias_arcsec < 1e-3
    damaged_asm, _, _ = build_assembly().detach("solar_array_p")
    damaged = _point(damaged_asm)
    assert damaged.bias_arcsec > 2 * nominal.bias_arcsec   # gg feedforward built on I₀ is now wrong


# --- campaign ----------------------------------------------------------------------

@pytest.fixture(scope="module")
def nominal_run():
    return run_verification()


def test_nominal_design_passes_all_checks_fast(nominal_run):
    assert nominal_run.failed() == []
    assert len(nominal_run.checks) == 14            # incl. orbit decay rate (space weather)
    assert nominal_run.elapsed_s < 3.0
    assert {"thermal", "power", "ADCS", "optics", "orbit"} == {c.subsystem for c in nominal_run.checks}


def test_undersized_heater_flags_thermal_and_alignment(nominal_run):
    r = run_verification(SatDesign(heater_max_w=60.0))
    failed = {c.name for c in r.failed()}
    assert "bench temperature min" in failed and "secondary tilt" in failed
    assert r.metrics["bench_T_min"] < nominal_run.metrics["bench_T_min"]


def test_debris_detachment_inherits_mass_properties_into_verification(nominal_run):
    ev = orbital_event(events=[debris_strike(5.0)], t_end=20.0)
    assert [e["kind"] for e in ev.events] == ["impact", "detach"]
    asm, w = inherit_from(ev)
    assert "solar_array_p" not in [p.name for p in asm.parts]
    assert np.linalg.norm(w) > 0                                # tumble from the strike
    r = run_verification(assembly=asm, initial_rates=w)
    assert r.metrics["mass"] == pytest.approx(nominal_run.metrics["mass"] - 350.0)
    assert r.metrics["cm"][1] < 0                               # CM moves away from the lost +y wing
    assert r.subsystems_failed() == ["power"]                   # half the array → negative energy balance
    assert r.metrics["orbit_balance_soc"] < 0


# --- diagnostics: satellite test/subsystem faults vs launch/flight faults ----------

from diagnostics.subsystems import classify_mission, diagnose_verification  # noqa: E402

DKW = dict(n_orbits=3, point_duration=330.0)


@pytest.fixture(scope="module")
def dnom():
    return run_verification(**DKW)


@pytest.fixture(scope="module")
def damaged_config():
    return inherit_from(orbital_event(events=[debris_strike(5.0)], t_end=20.0))


def test_identical_verification_has_no_anomaly(dnom):
    rep = diagnose_verification(dnom, run_verification(**DKW))
    assert not rep.anomaly and rep.domain == "none"


@pytest.mark.parametrize("param,value,domain,rel", [
    ("heater_max_w", 60.0, "satellite thermal design", 0.03),          # thermostat saturation (kinked)
    ("battery_wh", 6000.0, "satellite power design", 0.05),            # SOC ∝ 1/E_cap (inverse coordinate)
    ("truss_cte", 3e-6, "satellite structure/optics design", 0.02),     # only the optics channels see it
    ("snap_torque", 0.15, "satellite structure/ADCS design", 0.02),
])
def test_subsystem_design_fault_identified_and_quantified(dnom, param, value, domain, rel):
    act = run_verification(SatDesign(**{param: value}), **DKW)
    rep = diagnose_verification(dnom, act)
    assert rep.anomaly and rep.domain == domain
    assert rep.root_cause["kind"] == "parameter" and rep.root_cause["design_parameter"] == param
    best = rep.ranking[0]
    nominal = getattr(SatDesign(), param)
    assert best["estimated_delta"] == pytest.approx(value - nominal, rel=rel)
    assert abs(best["z"]) > 3 and rep.new_failures


def test_beta_angle_is_environment_not_design(dnom):
    rep = diagnose_verification(dnom, run_verification(SatDesign(beta_deg=60.0), **DKW))
    assert rep.domain == "environment" and rep.root_cause["design_parameter"] == "beta_deg"
    assert abs(rep.ranking[0]["estimated_delta"]) == pytest.approx(60.0, abs=3.0)


def test_small_build_scatter_is_within_tolerance(dnom):
    rep = diagnose_verification(dnom, run_verification(SatDesign(array_eff=0.115), **DKW))
    assert rep.domain == "within tolerance" and rep.root_cause["kind"] == "dispersion"
    assert abs(rep.ranking[0]["z"]) <= 3


def test_inherited_event_separated_from_satellite_design_fault(dnom, damaged_config):
    asm, w = damaged_config
    ev = diagnose_verification(dnom, run_verification(assembly=asm, initial_rates=w, **DKW))
    assert ev.domain == "flight/orbit event (inherited)" and ev.event_share > 0.99
    assert "solar_array_p" in ev.root_cause["summary"] and "secondary" not in ev.root_cause

    both = diagnose_verification(dnom, run_verification(SatDesign(heater_max_w=60.0), assembly=asm,
                                                        initial_rates=w, **DKW))
    assert both.domain == "flight/orbit event (inherited) + satellite thermal design"
    assert both.root_cause["secondary"]["design_parameter"] == "heater_max_w"
    mission = classify_mission(None, both)
    assert [f["domain"] for f in mission.findings] == ["flight/orbit event (inherited)", "satellite thermal design"]
    import json
    json.dumps(both.to_dict(), default=float)


def test_mission_classification_separates_launch_and_satellite_domains(dnom):
    from diagnostics import diagnose
    from physics.scenario import Detach, Scenario
    base = Scenario(t_end=12.0, dt=0.025)
    flight = diagnose(base.run(), Scenario(events=(Detach(6.0, "fin_mz"),), t_end=12.0, dt=0.025).run(), base,
                      parametric=False, sample_dt=0.25)
    sat = diagnose_verification(dnom, run_verification(SatDesign(heater_max_w=60.0), **DKW))
    m = classify_mission(flight, sat)
    assert [(f["phase"], f["domain"]) for f in m.findings] == [
        ("launch/flight", "launch/flight event"), ("satellite verification", "satellite thermal design")]
    assert [f["phase"] for f in m.design_faults] == ["satellite verification"]
    assert "[launch/flight]" in m.text() and "[satellite verification]" in m.text()
