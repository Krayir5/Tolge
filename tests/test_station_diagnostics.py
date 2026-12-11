"""Station fault injection → diagnosis must name the cause, the equation and the size."""
import json

import pytest

from diagnostics.station import Series, channels, diagnose_station, residuals, stack, term_attribution
from physics.station import Detach, Dock, Impact, Reboost, StationDesign, run_station

pytestmark = pytest.mark.slow

REBOOST = (Reboost(600.0, 900.0),)


@pytest.fixture(scope="module")
def nominal():
    return run_station()


@pytest.fixture(scope="module")
def nominal_reboost():
    return run_station(events=REBOOST)


def _diag(nom, events=(), **design):
    return diagnose_station(nom, run_station(StationDesign(**design), events=events))


def test_identical_runs_have_zero_residual_and_no_anomaly(nominal):
    import numpy as np
    s = Series.of(nominal)
    grid = np.arange(0.0, nominal.t[-1], 20.0)
    from diagnostics.station import _interp
    ref, _ = _interp(s, grid)
    assert np.max(np.abs(stack(residuals(channels(Series.of(run_station()), ref, grid), channels(s, ref, grid))))) == 0
    rep = diagnose_station(nominal, run_station())
    assert not rep.anomaly and rep.domain == "none"


@pytest.mark.parametrize("param,value,domain,term,rel,symptom", [
    ("radiator_area", 45.0, "station thermal design", "radiator rejection", 0.01, "thermal violation"),
    ("battery_kwh", 40.0, "station power design", None, 0.01, "power shortfall"),
    ("array_eff", 0.11, "station power design", "array power", 0.01, None),
    ("loop_conductance", 1000.0, "station thermal design", "coolant loop", 0.10, None),
])
def test_power_thermal_design_faults(nominal, param, value, domain, term, rel, symptom):
    rep = _diag(nominal, **{param: value})
    assert rep.anomaly and rep.domain == domain and rep.dominant_term == term
    assert rep.symptoms == ([symptom] if symptom else [])
    assert rep.root_cause["design_parameter"] == param
    best = rep.ranking[0]
    assert best["estimated_delta"] == pytest.approx(value - getattr(StationDesign(), param), rel=rel)
    assert abs(best["z"]) > 3


@pytest.mark.parametrize("param,value,domain,term", [
    ("thruster_offset_z", 0.1, "station propulsion design", "thrust torque"),      # tumbles after saturation
    ("wheel_h_max", 500.0, "station ADCS design", None),                          # telemetry plateau seed
    ("reboost_thrust", 500.0, "station propulsion design", "thrust force"),
])
def test_attitude_and_propulsion_faults_during_reboost(nominal_reboost, param, value, domain, term):
    rep = _diag(nominal_reboost, REBOOST, **{param: value})
    assert rep.domain == domain and rep.root_cause["design_parameter"] == param
    if term:
        assert rep.dominant_term == term
    assert rep.ranking[0]["estimated_delta"] == pytest.approx(value - getattr(StationDesign(), param), rel=0.01)
    if param != "reboost_thrust":
        assert "attitude/pointing loss" in rep.symptoms
        assert rep.root_cause["fit_window_s"][1] < rep.onset_t + 3000   # fitted before the chaotic phase


def test_within_tolerance_offset_that_still_saturates_is_a_margin_fault(nominal_reboost):
    rep = _diag(nominal_reboost, REBOOST, thruster_offset_z=0.01)
    assert rep.domain == "station design margin" and abs(rep.ranking[0]["z"]) <= 3
    assert "attitude/pointing loss" in rep.symptoms and rep.recommendations


def test_small_scatter_is_within_tolerance(nominal):
    rep = _diag(nominal, array_eff=0.138)
    assert rep.domain == "within tolerance" and not rep.symptoms


def test_drag_coefficient_and_density_are_reported_as_ambiguous(nominal):
    rep = _diag(nominal, cd=2.6)
    assert rep.root_cause["kind"] == "ambiguous"
    assert set(rep.root_cause["candidates"]) == {"cd", "density_scale"}
    assert rep.dominant_term in ("drag force", "aerodynamic torque")
    est = {b["param"]: b["estimated_delta"] for b in rep.ranking}
    assert est["cd"] == pytest.approx(0.4, rel=0.01)
    assert (1 + est["density_scale"]) == pytest.approx(2.6 / 2.2, rel=0.01)   # same ρ·C_d product


def test_beta_angle_is_environment(nominal):
    rep = _diag(nominal, beta_deg=40.0)
    assert rep.domain == "environment" and rep.ranking[0]["estimated_delta"] == pytest.approx(20.0, abs=0.5)


@pytest.mark.parametrize("event,kind", [
    (Dock(800.0), "docking of visitor"),
    (Impact(600.0, "array_p2", mass=0.05, speed=12e3), "MMOD impact on array_p2"),
    (Detach(600.0, "radiator_s"), "detach of radiator_s"),
])
def test_events_are_attributed_to_events(nominal, event, kind):
    rep = _diag(nominal, (event,))
    assert rep.root_cause["kind"] == "event" and rep.event_share > 0.99
    assert kind in rep.root_cause["summary"]


def test_event_and_independent_design_fault_are_both_reported(nominal):
    rep = _diag(nominal, (Detach(600.0, "array_p1"),), radiator_area=45.0)
    assert rep.domain == "orbital event + station thermal design"
    assert rep.root_cause["secondary"]["design_parameter"] == "radiator_area"
    json.dumps(rep.to_dict(), default=float)


def test_term_attribution_names_the_changed_equation(nominal):
    act = run_station(StationDesign(radiator_eps=0.7))
    terms = term_attribution(act, nominal)
    assert terms["radiator rejection"]["changed"] and not terms["drag force"]["changed"]
    assert terms["radiator rejection"]["relative"] == pytest.approx(1 - 0.7 / 0.88, rel=0.05)
