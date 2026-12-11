"""Fault injection → diagnosis must identify the injected cause."""
import numpy as np
import pytest

from diagnostics import diagnose
from diagnostics.residuals import compute_residuals
from physics.scenario import BirdStrike, Detach, DesignParams, Scenario

T_END = 15.0
BASE = Scenario(t_end=T_END, dt=0.025)


@pytest.fixture(scope="module")
def nominal():
    return BASE.run()


def _diag(nominal, scn, **kw):
    return diagnose(nominal, scn.run(), BASE, param_dt=0.05, sample_dt=0.25, **kw)


def test_identical_runs_have_zero_residual(nominal):
    res = compute_residuals(nominal, BASE.run())
    assert all(np.max(np.abs(v)) < 1e-9 for v in res.values.values())
    rep = diagnose(nominal, BASE.run(), BASE)
    assert not rep.anomaly and rep.root_cause["kind"] == "none"


@pytest.mark.parametrize("param,value,term_group,term", [
    ("thrust_scale", 0.95, "dominant_translational", "thrust"),
    ("fin_cant_deg", 0.5, "dominant_rotational", "aero"),
    ("cm_offset_y", 0.03, "dominant_rotational", "thrust"),
])
def test_parametric_fault_identified_and_quantified(nominal, param, value, term_group, term):
    nominal_value = getattr(DesignParams(), param)
    rep = _diag(nominal, Scenario(DesignParams().with_(**{param: value}), t_end=T_END, dt=0.025))
    assert rep.anomaly
    assert rep.root_cause["kind"] == "parameter"
    assert rep.root_cause["design_parameter"] == param
    best = rep.params["ranking"][0]
    assert best["estimated_delta"] == pytest.approx(value - nominal_value, rel=0.05)
    assert best["r2"] > 0.95
    assert rep.terms[term_group] == term


def test_bird_strike_fracture_reports_strength_shortfall(nominal):
    rep = _diag(nominal, Scenario(events=(BirdStrike(8.0, "fin_py"),), t_end=T_END, dt=0.025),
                parametric=False)
    assert rep.root_cause["kind"] == "event"
    assert rep.root_cause["design_parameter"] == "fin_strength"
    assert abs(rep.onset_t - 8.0) <= 0.5
    imp = rep.events[0]
    assert imp["fractured"] and imp["margin"] < 0
    assert imp["required_strength_N"] > imp["joint_strength_N"]
    assert any("joint strength" in r for r in rep.recommendations)
    # losing the +y fin: the aero moment change is mostly about the roll axis or the CM-shift yaw
    assert rep.terms["dominant_rotational"] in ("aero", "thrust")


def test_detachment_reports_mass_property_jump_and_phase(nominal):
    rep = _diag(nominal, Scenario(events=(Detach(6.0, "fin_mz"),), t_end=T_END, dt=0.025), parametric=False)
    det = [e for e in rep.events if e["kind"] == "detach"][0]
    assert det["dm_kg"] == pytest.approx(-20.0)
    assert det["dcm_mm"][2] > 0          # CM moves away from the lost -z fin
    assert rep.onset_phase == "liftoff"
    assert "detachment of fin_mz" in rep.root_cause["summary"]
    assert "ROOT CAUSE" in rep.text()
    d = rep.to_dict()
    import json
    json.dumps(d, default=float)        # report is JSON-serialisable for the UI


def test_bird_strike_load_scales_with_airspeed():
    """Same bird: survives at low speed (t=5 s), fractures the joint later (t=8 s)."""
    early = Scenario(events=(BirdStrike(5.0, "fin_py"),), t_end=6.0, dt=0.025).run()
    late = Scenario(events=(BirdStrike(8.0, "fin_py"),), t_end=9.0, dt=0.025).run()
    fe, fl = early.events[0]["fracture"], late.events[0]["fracture"]
    assert not fe.fractured and fl.fractured
    assert fl.load > fe.load
    assert [e["kind"] for e in late.events] == ["impact", "detach"]


# --- ±3σ dispersion significance via linear covariance (caganmakale C2/C3) -----------

def test_environment_density_fault_is_separated_from_design_drag(nominal):
    rep = _diag(nominal, Scenario(DesignParams(atm_density_scale=1.25), t_end=T_END, dt=0.025))
    assert rep.root_cause["kind"] == "environment"
    assert rep.root_cause["design_parameter"] == "atm_density_scale"
    best, second = rep.params["ranking"][:2]
    assert best["estimated_delta"] == pytest.approx(0.25, rel=0.05)
    assert best["r2"] - second["r2"] > 0.15            # distinguishable from body drag
    assert best["z"] > 3


def test_tolerance_level_deviation_is_not_called_a_fault(nominal):
    rep = _diag(nominal, Scenario(DesignParams(thrust_scale=0.995), t_end=T_END, dt=0.025))
    assert rep.anomaly                                  # detectable...
    assert rep.root_cause["kind"] == "dispersion"       # ...but within ±3σ tolerance
    assert abs(rep.params["ranking"][0]["z"]) < 1.0
    assert rep.params["dispersion"]["within_envelope"]


def test_design_fault_z_score_reported(nominal):
    rep = _diag(nominal, Scenario(DesignParams(thrust_scale=0.95), t_end=T_END, dt=0.025))
    b = rep.params["ranking"][0]
    assert b["z"] == pytest.approx(-5.0, rel=0.05)      # 5 % off with 3 % ±3σ → 5σ
    assert "σ" in rep.text()
