"""Fairing jettison, stage separation (springs, ignition delay, tip-off), satellite deployment
with the handoff to the HST-style orbital engine, tracked pieces and the separation diagnosis."""
import copy

import numpy as np
import pytest

from config import DesignError, register_design
from config.visual_design import to_physics_design
from diagnostics.separation import check, diagnose_separation
from physics.propulsion import StageSeparationEvent
from physics.scenario import DesignParams, Scenario
from physics.separation import (FairingJettisonEvent, IgnitionEvent, PayloadDeployEvent, SeparationLimits,
                                handoff_orbital_event)
from tests.test_ground_staging import MERGEN1

_EYE = np.eye(3)


@pytest.fixture(scope="module")
def m1():
    return register_design(to_physics_design(MERGEN1, "test_sep_m1"))


@pytest.fixture(scope="module")
def mission(m1):
    p = DesignParams.from_preset(m1.ref).with_(launch_lat_deg=40.0, target_perigee_km=200, target_apogee_km=400)
    scn = Scenario.for_design(p, t_end=900)
    return scn, scn.run()


def _pad(m1, **kw):
    """Simulation at lift-off (all tanks full) with an optional body rate."""
    sim = Scenario.for_design(DesignParams.from_preset(m1.ref), t_end=1).simulation()
    sim.y[10:13] = kw.get("omega", [0.0, 0.0, 0.0])
    sim.y[3:6] = sim.y[3:6] + np.array([10.0, 20.0, 300.0])
    return sim


def _momentum(entry, y_before, y_after, sim_before_mass):
    p = sim_before_mass * y_before[3:6]
    q = y_after[13] * y_after[3:6] + sum(e["mass"] * e["v"] for e in entry["entities"])
    return p, q


def _origin_inertia(m, cm, I):
    return I + m * (cm @ cm * _EYE - np.outer(cm, cm))


# --- fairing -------------------------------------------------------------------------------------

def test_fairing_jettison_updates_mass_cm_inertia_by_parallel_axis(m1):
    sim = _pad(m1, omega=[0.01, -0.02, 0.005])
    dyn, y = sim.dyn, sim.y.copy()
    part = dyn.vehicle.assembly.part("burun_konisi")
    before = dyn.vehicle.mass_props(y)
    new, y2, (e,) = FairingJettisonEvent(0.0, ("burun_konisi",), dv_mps=2.0, pieces=2).apply(dyn, y)
    after = new.vehicle.mass_props(y2)
    assert e["sep"] == "fairing" and len(e["entities"]) == 2
    assert after.mass == pytest.approx(before.mass - part.mass, rel=1e-12)
    assert after.cm == pytest.approx((before.mass * before.cm - part.mass * part.cm) / after.mass, abs=1e-9)
    I_exp = (_origin_inertia(before.mass, before.cm, before.inertia) - _origin_inertia(part.mass, part.cm, part.inertia_cm)
             - after.mass * (after.cm @ after.cm * _EYE - np.outer(after.cm, after.cm)))
    assert after.inertia == pytest.approx(I_exp, rel=1e-9, abs=1e-6)
    assert np.asarray(e["dI_B"]) == pytest.approx(after.inertia - before.inertia)
    # symmetric halves: no net push, no tip-off; linear momentum conserved with the rigid-body piece velocities
    assert e["dv_vehicle_mps"] == pytest.approx(0.0, abs=1e-12)
    assert np.linalg.norm(e["d_omega_B"]) == pytest.approx(0.0, abs=1e-12)
    p, q = _momentum(e, y, y2, before.mass)
    assert q == pytest.approx(p, rel=1e-12)
    # the halves open sideways at the spring speed (relative to the vehicle)
    rel = [np.linalg.norm(x["v"] - y2[3:6]) for x in e["entities"]]
    assert all(r > 1.9 for r in rel)


def test_asymmetric_fairing_pushes_and_spins_the_vehicle(m1):
    sim = _pad(m1)
    _, _, (e,) = FairingJettisonEvent(0.0, ("burun_konisi",), dv_mps=2.0, pieces=2, asymmetry=0.6,
                                      radius=0.8).apply(sim.dyn, sim.y.copy())
    assert e["dv_vehicle_mps"] > 1e-4
    assert np.linalg.norm(e["d_omega_B"]) > 1e-6


# --- stage separation ------------------------------------------------------------------------------

def test_stage_separation_springs_conserve_momentum_and_open_at_dv(m1):
    sim = _pad(m1)
    dyn, y = sim.dyn, sim.y.copy()
    pr = dyn.vehicle.propulsion
    before = dyn.vehicle.mass_props(y)
    stage_mass = sum(dyn.vehicle.assembly.part(n).mass for n in pr.parts_of_stage(1)
                     if not dyn.vehicle.assembly.part(n).propellant)
    stage_prop = sum(float(y[pr.base + pr.tank_index(n)]) for n in pr.parts_of_stage(1)
                     if n in {t.name for t in pr.tanks})
    new, y2, (e,) = StageSeparationEvent(0.0, 1, dv_mps=1.5, ignition_delay_s=2.0).apply(dyn, y)
    assert e["kind"] == "staging" and e["firing_at_sep"] is True        # full tanks: premature by design here
    assert e["propellant_jettisoned"] > 0.9 * stage_prop
    assert -e["dm"] == pytest.approx(stage_mass + stage_prop, rel=1e-9)
    after = new.vehicle.mass_props(y2)
    assert y2[13] == pytest.approx(after.mass, rel=1e-9)
    assert np.asarray(e["dcm_B"]) == pytest.approx(after.cm - before.cm)
    p, q = _momentum(e, y, y2, before.mass)
    assert q == pytest.approx(p, rel=1e-12)                              # springs are internal
    piece = e["entities"][0]
    C = __import__("physics.frames", fromlist=["quat_to_dcm"]).quat_to_dcm(y2[6:10])
    assert float(C[:, 0] @ (y2[3:6] - piece["v"])) == pytest.approx(1.5, rel=1e-9)
    # upper stage waits for its ignition
    assert new.vehicle.propulsion.stage == 2 and new.ignition_hold and not new.engine_on(0.0, y2)
    lit, _, (ig,) = IgnitionEvent(2.0, 2).apply(new, y2)
    assert ig["kind"] == "ignition" and lit.engine_on(2.0, y2)


def test_off_axis_spring_force_gives_tip_off(m1):
    sim = _pad(m1)
    new, y2, (e,) = StageSeparationEvent(0.0, 1, dv_mps=1.0, offset_m=0.2).apply(sim.dyn, sim.y.copy())
    after = new.vehicle.mass_props(y2)
    m_v, m_p = after.mass, -e["dm"]
    J = m_v * m_p / (m_v + m_p) * 1.0
    L = np.cross([0.0, 0.2, 0.0], [J, 0.0, 0.0])                         # force +x on the vehicle at +y offset
    assert np.asarray(e["d_omega_B"]) == pytest.approx(np.linalg.solve(after.inertia, L), rel=1e-9)


# --- full mission: separations, deployment, handoff, tracked pieces -----------------------------------

def test_mission_separates_deploys_and_hands_off(mission):
    scn, r = mission
    sep = r.separation
    kinds = [x["sep"] for x in sep["records"]]
    assert kinds == ["stage", "fairing", "upper_stage"]
    st, fa, dep = sep["records"]
    assert st["ignition_t"] - st["t"] == pytest.approx(2.0, abs=0.06)    # upper-stage ignition delay
    assert st["clearance_at_ignition_m"] > 1.5
    assert fa["alt_km"] >= 110.0 and fa["q_kpa"] < 0.1
    # insertion on target and the satellite released after it
    ins = sep["insertion"]
    assert abs(ins["perigee_km"] - 200) < 10 and abs(ins["apogee_km"] - 400) < 10
    h = sep["handoff"]
    assert h["t"] == pytest.approx(ins["t"] + 10.0, abs=0.06)
    assert h["mass"] == pytest.approx(350.0, rel=1e-9)
    assert h["tipoff_dps"] < 0.5
    # the 6-DOF state continues as the free satellite
    assert r.y[-1, 13] == pytest.approx(350.0, rel=1e-9)
    assert r.dynamics.vehicle.engine is None and r.dynamics.control_torque is None
    assert r.t[-1] >= h["t"] + 20.0 - 1e-6                               # observed after release
    # tracked pieces: stage 1 and both fairing halves come down, the upper stage stays near the satellite orbit
    ents = {e["name"]: e for e in sep["entities"]}
    assert ents["stage 1"]["status"] == "impacted"
    assert ents["fairing half 1"]["status"] == ents["fairing half 2"]["status"] == "impacted"
    up = ents["upper stage"]
    assert up["status"] in ("orbiting", "reentering") and abs(up["perigee_km"] - h["perigee_km"]) < 5
    # HST-style orbital engine continues from the handoff
    o = handoff_orbital_event(h, t_end=20.0, dt=0.5)
    assert np.allclose(o.y[0, 0:3], h["r"]) and np.allclose(o.y[0, 10:13], h["omega_B"])
    alt = np.linalg.norm(o.y[:, 0:3], axis=1) - 6378137.0
    assert alt.min() > 150e3


def test_nominal_mission_has_no_separation_finding(mission):
    scn, r = mission
    rep = diagnose_separation(scn, r, counterfactuals=False)
    assert not rep.anomaly and rep.root_cause is None, rep.text()


# --- diagnostics -----------------------------------------------------------------------------------

def _summary(**over):
    lim = SeparationLimits().__dict__
    base = {"limits": lim, "entities": [], "records": [], "fairing_planned": False, "payload_planned": False,
            "deployed_t": None, "insertion": None, "target": None, "config": {"fairing_alt_km": 110.0}}
    base.update(over)
    return base


def _stage(**kw):
    r = {"sep": "stage", "label": "stage separation", "t": 100.0, "stage": 1, "alt_km": 80.0, "q_kpa": 0.05,
         "dm": -1000.0, "mass_before": 5000.0, "mass_after": 4000.0, "sep_dv_mps": 1.0, "d_omega_dps": 0.0,
         "lateral_cg_m": 0.0, "propellant_jettisoned": 0.0, "propellant_jettisoned_frac": 0.0,
         "firing_at_sep": False, "burnout_t": 98.0, "ignition_delay_s": 2.0, "clearance_at_ignition_m": 2.0,
         "fpa_deg": 15.0}
    r.update(kw)
    return r


@pytest.mark.parametrize("record,kind", [
    (_stage(), None),
    (_stage(propellant_jettisoned=400.0, propellant_jettisoned_frac=0.1, firing_at_sep=True), "premature_separation"),
    (_stage(burnout_t=80.0), "late_separation"),
    (_stage(sep_dv_mps=0.1, clearance_at_ignition_m=0.2), "insufficient_separation"),
    (_stage(d_omega_dps=3.0), "asymmetric_separation"),
    (_stage(sep="fairing", label="fairing", alt_km=60.0, q_kpa=2.0), "fairing_early"),
    (_stage(sep="fairing", label="fairing", alt_km=230.0, q_kpa=0.0), "fairing_late"),
    (_stage(sep="upper_stage", label="deploy", sep_dv_mps=0.05), "payload_weak"),
    (_stage(sep="upper_stage", label="deploy", handoff={"tipoff_dps": 6.0}), "payload_tipoff"),
])
def test_separation_fault_checks(record, kind):
    found = [f["kind"] for f in check(_summary(records=[record]))]
    if kind is None:
        assert found == []
    else:
        assert kind in found


def test_insertion_and_sequence_checks():
    ins = {"perigee_km": 120.0, "apogee_km": 480.0, "inclination_deg": 41.0, "t": 400.0}
    k = [f["kind"] for f in check(_summary(target=(200, 400), insertion=ins))]
    assert "missed_insertion" in k and "short_lived_orbit" in k
    assert [f["kind"] for f in check(_summary(target=(200, 400)))] == ["no_insertion"]
    k = [f["kind"] for f in check(_summary(fairing_planned=True, payload_planned=True, deployed_t=410.0,
                                           insertion=dict(ins, perigee_km=200, apogee_km=400), target=(200, 400)))]
    assert k == ["fairing_never"]
    assert [f["kind"] for f in check(_summary(payload_planned=True))] == ["not_deployed"]


def test_weak_springs_are_diagnosed_and_confirmed(m1):
    p = DesignParams.from_preset(m1.ref).with_(launch_lat_deg=40.0, target_perigee_km=200, target_apogee_km=400,
                                               sep_impulse_scale=0.1)
    rep = diagnose_separation(Scenario.for_design(p, t_end=900), budget_s=60)
    assert rep.root_cause["kind"] == "insufficient_separation"
    assert rep.root_cause.get("confirmed_by") == "sep_impulse_scale"
    assert "SEPARATION ROOT CAUSE" in rep.text()


# --- schema ----------------------------------------------------------------------------------------

def _doc(**sep):
    doc = to_physics_design(MERGEN1, "test_sep_schema")
    doc["separation"].update(sep)
    return doc


@pytest.mark.parametrize("sep,msg", [
    ({"fairing": {"parts": ["faydalı_yük"]}}, "core"),
    ({"payload": {"parts": ["burun_konisi"]}}, "must include the core"),
    ({"fairing": {"parts": ["nope"]}}, "unknown component"),
    ({"fairing": {"parts": ["burun_konisi"], "pieces": 0}}, "pieces"),
    ({"stage_dv_mps": -1}, "stage_dv_mps"),
])
def test_schema_rejects_bad_separation(sep, msg):
    with pytest.raises(DesignError, match=msg):
        register_design(_doc(**sep))


def test_designs_without_separation_keep_plain_staging(m1):
    doc = copy.deepcopy(to_physics_design(MERGEN1, "test_sep_plain"))
    del doc["separation"]
    d = register_design(doc)
    sim = Scenario.for_design(DesignParams.from_preset(d.ref), t_end=200).simulation()
    sim.run_until(200)
    assert sim.monitor("separation") is None
    st = [e for e in sim.log if e["kind"] == "staging"][0]
    assert st["sep_dv_mps"] == 0.0 and not sim.dyn.ignition_hold
