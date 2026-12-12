"""High-school model rocket parachute recovery (physics/crew.py recovery stages,
designs/presets/high_school_model_rocket.json, the Üretim recovery bay in config/visual_design.py):
ascent to apogee, drogue at apogee and main at 250 m, deceleration under the canopies, touchdown
as ``landed`` / ``hard_impact`` with the run (and so the drawn trajectory) ending there, manual
deployment through the live trigger, the opening-q overload / tear check, wind drift, and the
server's frame / event fields the damage HUD and the flight console read."""
from __future__ import annotations

import copy
import json
import math
from pathlib import Path

import numpy as np
import pytest

from config import register_design
from config.loader import load_design
from config.visual_design import to_physics_design, to_visual_design
from physics.crew import TEAR_Q_FACTOR, TORN_AREA_FRACTION
from physics.scenario import DesignParams, Scenario, event_from_dict
from physics.vehicle import R, V

PRESET = "high_school_model_rocket"
BUILDER = Path(__file__).resolve().parent.parent / "visuals" / "src" / "design" / "lise_model_roketi.json"
T_END = 400.0


def _sim(name=PRESET, weather="calm", until=None, actions=()):
    """A simulation of ``name``, run to ``until`` (default: the end); ``actions``: (t, event dict)."""
    p = DesignParams.from_preset(name)
    sim = Scenario(params=p, t_end=T_END, weather=weather).simulation()
    for t, ev in sorted(actions, key=lambda a: a[0]):
        sim.run_until(t)
        sim.inject(event_from_dict(dict(ev, t=0.0)).to_sim(p.design))
    sim.run_until(until or T_END)
    return sim


def _rec(sim):
    return [e for e in sim.log if e["kind"] == "recovery"]


def _touchdown(sim):
    tds = [e for e in sim.log if e["kind"] == "proximity" and e.get("event") == "touchdown"]
    assert len(tds) == 1, "exactly one touchdown"
    return tds[0]


def _speed_at(sim, t):
    i = int(np.searchsorted(sim.ts, t))
    return float(np.linalg.norm(sim.ys[min(i, len(sim.ys) - 1)][V]))


def _vz_at(sim, t):
    i = min(int(np.searchsorted(sim.ts, t)), len(sim.ys) - 1)
    y = sim.ys[i]
    return float(y[V] @ y[R] / np.linalg.norm(y[R]))


@pytest.fixture(scope="module")
def calm():
    return _sim()


# ---------------------------------------------------------------- the preset
def test_preset_loads_with_dual_deploy_recovery():
    d = load_design(PRESET)
    assert d.summary()["label"] == "Lise Model Roket (Paraşütlü)"
    rec = d.section("recovery")
    names = [s["name"] for s in rec["stages"]]
    assert names == ["drogue", "main"]
    assert rec["stages"][0]["deploy"] == "apogee" and rec["stages"][1]["deploy"] == {"altitude_m": 250.0}
    assert all(s["max_q_kpa"] > 0 for s in rec["stages"])
    assert 0 < rec["safe_touchdown_mps"] < rec["hard_impact_mps"]
    assert len(d.components("fin")) == 4 and d.section("engine")["thrust"] > 0


# ---------------------------------------------------------------- ascent, deployment, descent, touchdown
def test_ascent_reaches_a_model_rocket_apogee(calm):
    c = calm.crew
    assert 900 < c.max_alt < 1600, c.max_alt
    assert 10 < c.apogee_t < 25
    rail = [e for e in calm.log if e["kind"] == "rail_exit"]
    assert not [e for e in calm.log if e["kind"] in ("aero_overload", "breakup")], "the airframe holds"
    assert not rail or rail[0]["speed"] > 10


def test_drogue_at_apogee_main_at_250_m(calm):
    drogue, main = _rec(calm)
    c = calm.crew
    assert drogue["stage"] == "drogue" and not drogue["manual"] and not drogue["before_apogee"]
    assert abs(drogue["t"] - c.apogee_t) < 0.05 and drogue["alt"] > 0.98 * c.max_alt
    assert drogue["state"] == "open" and drogue["q_kpa"] < drogue["max_q_kpa"]
    assert main["stage"] == "main" and main["t"] > drogue["t"]
    assert 245 < main["alt"] <= 250.5 and main["state"] == "open"
    assert main["label"] == "Ana paraşüt" and drogue["label"] == "Sürüklenme paraşütü"


def test_canopies_decelerate_the_descent(calm):
    drogue, main = _rec(calm)
    td = _touchdown(calm)
    falling = -_vz_at(calm, (drogue["t"] + main["t"]) / 2)            # under the drogue
    before_main = -_vz_at(calm, main["t"] - 0.1)
    under_main = -_vz_at(calm, main["t"] + 10)
    assert 8 < falling < 25, falling                                  # drogue: fast but controlled
    assert under_main < 0.5 * before_main, (before_main, under_main)  # the main slows it to a walk
    assert td["speed"] < 6.5 and td["t"] > main["t"] + 30


def test_soft_touchdown_is_landed_and_locks_the_trajectory(calm):
    td = _touchdown(calm)
    assert td["outcome"] == "landing" and td["terminal"] == "landed"
    assert td["safe_mps"] == 6.5 and td["impact_energy_kJ"] < 0.1
    assert td["chutes"] == ["open", "open"]
    assert calm.crew.terminated and calm.stopped
    assert calm.t == pytest.approx(td["t"], abs=1e-6), "the run ends at touchdown"
    n, t = len(calm.ts), calm.t
    calm.run_until(T_END + 100)                                      # nothing moves after touchdown
    assert len(calm.ts) == n and calm.t == t
    r = calm.result()
    assert r.ground["terminal"] == "landed" and r.crew["chutes"]["main"]["state"] == "open"


def test_no_parachute_is_a_hard_impact():
    doc = copy.deepcopy(load_design(PRESET).doc)
    del doc["recovery"]
    doc["name"] = "hs_model_no_chute_test"
    d = register_design(doc)
    sim = _sim(d.ref)
    td = _touchdown(sim)
    assert td["terminal"] == "hard_impact" and td["outcome"] == "crash" and td["speed"] > 50
    assert sim.crew is None and sim.stopped


# ---------------------------------------------------------------- manual deployment and the q check
def test_manual_deploy_during_the_burn_tears_the_drogue():
    sim = _sim(actions=[(2.0, {"type": "chute"})])
    cmd = [e for e in sim.log if e["kind"] == "chute_command"]
    assert len(cmd) == 1 and cmd[0]["t"] == pytest.approx(2.0, abs=0.02)
    drogue = _rec(sim)[0]
    assert drogue["manual"] and drogue["before_apogee"] and drogue["t"] == pytest.approx(2.0, abs=0.02)
    assert drogue["q_kpa"] > TEAR_Q_FACTOR * drogue["max_q_kpa"] and drogue["state"] == "torn"
    assert drogue["cd_area_m2"] == pytest.approx(0.24 * TORN_AREA_FRACTION)
    assert sim.crew.max_alt < 600, "the open canopy cut the climb short"
    main = _rec(sim)[1]
    assert not main["manual"] and main["state"] == "open"           # the main still works
    assert _touchdown(sim)["terminal"] == "landed"


def test_opening_above_the_limit_overloads_below_twice_it():
    doc = copy.deepcopy(load_design(PRESET).doc)
    doc["name"] = "hs_model_low_q_limit_test"
    doc["recovery"]["stages"][0]["max_q_kpa"] = 0.1                 # apogee q is ~0.14 kPa
    sim = _sim(register_design(doc).ref)
    drogue = _rec(sim)[0]
    assert 0.1 < drogue["q_kpa"] <= 0.2 and drogue["state"] == "overload"
    assert drogue["cd_area_m2"] == pytest.approx(0.24)               # overloaded, not torn


def test_manual_deploys_open_in_order_then_report_none_left():
    sim = _sim(actions=[(30.0, {"type": "chute"}), (31.0, {"type": "chute"}), (32.0, {"type": "chute"})])
    rec = _rec(sim)
    assert [e["stage"] for e in rec] == ["drogue", "main", None, None]
    assert not rec[0]["manual"]                                       # the drogue opened at apogee
    assert rec[1]["manual"] and rec[1]["alt"] > 300                    # main forced early, high up
    assert all(e["state"] == "none" and e["manual"] for e in rec[2:])  # nothing left to open
    assert _touchdown(sim)["terminal"] == "landed"


# ---------------------------------------------------------------- wind
def test_crosswind_drifts_the_canopy_and_hardens_the_touchdown():
    sim = _sim(weather="crosswind")
    td = _touchdown(sim)
    drift = math.sqrt(td["speed"] ** 2 - td["vertical_speed"] ** 2)
    assert drift > 5, "the canopy drifts with the wind"
    assert td["impact_mps"] == pytest.approx(math.hypot(td["vertical_speed"], 0.5 * drift), rel=1e-6)
    assert td["impact_mps"] < td["speed"] and td["outcome"] == "hard landing" and td["terminal"] == "hard_impact"
    drogue = _rec(sim)[0]
    assert drogue["state"] == "overload", "weathercocked into the wind: still fast at apogee"


# ---------------------------------------------------------------- the Üretim recovery bay
def test_builder_model_rocket_flies_dual_deploy_and_lands():
    vis = json.loads(BUILDER.read_text(encoding="utf-8"))
    assert [c["type"] for c in vis["components"]].count("recovery") == 2
    doc = to_physics_design(vis, "lise_model_roketi_test")
    st = doc["recovery"]["stages"]
    assert [s["deploy"] for s in st] == ["apogee", {"altitude_m": 250.0}]
    assert st[1]["cd_area_m2"] == pytest.approx(1.55 * math.pi * 0.6 ** 2, rel=1e-4)
    assert doc["control"] == {"rate_damper_gain": 0.0} and doc["params"]["control_torque_max"] == 0.0
    sim = _sim(register_design(doc).ref)
    assert 1000 < sim.crew.max_alt < 2000
    rec = _rec(sim)
    assert [e["state"] for e in rec] == ["open", "open"] and abs(rec[0]["t"] - sim.crew.apogee_t) < 0.05
    assert _touchdown(sim)["terminal"] == "landed"


def test_preset_drawing_has_recovery_bays_matching_the_stages():
    d = load_design(PRESET)
    vis = to_visual_design(d, 3.2)
    bays = [c for c in vis["components"] if c["type"] == "recovery"]
    assert [b["physicsName"] for b in bays] == ["drogue", "main"]
    assert [b["deployAltM"] for b in bays] == [0.0, 250.0]
    assert bays[1]["chuteDiameter"] == pytest.approx(2 * math.sqrt(2.4 / (1.5 * math.pi)), abs=1e-3)
    back = to_physics_design({**vis, "components": vis["components"]}, "hs_roundtrip_test")
    assert [s["deploy"] for s in back["recovery"]["stages"]] == ["apogee", {"altitude_m": 250.0}]


def test_builder_validation_rejects_a_bad_canopy():
    vis = json.loads(BUILDER.read_text(encoding="utf-8"))
    bay = next(c for c in vis["components"] if c["type"] == "recovery")
    bay["chuteDiameter"] = 0
    with pytest.raises(ValueError, match="chuteDiameter"):
        to_physics_design(vis, "bad_canopy")


# ---------------------------------------------------------------- server: frame and events
def test_server_frame_and_events_carry_the_parachute_state():
    from ui.server import Run, event_summary
    sim = _sim(until=20.0)
    fr = Run._recovery_frame(sim)
    assert [s["state"] for s in fr["stages"]] == ["open", "stowed"]
    assert fr["stages"][0]["q_kpa"] > 0 and fr["stages"][1]["deploy"] == 250.0 and fr["safe_mps"] == 6.5
    summary = event_summary(_rec(sim)[0])
    for k in ("stage", "label", "q_kpa", "max_q_kpa", "state", "manual", "before_apogee", "alt", "speed"):
        assert k in summary, k
    cmd = event_summary({"kind": "chute_command", "t": 1.0, "part": "recovery", "label": "parachute command"})
    assert cmd["kind"] == "chute_command"
    assert event_from_dict({"type": "chute", "t": 0, "part": "recovery"}).to_sim().apply(None, None)[2][0]["kind"] == "chute_command"
