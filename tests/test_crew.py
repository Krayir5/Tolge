"""Crewed rockets: passenger mass properties, felt G-load and dose, impact pulses,
proximity / collision / touchdown, recovery, validation and crew root-cause diagnosis."""
import math
from types import SimpleNamespace

import numpy as np
import pytest

from config import DesignError, load_design, register_design
from config.loader import SEATED_OCCUPANT, inertia_tensor
from diagnostics import diagnose
from diagnostics.crew import diagnose_crew, load_terms
from physics.constants import G0, R_EARTH
from physics.crew import CrewMonitor, CrewSpec, Passenger
from physics.gravity import accel_gravity
from physics.scenario import (BirdStrike, DesignParams, Obstacle, Scenario, build_vehicle, launch_state,
                              make_dynamics, pad_frame)
from physics.telemetry import enu_from_pad

HOP = "crewed_hop"
THRUST, ISP = 55000.0, 230.0
MDOT = THRUST / (ISP * G0)


def hop(**kw):
    return DesignParams.from_preset(HOP).with_(**kw)


def custom(name, passengers=None, **extra):
    """In-memory variant of the crewed hop (short mission, no hazards), flown in vacuum so that the
    felt load is exactly T/m and crossing times have closed forms."""
    doc = {"schema": "mergen.design/1", "name": name, "extends": HOP,
           "mission": {"t_end": 30.0, "hazards": []}, **extra}
    if passengers is not None:
        doc["crew"] = {"passengers": passengers}
    register_design(doc, source=f"{name}.json")
    return DesignParams.from_preset(name).with_(atm_density_scale=0.0)


# ------------------------------------------------------------- mass properties

def test_passengers_update_mass_cm_and_inertia_by_parallel_axis():
    d = load_design(HOP)
    p = hop()
    props = build_vehicle(p).assembly.properties()
    parts = d.parts(p)
    assert {"commander", "passenger"} <= {x.name for x in parts}
    m = sum(x.mass for x in parts)
    cm = sum(x.mass * x.cm for x in parts) / m
    I = sum(x.inertia_cm + x.mass * ((x.cm - cm) @ (x.cm - cm) * np.eye(3) - np.outer(x.cm - cm, x.cm - cm))
            for x in parts)
    assert props.mass == pytest.approx(m) and m == pytest.approx(1200 + 650 + 800 + 4 * 25 + 85 + 80)
    np.testing.assert_allclose(props.cm, cm, atol=1e-12)
    np.testing.assert_allclose(props.inertia, I, rtol=1e-12, atol=1e-9)
    seat = next(x for x in parts if x.name == "commander")
    np.testing.assert_allclose(seat.inertia_cm, inertia_tensor(SEATED_OCCUPANT, 85.0))
    assert props.inertia[0, 1] != 0.0          # seats at ±0.25 m in y and x≠cm → off-diagonal product of inertia


def test_passenger_shift_matches_composite_cm_formula():
    register_design({"schema": "mergen.design/1", "name": "hop_uncrewed", "extends": HOP,
                     "crew": {"crew_mode": "uncrewed"}}, source="u.json")
    empty = load_design("hop_uncrewed")
    assert not empty.crewed and empty.passengers() == [] and load_design(HOP).crewed
    p0 = build_vehicle(DesignParams.from_preset("hop_uncrewed")).assembly.properties()
    p1 = build_vehicle(hop()).assembly.properties()
    seats = [(85.0, np.array([3.0, 0.25, 0.0])), (80.0, np.array([3.0, -0.25, 0.0]))]
    m1 = p0.mass + 165.0
    assert p1.mass == pytest.approx(m1)
    np.testing.assert_allclose(p1.cm, (p0.mass * p0.cm + sum(m * r for m, r in seats)) / m1, atol=1e-12)
    heavy = build_vehicle(hop(crew_mass_kg=20.0)).assembly.properties()      # design parameter: +20 kg per person
    assert heavy.mass == pytest.approx(m1 + 40.0) and heavy.cm[0] > p1.cm[0]


def test_uncrewed_presets_have_no_monitor_and_unchanged_flight():
    r = Scenario(DesignParams(), t_end=2.0).run()
    assert r.crew is None and all(e["kind"] not in ("crew", "proximity") for e in r.events)
    r2 = Scenario(DesignParams(), t_end=2.0, crew_monitor=False).run()
    np.testing.assert_array_equal(r.y, r2.y)


def test_passengers_merge_by_name_in_custom_designs():
    register_design({"schema": "mergen.design/1", "name": "hop_heavy_pax", "extends": HOP,
                     "crew": {"passengers": [{"name": "passenger", "mass_kg": 110.0},
                                             {"name": "guest", "mass_kg": 70.0, "pos_m": [2.4, 0.0, 0.25],
                                              "g_tol_max": 9.0, "g_dose_limit": 90.0}]}}, source="m.json")
    pax = {p["name"]: p for p in load_design("hop_heavy_pax").passengers()}
    assert set(pax) == {"commander", "passenger", "guest"}
    assert pax["passenger"]["mass_kg"] == 110.0 and pax["passenger"]["g_tol_max"] == 12.0   # other fields kept


# ------------------------------------------------------------- felt load physics

def _fake_sim(p):
    return SimpleNamespace(dyn=make_dynamics(p), log=[])


def test_felt_load_is_specific_force_plus_rotation_at_the_seat():
    p = hop()
    sim = _fake_sim(p)
    y0 = launch_state(p, sim.dyn.vehicle)
    y0[3:6] = 0.0
    dt, w = 0.05, 1.5
    y0[10:13] = [0.0, 0.0, w]                                  # steady yaw spin, no thrust: free fall
    y1 = y0.copy()
    y1[3:6] = accel_gravity(y0[0:3], j2=True) * dt               # gravity is not felt
    seat = np.array([3.0, 0.25, 0.0])
    spec = CrewSpec((Passenger("a", 80.0, tuple(seat), 50.0, 1e6),))
    mon = CrewMonitor(spec, y0[0:3], y0[0:3])
    mon.after_step(sim, 0.0, y0, dt, y1)
    cm = sim.dyn.vehicle.assembly.properties(sim.dyn.propellant(y1)).cm
    rho = seat - cm
    expected = w * w * math.hypot(rho[0], rho[1]) / G0          # centripetal ω²·r⊥
    st = mon.pax["a"]
    assert st.peak_g == pytest.approx(expected, rel=1e-3)
    assert st.peak_lateral == pytest.approx(w * w * abs(rho[1]) / G0, rel=1e-3)


def test_ascent_felt_load_equals_thrust_over_mass():
    p = custom("hop_vac")
    r = Scenario.for_design(p, t_end=1.0).run()
    c = r.crew["passengers"]["commander"]
    m_end = r.y[-1, 13]
    assert c["peak_axial_g"] > 0                              # eyeballs-in along +x
    assert c["peak_g"] == pytest.approx(THRUST / (m_end + MDOT * 0.025) / G0, rel=0.01)


def test_g_threshold_fatality_logged_at_crossing_time():
    limit = 2.3
    p = custom("hop_low_g", [{"name": "commander", "g_tol_max": limit}, {"name": "passenger", "g_tol_max": 20.0}])
    r = Scenario.for_design(p, t_end=30.0).run()
    m0 = r.y[0, 13]
    t_star = (m0 - THRUST / (limit * G0)) / MDOT                # T/(m(t) g0) = limit
    fatal = [e for e in r.events if e["kind"] == "crew" and e["severity"] == "fatal"]
    assert [e["passenger"] for e in fatal] == ["commander"]
    assert fatal[0]["cause"] == "g_peak" and fatal[0]["axis"] == "axial"
    assert fatal[0]["t"] == pytest.approx(t_star, abs=0.1)
    inj = next(e for e in r.events if e["kind"] == "crew" and e["severity"] == "injury")
    assert inj["t"] < fatal[0]["t"] and inj["limit"] == pytest.approx(0.7 * limit)
    assert r.crew["passengers"]["passenger"]["severity"] == "ok" and not r.crew["survived"]


def test_cumulative_dose_fatality_logged_at_crossing_time():
    dose = 10.0
    p = custom("hop_low_dose", [{"name": "commander", "g_dose_limit": dose, "dose_injury": 5.0},
                                {"name": "passenger", "g_dose_limit": 500.0}])
    r = Scenario.for_design(p, t_end=30.0).run()
    m0 = r.y[0, 13]
    D = lambda t: THRUST / (G0 * MDOT) * math.log(m0 / (m0 - MDOT * t)) - t      # ∫ (T/(m g0) − 1) dt
    lo, hi = 0.0, 30.0
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if D(mid) < dose else (lo, mid)
    e = next(e for e in r.events if e["kind"] == "crew" and e["severity"] == "fatal")
    assert e["cause"] == "g_dose" and e["passenger"] == "commander"
    assert e["t"] == pytest.approx(lo, abs=0.1)
    assert r.crew["passengers"]["commander"]["dose_gs"] >= dose


def test_impact_pulse_through_the_seat():
    r = Scenario.for_design(hop(), (BirdStrike(15.0, "cabin", mass=25.0),), t_end=20.0).run()
    e = next(e for e in r.events if e["kind"] == "crew")
    assert e["cause"] == "impact_pulse" and e["severity"] == "fatal" and e["t"] == pytest.approx(15.0)
    assert e["event"] == "bird strike" and e["value"] > 40.0
    small = Scenario.for_design(hop(), (BirdStrike(15.0, "cabin", mass=1.0),), t_end=20.0).run()
    assert small.crew["worst"] == "ok" and 0 < small.crew["passengers"]["commander"]["peak_pulse_g"] < 28.0


# ------------------------------------------------------------- proximity / impact

def _track_point(p, t):
    r = Scenario.for_design(p, t_end=t).run()
    return enu_from_pad(r.t[-1], r.y[-1, 0:3], pad_frame(p.launch_lat_deg)[0]), r


def test_collision_with_obstacle_on_track_terminates_and_is_fatal():
    p = custom("hop_track")
    c, ref = _track_point(p, 12.0)
    ob = Obstacle("drone", *c, radius_m=1.0, near_miss_m=20.0)
    r = Scenario.for_design(p, obstacles=(ob,), dt=0.2).run()     # steps of ~20 m: the segment test still hits
    hit = next(e for e in r.events if e["kind"] == "proximity")
    assert hit["event"] == "collision" and hit["hazard"] == "drone"
    assert hit["t"] == pytest.approx(12.0, abs=0.05)
    assert r.t[-1] < 12.3 and r.crew["terminated"] and r.crew["hazards"]["drone"]["collision"]
    assert {e["cause"] for e in r.events if e["kind"] == "crew"} == {"collision"}
    assert r.crew["worst"] == "fatal"


def test_near_miss_reports_closest_approach():
    p = custom("hop_track2")
    c, ref = _track_point(p, 12.0)
    v = ref.y[-1, 3:6]
    north_off = 30.0 + 5.0                                     # pass 30 m from a 5 m sphere, off to the north
    ob = Obstacle("balloon", c[0], c[1] + north_off, c[2], radius_m=5.0, near_miss_m=50.0)
    r = Scenario.for_design(p, obstacles=(ob,)).run()
    nm = [e for e in r.events if e["kind"] == "proximity" and e["event"] == "near_miss"]
    assert len(nm) == 1 and nm[0]["distance"] == pytest.approx(30.0, abs=3.0)
    assert nm[0]["t"] == pytest.approx(12.0, abs=0.3)
    assert r.crew["worst"] == "ok" and not r.crew["hazards"]["balloon"]["collision"]


def test_parachutes_deploy_and_touchdown_speed_sets_outcome():
    r = Scenario.for_design(hop()).run()
    rec = [e for e in r.events if e["kind"] == "recovery"]
    assert [e["stage"] for e in rec] == ["drogue", "main"]
    assert rec[0]["t"] == pytest.approx(r.crew["apogee_t"]) and rec[1]["alt"] <= 1500.0
    land = r.crew["landing"]
    m = r.y[-1, 13]
    v_term = math.sqrt(2 * m * G0 / (1.225 * 700.0))
    assert land["outcome"] == "landing" and land["speed"] == pytest.approx(v_term, rel=0.03)
    assert r.crew["survived"] and r.crew["worst"] == "ok"
    from physics.ground import Hull
    low = Hull(r.dynamics_history[0][1].vehicle, hop().design.section("geometry")["length"]).lowest(r.y[-1], r.dynamics.vehicle)
    assert abs(low) < 1e-3                                      # stopped with the hull on the surface
    crash = Scenario.for_design(hop(chute_area_scale=0.1)).run()
    e = next(e for e in crash.events if e["kind"] == "crew")
    assert e["cause"] == "ground_impact" and e["severity"] == "fatal" and e["value"] > 15.0


# ------------------------------------------------------------- validation

@pytest.mark.parametrize("crew, expect", [
    ({"passengers": [{"name": "a", "mass_kg": -80, "pos_m": [0, 0, 0], "g_tol_max": 10, "g_dose_limit": 50}]},
     "crew.passengers[0] (a).mass_kg: must be > 0 (got -80)"),
    ({"passengers": [{"name": "a", "mass_kg": 80, "pos_m": [0, 0, 0], "g_tol_max": float("nan"), "g_dose_limit": 50}]},
     "crew.passengers[0] (a).g_tol_max: must be finite"),
    ({"passengers": [{"name": "a", "mass_kg": 80, "g_tol_max": 10, "g_dose_limit": 50}]},
     "crew.passengers[0] (a).pos_m"),
    ({"passengers": [{"name": "a", "mass_kg": 80, "pos_m": [0, 0, 0], "g_tol_max": 10, "g_dose_limit": 50,
                      "g_injury": 12}]}, "g_injury: must not exceed g_tol_max (10)"),
    ({"passengers": [{"name": "core", "mass_kg": 80, "pos_m": [0, 0, 0], "g_tol_max": 10, "g_dose_limit": 50}]},
     "must be unique among passengers and components"),
    ({"passengers": [{"name": "a", "mass_kg": 800, "pos_m": [0, 0, 0], "g_tol_max": 10, "g_dose_limit": 50}]},
     "is not a person"),
    ({"passengers": [{"name": "a", "mas_kg": 80}]}, "mas_kg: unknown key — did you mean mass_kg"),
    ({"crew_mode": "robot", "passengers": []}, "crew.crew_mode: must be 'crewed' or 'uncrewed'"),
    ({"passengers": []}, "a crewed vehicle needs at least one passenger"),
    ({"impact_injury_mps": 20, "impact_fatal_mps": 10, "passengers": []}, "impact_injury_mps: must not exceed"),
])
def test_crew_validation_errors(crew, expect):
    doc = {"schema": "mergen.design/1", "kind": "rocket", "name": "bad_crew", "extends": "sounding_rocket", "crew": crew}
    with pytest.raises(DesignError) as e:
        register_design(doc, source="bad_crew.json")
    assert expect in str(e.value)


def test_hazard_and_recovery_validation_errors():
    doc = {"schema": "mergen.design/1", "name": "bad_hz", "extends": HOP,
           "mission": {"hazards": [{"name": "x", "center_enu": [0, 0], "radius_m": 0}]},
           "recovery": {"stages": [{"name": "d", "cd_area_m2": -1, "deploy": "later"}]}}
    with pytest.raises(DesignError) as e:
        register_design(doc, source="bad_hz.json")
    msg = str(e.value)
    for s in ("mission.hazards[0].center_enu", "mission.hazards[0].radius_m: must be > 0",
              "recovery.stages[0].cd_area_m2: must be > 0", "recovery.stages[0].deploy: must be 'apogee'"):
        assert s in msg


# ------------------------------------------------------------- diagnostics

def test_nominal_crewed_flight_is_safe():
    rep = diagnose_crew(Scenario.for_design(hop()))
    assert rep.status == "safe" and rep.finding is None and rep.counterfactuals == []
    assert "CREW SAFE" in rep.text() and "tethered_aerostat" in rep.text()


def test_diagnosis_pins_parameter_behind_parachute_opening_shock():
    rep = diagnose_crew(Scenario.for_design(hop(chute_inflation_scale=0.05)))
    assert rep.status == "fatal" and rep.finding["cause"] == "g_peak"
    assert rep.mechanism["dominant"] == "recovery" and rep.mechanism["share"]["recovery"] > 0.9
    assert rep.cause["kind"] == "parameter" and rep.cause["design_parameter"] == "chute_inflation_scale"


def test_diagnosis_separates_root_parameter_from_bystander():
    """Thrust misalignment ruins the trajectory; the parachute then opens at speed and kills the crew.
    A bystander fin-cant offset is reset too, but it does not save the crew."""
    scn = Scenario.for_design(hop(thrust_misalign_deg=0.3, fin_cant_deg=0.1), t_end=40.0)
    rep = diagnose_crew(scn, recommend=False)
    assert rep.status == "fatal" and rep.mechanism["dominant"] == "recovery"
    assert rep.cause["design_parameter"] == "thrust_misalign_deg"
    by = {c["name"]: c for c in rep.counterfactuals}
    assert by["thrust_misalign_deg"]["improves"] and not by["fin_cant_deg"]["improves"]


def test_diagnosis_pins_flight_event_and_collision_parameter():
    rep = diagnose_crew(Scenario.for_design(hop(), (BirdStrike(15.0, "cabin", mass=25.0),), t_end=20.0))
    assert rep.finding["cause"] == "impact_pulse" and rep.cause["kind"] == "event"
    assert "BirdStrike" in rep.cause["event"]
    rep = diagnose_crew(Scenario.for_design(hop(pitch_kick_deg=3.0), t_end=40.0), recommend=False)
    assert rep.finding["cause"] == "collision" and rep.finding["hazard"] == "tethered_aerostat"
    assert rep.cause["design_parameter"] == "pitch_kick_deg"


def test_design_limit_gets_bisection_recommendation():
    custom("hop_weak_crew", [{"name": "commander", "g_tol_max": 2.4}])
    p = DesignParams.from_preset("hop_weak_crew")            # nominal air: nothing off-nominal to blame
    rep = diagnose_crew(Scenario.for_design(p, t_end=30.0))
    assert rep.cause["kind"] == "design" and rep.mechanism["dominant"] == "thrust"
    req = rep.cause["required"]
    assert req["param"] == "thrust_scale" and req["value"] < 1.0
    safe = Scenario.for_design(p.with_(thrust_scale=req["value"]), t_end=30.0).run()
    assert safe.crew["passengers"]["commander"]["peak_g"] < 2.4      # fatal limit cleared (injury band may remain)
    terms = load_terms(make_dynamics(p), 0.0, launch_state(p, build_vehicle(p)), [3.0, 0.25, 0.0])
    assert terms["terms_g"]["thrust"] == pytest.approx(terms["total_g"], rel=0.01)


def test_main_diagnosis_includes_crew_report():
    scn = Scenario.for_design(hop(), (BirdStrike(15.0, "cabin", mass=25.0),), t_end=20.0)
    actual = scn.run()
    rep = diagnose(scn.nominal().run(), actual, scn, parametric=False)
    d = rep.to_dict()
    assert d["crew"]["status"] == "fatal" and d["text"].startswith("CREW FATAL")
    assert "peak_state" not in d["crew"]["summary"]["passengers"]["commander"]
