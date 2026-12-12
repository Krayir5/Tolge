"""Ground contact, staging, launch azimuth, gravity-turn steering, orbit insertion and the
3D designer → physics design converter."""
import copy

import numpy as np
import pytest

from config import DesignError, register_design
from config.visual_design import to_physics_design
from physics.constants import MU_EARTH, R_EARTH
from physics.frames import quat_to_dcm
from physics.ground import Hull, ground_velocity, outcome, touchdown_state
from physics.guidance import elements
from physics.scenario import DesignParams, Scenario

MERGEN1 = {"name": "Mergen-1", "components": [
    {"type": "nose", "name": "Burun konisi", "stage": 2, "length": 3.2, "diameter": 1.6, "wall": 3, "material": "cfrp"},
    {"type": "payload", "name": "Faydalı yük", "stage": 2, "length": 1.5, "diameter": 1.6, "mass": 350},
    {"type": "tank", "name": "2. kademe tankı", "stage": 2, "length": 3.6, "diameter": 1.6, "wall": 3.5, "material": "al2195",
     "propellant": "lox-rp1", "fill": 95, "pressureBar": 3},
    {"type": "engine", "name": "2. kademe motoru", "stage": 2, "length": 1.4, "diameter": 1.1, "mass": 160,
     "material": "inconel718", "thrust": 80, "isp": 340},
    {"type": "body", "name": "Ara kademe", "stage": 1, "length": 1.8, "diameter": 1.6, "wall": 4, "material": "cfrp", "overlap": 1.4},
    {"type": "tank", "name": "1. kademe tankı", "stage": 1, "length": 15, "diameter": 1.8, "wall": 5, "material": "al2219",
     "propellant": "lox-rp1", "fill": 97, "pressureBar": 3.5},
    {"type": "engine", "name": "1. kademe motoru", "stage": 1, "length": 1.8, "diameter": 1.6, "mass": 950,
     "material": "inconel718", "thrust": 650, "isp": 285},
    {"type": "fins", "name": "Kanatçıklar", "stage": 1, "count": 4, "root": 1.6, "tip": 0.7, "span": 0.9, "thickness": 12,
     "material": "al2219"}]}


@pytest.fixture(scope="module")
def mergen1():
    return register_design(to_physics_design(MERGEN1, "test_mergen1"))


# --- ground contact ---------------------------------------------------------------------------

def test_touchdown_state_interpolates_onto_surface():
    up = np.array([R_EARTH, 0, 0])
    y0 = np.zeros(14); y0[0:3] = up + [100.0, 0, 0]; y0[6] = 1.0; y0[13] = 10.0
    y0[3:6] = ground_velocity(y0[0:3]) + [-200.0, 0, 0]        # 200 m/s straight down relative to the ground
    y1 = y0.copy(); y1[0:3] = up + [-100.0, 0, 0]
    s, t, y, speed, vv = touchdown_state(1.0, y0, 2.0, y1)
    assert s == pytest.approx(0.5)
    assert t == pytest.approx(1.5)
    assert np.linalg.norm(y[0:3]) == pytest.approx(R_EARTH, abs=1e-6)
    assert np.allclose(y[10:13], 0.0)
    assert speed == pytest.approx(200.0, rel=0.01)
    assert outcome(5) == "landing" and outcome(12) == "hard landing" and outcome(50) == "crash"


@pytest.mark.parametrize("preset", ["high_school_rocket", "university_rocket"])
def test_flights_stop_on_the_surface(preset):
    r = Scenario.for_design(DesignParams.from_preset(preset), t_end=900).run()
    hull = hull_of(preset, r)
    low = np.array([hull.lowest(y, r.dynamics.vehicle) for y in r.y])
    assert low[1:].min() > -1e-3                    # no part of the hull ever below the surface
    assert low[0] > -0.01                           # (on the pad only the tilted base corner dips)
    assert abs(low[-1]) < 1e-3                      # ends resting on it
    assert r.t[-1] < 900                            # stopped at touchdown, not at t_end
    assert r.ground["outcome"] == "crash"
    td = [e for e in r.events if e["kind"] == "proximity" and e.get("event") == "touchdown"]
    assert len(td) == 1 and td[0]["impact_energy_kJ"] > 0


# --- launch azimuth -----------------------------------------------------------------------------

def test_default_azimuth_is_the_legacy_east_kick():
    a = Scenario.for_design(DesignParams.from_preset("university_rocket"), t_end=5).run()
    b = Scenario.for_design(DesignParams.from_preset("university_rocket").with_(launch_azimuth_deg=90.0), t_end=5).run()
    assert np.array_equal(a.y, b.y)


def test_azimuth_turns_the_kick():
    from physics.telemetry import enu_from_pad
    from physics.scenario import pad_frame
    out = {}
    for az in (0.0, 90.0):
        p = DesignParams.from_preset("university_rocket").with_(launch_azimuth_deg=az, pitch_kick_deg=5.0)
        r = Scenario.for_design(p, t_end=8).run()
        out[az] = enu_from_pad(r.t[-1], r.y[-1, 0:3], pad_frame(p.launch_lat_deg)[0])
    assert out[0.0][1] > abs(out[0.0][0])           # due north
    assert out[90.0][0] > abs(out[90.0][1])         # due east


# --- converter ------------------------------------------------------------------------------------

def test_converter_builds_a_valid_two_stage_design(mergen1):
    doc = to_physics_design(MERGEN1, "x")
    prop = doc["propulsion"]
    assert [s["stage"] for s in prop["stages"]] == [2]
    stage_of = {c["name"]: c.get("stage", 2) for c in doc["components"]}
    assert {stage_of[t["component"]] for t in prop["tanks"]} == {1, 2}
    assert doc["control"]["mode"] == "gravity_turn"
    m0 = Scenario.for_design(DesignParams.from_preset(mergen1.ref), t_end=0.1).run().y[0, 13]
    assert 45e3 < m0 < 50e3                          # 47.6 t lift-off mass (3D designer analysis)


def test_converter_rejects_a_stage_without_engine():
    bad = copy.deepcopy(MERGEN1)
    bad["components"] = [c for c in bad["components"] if c["name"] != "2. kademe motoru"]
    with pytest.raises(ValueError):
        to_physics_design(bad, "bad")


def test_schema_checks_control_mode():
    doc = to_physics_design(MERGEN1, "bad_mode")
    doc["control"]["mode"] = "autopilot"
    with pytest.raises(DesignError):
        register_design(doc)


# --- staging --------------------------------------------------------------------------------------

def test_stage_separation_drops_mass_and_lights_stage_two(mergen1):
    sim = Scenario.for_design(DesignParams.from_preset(mergen1.ref), t_end=200).simulation()
    sim.run_until(200)
    st = [e for e in sim.log if e["kind"] == "staging"]
    assert len(st) == 1
    e = st[0]
    assert e["stage"] == 1 and e["next_stage"] == 2 and e["dm"] < 0
    pr = sim.dyn.vehicle.propulsion
    assert pr.stage == 2
    _, d = sim.dyn.evaluate(sim.t, sim.y)
    assert d["thrust"] == pytest.approx(80e3, rel=0.1)       # stage-2 vacuum engine burning
    assert pr.feed and all(pr.tanks[i].stage == 2 for i in pr.feed)
    ps = sim.monitor("propulsion").summary()
    assert ps["n_stages"] == 2 and ps["stages"][0]["separation_t"] > ps["stages"][0]["burnout_t"]


# --- orbit insertion -------------------------------------------------------------------------------

def test_elements_of_a_circular_orbit():
    r = np.array([R_EARTH + 400e3, 0, 0])
    v = np.array([0, np.sqrt(MU_EARTH / r[0]), 0])
    hp, ha, e, inc, a = elements(r, v)
    assert hp == pytest.approx(400e3, abs=1.0) and ha == pytest.approx(400e3, abs=1.0)
    assert e < 1e-9 and inc == pytest.approx(0.0, abs=1e-6)


def test_mission_reaches_orbit_and_stops(mergen1):
    p = DesignParams.from_preset(mergen1.ref).with_(launch_lat_deg=40.0, target_perigee_km=200, target_apogee_km=400)
    r = Scenario.for_design(p, t_end=900).run()
    assert r.orbit is not None and r.orbit["orbit"] == "orbit"
    assert r.orbit["perigee_km"] > 100
    assert r.ground is None
    assert r.t[-1] < r.orbit["t"] + 31                        # coast cut short after insertion
    assert any(e["kind"] == "cutoff" and e.get("label") == "orbit insertion" for e in r.events)


def hull_of(preset, r):
    """The hull the ground monitor uses for a flight of ``preset`` (geometry length)."""
    return Hull(r.dynamics_history[0][1].vehicle, DesignParams.from_preset(preset).design.section("geometry")["length"])


# --- contact on the whole hull, any attitude (physics/ground.py Hull) -------------------------------

def test_nose_first_fall_stops_when_the_nose_touches():
    """A finless-stable rocket that comes down nose-first stops with its nose on the ground, the
    base (the reference point, where the scene draws the motor end) one hull length up."""
    r = Scenario.for_design(DesignParams.from_preset("high_school_rocket"), t_end=900).run()
    y = r.y[-1]
    up = y[0:3] / np.linalg.norm(y[0:3])
    nose = quat_to_dcm(y[6:10])[:, 0]
    lo, hi, rad = hull_of("high_school_rocket", r).bounds(r.dynamics.vehicle)
    assert nose @ up < -0.9                                     # nose down
    base_alt = np.linalg.norm(y[0:3]) - R_EARTH
    assert base_alt + hi * (nose @ up) - rad * np.sqrt(max(1 - (nose @ up) ** 2, 0)) == pytest.approx(0, abs=1e-3)
    assert base_alt > 0.8 * hi                                  # the body did not go through the ground


@pytest.mark.parametrize("preset", ["university_rocket", "sounding_rocket"])
def test_tipped_over_rocket_never_sinks(preset):
    """Kicked 80° at the launcher it never climbs AIRBORNE_M, yet it still stops on the ground."""
    r = Scenario.for_design(DesignParams.from_preset(preset).with_(pitch_kick_deg=80.0), t_end=300).run()
    hull = hull_of(preset, r)
    low = np.array([hull.lowest(y, r.dynamics.vehicle) for y in r.y])
    assert low.min() > -2.0 - 1e-6 and abs(low[-1]) < 1e-3
    assert r.ground is not None and r.t[-1] < 300


def test_hull_extent_matches_the_geometry():
    for preset in ("university_rocket", "high_school_rocket", "sounding_rocket"):
        p = DesignParams.from_preset(preset)
        veh = Scenario.for_design(p, t_end=1).simulation().dyn.vehicle
        g = p.design.section("geometry")
        lo, hi, rad = Hull(veh).bounds(veh)
        assert lo == 0.0 and hi == pytest.approx(g["length"], rel=0.12)        # from the parts alone
        assert Hull(veh, g["length"]).bounds(veh)[:2] == (0.0, pytest.approx(g["length"]))
        assert rad == pytest.approx(np.sqrt(p.design.section("aero")["ref_area"] / np.pi))


def test_upright_pad_state_is_on_the_ground_and_sideways_uses_the_radius():
    p = DesignParams.from_preset("sounding_rocket")
    sim = Scenario.for_design(p, t_end=1).simulation()
    hull = Hull(sim.dyn.vehicle, p.design.section("geometry")["length"])
    y = sim.y.copy()
    tilt = np.arccos(np.clip(quat_to_dcm(y[6:10])[:, 0] @ (y[0:3] / np.linalg.norm(y[0:3])), -1, 1))
    _, _, rad = hull.bounds(sim.dyn.vehicle)
    assert hull.lowest(y, sim.dyn.vehicle) == pytest.approx(-rad * np.sin(tilt), abs=1e-6)   # base corner
    up = y[0:3] / np.linalg.norm(y[0:3])
    side = np.cross(up, [0.0, 1.0, 0.0]); side /= np.linalg.norm(side)
    from physics.frames import dcm_to_quat
    y[6:10] = dcm_to_quat(np.column_stack([side, np.cross(up, side), up]))   # lying flat
    y[0:3] = up * (R_EARTH + 5.0)
    _, _, rad = hull.bounds(sim.dyn.vehicle)
    assert hull.lowest(y, sim.dyn.vehicle) == pytest.approx(5.0 - rad)
