"""Integration and regression pass over edge cases (physics/, diagnostics/, config/).

Each test drives the full chain (design → physics → diagnostics) and requires a clean end:
finite states, a clear finding or DesignError, and no crash. Crew G / dose / impact /
collision, the separation and HST verification sequence and the five atmosphere layers have
their own detailed suites (test_crew.py, test_separation.py, test_satellite.py,
test_atmosphere_layers.py); here they are exercised together, under weather and at the limits.
"""
import copy
import json
import math
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from config import DesignError, load_design, register_design
from config.visual_design import to_physics_design
from diagnostics.design_check import flight_findings, prelaunch_findings
from physics import atmosphere
from physics.environment import load as load_env
from physics.ground import Hull
from physics.scenario import DesignParams, Scenario
from tests.test_ground_staging import MERGEN1

DESIGNS = Path(__file__).resolve().parents[1] / "designs"

# a 100 m nose cone on a 5 m motor: statically hopeless and structurally overloaded
LONG_NOSE = {"name": "Uzun burun", "components": [
    {"type": "nose", "name": "Burun", "stage": 1, "length": 100, "diameter": 0.5, "wall": 2, "material": "cfrp"},
    {"type": "tank", "name": "Tank", "stage": 1, "length": 5, "diameter": 0.5, "wall": 4, "material": "al2219",
     "propellant": "apcp", "fill": 90, "pressureBar": 60},
    {"type": "engine", "name": "Motor", "stage": 1, "length": 0.5, "diameter": 0.4, "mass": 15, "material": "ss304l",
     "thrust": 30, "isp": 240},
    {"type": "fins", "name": "Kanat", "stage": 1, "count": 4, "root": 0.5, "tip": 0.2, "span": 0.3, "thickness": 5,
     "material": "al2219"}]}


def _finite(r):
    assert np.isfinite(r.y).all() and np.isfinite(r.t).all()


def _report():
    return SimpleNamespace(atmosphere=None, events=[], anomaly=False, root_cause={}, crew=None, separation=None)


# --- 1. negative static margin, extreme nose: instability and breakup ----------------------------

@pytest.fixture(scope="module")
def long_nose():
    f, d = prelaunch_findings(LONG_NOSE)
    return {x["code"]: x for x in f}, d["name"]


def test_extreme_nose_is_blocked_before_launch(long_nose):
    f, name = long_nose
    sm, nb = f["static_margin"], f["nose_bending"]
    assert sm["severity"] == "critical" and sm["params"]["static_margin_cal"] < -40
    assert sm["params"]["destabilizing_kNm"] > sm["params"]["control_kNm"]       # TVC cannot hold it
    assert nb["severity"] == "critical" and nb["params"]["bending_kNm"] > nb["params"]["allowable_kNm"]
    geo = load_design(name).section("geometry")
    assert geo["nose_length"] == 100 and geo["nose_moment_max"] > 0                # handed to the physics


def test_tvc_authority_uses_the_nozzle_arm_not_half_the_length():
    """Regression: the converted control torque was 5 % thrust × L/2, ~7× too much on a long nose."""
    doc = to_physics_design(LONG_NOSE, "tvc_arm")
    arm = abs(doc["engine"]["nozzle"][0])
    assert doc["params"]["control_torque_max"] == pytest.approx(0.05 * doc["engine"]["thrust"] * arm, rel=1e-6)
    assert arm < 0.2 * doc["geometry"]["length"]


@pytest.mark.parametrize("weather", ["moderate_crosswind", "storm_gusts"])
def test_extreme_nose_tumbles_and_breaks_up_in_wind(long_nose, weather):
    _, name = long_nose
    r = Scenario.for_design(DesignParams.from_preset(name), t_end=120, weather=load_env(weather)).run()
    _finite(r)
    br = r.structure["breakup"]
    assert br is not None and br["cause"] == "nose_bending" and br["moment_Nm"] > br["allowable_Nm"]
    assert r.t[-1] == pytest.approx(br["t"]) and r.t[-1] < 60                     # the flight ends there
    assert r.structure["exposure"]["max_alpha_deg"] > 10                          # it departed from trim first
    f = flight_findings(_report(), r, vd=LONG_NOSE)
    nb = next(x for x in f if x["code"] == "nose_breakup")
    assert nb["severity"] == "critical" and nb["components"] == ["Burun"] and nb["fix"]


def test_unstable_rocket_in_calm_air_is_held_at_trim_and_stays_finite(long_nose):
    """Without any disturbance the unstable rocket sits at its (unstable) trim: no breakup, no NaN."""
    _, name = long_nose
    r = Scenario.for_design(DesignParams.from_preset(name), t_end=30).run()
    _finite(r)
    assert r.structure["breakup"] is None and r.structure["exposure"]["max_nose_moment_fraction"] < 1


def test_calm_air_aero_overload_tears_fins_off():
    """Regression: fin overload was only checked with weather on; calm air never broke a fin."""
    p = DesignParams.from_preset("university_rocket").with_(fin_strength=0.5)      # calm-air fin loads peak near 1 N
    r = Scenario.for_design(p, t_end=30).run()
    _finite(r)
    over = [e for e in r.events if e["kind"] == "aero_overload"]
    det = [e for e in r.events if e["kind"] == "detach" and e.get("cause") == "aero_overload"]
    assert over and len(det) == len(over) and over[0]["load_N"] > over[0]["joint_strength_N"]
    assert len(r.dynamics.vehicle.surfaces) == 4 - len(det)
    assert {x["code"] for x in flight_findings(_report(), r)} >= {"aero_overload"}
    strong = Scenario.for_design(DesignParams.from_preset("university_rocket"), t_end=30).run()
    assert not [e for e in strong.events if e["kind"] == "aero_overload"]
    assert 0 < strong.structure["exposure"]["max_aero_load_fraction"] < 1


# --- 2. crew lethality and impact, end to end ----------------------------------------------------

@pytest.mark.parametrize("kw,cause", [({"thrust_scale": 6.0}, "g_peak"),              # ≈ 12.5 g on the seats
                                      ({"chute_area_scale": 0.05}, "ground_impact")])
def test_crew_lethal_flights_end_cleanly(kw, cause):
    p = DesignParams.from_preset("crewed_hop").with_(**kw)
    r = Scenario.for_design(p).run()
    _finite(r)
    fatal = [e for e in r.events if e["kind"] == "crew" and e["severity"] == "fatal"]
    assert fatal and cause in {e["cause"] for e in fatal} and not r.crew["survived"]
    hull = Hull(r.dynamics_history[0][1].vehicle, p.design.section("geometry")["length"])
    _, _, rad = hull.bounds(r.dynamics.vehicle)
    corner = rad * math.sin(math.radians(p.pitch_kick_deg)) + 1e-3      # tilted base corner on the pad
    low = [hull.lowest(y, r.dynamics.vehicle) for y in r.y]
    assert min(low) > -corner and abs(low[-1]) < 1e-3 or r.ground is None


# --- 3. separation into orbit through the layers, in wind ----------------------------------------

@pytest.fixture(scope="module")
def orbit_in_wind():
    from config import register_design
    from diagnostics import diagnose
    from physics.telemetry import sample_states, series
    d = register_design(to_physics_design(MERGEN1, "integration_m1"))
    p = DesignParams.from_preset(d.ref).with_(launch_lat_deg=28.5, target_perigee_km=300, target_apogee_km=400)
    scn = Scenario.for_design(p, t_end=900, weather=load_env("moderate_crosswind"))
    r = scn.run()
    ts = np.arange(0.0, r.t[-1], 2.0)
    return r, diagnose(r, r, scn, parametric=False), series(ts, sample_states(r, ts), r.dynamics_at)


def test_orbit_flight_in_wind_separates_deploys_and_verifies(orbit_in_wind):
    r, rep, tel = orbit_in_wind
    _finite(r)
    assert r.orbit is not None and r.orbit["perigee_km"] > 250                    # regression: it broke up in wind
    assert [s["sep"] for s in r.separation["records"]] == ["stage", "fairing", "upper_stage"]
    ho = r.separation["handoff"]
    assert ho is not None and ho["lifetime_days"] > 1 and np.isfinite(ho["perigee_km"])
    assert r.structure["breakup"] is None and r.structure["exposure"]["max_nose_moment_fraction"] < 0.5
    from physics.separation import handoff_verification                         # HST-style test campaign
    v = handoff_verification(ho)
    assert v.checks and all(np.isfinite(c.value) for c in v.checks if isinstance(c.value, (int, float)))


def test_orbit_flight_crosses_the_layers_without_spikes(orbit_in_wind):
    _, rep, tel = orbit_in_wind
    layers = np.asarray(tel["layer"])
    assert {0, 1, 2, 3} <= set(layers.tolist())                                   # tropo → thermosphere
    assert np.all(np.diff(layers[: int(np.argmax(layers == 3)) + 1]) >= 0)         # in order on the way up
    for k in ("rho", "T_air", "mach", "heat_flux", "drag_accel"):
        v = np.asarray(tel[k], float)
        assert np.isfinite(v).all(), k
    assert list(rep.atmosphere.layers)[:4] == list(atmosphere.LAYERS[:4])
    assert rep.atmosphere.layers["troposphere"]["max_q_kpa"] > 0


# --- 4. every design file in designs/ ------------------------------------------------------------

def _files():
    return sorted(p for p in DESIGNS.rglob("*") if p.suffix in (".json", ".yaml") and not p.name.startswith("_"))


@pytest.mark.parametrize("path", _files(), ids=lambda p: str(p.relative_to(DESIGNS)))
def test_every_design_file_is_valid_and_runs_finite(path):
    from config.loader import read_file
    doc = read_file(path)
    kind = doc.get("kind")
    if kind in ("weather", "space_weather"):
        w = load_env(str(path), kind)
        if kind == "weather":
            for h in (0.0, 500.0, 5e3, 11e3, 30e3, 60e3, 90e3, 200e3, 600e3, 1.5e6):
                assert np.isfinite(w.properties(h)).all() and np.isfinite(w.wind_enu(h)).all()
        else:
            assert w.f107 > 0 and w.ap >= 0 and np.isfinite(w.t_inf)
        return
    d = load_design(str(path))
    if d.kind != "rocket":
        assert d.components() and np.isfinite(d.summary()["fixed_mass_kg"])
        return
    r = Scenario.for_design(DesignParams.from_preset(str(path)), t_end=5).run()
    _finite(r)
    assert r.y[-1, 13] > 0


# --- 5. invalid inputs fail cleanly --------------------------------------------------------------

@pytest.mark.parametrize("kw,msg", [
    ({"thrust_scale": float("nan")}, "thrust_scale: must be finite"),
    ({"pitch_kick_deg": float("inf")}, "pitch_kick_deg: must be finite"),
    ({"thrust_scale": -1.0}, "thrust_scale: must be ≥ 0"),
    ({"fin_strength": 0.0}, "fin_strength: must be > 0"),
    ({"launch_lat_deg": 95.0}, "launch_lat_deg: must be ≥ -90 and ≤ 90"),
    ({"atm_density_scale": -0.2}, "atm_density_scale: must be ≥ 0"),
    ({"fairing_asymmetry": 1.5}, "fairing_asymmetry: must be ≥ 0 and ≤ 1"),
])
def test_bad_parameters_are_rejected_with_the_field_named(kw, msg):
    with pytest.raises(DesignError) as e:
        DesignParams.from_preset("university_rocket").with_(**kw)
    assert msg in str(e.value) and e.value.problems


def test_bad_parameters_over_http_are_a_400():
    import threading
    import urllib.error
    import urllib.request
    from ui.server import make_server
    srv = make_server(port=0)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    try:
        body = json.dumps({"design": "university_rocket", "params": {"thrust_scale": -2}}).encode()
        req = urllib.request.Request(f"http://127.0.0.1:{srv.server_address[1]}/api/runs", body,
                                     {"Content-Type": "application/json"})
        with pytest.raises(urllib.error.HTTPError) as e:
            urllib.request.urlopen(req, timeout=10)
        assert e.value.code == 400 and "thrust_scale" in json.loads(e.value.read())["error"]
    finally:
        srv.shutdown()


@pytest.mark.parametrize("mutate,msg", [
    (lambda v: v["components"][0].__setitem__("length", float("nan")), "length must be a finite positive number"),
    (lambda v: v["components"][1].__setitem__("diameter", float("inf")), "Faydalı yük: diameter must be a finite"),
    (lambda v: v["components"][3].__setitem__("thrust", -80), "thrust must be a finite positive number"),
    (lambda v: v["components"][0].__setitem__("wall", "kalın"), "wall must be a finite positive number"),
    (lambda v: v["components"][2].__setitem__("fill", 400), "fill must be 0–100 %"),
    (lambda v: v["components"][0].__setitem__("wall", 900), "wall (900 mm) must be thinner than the radius"),
    (lambda v: v.__setitem__("components", []), "design has no components"),
])
def test_bad_scene_designs_are_critical_findings_not_crashes(mutate, msg):
    v = copy.deepcopy(MERGEN1)
    mutate(v)
    f, _ = prelaunch_findings(v)
    assert [x["code"] for x in f] and all(x["code"] == "design_invalid" and x["severity"] == "critical" for x in f)
    assert any(msg in x["message"] for x in f), [x["message"] for x in f]


# --- 6. low-end performance ----------------------------------------------------------------------

def test_low_end_budget():
    """Reference budgets with a wide margin for slow machines: a full sounding-rocket flight and the
    pre-launch design check (run on every designer edit) stay well inside the 30 s kill rule."""
    t0 = time.perf_counter()
    r = Scenario.for_design(DesignParams.from_preset("sounding_rocket")).run()
    flight = time.perf_counter() - t0
    _finite(r)
    prelaunch_findings(MERGEN1)
    t0 = time.perf_counter()
    prelaunch_findings(copy.deepcopy(MERGEN1))
    check = time.perf_counter() - t0
    t0 = time.perf_counter()
    for h in np.linspace(0, 1.2e6, 2000):
        atmosphere.properties(h)
    atm = (time.perf_counter() - t0) / 2000
    assert flight < 10.0 and check < 0.5 and atm < 50e-6, (flight, check, atm)
    assert math.isfinite(flight)


@pytest.mark.parametrize("name,kw", [("high_school_rocket", {"fin_strength": 0.3}), ("crewed_hop", {"chute_area_scale": 0.05})])
def test_failure_reports_are_strict_json(name, kw):
    """Fault reports serialise with allow_nan=False: no NaN or Infinity anywhere."""
    from diagnostics import diagnose
    nom = DesignParams.from_preset(name)
    scn = Scenario.for_design(nom.with_(**kw))
    rep = diagnose(scn.run(), Scenario.for_design(nom).run(), scn, parametric=False)
    json.dumps(rep.to_dict(), allow_nan=False, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
    assert rep.anomaly


@pytest.mark.parametrize("lat", [28.608, 5.236])          # Kennedy, Kourou
def test_orbital_rocket_without_target_escapes_cleanly(lat):
    """Regression: with no target orbit Mergen-1's upper stage burns out on an escape trajectory.
    That handoff had perigee = apogee = inf → ZeroDivisionError in the lifetime estimate, and the
    600 s flight at the ascent step overran the live run's 30 s wall budget."""
    d = register_design(to_physics_design(MERGEN1, "integration_m1_escape"))
    scn = Scenario.for_design(DesignParams.from_dict({"preset": d.ref, "launch_lat_deg": lat, "launch_azimuth_deg": 90}),
                              t_end=600, weather="calm")
    t0 = time.perf_counter()
    r = scn.run()
    wall = time.perf_counter() - t0
    ho = r.separation["handoff"]
    assert ho["escape"] and ho["eccentricity"] > 1
    assert 120 < ho["perigee_km"] < 1000 and "lifetime_days" not in ho       # real closest approach, no decay
    assert r.t[-1] <= ho["t"] + 31                                           # ends 30 s after the release
    assert wall < 25
    from diagnostics.design_check import flight_findings
    assert "payload_escape" in [f["code"] for f in flight_findings(None, r, scn.params.design, MERGEN1)]
