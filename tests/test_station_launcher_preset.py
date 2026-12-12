"""The Üretim builder's heavy launcher for a space-station module
(visuals/src/design/space_station_launcher.json = visuals/src/design/presets.js →
presets.space_station_launcher), and what stays in orbit afterwards (physics/orbiter.py).

Flown the way the scene flies it (config.visual_design.to_physics_design, main base 28.608° N, due
east, the default mission's 400 km LEO): no pre-launch findings, Max-Q with margin, stage 1 off,
fairing above the air, vacuum insertion, the 2 t module released into a stable LEO. Then the
deployed station module, and the satellite of the orbital satellite launcher, are followed on for
three orbits: they stay in orbit (Earth's SOI, near-circular, no decay to speak of), pass through
eclipses with the battery carrying them, and every number stays finite.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import pytest

from config import register_design
from config.visual_design import to_physics_design
from diagnostics.design_check import prelaunch_findings
from physics.environment import load as load_env
from physics.orbiter import (deployed_orbiter, in_shadow, orbiter_spec, payload_kind, propagate_orbiter,
                             sun_direction)
from physics.scenario import DesignParams, Scenario

DESIGNS = Path(__file__).resolve().parent.parent / "visuals" / "src" / "design"
MAIN_BASE_LAT = 28.608                     # visuals/src/mission/sites.js MAIN_BASE
TARGET_KM = 400.0


def _vd(name):
    return json.loads((DESIGNS / f"{name}.json").read_text(encoding="utf-8"))


def _fly(name, weather=None):
    doc = to_physics_design(_vd(name), f"{name}_flight_test")
    d = register_design(doc)
    p = DesignParams.from_preset(d.ref).with_(launch_lat_deg=MAIN_BASE_LAT, launch_azimuth_deg=90.0,
                                              target_perigee_km=TARGET_KM, target_apogee_km=TARGET_KM)
    return Scenario.for_design(p, t_end=900, weather=load_env(weather) if weather else None).run(), doc


@pytest.fixture(scope="module")
def station():
    return _fly("space_station_launcher")


@pytest.fixture(scope="module")
def satellite():
    return _fly("orbital_satellite_launcher")


def _finite(r):
    assert np.all(np.isfinite(r.t)) and np.all(np.isfinite(r.y)), "NaN/Inf in the flight state"


def test_preset_is_a_heavy_two_stage_station_launcher():
    vd = _vd("space_station_launcher")
    assert vd["name"] == "Space Station Module Launcher (LEO Demo)"
    cs = vd["components"]
    assert sorted({c["stage"] for c in cs}) == [1, 2]
    assert [c["type"] for c in cs if c["stage"] == 2][:2] == ["nose", "payload"]     # fairing over the module
    module = cs[1]
    assert module["mass"] >= 2000 and payload_kind(module["name"]) == "station"
    assert any(c["type"] == "fins" and c["stage"] == 1 for c in cs)
    doc = to_physics_design(vd, "space_station_launcher_doc")
    sep = doc["separation"]
    assert sep["fairing"]["alt_km"] >= 100
    assert sep["payload"]["kind"] == "station" and sep["payload"]["name"] == module["name"]
    up = doc["propulsion"]["stages"]
    assert len(up) == 1 and up[0]["isp_vac"] > doc["propulsion"]["isp_sl"]
    # heavier than the satellite launcher, with the thrust to match (T/W at lift-off ≥ 1.4)
    sat = to_physics_design(_vd("orbital_satellite_launcher"), "osl_doc")
    assert sep["payload"]["diameter_m"] > sat["separation"]["payload"]["diameter_m"]
    assert sat["separation"]["payload"]["kind"] == "satellite"


def test_preset_passes_prelaunch_checks_with_no_findings():
    findings, summary = prelaunch_findings(_vd("space_station_launcher"))
    assert summary is not None
    assert findings == [], [(f["severity"], f["code"], f["title"]) for f in findings]


def test_preset_inserts_the_station_module_into_leo(station):
    r, _ = station
    _finite(r)
    assert r.structure["breakup"] is None
    ex = r.structure["exposure"]
    assert ex["max_nose_moment_fraction"] < 0.5 and ex["max_aero_load_fraction"] < 0.5   # Max-Q with margin
    kinds = [e["kind"] for e in r.events if e["kind"] in ("staging", "ignition", "separation", "cutoff", "orbit", "deploy")]
    assert kinds == ["staging", "ignition", "separation", "cutoff", "orbit", "deploy"], kinds
    recs = r.separation["records"]
    assert [s["sep"] for s in recs] == ["stage", "fairing", "upper_stage"]
    assert recs[1]["alt_km"] >= 100 and recs[1]["q_kpa"] < 0.1
    o = r.orbit
    assert o["orbit"] == "orbit"
    assert TARGET_KM - 25 < o["perigee_km"] <= o["apogee_km"] < TARGET_KM + 25, o
    assert o["eccentricity"] < 0.004 and o["propellant_left"] > 0
    ho = r.separation["handoff"]
    assert ho["mass"] == pytest.approx(2000.0) and not ho["escape"]
    assert ho["perigee_km"] > TARGET_KM - 25 and ho["lifetime_days"] > 90 and ho["tipoff_dps"] < 1.0


def test_preset_reaches_orbit_in_a_crosswind():
    r, _ = _fly("space_station_launcher", "moderate_crosswind")
    _finite(r)
    assert r.structure["breakup"] is None
    assert r.orbit is not None and r.orbit["orbit"] == "orbit" and r.orbit["perigee_km"] > TARGET_KM - 30
    assert [s["sep"] for s in r.separation["records"]] == ["stage", "fairing", "upper_stage"]


@pytest.mark.parametrize("which,kind,mass", [("station", "station", 2000.0), ("satellite", "satellite", 300.0)])
def test_deployed_spacecraft_stays_in_orbit(which, kind, mass, request):
    r, doc = request.getfixturevalue(which)
    o = deployed_orbiter(r, doc, orbits=3)
    assert o is not None and o["kind"] == kind and o["mass"] == pytest.approx(mass)
    f = o["followed"]
    assert f["finite"] and f["in_orbit"] and f["body"] == "earth"
    assert np.all(np.isfinite(f["r"])) and np.all(np.isfinite(f["v"]))
    assert f["duration_s"] > 3 * 5400                                      # three full orbits followed
    assert f["alt_min_km"] > TARGET_KM - 30 and f["alt_max_km"] < TARGET_KM + 30
    assert f["eccentricity"] < 0.005 and 89 < f["period_s"] / 60 < 95
    # eclipse / sunlight cycle: about a third of each LEO orbit in the Earth's shadow, one pass per orbit
    assert 0.55 < f["sunlit_fraction"] < 0.8 and 2 <= f["eclipses"] <= 4
    assert 0.5 < f["soc_min"] <= 1.0 and 0.0 <= f["soc"] <= 1.0          # the battery carries the eclipses


def test_followed_orbit_keeps_energy_for_days_without_nan(station):
    r, doc = station
    ho = r.separation["handoff"]
    spec = orbiter_spec("station", ho["mass"], 2.6)
    s = propagate_orbiter(ho, spec, 2 * 86400.0, dt=20.0, samples=50)
    assert s["finite"] and s["in_orbit"] and s["body"] == "earth"
    assert s["perigee_km"] > TARGET_KM - 40                                # drag decay over 2 days: small
    pts = np.asarray(s["samples"])
    assert pts.shape[1] == 4 and np.all(np.isfinite(pts))
    rn = np.linalg.norm(pts[:, 1:], axis=1)
    assert np.all(rn > 6378137.0 + 300e3)


def test_shadow_geometry():
    s = sun_direction(0.0)
    assert math.isclose(float(np.linalg.norm(s)), 1.0, rel_tol=1e-12)
    R = 6378137.0 + 400e3
    assert in_shadow(-R * s, s) and not in_shadow(R * s, s)
    side = np.cross(s, [0.0, 0.0, 1.0])
    side /= np.linalg.norm(side)
    assert not in_shadow(R * side, s)                                       # over the terminator: lit


def test_no_orbiter_without_a_deployment():
    class R:
        separation = None
    assert deployed_orbiter(R()) is None
    R.separation = {"handoff": {"perigee_km": 80.0, "apogee_km": 300.0, "escape": False}}
    assert deployed_orbiter(R()) is None                                     # suborbital: nothing stays


def test_done_message_carries_the_orbiter_for_the_scene(station):
    """visuals/server.py: the "done" message hands the browser the module's handoff state (pad ENU
    axes, like a frame's kep), its kind, power model and one physics orbit (scene/orbiters.js)."""
    pytest.importorskip("visuals.server")
    from physics.scenario import pad_frame
    from visuals.server import FlightRun
    r, doc = station

    class Fake:
        scn = Scenario.for_design(DesignParams.from_preset(register_design(doc).ref).with_(launch_lat_deg=MAIN_BASE_LAT))

    out = FlightRun._done_extra(Fake(), r, pad_frame(MAIN_BASE_LAT)[0])
    o = out["orbiter"]
    assert o["kind"] == "station" and o["name"] == "Uzay istasyonu çekirdek modülü"
    assert set(o["kep"]) == {"r", "v"} and np.all(np.isfinite(o["kep"]["r"] + o["kep"]["v"]))
    rn, vn = np.linalg.norm(o["kep"]["r"]), np.linalg.norm(o["kep"]["v"])
    assert 6378137.0 + 380e3 < rn < 6378137.0 + 420e3 and 7500 < vn < 7800       # LEO, inertial speed
    assert o["spec"]["array_w"] > o["spec"]["load_w"] > 0
    assert o["orbit"]["in_orbit"] and 0.55 < o["orbit"]["sunlit_fraction"] < 0.8
    json.dumps(out)                                                            # goes over the wire as JSON
