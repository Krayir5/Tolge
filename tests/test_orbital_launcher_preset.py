"""The Üretim builder's ready-made orbital launcher (visuals/src/design/orbital_satellite_launcher.json,
the same document as visuals/src/design/presets.js → presets.orbital_satellite_launcher).

Flown the way the scene flies it: the drawn rocket goes through config.visual_design.to_physics_design
(what the server's /api/design/visual does on "Fırlat"), stands on the main base (28.608° N) and
launches due east at the default mission's 400 km LEO target with a 900 s horizon. It has to pass
the pre-launch checks with no findings, then climb through Max-Q, drop stage 1, shed the fairing
above the air, insert with the vacuum upper stage and release the satellite: no NaN/Inf, no
structural breakup, calm air and a crosswind.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest

from config import register_design
from config.visual_design import to_physics_design
from diagnostics.design_check import prelaunch_findings
from physics.environment import load as load_env
from physics.scenario import DesignParams, Scenario

PRESET = Path(__file__).resolve().parent.parent / "visuals" / "src" / "design" / "orbital_satellite_launcher.json"
MAIN_BASE_LAT = 28.608                     # visuals/src/mission/sites.js MAIN_BASE
TARGET_KM = (400.0, 400.0)                 # the default mission's LEO


def _design():
    return json.loads(PRESET.read_text(encoding="utf-8"))


def _fly(weather=None):
    d = register_design(to_physics_design(_design(), "orbital_satellite_launcher_test"))
    p = DesignParams.from_preset(d.ref).with_(launch_lat_deg=MAIN_BASE_LAT, launch_azimuth_deg=90.0,
                                              target_perigee_km=TARGET_KM[0], target_apogee_km=TARGET_KM[1])
    return Scenario.for_design(p, t_end=900, weather=load_env(weather) if weather else None).run()


@pytest.fixture(scope="module")
def calm():
    return _fly()


def _finite(r):
    assert np.all(np.isfinite(r.t)) and np.all(np.isfinite(r.y)), "NaN/Inf in the flight state"


def test_preset_is_a_two_stage_satellite_launcher():
    vd = _design()
    assert vd["name"] == "Orbital Satellite Launcher (LEO Demo)"
    cs = vd["components"]
    assert sorted({c["stage"] for c in cs}) == [1, 2]
    assert [c["type"] for c in cs if c["stage"] == 2][:2] == ["nose", "payload"]      # fairing over the satellite
    assert any(c["type"] == "fins" and c["stage"] == 1 for c in cs)                 # booster fins
    doc = to_physics_design(vd, "orbital_satellite_launcher_doc")
    sep = doc["separation"]
    assert "fairing" in sep and sep["fairing"]["alt_km"] >= 100                      # jettisoned above the air
    assert "payload" in sep                                                         # the satellite is deployed
    up = doc["propulsion"]["stages"]
    assert len(up) == 1 and up[0]["isp_vac"] > doc["propulsion"]["isp_sl"]          # vacuum-optimised stage 2


def test_preset_passes_prelaunch_checks_with_no_findings():
    findings, summary = prelaunch_findings(_design())
    assert summary is not None
    assert findings == [], [(f["severity"], f["code"], f["title"]) for f in findings]   # stable, no warnings


def test_preset_reaches_orbit_and_deploys_the_satellite(calm):
    r = calm
    _finite(r)
    assert r.structure["breakup"] is None
    ex = r.structure["exposure"]
    assert ex["max_nose_moment_fraction"] < 0.5 and ex["max_aero_load_fraction"] < 0.5   # Max-Q with margin
    kinds = [e["kind"] for e in r.events if e["kind"] in ("staging", "ignition", "separation", "cutoff", "orbit", "deploy")]
    assert kinds == ["staging", "ignition", "separation", "cutoff", "orbit", "deploy"], kinds
    recs = r.separation["records"]
    assert [s["sep"] for s in recs] == ["stage", "fairing", "upper_stage"]
    assert recs[1]["alt_km"] >= 100 and recs[1]["q_kpa"] < 0.1                       # fairing off above the air
    o = r.orbit
    assert o["orbit"] == "orbit"
    assert TARGET_KM[0] - 25 < o["perigee_km"] <= o["apogee_km"] < TARGET_KM[1] + 25, o            # near-circular LEO
    assert o["eccentricity"] < 0.004 and o["propellant_left"] > 0
    ho = r.separation["handoff"]
    assert ho["mass"] == pytest.approx(300.0) and not ho["escape"]
    assert ho["perigee_km"] > TARGET_KM[0] - 25 and ho["lifetime_days"] > 30 and ho["tipoff_dps"] < 1.0


def test_preset_flies_to_orbit_in_a_crosswind():
    r = _fly("moderate_crosswind")
    _finite(r)
    assert r.structure["breakup"] is None
    assert r.orbit is not None and r.orbit["orbit"] == "orbit" and r.orbit["perigee_km"] > TARGET_KM[0] - 30
    assert [s["sep"] for s in r.separation["records"]] == ["stage", "fairing", "upper_stage"]
