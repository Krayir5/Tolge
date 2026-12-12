"""Pre-launch design checks (diagnostics.design_check), the UI check endpoint, and post-flight findings."""
import copy
import json
import threading
import urllib.request
from types import SimpleNamespace

import pytest

from diagnostics.design_check import flight_findings, prelaunch_findings, static_margin
from physics.scenario import DesignParams, Scenario
from tests.test_ground_staging import MERGEN1

KEYS = {"code", "severity", "title", "message", "components", "params", "fix", "source"}


def _variant(**by_type):
    v = copy.deepcopy(MERGEN1)
    for c in v["components"]:
        for t, upd in by_type.items():
            if c["type"] == t:
                upd(c)
    return v


def _codes(vd):
    f, _ = prelaunch_findings(vd)
    assert all(KEYS <= set(x) and x["severity"] in ("critical", "warning") and x["fix"] for x in f)
    return {x["code"]: x for x in f}


def test_reference_rocket_flies_with_a_tvc_warning_only():
    f = _codes(MERGEN1)
    assert set(f) == {"static_margin"}
    sm = f["static_margin"]
    assert sm["severity"] == "warning" and "itki vektör" in sm["title"]
    assert sm["params"]["control_kNm"] > sm["params"]["destabilizing_kNm"]
    assert "Kanatçıklar" in sm["components"]


def test_oversized_thin_nose_cone_fails_bending_and_stability():
    vd = copy.deepcopy(MERGEN1)
    vd["components"][0].update(diameter=3.0, length=4.0, wall=0.5)
    f = _codes(vd)
    assert f["nose_bending"]["severity"] == "critical"
    assert f["nose_bending"]["components"] == ["Burun konisi"]
    assert f["nose_bending"]["params"]["bending_kNm"] > f["nose_bending"]["params"]["allowable_kNm"]
    assert "mm" in f["nose_bending"]["fix"]
    assert f["oversized_nose"]["severity"] == "warning"
    assert f["static_margin"]["severity"] == "critical"          # CP ahead of CG beyond the TVC authority
    # the suggested wall fixes the bending finding
    need = float(f["nose_bending"]["fix"].split("≥ ")[1].split(" mm")[0])
    vd["components"][0]["wall"] = need + 0.05
    assert "nose_bending" not in _codes(vd)


def test_thrust_to_weight_and_tank_pressure():
    weak = _variant(engine=lambda c: c.update(thrust=c["thrust"] * 0.3) if c["stage"] == 1 else None)
    f = _codes(weak)
    assert f["thrust_to_weight"]["severity"] == "critical" and f["thrust_to_weight"]["params"]["thrust_to_weight"] < 1
    thin = _variant(tank=lambda c: c.update(wall=0.5))
    tanks = [x for x in prelaunch_findings(thin)[0] if x["code"] == "tank_pressure"]
    assert {x["severity"] for x in tanks} == {"critical", "warning"}
    assert all(len(x["components"]) == 1 for x in tanks)


def test_unconvertible_design_is_critical_with_a_fix():
    vd = copy.deepcopy(MERGEN1)
    vd["components"] = [c for c in vd["components"] if not (c["type"] == "engine" and c["stage"] == 2)]
    f = _codes(vd)
    assert f["design_invalid"]["severity"] == "critical" and "motor" in f["design_invalid"]["fix"]


def test_bigger_fins_move_the_cp_aft():
    def margin(vd):
        _, d = prelaunch_findings(vd)
        sim = Scenario.for_design(DesignParams.from_preset(d["name"]), t_end=1).simulation()
        return static_margin(sim.dyn, sim.y)["calibers"]
    big = _variant(fins=lambda c: c.update(span=c["span"] * 3, root=c["root"] * 2))
    assert margin(big) > margin(MERGEN1)


def test_checks_are_fast():
    import time
    prelaunch_findings(MERGEN1)
    t0 = time.perf_counter()
    for _ in range(5):
        prelaunch_findings(MERGEN1)
    assert (time.perf_counter() - t0) / 5 < 0.25


def test_check_endpoint(tmp_path):
    from ui.server import make_server
    srv = make_server(port=0)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    try:
        url = f"http://127.0.0.1:{srv.server_address[1]}/api/designs/visual/check"

        def post(vd):
            req = urllib.request.Request(url, json.dumps({"design": vd}).encode(), {"Content-Type": "application/json"})
            with urllib.request.urlopen(req, timeout=20) as r:
                return json.loads(r.read())
        ok = post(MERGEN1)
        assert ok["ok"] and not ok["blocked"] and ok["design"]["name"].startswith("visual_")
        bad = copy.deepcopy(MERGEN1)
        bad["components"][0].update(diameter=3.0, wall=0.5)
        r = post(bad)
        assert r["blocked"] and any(f["code"] == "nose_bending" for f in r["findings"])
    finally:
        srv.shutdown()


# --- post-flight ---------------------------------------------------------------------------------

def test_thermal_limit_from_peak_heating():
    atm = SimpleNamespace(peak=lambda key: ("mesosphere", 400.0))            # 400 kW/m² → ≈ 1700 K
    rep = SimpleNamespace(atmosphere=atm, events=[], anomaly=False, root_cause={})
    f = flight_findings(rep, None, vd=MERGEN1)
    th = [x for x in f if x["code"] == "thermal_limit"]
    assert th and th[0]["severity"] == "warning" and th[0]["components"] == ["Burun konisi"]
    assert th[0]["params"]["wall_K"] > th[0]["params"]["limit_K"] and th[0]["source"] == "flight"
    cool = SimpleNamespace(atmosphere=SimpleNamespace(peak=lambda key: ("mesosphere", 0.5)), events=[],
                           anomaly=False, root_cause={})
    assert not flight_findings(cool, None, vd=MERGEN1)


@pytest.fixture(scope="module")
def flown():
    from config import register_design
    from config.visual_design import to_physics_design
    from diagnostics import diagnose
    d = register_design(to_physics_design(MERGEN1, "test_dc_m1"))
    p = DesignParams.from_preset(d.ref).with_(launch_lat_deg=40.0, target_perigee_km=200, target_apogee_km=400)
    scn = Scenario.for_design(p, t_end=900)
    r = scn.run()
    return r, diagnose(r, r, scn, parametric=False)


def test_flight_findings_on_a_real_flight(flown):
    r, rep = flown
    f = flight_findings(rep, r, vd=MERGEN1)
    assert all(KEYS <= set(x) and x["source"] == "flight" for x in f)
    assert not [x for x in f if x["code"] in ("structural_failure", "aero_overload", "crew_limit")]
    # the deployed satellite's thermal / power verification at the reached orbit feeds the list
    assert {x["code"] for x in f} <= {"power_limit", "thermal_limit", "missed_insertion", "short_lived_orbit"}
    assert all(not x["title"].isascii() or x["code"] == "thermal_limit" for x in f)   # Turkish titles


# --- the scene draws the flown physics design (config/visual_design.to_visual_design) ----------

VIS_MATERIALS = {"al2219", "al2195", "ti64", "ss304l", "cfrp", "gfrp", "inconel718"}
VIS_PROPELLANTS = {"lox-rp1", "lox-ch4", "lox-lh2", "n2o4-udmh", "apcp"}


@pytest.mark.parametrize("preset", ["university_rocket", "high_school_rocket", "sounding_rocket",
                                    "liquid_sounding_rocket", "crewed_hop", "university_rocket_apcp"])
def test_physics_presets_get_their_own_scene_model(preset):
    from ui.server import config
    cfg = config(preset)
    v = cfg["visual"]
    comps = v["components"]
    assert comps[0]["type"] == "nose" and comps[-1]["type"] == "engine"
    stack = sum(c["length"] for c in comps if c["type"] != "fins")
    assert stack == pytest.approx(cfg["geometry"]["length"], rel=1e-3)          # same length as the physics
    assert all(c["diameter"] == pytest.approx(2 * cfg["geometry"]["radius"]) for c in comps if c["type"] in ("nose", "body", "tank"))
    for c in comps:                                   # what visuals/src/design/analysis.js validates
        assert c["material"] in VIS_MATERIALS and isinstance(c["stage"], int) and c["stage"] >= 1
        if c["type"] == "fins":
            assert c["count"] > 0 and c["root"] > 0 and c["span"] > 0 and c["thickness"] > 0 and c["tip"] >= 0
            continue
        assert c["length"] > 0 and c["diameter"] > 0
        if c["type"] == "engine":
            assert c["mass"] > 0 and c["thrust"] > 0 and c["isp"] > 0
        else:
            assert 0 < c["wall"] / 1000 < c["diameter"] / 2
        if c["type"] == "tank":
            assert c["propellant"] in VIS_PROPELLANTS and 0 <= c["fill"] <= 100 and c["pressureBar"] >= 0
    assert v["massKg"] > 0 and v["lengthM"] == cfg["geometry"]["length"]
    assert any(c["type"] == "tank" for c in comps)


def test_satellite_and_station_have_no_rocket_model():
    from config import load_design
    from config.visual_design import to_visual_design
    assert to_visual_design(load_design("hst_satellite")) is None
