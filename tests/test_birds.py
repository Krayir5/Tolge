"""Player-triggered bird strike (physics/birds.py): zones, diagnosis, severity, server summary."""
import numpy as np
import pytest

from physics.birds import CRIT_KJ, ZONES, core_part, resolve_zone, zone_point
from physics.scenario import BirdStrike, DesignParams, Scenario, event_from_dict
from ui.server import event_summary

DESIGN = DesignParams().design


def _bird(zone, t=8.0, t_end=9.0, **kw):
    r = Scenario.for_design(DesignParams(), (BirdStrike(t, "fin_py", zone=zone, **kw),), t_end=t_end).run()
    hits = [e for e in r.events if e.get("label") == "bird strike"]
    assert len(hits) == 1
    return r, hits[0]


def test_zones_resolve_to_the_right_part_and_point():
    assert resolve_zone(DESIGN, "", "fin_pz") == ("fin", "fin_pz")          # legacy: fin part → fin
    assert resolve_zone(DESIGN, "", "core") == ("nose", "core")             # legacy: else the nose tip
    for z in ("nose", "body", "engine"):
        assert resolve_zone(DESIGN, z, "fin_py") == (z, core_part(DESIGN))
        assert resolve_zone(DESIGN, z, "") == (z, "core")
    assert resolve_zone(DESIGN, "fin", "core")[1] in DESIGN.names("fin")
    with pytest.raises(ValueError):
        resolve_zone(DESIGN, "wing", "core")
    xs = {z: zone_point(DESIGN, z, resolve_zone(DESIGN, z, "fin_py")[1])[0][0] for z in ZONES}
    assert xs["nose"] > xs["body"] > xs["fin"] and xs["nose"] > xs["engine"]   # nose ahead, engine aft


def test_legacy_bird_strike_is_unchanged():
    """No zone: same contact point, normal and impulse as before the zones existed."""
    ev = BirdStrike(8.0, "fin_py").to_sim(DESIGN)
    c = DESIGN.component("fin_py")
    assert np.allclose(ev.point_B, np.array(c["position"]) + [0.5 * c["fin"]["chord"], 0, 0])
    assert np.allclose(ev.normal_B, [1, 0, 0]) and ev.zone == "fin" and ev.label == "bird strike"
    nose = BirdStrike(8.0, "core").to_sim(DESIGN)
    assert np.allclose(nose.point_B, [DESIGN.section("geometry")["nose_x"], 0, 0])


def test_fin_hit_tears_the_fin_and_is_critical():
    r, e = _bird("fin")
    assert e["zone"] == "fin" and e["fracture"].fractured and e["severity"] == "CRIT"
    assert any(x["kind"] == "detach" and x["part"] == "fin_py" for x in r.events)
    assert "joint failed" in e["cause"]


@pytest.mark.parametrize("zone", ["nose", "body", "engine"])
def test_core_hits_kick_the_vehicle_and_report_a_diagnosis(zone):
    r, e = _bird(zone)
    assert e["part"] == "core" and not e["fracture"].fractured                  # the core holds
    assert e["zone"] == zone and e["energy_kJ"] == pytest.approx(0.5 * 1.8 * e["rel_speed"] ** 2 / 1e3)
    assert 100 < e["alt_m"] < 3000 and e["rel_speed"] > 30
    assert e["severity"] == ("CRIT" if e["energy_kJ"] >= CRIT_KJ else "WARN")
    assert f"on the {zone}" in e["cause"] and np.all(np.isfinite(r.y))
    assert np.linalg.norm(e["result"].impulse) > 0


def test_severity_follows_the_energy():
    _, slow = _bird("nose", t=4.0, t_end=5.0)
    _, heavy = _bird("nose", mass=20.0)
    assert slow["severity"] == "WARN" and slow["energy_kJ"] < CRIT_KJ
    assert heavy["severity"] == "CRIT" and heavy["energy_kJ"] >= CRIT_KJ


def test_trigger_payload_and_event_summary_carry_the_zone():
    ev = event_from_dict({"type": "bird", "part": "", "zone": "engine", "t": 0.0})
    assert isinstance(ev, BirdStrike) and ev.zone == "engine"
    _, e = _bird("body")
    s = event_summary(e)
    for k in ("zone", "alt_m", "rel_speed", "energy_kJ", "bird_mass", "severity", "cause"):
        assert k in s
    assert s["zone"] == "body" and s["fractured"] is False


def test_no_bird_without_the_player():
    r = Scenario.for_design(DesignParams(), (), t_end=12.0).run()
    assert not any(e.get("label") == "bird strike" for e in r.events)
