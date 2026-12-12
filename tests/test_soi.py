"""Patched conics / sphere of influence (physics/soi.py) and its wiring into the flight model."""
import copy

import numpy as np
import pytest

from config import DesignError, load_design, register_design
from diagnostics.soi import SoiReport, diagnose_soi
from physics import soi
from physics.constants import MU_EARTH, R_EARTH
from physics.gravity import accel_gravity, orbit_rhs
from physics.integrators import integrate
from physics.scenario import DesignParams, Scenario, gravity_model, make_dynamics


def test_soi_radii_match_the_laplace_values():
    assert soi.soi_radius(10.0, 1.0, 1.0) == pytest.approx(10.0)
    assert soi.SOI["earth"] / 1e3 == pytest.approx(924_600, rel=0.01)
    assert soi.SOI["moon"] / 1e3 == pytest.approx(66_100, rel=0.01)
    assert soi.SOI["mars"] / 1e3 == pytest.approx(577_000, rel=0.02)
    assert soi.SOI["venus"] / 1e3 == pytest.approx(616_000, rel=0.02)
    # the Moon's SOI stays far beyond the fast path: Earth-bound flights never look up an ephemeris
    assert soi.BODIES["moon"]["a"] - soi.SOI["moon"] > soi.FAST_R


def test_near_earth_is_exactly_the_old_two_body_j2_model():
    r = np.array([R_EARTH + 400e3, 1e5, 2e5])
    assert np.array_equal(soi.accel_patched(r, 123.0), accel_gravity(r, True))
    rb = np.tile(r, (4, 1)) * np.linspace(1, 20, 4)[:, None]
    assert np.array_equal(soi.accel_patched(rb, 5.0), accel_gravity(rb, True))
    assert soi.dominant_body(r) == "earth"


def test_third_body_perturbation_is_small_near_earth_and_moon_ward():
    r = np.array([R_EARTH + 500e3, 0.0, 0.0])
    a0, a1 = accel_gravity(r), soi.accel_patched(r, 0.0, third_body=True)
    ratio = np.linalg.norm(a1 - a0) / np.linalg.norm(a0)
    assert 1e-9 < ratio < 1e-5                      # lunisolar tide in LEO: ~1e-7 of g


def test_dominant_body_switches_at_each_sphere():
    eph = soi.ephemeris(0.0)
    pm = eph["moon"][0]
    assert soi.dominant_body(pm + [5e6, 0, 0], eph=eph) == "moon"
    assert soi.dominant_body(pm * (1 + 1.2 * soi.SOI["moon"] / np.linalg.norm(pm)), eph=eph) == "earth"
    u = -pm / np.linalg.norm(pm)                    # away from the Moon, past the Earth's SOI
    assert soi.dominant_body(u * 1.2 * soi.SOI["earth"], eph=eph) == "sun"
    R_mars = eph["mars"][0] - eph["earth"][0]       # geocentric position of Mars
    assert soi.dominant_body(R_mars + [1e8, 0, 0], eph=eph) == "mars"


def test_inside_the_moon_soi_the_motion_is_a_moon_centred_conic():
    t0 = 0.0
    pm, _ = soi.ephemeris(t0)["moon"]
    _, vm = soi.relative_state("moon", np.zeros(3), np.zeros(3), t0)   # -(Moon state)
    vm = -vm
    mu = soi.BODIES["moon"]["mu"]
    rr = soi.BODIES["moon"]["radius"] + 100e3
    d = np.array([rr, 0.0, 0.0])
    w = np.array([0.0, 0.0, np.sqrt(mu / rr)])      # circular, polar
    y0 = np.concatenate([pm + d, vm + w])
    period = 2 * np.pi * np.sqrt(rr**3 / mu)
    ts, ys = integrate(orbit_rhs(patched=True), y0, t0, period, 5.0)
    rel = [soi.relative_state("moon", y[:3], y[3:], t) for t, y in zip(ts, ys)]
    dist = np.array([np.linalg.norm(a) for a, _ in rel])
    assert np.max(np.abs(dist / rr - 1)) < 1e-6     # stays on its circle about the Moon
    assert np.linalg.norm(rel[-1][0] - d) < 50.0     # and closes after one period


def test_monitor_logs_each_soi_crossing_and_switches_the_reference():
    class Sim:
        log = []
    sim, mon = Sim(), soi.SoiMonitor()
    eph = soi.ephemeris(0.0)
    pm = eph["moon"][0]
    leo = np.array([R_EARTH + 400e3, 0, 0, 0, 7.6e3, 0])
    mon.after_step(sim, 0.0, leo, 0.0, leo)
    assert mon.transitions == [] and mon.body == "earth"
    near_moon = np.concatenate([pm + [3e6, 0, 0], [0, 0, 0]])
    mon.after_step(sim, 0.0, leo, 0.0, near_moon)
    mon.after_step(sim, 0.0, near_moon, 0.0, near_moon)      # still inside: no repeat
    mon.after_step(sim, 0.0, near_moon, 0.0, leo)
    kinds = [(e["from"], e["to"]) for e in sim.log]
    assert kinds == [("earth", "moon"), ("moon", "earth")]
    assert sim.log[0]["r_rel_km"] == pytest.approx(3000.0, rel=1e-6)
    mon.after_step(sim, 0.0, leo, 0.0, np.full(6, np.nan))   # a broken state changes nothing
    s = mon.summary()
    assert s["body"] == "earth" and len(s["transitions"]) == 2
    rep = SoiReport.from_summary(s)
    assert rep.left_earth and "Earth → Moon" in rep.text() and rep.to_dict()["final_body"] == "earth"


def test_earth_bound_flight_runs_patched_conics_with_no_transition():
    p = DesignParams()
    assert gravity_model(p.design)["model"] == "patched_conics"
    dyn = make_dynamics(p)
    assert dyn.gravity == "patched"
    res = Scenario(p, t_end=3.0).run()
    assert res.soi is not None and res.soi["transitions"] == [] and res.soi["body"] == "earth"
    assert not diagnose_soi(res).left_earth
    # identical to the former two-body + J2 model on Earth-bound flights
    from dataclasses import replace
    r = res.y[-1, :3]
    assert np.array_equal(dyn.gravity_accel(1.0, r), replace(dyn, gravity="j2").gravity_accel(1.0, r))


def test_gravity_section_is_validated_and_selects_the_model():
    doc = copy.deepcopy(load_design("sounding_rocket").doc)
    doc["name"] = "soi_j2_rocket"
    doc.setdefault("environment", {})["gravity"] = {"model": "j2", "third_body": False, "epoch_days": 9000}
    d = register_design(doc, "t")
    assert gravity_model(d) == {"model": "j2", "dyn": "j2", "third_body": False, "epoch_days": 9000.0}
    bad = copy.deepcopy(doc)
    bad["name"] = "soi_bad_rocket"
    bad["environment"]["gravity"] = {"model": "nbody", "third_body": "yes", "epoch": 1}
    with pytest.raises(DesignError) as e:
        register_design(bad, "t")
    p = "\n".join(e.value.problems)
    assert "environment.gravity.model: must be one of" in p
    assert "environment.gravity.third_body: must be true or false" in p
    assert "environment.gravity.epoch: unknown key" in p


def test_escape_trajectory_reaches_the_sun_soi_with_one_hand_off():
    """A hyperbolic departure leaves the Earth's SOI once; the conic about the Sun takes over."""
    r0 = R_EARTH + 300e3
    eph = soi.ephemeris(0.0)
    pm = eph["moon"][0]
    u = np.cross([0.0, 0.0, 1.0], pm)                 # depart at right angles to the Moon's direction
    u /= np.linalg.norm(u)
    v = np.sqrt(2 * MU_EARTH / r0) * 1.4
    y0 = np.concatenate([u * r0, np.cross([0.0, 0.0, 1.0], u) * v])   # z × u: pointing away from the Moon
    ts, ys = integrate(orbit_rhs(patched=True), y0, 0.0, 6 * 86400.0, 60.0)

    class Sim:
        log = []
    sim, mon = Sim(), soi.SoiMonitor()
    for i in range(1, len(ts)):
        mon.after_step(sim, ts[i - 1], ys[i - 1], ts[i], ys[i])
    assert [e["to"] for e in sim.log] == ["sun"]
    assert sim.log[0]["r_rel_km"] == pytest.approx(149.6e6, rel=0.02)   # heliocentric distance ~1 AU
    assert np.all(np.isfinite(ys))
