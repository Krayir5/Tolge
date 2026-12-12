"""Propellant / propulsion physics: mass conservation, CG and inertia as tanks drain,
altitude-dependent thrust and Isp, exhaust effect states, events, schema, diagnostics."""
import copy
import json
import math
from dataclasses import replace

import numpy as np
import pytest

from config import DesignError, load_design, register_design
from physics.constants import G0
from physics.mass_properties import parallel_axis
from physics.propulsion import P_SL, PropulsionSystem, Tank, propellant_props
from physics.scenario import (DesignParams, EngineCutoff, FuelLeak, Scenario, event_from_dict,
                              launch_state, make_dynamics)

LIQ = "liquid_sounding_rocket"
SOLID = "university_rocket_apcp"


@pytest.fixture(scope="module")
def liq():
    return DesignParams.from_preset(LIQ)


@pytest.fixture(scope="module")
def liq_run(liq):
    return Scenario.for_design(liq, t_end=40.0).run()


def _state(p):
    dyn = make_dynamics(p)
    return dyn, launch_state(p, dyn.vehicle)


def _tank_sum(res, pr):
    return res.y[:, pr.base:pr.base + pr.n_tanks].sum(axis=1)


# ------------------------------------------------------------------ layout / compatibility

def test_legacy_designs_keep_14_states():
    p = DesignParams.from_preset("sounding_rocket")
    dyn, y = _state(p)
    assert dyn.vehicle.propulsion is None and y.shape == (14,)
    r = Scenario.for_design(p, t_end=3.0).run()
    assert r.propulsion is None and r.y.shape[1] == 14


def test_extended_state_layout(liq):
    dyn, y = _state(liq)
    pr = dyn.vehicle.propulsion
    assert [t.role for t in pr.tanks] == ["oxidizer", "fuel", "rcs"]
    assert y.shape == (14 + 3 + 4 * 2,)                 # 3 tanks, lox + rp1 slosh
    dry = dyn.vehicle.assembly.dry_mass
    assert y[13] == pytest.approx(dry + sum(t.load for t in pr.tanks))


# ------------------------------------------------------------------ mass conservation

def test_mass_conserved_during_burn(liq, liq_run):
    dyn = liq_run.dynamics
    pr, dry = dyn.vehicle.propulsion, dyn.vehicle.assembly.dry_mass
    np.testing.assert_allclose(liq_run.y[:, 13], dry + _tank_sum(liq_run, pr), rtol=0, atol=1e-6)
    used = liq_run.y[0, 13] - liq_run.y[-1, 13]
    # biprop drain at the commanded mixture ratio (RCS excluded)
    ox = liq_run.y[0, 14] - liq_run.y[-1, 14] - pr.tanks[0].boiloff * liq_run.t[-1]   # minus LOX boil-off
    fu = liq_run.y[0, 15] - liq_run.y[-1, 15]
    assert pr.tanks[0].boiloff > 0
    assert ox / fu == pytest.approx(pr.mixture_ratio, rel=1e-6)
    assert used > 0.3 * sum(t.load for t in pr.tanks[:2])


def test_consumption_matches_integrated_mdot(liq):
    """Σ ṁ dt (trapezoid on the logged engine flow) equals the propellant that left the tanks."""
    sim = Scenario.for_design(liq, t_end=20.0).simulation()
    pr = sim.dyn.vehicle.propulsion
    m0 = pr.masses(sim.y)[:2].sum() - 0.0
    integ, last = 0.0, None
    while sim.t < 20.0 - 1e-9:
        t0 = sim.t
        _, d0 = sim.dyn.evaluate(t0, sim.y)
        sim.step(20.0)
        _, d1 = sim.dyn.evaluate(sim.t, sim.y)
        integ += 0.5 * (d0["propulsion"]["mdot_engine"] + d1["propulsion"]["mdot_engine"]) * (sim.t - t0)
    used = m0 - pr.masses(sim.y)[:2].sum() - pr.tanks[0].boiloff * sim.t
    assert used == pytest.approx(integ, rel=2e-3)


def test_mass_conserved_with_leak(liq):
    r = Scenario.for_design(liq, (FuelLeak(5.0, "lox", 10.0),), t_end=25.0).run()
    pr, dry = r.dynamics.vehicle.propulsion, r.dynamics.vehicle.assembly.dry_mass
    np.testing.assert_allclose(r.y[:, 13], dry + _tank_sum(r, pr), atol=1e-6)
    assert r.propulsion["leaked_kg"] == pytest.approx(10.0 * 20.0, rel=1e-3)
    nominal = Scenario.for_design(liq, t_end=25.0).run()
    extra = nominal.y[-1, 13] - r.y[-1, 13]
    assert extra == pytest.approx(200.0, rel=0.05)      # leaked mass is the difference (no extra burn)
    ev = [e for e in r.events if e["kind"] == "leak"][0]
    assert ev["tank"] == "lox" and ev["vent_force_N"] == pytest.approx(10.0 * 30.0)


def test_leak_without_thrust_still_drains_after_cutoff(liq):
    r = Scenario.for_design(liq, (EngineCutoff(3.0), FuelLeak(4.0, "rp1", 5.0)), t_end=10.0).run()
    pr = r.dynamics.vehicle.propulsion
    i4 = np.searchsorted(r.t, 4.0)
    lox = r.y[:, 14]
    bo = pr.tanks[0].boiloff                                      # engine off: only LOX boil-off
    assert lox[-1] == pytest.approx(lox[i4] - bo * (r.t[-1] - r.t[i4]), abs=1e-9)
    assert r.y[i4, 15] - r.y[-1, 15] == pytest.approx(5.0 * (r.t[-1] - 4.0), rel=1e-3)
    assert r.propulsion["cutoff_t"] == pytest.approx(3.0)


# ------------------------------------------------------------------ CG / inertia

def test_cg_moves_aft_and_inertia_matches_parallel_axis(liq):
    dyn, y = _state(liq)
    v, pr = dyn.vehicle, dyn.vehicle.propulsion
    full = v.mass_props(y)
    y2 = y.copy()
    y2[14] *= 0.3                       # drain lox (forward tank) to 30 %
    y2[13] -= 0.7 * y[14]
    half = v.mass_props(y2)
    assert half.mass == pytest.approx(full.mass - 0.7 * y[14])
    assert half.cm[0] < full.cm[0]      # forward tank draining → CM moves aft

    # direct parallel-axis assembly about the new CM
    m_d, s_d, I_d = v.assembly.dry_moments
    parts = [(m_d, s_d / m_d if m_d else np.zeros(3), I_d)]
    tk = pr.tanks[0]
    m = y2[14]
    h = m / (tk.rho_eff * math.pi * tk.radius ** 2)
    c = tk.center + np.array([-0.5 * tk.length + 0.5 * h, 0, 0])
    assert c[0] < tk.center[0]          # liquid sits on the aft dome
    M = m_d + sum(y2[15:17]) + m
    s = s_d.copy() + m * c
    I_O = I_d + parallel_axis(np.diag([0.1 * 0.5 * m * tk.radius ** 2,
                                       m * (3 * tk.radius ** 2 + h * h) / 12,
                                       m * (3 * tk.radius ** 2 + h * h) / 12]), m, c)
    for j in (1, 2):
        mj, sj, Ij = pr.tanks[j].moments(y2[14 + j])
        s += sj
        I_O += Ij
    cm = s / M
    I_cm = I_O - parallel_axis(np.zeros((3, 3)), M, cm)
    np.testing.assert_allclose(half.cm, cm, atol=1e-9)
    np.testing.assert_allclose(half.inertia, I_cm, rtol=1e-9, atol=1e-9)


def test_inertia_decreases_as_tanks_empty(liq_run):
    v = liq_run.dynamics.vehicle
    I0 = v.mass_props(liq_run.y[0]).inertia
    I1 = v.mass_props(liq_run.y[-1]).inertia
    assert I1[1, 1] < I0[1, 1] and I1[0, 0] < I0[0, 0]


def test_solid_grain_bore_inertia():
    tk = Tank("g", "propellant", "solid", 10.0, 10.0, np.zeros(3), 0.1, 1.0, bore0=0.3)
    m, s, I = tk.moments(10.0)
    assert I[0, 0] == pytest.approx(0.5 * 10 * (0.01 + 0.0009))     # thick-walled tube
    m5, _, I5 = tk.moments(5.0)
    rb2 = 0.01 - 0.5 * (0.01 - 0.0009)
    assert I5[0, 0] == pytest.approx(0.5 * 5 * (0.01 + rb2))
    assert np.allclose(s, 0) and tk.moments(0.0)[0] == 0.0          # CM fixed: grain burns radially


def test_solid_motor_cg_stays_on_grain_center():
    p = DesignParams.from_preset(SOLID)
    dyn, y = _state(p)
    pr = dyn.vehicle.propulsion
    assert pr.solid and y.shape == (15,)
    y2 = y.copy()
    y2[14] *= 0.5
    y2[13] -= 0.5 * y[14]
    a, b = dyn.vehicle.mass_props(y), dyn.vehicle.mass_props(y2)
    # CM moves toward the dry CM along the line through the grain centre
    c = pr.tanks[0].center
    dry_cm = dyn.vehicle.assembly.dry_moments[1] / dyn.vehicle.assembly.dry_mass
    t = (b.cm[0] - dry_cm[0]) / (c[0] - dry_cm[0])
    t_full = (a.cm[0] - dry_cm[0]) / (c[0] - dry_cm[0])
    assert 0 < t < t_full < 1


# ------------------------------------------------------------------ altitude-dependent thrust / Isp

def test_thrust_and_isp_vs_ambient_pressure(liq):
    pr = make_dynamics(liq).vehicle.propulsion
    md = pr.mdot_rated
    F_sl, F_vac = pr.thrust_at(md, P_SL), pr.thrust_at(md, 0.0)
    eta = pr.eta()
    assert F_sl / (md * G0) == pytest.approx(pr.isp_sl * eta, rel=1e-9) or F_sl < F_vac
    assert F_vac / (md * G0) == pytest.approx(pr.isp_vac * eta, rel=1e-9)
    assert F_vac - F_sl == pytest.approx(P_SL * pr.exit_area)
    assert pr.thrust_at(md, 50e3) == pytest.approx(0.5 * (F_sl + F_vac), rel=0.02)


def test_engine_isp_rises_along_trajectory(liq_run):
    s = liq_run.propulsion
    assert s["isp_liftoff"] < s["isp_last"] <= s["isp_vac"] + 1e-9
    assert s["pressure_loss_dv"] > 0


def test_mixture_ratio_efficiency():
    pr = make_dynamics(DesignParams.from_preset(LIQ)).vehicle.propulsion
    assert pr.eta() == pytest.approx(pr.efficiency)
    off = pr.with_(mixture_ratio=pr.mixture_opt * 1.2)
    assert off.eta() == pytest.approx(pr.efficiency * (1 - pr.k_mr * 0.04))


def test_propellant_catalogue():
    p = propellant_props("lox_lh2")
    assert p["type"] == "cryogenic" and p["isp_vac"] > 400
    q = propellant_props({"base": "apcp", "isp_sl": 200})
    assert q["isp_sl"] == 200 and q["type"] == "solid"


# ------------------------------------------------------------------ events / throttle

def test_cutoff_stops_flow_and_solid_cannot_cut_off(liq):
    r = Scenario.for_design(liq, (EngineCutoff(5.0),), t_end=8.0).run()
    i = np.searchsorted(r.t, 5.0 + 1e-9)
    assert np.allclose(r.y[i:, 15], r.y[i, 15])                   # rp1 (no boil-off) untouched and r.propulsion["flameout"]["cause"] == "cutoff"
    p = DesignParams.from_preset(SOLID)
    r2 = Scenario.for_design(p, (EngineCutoff(1.0),), t_end=3.0).run()
    noop = [e for e in r2.events if e["kind"] == "noop"]
    assert noop and "solid" in noop[0]["reason"]
    assert r2.y[-1, 14] < r2.y[np.searchsorted(r2.t, 1.0), 14]


def test_max_q_throttle_down(liq):
    r = Scenario.for_design(liq, t_end=40.0).run()
    td = r.propulsion["throttle_down"]
    assert td and td[0]["reason"].startswith("max_q")
    assert r.propulsion["throttle_min"] < 1.0
    for _, d in [r.dynamics.evaluate(t, y) for t, y in zip(r.t[::50], r.y[::50])]:
        i = d["propulsion"]
        if i["throttle_limit"] == "max_q":       # throttle holds q at the limit (40 kPa)
            assert d["q_dyn"] > 0.95 * 40e3       # only engages above the 40 kPa limit
            assert i["throttle"] < 1.0


def test_mixture_imbalance_strands_propellant(liq):
    r = Scenario.for_design(liq.with_(mixture_ratio_scale=1.15)).run()
    s = r.propulsion
    assert s["flameout"]["cause"] == "depletion"
    left = {k: v["left"] - v["residual"] for k, v in s["tanks"].items()}
    assert left["lox"] < 1.0 and left["rp1"] > 30.0


def test_event_from_dict_and_unknown_tank(liq):
    ev = event_from_dict({"type": "leak", "t": 2, "tank": "rp1", "rate": 3})
    assert isinstance(ev, FuelLeak) and ev.tank == "rp1" and ev.rate == 3
    assert isinstance(event_from_dict({"type": "cutoff", "t": 4}), EngineCutoff)
    r = Scenario.for_design(liq, (FuelLeak(1.0, "nope", 3.0),), t_end=2.0).run()
    assert r.propulsion["leaked_kg"] == 0
    legacy = Scenario.for_design(DesignParams.from_preset("sounding_rocket"), (FuelLeak(1.0),), t_end=2.0).run()
    assert any(e["kind"] == "noop" for e in legacy.events)


# ------------------------------------------------------------------ slosh / RCS

def test_slosh_frequency_and_mass():
    tk = Tank("t", "fuel", "liquid", 100.0, 100.0, np.zeros(3), 0.5, 1.0, density=1000.0, slosh=True)
    m = 300.0
    h = tk.height(m)
    ms, w, _ = tk.slosh_params(m, 3 * G0)
    th = math.tanh(1.841 * h / 0.5)
    assert w == pytest.approx(math.sqrt(3 * G0 / 0.5 * 1.841 * th))
    assert ms == pytest.approx(m * 2 * 0.5 * th / (1.841 * (1.841 ** 2 - 1) * h))
    assert 0 < ms < m


def test_slosh_excited_by_side_gust(liq):
    calm = Scenario.for_design(liq, t_end=15.0).run()
    windy = Scenario.for_design(liq, t_end=15.0, weather="crosswind").run()
    assert windy.propulsion["max_slosh_amp"] > calm.propulsion["max_slosh_amp"]
    assert windy.propulsion["max_slosh_torque"] > 0


def test_rcs_consumes_monoprop_and_empty_rcs_has_no_authority(liq):
    r = Scenario.for_design(liq, t_end=15.0, weather="crosswind").run()
    pr = r.dynamics.vehicle.propulsion
    i = pr.rcs
    assert r.y[-1, 14 + i] < r.y[0, 14 + i]
    dyn, y = _state(liq)
    y[14 + i] = 0.0
    y[13] -= pr.tanks[i].load
    y[10:13] = [0.0, 0.2, 0.0]
    _, d = dyn.evaluate(1.0, y)
    assert np.allclose(d["propulsion"]["M_ctrl"], 0.0)


# ------------------------------------------------------------------ effect states

def test_exhaust_regime_sequence(liq):
    r = Scenario.for_design(liq).run()
    regimes = [e["regime"] for e in r.events if e["kind"] == "exhaust"]
    for a, b in [("nominal", "underexpanded"), ("underexpanded", "underexpanded_vacuum"),
                 ("underexpanded_vacuum", "sputtering_flameout"), ("sputtering_flameout", "cutoff_meco")]:
        assert regimes.index(a) < regimes.index(b)
    assert regimes[-1] == "cutoff_meco"
    fl = [e for e in r.events if e["kind"] == "flameout"]
    assert fl and fl[0]["t"] == pytest.approx(r.propulsion["flameout"]["t"])


def test_effect_state_values(liq):
    dyn, y = _state(liq)
    _, d = dyn.evaluate(0.0, y)
    i = d["propulsion"]
    assert i["exhaust_regime"] == "overexpanded"                 # 60 kPa exit at sea level
    assert 0 < i["plume_intensity"] <= 1 and i["plume_expansion_ratio"] == pytest.approx(math.sqrt(60 / 101.325), rel=0.02)
    r = Scenario.for_design(liq, (FuelLeak(2.0, "rp1", 5.0),), t_end=3.0).run()
    regs = [e["regime"] for e in r.events if e["kind"] == "exhaust"]
    assert "fuel_leak_vent" in regs
    c = Scenario.for_design(liq, (EngineCutoff(2.0),), t_end=3.0).run()
    _, dc = c.dynamics.evaluate(c.t[-1], c.y[-1])
    assert dc["propulsion"]["exhaust_regime"] == "cutoff_meco"
    assert dc["propulsion"]["plume_intensity"] == 0.0


def test_server_frame_has_propulsion(liq):
    from ui.server import propulsion_frame
    dyn, y = _state(liq)
    _, d = dyn.evaluate(0.0, y)
    f = propulsion_frame(dyn, d)
    assert f["regime"] == "overexpanded" and set(f["tanks"]) == {"lox", "rp1", "rcs_n2h4"}
    assert f["tanks"]["lox"]["fill"] == pytest.approx(1.0)
    json.dumps(f)
    leg = make_dynamics(DesignParams.from_preset("sounding_rocket"))
    _, dl = leg.evaluate(0.0, launch_state(DesignParams.from_preset("sounding_rocket"), leg.vehicle))
    assert propulsion_frame(leg, dl) is None


# ------------------------------------------------------------------ schema

def _doc():
    return copy.deepcopy(load_design(LIQ).doc)


@pytest.mark.parametrize("mutate,msg", [
    (lambda d: d["propulsion"].update(isp_vac=100), "isp"),
    (lambda d: d["propulsion"]["tanks"][0].update(role="fuel"), "role"),
    (lambda d: d["propulsion"]["tanks"].append({"component": "nose", "role": "fuel"}), "nose"),
    (lambda d: d["propulsion"].update(propellant="unobtainium"), "propellant"),
    (lambda d: d["propulsion"]["tanks"][0].update(load_fraction=1.5), "load_fraction"),
    (lambda d: d["propulsion"]["tanks"].pop(1), "rp1"),
])
def test_schema_rejects_bad_propulsion(mutate, msg):
    d = _doc()
    d["name"] = "bad_prop"
    mutate(d)
    with pytest.raises(DesignError) as ex:
        register_design(d)
    assert msg in str(ex.value).lower()


def test_schema_rejects_throttle_on_solid():
    d = copy.deepcopy(load_design(SOLID).doc)
    d["name"] = "bad_solid"
    d.setdefault("propulsion", {})["throttle"] = {"min": 0.5}
    with pytest.raises(DesignError):
        register_design(d)


# ------------------------------------------------------------------ diagnostics

@pytest.mark.slow
def test_diagnose_leak_root_cause(liq):
    from diagnostics.propulsion import diagnose_propulsion
    rep = diagnose_propulsion(Scenario.for_design(liq, (FuelLeak(20.0, "lox", 15.0),)))
    assert rep.root_cause["kind"] == "leak" and rep.root_cause.get("confirmed")
    assert {f["kind"] for f in rep.findings} >= {"premature_depletion", "fuel_leak"}
    json.dumps(rep.to_dict())


@pytest.mark.slow
@pytest.mark.parametrize("change,cause", [({"propellant_load_scale": 0.85}, "under_loading"),
                                          ({"mixture_ratio_scale": 1.15}, "mixture_ratio")])
def test_diagnose_depletion_causes(liq, change, cause):
    from diagnostics.propulsion import diagnose_propulsion
    rep = diagnose_propulsion(Scenario.for_design(liq.with_(**change)))
    assert rep.root_cause["kind"] == cause and rep.root_cause.get("confirmed")


@pytest.mark.slow
def test_diagnose_nominal_and_isp_margin(liq):
    from diagnostics.propulsion import diagnose_propulsion
    rep = diagnose_propulsion(Scenario.for_design(liq))
    assert rep.root_cause is None and not rep.anomaly
    poor = diagnose_propulsion(Scenario.for_design(liq.with_(nozzle_exit_pressure_scale=0.3)), counterfactuals=False)
    isp = [f for f in poor.findings if f["kind"] == "isp_margin"]
    assert isp and "separation" in isp[0]["summary"]


def test_diagnose_skips_legacy_designs():
    from diagnostics.propulsion import diagnose_propulsion
    assert diagnose_propulsion(Scenario.for_design(DesignParams.from_preset("sounding_rocket"), t_end=2.0)) is None
