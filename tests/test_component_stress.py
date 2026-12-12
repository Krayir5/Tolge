"""Live per-part load fractions for the 3D scene's damage schematic (physics/structure.py
load_fractions, visuals/server.py FlightRun._stress): same load models as the checks that tear a
fin off or break up the nose, finite everywhere, and they agree with what those checks then do."""
import math

import numpy as np
import pytest

from physics.environment import load as load_env
from physics.scenario import DesignParams, Scenario
from physics.structure import load_fractions
from tests.test_integration_edges import LONG_NOSE


def _finite(d):
    for k, v in d.items():
        if isinstance(v, dict):
            _finite(v)
        elif isinstance(v, float):
            assert math.isfinite(v), k


def _fly(scn, t_end, every=0.25):
    """Step a simulation, yielding (sim, load_fractions) every `every` seconds of flight."""
    sim = scn.simulation()
    mon = sim.monitor("structure")
    t = 0.0
    while t < t_end and sim.t < t_end - 1e-9 and not sim.stopped:
        t += every
        sim.step(t)
        yield sim, load_fractions(sim.dyn, sim.t, sim.y, mon.nose_length, mon.nose_max)


def test_fin_fractions_track_the_monitor_peak_and_stay_finite():
    """The live fin fractions peak where the structure monitor's exposure does (same model; calm
    air, where the structure monitor itself checks the fins)."""
    scn = Scenario.for_design(DesignParams.from_preset("university_rocket"), t_end=20)
    peak, n = 0.0, 0
    for sim, lf in _fly(scn, 20.0, 0.1):
        _finite(lf)
        assert set(lf["fins"]) == {s.part for s in sim.dyn.vehicle.surfaces}
        assert all(v >= 0 for v in lf["fins"].values())
        peak = max([peak, *lf["fins"].values()])
        n += 1
    exp = sim.monitor("structure").exp["max_aero_load_fraction"]
    assert 150 < n <= 201 and exp > 0
    assert peak <= exp * (1 + 1e-9)                    # sampled at fewer instants than every step
    assert peak > 0.5 * exp                            # but it sees the same loads


def test_nose_bending_fraction_reaches_one_where_the_nose_breaks():
    from diagnostics.design_check import prelaunch_findings
    _, d = prelaunch_findings(LONG_NOSE)
    scn = Scenario.for_design(DesignParams.from_preset(d["name"]), t_end=120, weather=load_env("storm_gusts"))
    last = None
    for sim, lf in _fly(scn, 120.0, 0.05):
        _finite(lf)
        assert lf["nose_bending"] is not None and lf["nose_bending"] >= 0
        last = lf
    br = sim.monitor("structure").breakup
    assert br is not None and br["cause"] == "nose_bending"
    assert last["nose_bending"] == pytest.approx(br["moment_Nm"] / br["allowable_Nm"], rel=1e-6)
    assert last["nose_bending"] > 1.0


def test_in_vacuum_and_on_the_pad_the_fractions_are_zero_not_nan():
    scn = Scenario.for_design(DesignParams.from_preset("university_rocket"), t_end=5)
    sim = scn.simulation()
    lf = load_fractions(sim.dyn, 0.0, sim.y)                  # on the pad: no airspeed
    assert all(v == 0.0 for v in lf["fins"].values()) and lf["nose_bending"] is None
    y = sim.y.copy()
    y[0:3] *= (6371e3 + 300e3) / np.linalg.norm(y[0:3])      # far above the air
    lf = load_fractions(sim.dyn, 0.0, y, 1.0, 1.0)
    assert all(v == 0.0 for v in lf["fins"].values()) and lf["nose_bending"] == 0.0


def test_visuals_frame_carries_finite_stress():
    pytest.importorskip("visuals.server")
    from visuals.server import FlightRun
    scn = Scenario.for_design(DesignParams.from_preset("liquid_sounding_rocket"), t_end=30)
    run = FlightRun.__new__(FlightRun)
    run.scn = scn
    sim = scn.simulation()
    sim.step(20.0)
    _, d = sim.dyn.evaluate(sim.t, sim.y)
    T = sim.dyn.air(d["alt"], sim.t)[0]
    s = run._stress(sim, {"atm": {"heat_kw_m2": d.get("heat_flux", 0.0) / 1e3, "T": T}, "speed": d["airspeed"]})
    _finite(s)
    assert s["fins"] and all(v >= 0 for v in s["fins"].values())
    assert s["g_axial"] > 1 and s["max_g"] == pytest.approx(6.0)       # throttled to the design's max_g
    assert s["g_axial"] < s["max_g"] * 1.05
    assert s["limit_K"] > 0 and 0 <= s["nose_thermal"] < 1 and s["breakup"] is None
    assert s["wall_K"] <= T + d["airspeed"] ** 2 / 2010.0 + 1e-9        # never above the air's recovery temperature


def _run(preset):
    pytest.importorskip("visuals.server")
    from visuals.server import FlightRun
    run = FlightRun.__new__(FlightRun)
    run.scn = Scenario.for_design(DesignParams.from_preset(preset), t_end=10)
    return run


def test_nose_skin_heats_with_its_heat_capacity_and_never_past_recovery():
    """Thin-skin balance: from the pad's air temperature, slower than the radiative-equilibrium
    bound, never above the recovery temperature T + V²/2cₚ, and it cools again in vacuum."""
    from diagnostics.design_check import EMISSIVITY, SIGMA_SB
    run = _run("liquid_sounding_rocket")
    mat, lim, cap = run._nose_limit()
    assert lim > 0 and 1e3 < cap < 1e5
    assert run._nose_wall(0.0, 0.0, 288.0, 0.0, cap) == pytest.approx(288.0)
    T, Tr = 288.0, 280.0 + 300.0 ** 2 / 2010.0
    for k in range(1, 400):                               # low and slow: big flux, low recovery
        T = run._nose_wall(k * 0.5, 150e3, 280.0, 300.0, cap)
        assert math.isfinite(T) and T <= Tr + 1e-9
    assert T == pytest.approx(Tr, abs=2.0)                 # it settles at what the air can give
    run2 = _run("liquid_sounding_rocket")
    run2._nose_wall(0.0, 0.0, 220.0, 0.0, cap)
    T5 = run2._nose_wall(5.0, 300e3, 220.0, 2500.0, cap)    # fast: the skin lags the steady bound
    assert 220.0 < T5 < (300e3 / (EMISSIVITY * SIGMA_SB)) ** 0.25
    Tv = run2._nose_wall(600.0, 0.0, 0.0, 2500.0, cap)       # coasting in vacuum: it radiates the heat away
    assert Tv < T5 and math.isfinite(Tv)


def test_live_nose_heating_stays_below_the_limit_in_a_nominal_climb():
    """A nominal liquid sounding rocket climb does not read as a burnt nose (no false alarm)."""
    run = _run("liquid_sounding_rocket")
    run.scn = Scenario.for_design(DesignParams.from_preset("liquid_sounding_rocket"), t_end=120)
    sim = run.scn.simulation()
    peak = 0.0
    for k in range(1, 121):
        sim.step(float(k))
        if sim.stopped:
            break
        _, d = sim.dyn.evaluate(sim.t, sim.y)
        T = sim.dyn.air(d["alt"], sim.t)[0] if d["alt"] < 150e3 else 0.0
        s = run._stress(sim, {"atm": {"heat_kw_m2": d.get("heat_flux", 0.0) / 1e3, "T": T}, "speed": d["airspeed"]})
        _finite(s)
        peak = max(peak, s["nose_thermal"])
    assert 0.3 < peak < 1.0
