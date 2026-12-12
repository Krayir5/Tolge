"""Weather that changes during the mission (physics.environment ``timeline``), standard launch-site
elevation (Scenario.elevation_m) and the pre-computed nominal path the browser draws."""
import numpy as np
import pytest

from config import DesignError
from physics import atmosphere
from physics import environment as env
from physics.constants import R_EARTH
from physics.environment import CALM, Weather
from physics.scenario import DesignParams, Scenario

FRONT = {"name": "front_test", "surface_wind_mps": 3.0, "seed": 5,
         "timeline": [{"t_s": 20.0, "ramp_s": 10.0, "label": "front", "surface_wind_mps": 15.0,
                       "gust_sigma_mps": 4.0, "delta_T": -5.0},
                      {"t_s": 60.0, "preset": "calm"}]}


# ------------------------------------------------------------------ the timeline itself

def test_static_weather_is_its_own_state_at_every_time():
    w = env.load("storm_gusts")
    assert w.timeline == () and w.at(0.0) is w and w.at(1e6) is w and w.changes() == []
    assert CALM.at(50.0) is CALM


def test_timeline_holds_ramps_and_settles():
    w = env.load(FRONT)
    assert w.active and [c["t_s"] for c in w.changes()] == [20.0, 60.0]
    assert w.at(0.0).surface_wind_mps == 3.0 and w.at(19.9).surface_wind_mps == 3.0
    assert w.at(30.0).surface_wind_mps == 15.0 and w.at(59.0).gust_sigma_mps == 4.0
    mid = w.at(25.0)                                    # smoothstep: halfway in time = halfway in value
    assert mid.mean_wind(10.0)[0] == pytest.approx(9.0, rel=1e-9)
    assert mid.gust_sigma_mps == pytest.approx(2.0)
    T_mid = mid.properties(1000.0)[0]
    assert T_mid == pytest.approx(atmosphere.properties(1000.0, -2.5)[0], abs=1e-6)
    assert w.at(1000.0).surface_wind_mps == 0.0 and not w.at(1000.0).active    # second key: calm preset


def test_timeline_is_continuous_across_a_ramp():
    w = env.load(FRONT)
    ts = np.linspace(19.0, 31.0, 241)
    u = np.array([w.at(t).mean_wind(10.0)[0] for t in ts])
    assert np.max(np.abs(np.diff(u))) < 0.12            # no jump (12 m/s over 10 s in 0.05 s steps)


def test_timeline_round_trips_through_its_document():
    w = env.load(FRONT)
    doc = w.to_dict()
    w2 = env.load({**doc, "name": "front_copy"})
    for t in (0.0, 22.0, 45.0, 70.0, 200.0):
        assert w2.at(t).mean_wind(500.0) == pytest.approx(w.at(t).mean_wind(500.0))


@pytest.mark.parametrize("timeline, message", [
    ([{"t_s": 10.0, "ramp_s": 30.0}, {"t_s": 20.0}], "before the previous change has finished"),
    ([{"t_s": -1.0}], "t_s"),
    ([{"t_s": 5.0, "windspeed": 3.0}], "unknown key"),
    ([{"t_s": 5.0, "surface_wind_mps": 500.0}], "surface_wind_mps"),
    ([{"t_s": 5.0, "preset": "no_such_weather"}], "no_such_weather"),
    ("soon", "list"),
])
def test_bad_timelines_are_refused(timeline, message):
    with pytest.raises(DesignError) as e:
        env.load({"name": "bad", "timeline": timeline})
    assert message in str(e.value)


def test_presets_with_timelines_load():
    sq = env.load("squall_line")
    assert len(sq.changes()) == 2 and sq.at(50.0).rain_rate_mmh > 0 and sq.at(0.0).rain_rate_mmh == 0
    so = env.load("storm_onset", "space_weather")
    assert so.at(0.0).ap == 15.0 and so.at(9000.0).ap == 240.0 and so.at(30000.0).ap == 40.0


# ------------------------------------------------------------------ rocket flight

def _run(weather, t_end=30.0):
    return Scenario(DesignParams(), t_end=t_end, weather=weather, launch_rail=True).run()


def test_flight_is_unchanged_until_the_weather_changes():
    base = {"name": "steady", "surface_wind_mps": 6.0, "seed": 3}
    later = {**base, "name": "later", "timeline": [{"t_s": 8.0, "ramp_s": 4.0, "surface_wind_mps": 18.0}]}
    a, b = _run(base), _run(later)
    k = int(np.searchsorted(a.t, 7.9))
    np.testing.assert_allclose(a.y[:k, 0:3], b.y[:k, 0:3], rtol=0, atol=1e-9)
    assert np.linalg.norm(a.y[-1, 0:3] - b.y[-1, 0:3]) > 1.0


def test_a_change_after_the_flight_changes_nothing():
    base = {"name": "steady2", "surface_wind_mps": 6.0, "seed": 3}
    never = {**base, "name": "never", "timeline": [{"t_s": 1e5, "surface_wind_mps": 30.0}]}
    a, b = _run(base, 15.0), _run(never, 15.0)
    np.testing.assert_array_equal(a.y, b.y)


def test_monitor_logs_changes_and_diagnostics_report_them():
    from diagnostics.weather import diagnose_weather
    scn = Scenario(DesignParams(), t_end=40.0, weather=FRONT)
    r = scn.run()
    ev = [e for e in r.events if e["kind"] == "weather"]
    assert [e["t"] for e in ev] == [20.0, 60.0][:len(ev)] and ev and ev[0]["label"] == "front"
    exp = r.environment["exposure"]
    assert exp["weather_changes"][0]["t_s"] == 20.0
    assert exp["delta_T_K"] < -1.0                       # the colder air met after the change
    assert r.environment["timeline"][0]["label"] == "front"
    rep = diagnose_weather(scn, r)
    assert "changed during the flight" in rep.text()


# ------------------------------------------------------------------ space weather over the mission

def test_space_weather_schedule_is_precomputed_and_interpolated():
    sw = env.load("storm_onset", "space_weather")
    f = sw.schedule(4 * 3600.0, lambda s: s.ap, dt=60.0)
    assert f(0.0) == pytest.approx(15.0) and f(3 * 3600.0) == pytest.approx(240.0)
    assert 15.0 < f(4500.0) < 240.0
    quiet = env.load("quiet", "space_weather")
    q = quiet.schedule(1e4, lambda s: s.ap)              # no timeline: a constant, nothing sampled
    assert q(0.0) == q(9e3) == quiet.ap


def test_station_feels_the_storm_only_after_it_arrives():
    from physics.station import StationDesign, run_station
    d = StationDesign()
    late = {"kind": "space_weather", "name": "late_storm", "f107": 150.0, "ap": 15.0,
            "timeline": [{"t_s": 900.0, "ramp_s": 300.0, "ap": 240.0, "f107": 180.0}]}
    q = run_station(d, 1800.0, space_weather={**late, "name": "no_storm", "timeline": []})
    s = run_station(d, 1800.0, space_weather=late)
    k = int(np.searchsorted(q.t, 850.0))
    np.testing.assert_allclose(q.y[:k, 0:3], s.y[:k, 0:3], rtol=0, atol=1e-6)
    alt = lambda r: np.linalg.norm(r.y[-1, 0:3]) - R_EARTH
    assert alt(s) < alt(q) - 0.05


def test_satellite_decay_uses_the_mission_mean_density():
    from physics.satellite.campaign import run_verification
    quiet = run_verification(space_weather={"kind": "space_weather", "name": "q1", "f107": 150.0, "ap": 15.0},
                             n_orbits=2.0, point_duration=60.0)
    storm = run_verification(space_weather={"kind": "space_weather", "name": "s1", "f107": 150.0, "ap": 240.0},
                             n_orbits=2.0, point_duration=60.0)
    mid = run_verification(space_weather={"kind": "space_weather", "name": "m1", "f107": 150.0, "ap": 15.0,
                                          "timeline": [{"t_s": 3000.0, "ramp_s": 600.0, "ap": 240.0}]},
                           n_orbits=2.0, point_duration=60.0)
    d = lambda r: r.metrics["decay_m_per_day"]
    assert d(quiet) < d(mid) < d(storm)


# ------------------------------------------------------------------ standard elevation

def test_zero_elevation_changes_nothing():
    a = Scenario(DesignParams(), t_end=10.0).run()
    b = Scenario(DesignParams(), t_end=10.0, elevation_m=0.0).run()
    np.testing.assert_array_equal(a.y, b.y)


def test_high_site_flies_in_thinner_air():
    lo = Scenario(DesignParams(), t_end=25.0).simulation()
    hi = Scenario(DesignParams(), t_end=25.0, elevation_m=2500.0).simulation()
    assert hi.dyn.air(100.0)[2] == pytest.approx(atmosphere.properties(2600.0)[2], rel=1e-9)
    assert hi.dyn.air(100.0)[2] < 0.8 * lo.dyn.air(100.0)[2]
    a, b = lo.run_until(25.0), hi.run_until(25.0)
    alt = lambda r: np.linalg.norm(r.y[-1, 0:3]) - R_EARTH
    assert alt(b) > alt(a)                               # less drag on the way up


@pytest.mark.parametrize("bad", [-1000.0, 1e5, float("nan"), "high"])
def test_bad_elevation_is_refused(bad):
    with pytest.raises(DesignError):
        Scenario(DesignParams(), elevation_m=bad)


# ------------------------------------------------------------------ visuals server

def test_nominal_path_for_the_browser_is_small_and_starts_at_the_pad():
    pytest.importorskip("visuals.server")
    from physics.scenario import pad_frame
    from physics.telemetry import sample_states
    from visuals.server import FlightRun
    scn = Scenario(DesignParams(), t_end=40.0)
    nom = scn.nominal().run()
    tn = np.arange(0.0, nom.t[-1] + 1e-9, 0.05)
    yn = sample_states(nom, tn)
    extra = FlightRun._nominal_extra(FlightRun.__new__(FlightRun), nom, tn, yn, pad_frame(scn.params.launch_lat_deg)[0])
    assert len(extra["path_t"]) == len(extra["path_enu3"]) <= FlightRun.NOMINAL_PATH_N + 1
    assert extra["path_t"][0] == 0.0 and extra["path_t"][-1] == pytest.approx(tn[-1])
    assert np.linalg.norm(extra["path_enu3"][0]) < 50.0
    assert extra["path_enu3"][-1][2] > 100.0
