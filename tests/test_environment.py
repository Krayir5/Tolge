"""External environment: wind / shear / gusts / turbulence, off-nominal atmosphere, rain,
icing, launch rail, gust overload, crew coupling, space weather (satellite, station),
weather-vs-design-margin diagnostics and weather-file validation."""
import json
import math

import numpy as np
import pytest

from config import DesignError, list_designs, register_design
from physics import atmosphere
from physics import environment as env
from physics.constants import R_EARTH
from physics.environment import QUIET, SpaceWeather, Weather
from physics.scenario import DesignParams, Scenario, make_dynamics, pad_frame, launch_state
from physics.telemetry import enu_from_pad


# ------------------------------------------------------------------ wind field

def test_power_law_boundary_layer_and_direction():
    w = Weather(name="t", surface_wind_mps=10.0, wind_from_deg=0.0, shear_exponent=0.2, boundary_layer_m=1000.0)
    np.testing.assert_allclose(w.wind_enu(10.0), [0.0, -10.0, 0.0], atol=1e-12)     # from north → blows south
    assert np.linalg.norm(w.wind_enu(500.0)) == pytest.approx(10.0 * 50.0 ** 0.2)
    np.testing.assert_allclose(w.wind_enu(5000.0), w.wind_enu(1000.0))               # constant above the layer
    west = Weather(name="t", surface_wind_mps=5.0, wind_from_deg=270.0, shear_exponent=0.0)
    np.testing.assert_allclose(west.wind_enu(100.0), [5.0, 0.0, 0.0], atol=1e-12)     # westerly blows east


def test_jet_shear_layer_and_discrete_gust_shapes():
    w = Weather(name="t", jet_mps=40.0, jet_alt_m=10000.0, jet_width_m=2000.0, jet_from_deg=270.0,
                shear_layers=((3000.0, 400.0, 20.0, 180.0),), discrete_gusts=((1500.0, 300.0, 12.0, 90.0),))
    assert w.wind_enu(10000.0)[0] == pytest.approx(40.0 + 0.0, rel=1e-3)
    assert w.wind_enu(10000.0 + 2000.0)[0] == pytest.approx(40.0 / math.e, rel=1e-3)
    north = lambda h: w.mean_wind(h)[1]                          # from south → +north
    assert north(3000.0) == pytest.approx(10.0, rel=1e-6) and north(5000.0) == pytest.approx(20.0, rel=1e-3)
    assert north(1000.0) == pytest.approx(0.0, abs=1e-3)
    assert w.gust(1650.0)[0] == pytest.approx(-12.0) and np.allclose(w.gust(1400.0), 0)   # 1−cos peak at the middle


def test_turbulence_rms_is_sigma_and_field_is_smooth_and_repeatable():
    w = Weather(name="t", gust_sigma_mps=4.0, gust_length_m=300.0, gust_top_m=1e9, seed=3)
    hs = np.arange(0.0, 200000.0, 7.0)
    g = np.array([w.gust(h) for h in hs])
    assert np.sqrt(np.mean(g[:, 0] ** 2)) == pytest.approx(4.0, rel=0.15)
    assert np.sqrt(np.mean(g[:, 2] ** 2)) == pytest.approx(0.6 * 4.0, rel=0.15)
    fine = np.array([w.gust(h)[0] for h in np.arange(0.0, 3000.0, 1.0)])
    assert np.max(np.abs(np.diff(fine))) < 0.5                  # 1 m apart: continuous field (RK4-friendly)
    np.testing.assert_array_equal(Weather(name="t", gust_sigma_mps=4.0, seed=3).gust(123.0),
                                  Weather(name="u", gust_sigma_mps=4.0, seed=3).gust(123.0))


def test_inertial_wind_is_local_east_north_up():
    r0, up, east, north = pad_frame(39.0)
    w = Weather(name="t", surface_wind_mps=7.0, wind_from_deg=225.0, shear_exponent=0.0)
    wI = w.wind_inertial(r0 + 100.0 * up)
    enu = w.wind_enu(100.0)
    np.testing.assert_allclose([wI @ east, wI @ north, wI @ up], enu, atol=1e-9)


# ------------------------------------------------------------------ atmosphere / precipitation

def test_off_nominal_atmosphere():
    hot = env.load("hot_day")
    T, p, rho, a = hot.properties(1000.0)
    T0, p0, rho0, _ = atmosphere.properties(1000.0)
    assert T == pytest.approx(T0 + 25.0) and p == pytest.approx(0.96 * p0)
    assert rho == pytest.approx(0.96 * p0 / (atmosphere.R_AIR * (T0 + 25.0)))
    assert env.load("cold_dense_day").properties(0.0)[2] > 1.225 * 1.13


def test_rain_drag_term_opposes_air_velocity():
    w = Weather(name="t", rain_rate_mmh=50.0, rain_top_m=3000.0, cloud_top_m=3000.0)
    assert w.rain_water(1000.0) == pytest.approx(0.072e-3 * 50.0 ** 0.88) and w.rain_water(4000.0) == 0.0
    p = DesignParams()
    dyn = make_dynamics(p, w)
    y = launch_state(p, dyn.vehicle)
    y[3:6] += 200.0 * y[0:3] / np.linalg.norm(y[0:3])           # climbing at 200 m/s through the rain
    _, d = dyn.evaluate(0.0, y)
    a_wx = d["terms_trans"]["weather"]
    v_air = d["v_air_B"]
    assert np.linalg.norm(a_wx) > 0 and float(a_wx @ (y[0:3] / np.linalg.norm(y[0:3]))) < 0
    k = w.rain_water(0.0) + 0.5 * d["rho"] * dyn.vehicle.body.cd * w.rain_cd_per_mmh * 50.0
    assert np.linalg.norm(a_wx) * d["mass"] == pytest.approx(k * dyn.vehicle.body.ref_area * np.linalg.norm(v_air) ** 2)


def test_icing_needs_supercooled_water():
    w = env.load("icing")
    assert w.icing_flux(2000.0, 275.0, 100.0) == 0.0                # above freezing
    assert w.icing_flux(2000.0, 220.0, 100.0) == 0.0                # glaciated
    assert w.icing_flux(6000.0, 260.0, 100.0) == 0.0                # above the cloud
    assert w.icing_flux(2000.0, 260.0, 100.0) == pytest.approx(0.6 * (0.8e-3 + w.rain_water(2000.0)) * 100.0)


# ------------------------------------------------------------------ flight coupling

def test_calm_weather_is_bit_identical_to_the_legacy_path():
    p = DesignParams()
    a = Scenario(p, t_end=5.0).run()
    b = Scenario(p, t_end=5.0, weather="calm").run()
    np.testing.assert_array_equal(a.y, b.y)
    assert a.environment is None and b.environment is None


def test_launch_rail_holds_attitude_then_reports_exit():
    p = DesignParams()
    r = Scenario(p, t_end=4.0, weather="moderate_crosswind").run()
    ex = next(e for e in r.events if e["kind"] == "rail_exit")
    on_rail = r.t < ex["t"] - 1e-9
    assert np.max(np.abs(r.y[on_rail, 10:13])) == 0.0                  # no rotation on the rail
    a = 60000.0 / 2880.0 - 9.80665 * math.cos(math.radians(2.0))
    assert ex["speed"] == pytest.approx(math.sqrt(2 * a * 12.0), rel=0.05)
    assert 5.0 < ex["wind_mps"] < 9.0                               # 6 m/s at 10 m, power law + light turbulence
    assert ex["aoa_deg"] == pytest.approx(math.degrees(math.atan2(ex["wind_mps"], ex["speed"])), abs=3.0)


def test_statically_stable_rocket_weathercocks_into_the_wind():
    p = DesignParams.from_preset("university_rocket")
    calm = Scenario.for_design(p, t_end=20.0).run()
    north = Scenario.for_design(p, t_end=20.0, weather="moderate_crosswind").run()     # wind FROM the north
    r0 = pad_frame(p.launch_lat_deg)[0]
    n_calm = enu_from_pad(calm.t[-1], calm.y[-1, 0:3], r0)[1]
    n_wind = enu_from_pad(north.t[-1], north.y[-1, 0:3], r0)[1]
    assert n_wind > n_calm + 50.0                                     # nose turns into the wind and flies north


def test_icing_adds_mass_moves_cm_forward_and_cuts_fin_lift():
    p = DesignParams()
    r = Scenario(p, t_end=40.0, weather="icing").run()
    ice = r.environment["exposure"]["ice_kg"]
    assert ice > 0.5
    asm = r.dynamics.vehicle.assembly
    names = {x.name for x in asm.parts}
    assert "ice_nose" in names and "ice_fin_py" in names
    assert sum(x.mass for x in asm.parts if x.name.startswith("ice_")) == pytest.approx(ice)
    calm = Scenario(p, t_end=40.0, weather="calm", launch_rail=True).run()
    assert r.y[-1, 13] - calm.y[-1, 13] == pytest.approx(ice, rel=1e-6)       # propellant burn unchanged
    assert asm.properties(0.0).cm[0] > calm.dynamics.vehicle.assembly.properties(0.0).cm[0]
    assert r.environment["exposure"]["iced_lift_factor"] < 1.0
    assert min(s.cn_alpha for s in r.dynamics.vehicle.surfaces) < 4.0


def test_gust_overload_breaks_a_weak_fin_only_in_the_storm():
    register_design({"schema": "mergen.design/1", "name": "weak_fins", "extends": "sounding_rocket",
                     "params": {"fin_strength": 6000.0}}, source="w.json")
    p = DesignParams.from_preset("weak_fins")
    storm = Scenario(p, t_end=40.0, weather="storm_gusts").run()
    ov = [e for e in storm.events if e["kind"] == "aero_overload"]
    assert ov and ov[0]["load_N"] > 6000.0 and ov[0]["margin"] < 0
    assert any(e["kind"] == "detach" and e.get("cause") == "aero_overload" for e in storm.events)
    calm = Scenario(p, t_end=40.0, weather="calm", launch_rail=True).run()
    assert not any(e["kind"] in ("aero_overload", "detach") for e in calm.events)


def test_crew_feels_weather_and_diagnosis_blames_weather_within_envelope():
    from diagnostics.crew import diagnose_crew
    scn = Scenario.for_design(DesignParams.from_preset("crewed_hop"), weather="moderate_crosswind")
    rep = diagnose_crew(scn, recommend=False)
    assert rep.status in ("injury", "fatal")
    assert rep.cause["kind"] == "design_margin" and rep.cause["weather"] == "moderate_crosswind"
    assert rep.counterfactuals[0]["kind"] == "weather" and rep.counterfactuals[0]["status"] == "safe"


# ------------------------------------------------------------------ weather diagnosis

def test_weather_verdicts_separate_severity_from_design_margin():
    from diagnostics.weather import diagnose_weather
    storm = diagnose_weather(Scenario.for_design(DesignParams(), weather="storm_gusts", t_end=40.0))
    assert storm.verdict["kind"] == "weather" and {e["quantity"] for e in storm.exceedances} >= {"max_wind_mps", "max_rain_mmh"}
    margin = diagnose_weather(Scenario.for_design(DesignParams(), weather="moderate_crosswind"))
    assert margin.verdict["kind"] == "design_margin" and not margin.exceedances
    assert any("Weathercocking" in r for r in margin.recommendations)
    hot = diagnose_weather(Scenario.for_design(DesignParams.from_preset("university_rocket"), weather="hot_day"))
    assert hot.verdict["kind"] == "tolerated"
    assert diagnose_weather(Scenario(DesignParams(), t_end=2.0)) is None


def test_design_file_selects_weather_and_declares_its_envelope():
    register_design({"schema": "mergen.design/1", "name": "windy_site", "extends": "university_rocket",
                     "environment": {"weather": "crosswind",
                                     "weather_limits": {"max_wind_mps": 40.0, "max_shear_mps_per_km": 60.0}}},
                    source="ws.json")
    scn = Scenario.for_design(DesignParams.from_preset("windy_site"), t_end=10.0)
    assert scn.resolved_weather().name == "crosswind"
    r = scn.run()
    assert r.environment["weather"] == "crosswind" and r.environment["exceedances"] == []
    assert r.environment["limits"]["max_wind_mps"] == 40.0


def test_main_diagnosis_carries_weather_report():
    from diagnostics import diagnose
    scn = Scenario.for_design(DesignParams(), weather="storm_gusts", t_end=40.0)
    actual = scn.run()
    rep = diagnose(scn.nominal().run(), actual, scn, parametric=False)
    d = rep.to_dict()
    assert d["weather"]["verdict"]["kind"] == "weather" and "WEATHER [external weather severity]" in d["text"]


# ------------------------------------------------------------------ space weather

def test_thermospheric_density_follows_exospheric_temperature():
    assert QUIET.density_scale(500e3) == 1.0 and not QUIET.active
    storm = env.load("geomagnetic_storm", "space_weather")
    assert storm.exospheric_T == pytest.approx(379 + 3.24 * 180 + 1.3 * 240)
    assert storm.density_scale(100e3) == 1.0
    assert 1.0 < storm.density_scale(300e3) < storm.density_scale(500e3)
    assert SpaceWeather(ap=50).density_scale(400e3) < SpaceWeather(ap=150).density_scale(400e3)
    sm = env.load("solar_max", "space_weather")
    assert sm.solar_flux == pytest.approx(1361.0 * 1.001 / 0.983 ** 2)


def test_satellite_space_weather_thermal_power_orbit_and_verdicts():
    from diagnostics.subsystems import diagnose_verification
    from physics.satellite.campaign import run_verification
    from physics.satellite.model import SatDesign
    nom = run_verification()
    storm = run_verification(space_weather="geomagnetic_storm")
    assert storm.metrics["decay_m_per_day"] == pytest.approx(
        nom.metrics["decay_m_per_day"] * storm.design.density_scale, rel=1e-9)
    assert [c.name for c in storm.failed()] == ["orbit decay rate"]
    rep = diagnose_verification(nom, storm)
    assert rep.domain == "external space weather severity" and rep.root_cause["kind"] == "environment"
    hot = run_verification(SatDesign(solar_flux_scale=1.05, albedo=0.4))
    assert hot.metrics["shell_T_max"] > nom.metrics["shell_T_max"]
    weak = run_verification(space_weather="solar_particle_event")
    assert weak.metrics["min_soc"] < nom.metrics["min_soc"]
    # the same storm inside a declared envelope is a design-margin finding
    register_design({"schema": "mergen.design/1", "name": "hst_tough_env", "extends": "hst_satellite",
                     "environment": {"space_weather_limits": {"max_density_scale": 20.0, "max_ap": 300.0}}},
                    source="h.json")
    d = SatDesign.from_preset("hst_tough_env")
    rep2 = diagnose_verification(run_verification(d), run_verification(d, space_weather="geomagnetic_storm"))
    assert rep2.domain == "design margin" and rep2.root_cause["kind"] == "margin"


def test_station_space_weather_drag_and_flux():
    from physics.station import StationDesign, run_station
    d = StationDesign()
    storm = env.load("geomagnetic_storm", "space_weather")
    d2 = storm.apply_station(d)
    assert d2.density_scale == pytest.approx(storm.density_scale(d.altitude))
    n = run_station(d, 1800.0)
    s = run_station(d, 1800.0, space_weather="geomagnetic_storm")
    alt = lambda r: np.linalg.norm(r.y[-1, 0:3]) - R_EARTH
    assert alt(s) < alt(n) - 1.0
    from physics.station.power_thermal import array_power
    assert array_power(d.with_(solar_flux_scale=1.03, array_degradation=0.1), 1.0, {"w": 0.0}) == pytest.approx(
        array_power(d, 1.0, {"w": 0.0}) * 1.03 * 0.9)


# ------------------------------------------------------------------ files / validation

def test_presets_load_and_list():
    names = {w["name"] for w in env.list_weather("weather")}
    assert {"calm", "crosswind", "moderate_crosswind", "wind_shear", "storm_gusts", "icing", "hot_day",
            "cold_dense_day"} <= names
    assert {w["name"] for w in env.list_weather("space_weather")} >= {"quiet", "solar_max", "geomagnetic_storm",
                                                                       "solar_particle_event"}
    assert all("error" not in w for w in env.list_weather())
    assert not any(d["name"] in names for d in list_designs())        # weather files are not designs
    assert env.load("calm") is env.CALM and env.load(None, "space_weather") is env.QUIET


@pytest.mark.parametrize("doc, expect", [
    ({"surface_wind_mps": -3}, "surface_wind_mps: must be within 0–80 (got -3)"),
    ({"surface_wnd_mps": 3}, "surface_wnd_mps: unknown key — did you mean surface_wind_mps"),
    ({"delta_T": float("nan")}, "delta_T: must be finite"),
    ({"cloud_base_m": 3000, "cloud_top_m": 1000}, "cloud_top_m: must not be below cloud_base_m"),
    ({"lwc_gm3": 0.5}, "lwc_gm3: cloud liquid water needs a cloud layer"),
    ({"shear_layers": [{"alt_m": 1000, "thickness_m": 0, "delta_mps": 5, "from_deg": 90}]},
     "shear_layers[0].thickness_m: must be > 0"),
    ({"kind": "space_weather", "ap": 900}, "ap: must be within 0–400"),
    ({"kind": "space_weather", "surface_wind_mps": 3}, "surface_wind_mps: unknown key"),
])
def test_weather_validation_errors(doc, expect):
    with pytest.raises(DesignError) as e:
        env.load({"schema": env.SCHEMA, "name": "bad", **doc}, doc.get("kind", "weather"))
    assert expect in str(e.value) and "invalid" in str(e.value)


def test_unknown_weather_and_bad_environment_section():
    with pytest.raises(DesignError) as e:
        env.load("storm_gust")
    assert "did you mean storm_gusts" in str(e.value)
    with pytest.raises(DesignError) as e:
        register_design({"schema": "mergen.design/1", "name": "bad_env", "extends": "sounding_rocket",
                         "environment": {"weather": {"surface_wind_mps": 500},
                                         "weather_limits": {"max_wind": 10, "density_scale": [1.2, 0.8]}}},
                        source="b.json")
    msg = str(e.value)
    assert "environment.weather.surface_wind_mps: must be within" in msg
    assert "environment.weather_limits.max_wind: unknown key — did you mean max_wind_mps" in msg
    assert "environment.weather_limits.density_scale: must be [low, high]" in msg


# ------------------------------------------------------------------ user-controlled weather

def test_extends_overrides_only_listed_keys():
    w = env.load({"extends": "storm_gusts", "name": "my_storm", "surface_wind_mps": 5.0})
    base = env.load("storm_gusts")
    assert w.surface_wind_mps == 5.0 and w.name == "my_storm"
    assert w.rain_rate_mmh == base.rain_rate_mmh and w.discrete_gusts == base.discrete_gusts
    assert "based on" in w.label
    # partial edits are judged on the merged result: lwc alone is fine when the base has a cloud
    assert env.load({"extends": "icing", "lwc_gm3": 1.5}).lwc_gm3 == 1.5
    with pytest.raises(DesignError) as e:
        env.load({"extends": "icing", "cloud_top_m": 100.0})
    assert "cloud_top_m: must not be below cloud_base_m" in str(e.value)
    with pytest.raises(DesignError) as e:
        env.load({"extends": "storm_gustz"})
    assert "extends: no weather preset or file named 'storm_gustz'" in str(e.value)
    with pytest.raises(DesignError) as e:
        env.load({"extends": "geomagnetic_storm"})          # a space weather is not a weather
    assert "extends:" in str(e.value)


def test_extends_cycle_is_reported(tmp_path, monkeypatch):
    for a, b in (("loop_a", "loop_b"), ("loop_b", "loop_a")):
        (tmp_path / f"{a}.json").write_text(json.dumps({"schema": env.SCHEMA, "name": a, "extends": b}))
    monkeypatch.setenv("MERGEN_DESIGN_PATH", str(tmp_path))
    env.clear_cache()
    with pytest.raises(DesignError) as e:
        env.load("loop_a")
    assert "deeper than" in str(e.value)
    assert {"loop_a", "loop_b"} <= {w["name"] for w in env.list_weather() if "error" in w}


def test_uploaded_weather_is_loadable_by_name():
    w = env.register_weather({"schema": env.SCHEMA, "name": "upl_gale", "extends": "crosswind",
                              "surface_wind_mps": 22.0}, "gale.json")
    assert env.load("upl_gale") is w and w.surface_wind_mps == 22.0
    item = next(x for x in env.list_weather("weather") if x["name"] == "upl_gale")
    assert item["uploaded"] and item["values"]["surface_wind_mps"] == 22.0
    with pytest.raises(DesignError, match="built-in preset"):
        env.register_weather({"name": "storm_gusts", "extends": "calm"})
    with pytest.raises(DesignError, match="only extend a weather by name"):
        env.register_weather({"name": "x1", "extends": "/etc/passwd.json"})
    sw = env.register_weather({"schema": env.SCHEMA, "kind": "space_weather", "name": "upl_storm", "ap": 300.0})
    assert env.load("upl_storm", "space_weather") is sw


def test_example_custom_weathers_load_and_behave():
    items = {w["name"]: w for w in env.list_weather()}
    examples = ["_template", "sea_breeze_afternoon", "gust_front_downburst", "freezing_drizzle", "desert_dust_wind",
                "winter_jet_core", "carrington_class_storm", "solar_minimum_aphelion"]
    for n in examples:
        assert n in items and "error" not in items[n] and not items[n]["preset"], n
    assert not env.load("_template").active                         # template == calm
    assert env.load("winter_jet_core").wind_enu(10000.0)[0] > 80.0
    assert env.load("freezing_drizzle").icing_flux(1000.0, 260.0, 100.0) > 0
    assert env.load("desert_dust_wind").properties(0.0)[2] < 1.0
    storm = env.load("carrington_class_storm", "space_weather").density_scale(420e3)
    assert storm > env.load("geomagnetic_storm", "space_weather").density_scale(420e3)
    assert env.load("solar_minimum_aphelion", "space_weather").density_scale(420e3) < 1.0
    p = DesignParams.from_preset("university_rocket")
    breeze = Scenario.for_design(p, weather="sea_breeze_afternoon", t_end=15.0).run()
    assert breeze.environment["exceedances"] == []                   # an ordinary day: inside the envelope
    burst = Scenario.for_design(p, weather="gust_front_downburst", t_end=15.0).run()
    assert "max_gust_mps" in {e["quantity"] for e in burst.environment["exceedances"]}


@pytest.mark.parametrize("kind", ["weather", "space_weather"])
def test_every_editable_field_round_trips_at_its_slider_limits(kind):
    base = "storm_gusts" if kind == "weather" else "quiet"
    specs = env.field_specs(kind)
    assert len({s["key"] for s in specs}) == len(specs)
    for s in specs:
        for v in (s["min"], s["max"]):
            k, _, rest = s["key"].partition(".")
            if rest:                                                 # first layer of a list
                f = rest.split(".")[1]
                row = {"alt_m": 1000.0, "thickness_m": 300.0, "from_deg": 0.0,
                       "delta_mps" if k == "shear_layers" else "amplitude_mps": 5.0, f: v}
                doc = {"extends": base, k: [row]}
            else:
                doc = {"extends": base, k: v}
            if k in ("cloud_base_m", "cloud_top_m"):                 # keep the cloud layer consistent
                doc.update({"cloud_base_m": 0.0, "lwc_gm3": 0.0} if k == "cloud_top_m" else {"cloud_top_m": 20000.0})
            w = env.load(doc, kind)
            got = getattr(w, k)[0][("alt_m", "thickness_m", "delta_mps" if k == "shear_layers" else "amplitude_mps",
                                    "from_deg").index(rest.split(".")[1])] if rest else getattr(w, k)
            assert got == pytest.approx(v), s["key"]


def test_design_file_inline_weather_may_extend_a_preset():
    register_design({"schema": "mergen.design/1", "name": "gusty_site", "extends": "high_school_rocket",
                     "environment": {"weather": {"extends": "crosswind", "surface_wind_mps": 9.0}}}, source="g.json")
    scn = Scenario.for_design(DesignParams.from_preset("gusty_site"), t_end=3.0)
    assert scn.resolved_weather().surface_wind_mps == 9.0
    with pytest.raises(DesignError) as e:
        register_design({"schema": "mergen.design/1", "name": "gusty_bad", "extends": "high_school_rocket",
                         "environment": {"weather": {"extends": "icing", "cloud_top_m": 10.0}}}, source="g2.json")
    assert "environment.weather.cloud_top_m: must not be below cloud_base_m" in str(e.value)
