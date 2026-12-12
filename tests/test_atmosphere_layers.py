"""Five-layer atmosphere: layer placement, US76 references, continuity (C⁰ everywhere, C¹ above 86 km),
solar activity, exobase, rarefied drag / heating, weather fade, telemetry, diagnostics and speed."""
import math
import time

import numpy as np
import pytest

from config import register_design
from config.visual_design import to_physics_design
from diagnostics import diagnose
from diagnostics.atmosphere import assess, layer_exposure
from physics import atmosphere as A
from physics.environment import SpaceWeather, Weather
from physics.gravity import orbit_lifetime_days
from physics.scenario import DesignParams, Scenario
from physics.telemetry import sample_states, series
from tests.test_ground_staging import MERGEN1

T_MIN, T_MAX = A.exospheric_t_inf(70, 5), A.exospheric_t_inf(250, 30)
BOUNDARIES_KM = [11.0191, 20.0631, 32.1619, 47.3501, 51.4125, 71.8020, 86.0, 91.0, 110.0, 120.0, 150.0, 180.0,
                 500.0, 1000.0]


# --- layers and reference values -------------------------------------------------------------------

def test_five_layers_in_order_with_their_bounds():
    z = np.linspace(-500.0, 2000e3, 40001)
    idx = np.array([A.layer_index(x) for x in z])
    assert set(idx) == {0, 1, 2, 3, 4} and np.all(np.diff(idx) >= 0)
    b = A.layer_bounds()
    assert list(b) == list(A.LAYERS)
    for name, (lo, hi) in b.items():
        mid = lo + 1.0 if math.isinf(hi) else 0.5 * (lo + hi)
        assert A.layer(mid) == name
    assert b["troposphere"][1] == pytest.approx(11019.1, abs=1)
    assert b["mesosphere"][1] == 86e3
    assert 400e3 < b["thermosphere"][1] < 600e3          # exobase at the reference sun


@pytest.mark.parametrize("z_km,T_ref", [(0, 288.15), (11.0191, 216.65), (47.3501, 270.65), (86, 186.87),
                                        (100, 195.08), (110, 240.0), (120, 360.0), (200, 854.56), (400, 995.83),
                                        (500, 999.24)])
def test_us76_temperatures(z_km, T_ref):
    assert A.properties(z_km * 1e3)[0] == pytest.approx(T_ref, abs=0.1)


@pytest.mark.parametrize("z_km", [90, 100, 120, 150, 200, 300, 400, 500, 700, 1000])
def test_reference_density_passes_through_table_nodes(z_km):
    row = A._TABLE[A._TABLE[:, 0] == z_km][0]
    assert A.density(z_km * 1e3) == pytest.approx(row[1], rel=1e-9)


def test_composition_pressure_and_sound_speed_above_86_km():
    T, p, rho, a = A.properties(400e3)
    M = A.molar_mass(400e3)
    assert M == pytest.approx(0.01598, rel=1e-3)                 # atomic oxygen dominates
    assert p == pytest.approx(rho * A.R_STAR * T / M)
    assert a == pytest.approx(math.sqrt(5 / 3 * A.R_STAR * T / M), rel=0.02)


# --- continuity ------------------------------------------------------------------------------------

@pytest.mark.parametrize("t_inf", [A.T_INF_REF, T_MIN, T_MAX])
@pytest.mark.parametrize("dT", [0.0, 15.0])
def test_density_and_temperature_continuous_at_every_boundary(t_inf, dT):
    bounds = BOUNDARIES_KM + [A.exobase_altitude(t_inf) / 1e3]
    for zk in bounds:
        z = zk * 1e3
        lo, hi = A.properties(z - 0.01, dT, 1.0, t_inf), A.properties(z + 0.01, dT, 1.0, t_inf)
        assert hi[2] / lo[2] == pytest.approx(1.0, abs=1e-5), zk
        assert hi[0] - lo[0] == pytest.approx(0.0, abs=1e-3), zk
        assert hi[1] / lo[1] == pytest.approx(1.0, abs=1e-5), zk


@pytest.mark.parametrize("t_inf", [A.T_INF_REF, T_MIN, T_MAX])
def test_density_slope_continuous_above_86_km(t_inf):
    """C¹: one-sided d ln ρ/dz agree at the knots (no kinks for RK4 to trip over)."""
    for zk in [86.0, 90.0, 100.0, 120.0, 150.0, 500.0, 700.0, 1000.0]:
        z, h = zk * 1e3, 1.0

        def lr(x):
            return math.log(A.properties(x, t_inf=t_inf)[2])
        left, right = (lr(z) - lr(z - h)) / h, (lr(z + h) - lr(z)) / h
        assert right == pytest.approx(left, rel=2e-3), zk


@pytest.mark.parametrize("t_inf", [A.T_INF_REF, T_MIN, T_MAX])
def test_profile_finite_positive_monotone(t_inf):
    z = np.concatenate([[-1e4, -1.0], np.linspace(0, 3000e3, 30001), [1e7, 1e8]])
    out = np.array([A.properties(x, 0.0, 1.0, t_inf) for x in z])
    assert np.all(np.isfinite(out)) and np.all(out[:, 2] > 0) and np.all(out[:, 0] > 150)
    assert np.all(np.diff(out[:, 2]) <= 0)


def test_rk4_sees_no_density_spikes():
    """A ballistic fall through all layers with RK4 at 1 s: the drag never jumps between steps."""
    beta = 0.01
    r, v = 1200e3, 0.0

    def acc(r_, v_):
        rho = A.properties(r_)[2]
        return -9.80665 * (6371e3 / (6371e3 + r_)) ** 2 + 0.5 * rho * beta * v_ * v_

    drag_prev = None
    for _ in range(1200):
        k1 = (v, acc(r, v))
        k2 = (v + 0.5 * k1[1], acc(r + 0.5 * k1[0], v + 0.5 * k1[1]))
        k3 = (v + 0.5 * k2[1], acc(r + 0.5 * k2[0], v + 0.5 * k2[1]))
        k4 = (v + k3[1], acc(r + k3[0], v + k3[1]))
        r += (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]) / 6
        v += (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1]) / 6
        assert math.isfinite(r) and math.isfinite(v)
        if r <= 0:
            break
        drag = 0.5 * A.properties(r)[2] * beta * v * v
        if drag_prev is not None and drag_prev > 1e-3:
            assert drag / drag_prev < 3.0
        drag_prev = drag
    assert r <= 0


# --- solar activity, exobase, orbital drag -----------------------------------------------------------

def test_solar_activity_scales_only_the_thermosphere():
    for t in (T_MIN, T_MAX):
        assert A.solar_density_ratio(100e3, t) == 1.0
        assert A.properties(80e3, t_inf=t) == A.properties(80e3)
    r_max, r_min = A.solar_density_ratio(400e3, T_MAX), A.solar_density_ratio(400e3, T_MIN)
    assert 2.0 < r_max < 6.0 and 0.08 < r_min < 0.3              # MSIS-class swing at 400 km
    assert A.solar_density_ratio(600e3, T_MAX) > r_max            # grows with altitude…
    assert A.solar_density_ratio(1500e3, T_MAX) < 3 * A.solar_density_ratio(1000e3, T_MAX)   # …then levels off
    assert SpaceWeather(f107=250, ap=30).density_scale(400e3) == pytest.approx(r_max)


def test_exobase_rises_with_solar_activity():
    lo, ref, hi = (A.exobase_altitude(t) for t in (T_MIN, A.T_INF_REF, T_MAX))
    assert 300e3 < lo < ref < hi < 1000e3
    T, _, rho, _ = A.properties(ref)
    assert A.mean_free_path(rho, ref) == pytest.approx(A.scale_height(T, ref), rel=1e-3)


def test_orbit_lifetime_follows_solar_activity():
    life = [orbit_lifetime_days(400, 400, 0.01, t) for t in (T_MIN, A.T_INF_REF, T_MAX)]
    assert life[0] > life[1] > life[2] > 30
    assert 150 < life[1] < 700                                    # ~1 year at 400 km, β = 0.01 m²/kg
    hst = orbit_lifetime_days(540, 540, 0.0052)
    assert 3000 < hst < 20000                                     # decades, HST-like
    assert orbit_lifetime_days(100, 300, 0.01) == 0.0


# --- rarefied flow, heating, exosphere ---------------------------------------------------------------

def test_knudsen_bridge_is_smooth_and_regimes():
    assert A.bridge(1e-4) == 0.0 and A.bridge(100.0) == 1.0
    for k in (A.KN_CONTINUUM, A.KN_FREE):
        assert A.bridge(k * 1.0001) == pytest.approx(A.bridge(k * 0.9999), abs=1e-6)
    ks = np.logspace(-4, 2, 500)
    assert np.all(np.diff([A.bridge(k) for k in ks]) >= 0)
    assert [A.flow_regime(k) for k in (1e-4, 1e-2, 1.0, 50.0)] == ["continuum", "slip", "transitional",
                                                                    "free molecular"]


@pytest.fixture(scope="module")
def m1():
    return register_design(to_physics_design(MERGEN1, "test_layers_m1"))


def _state_at(alt, speed):
    from physics.frames import dcm_to_quat
    y = np.zeros(14)
    y[0:3] = [6378137.0 + alt, 0.0, 0.0]
    y[3:6] = [0.0, speed + 7.292115e-5 * (6378137.0 + alt), 0.0]          # air-relative speed along +y
    y[6:10] = dcm_to_quat(np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]]).T)
    return y


def test_drag_and_heating_per_layer(m1):
    sim = Scenario.for_design(DesignParams.from_preset(m1.ref), t_end=1).simulation()
    dyn = sim.dyn
    y0 = sim.y.copy()
    out = {}
    for alt, v in [(5e3, 300.0), (30e3, 1500.0), (70e3, 3000.0), (150e3, 7500.0), (700e3, 7500.0)]:
        y = y0.copy()
        y[0:13] = _state_at(alt, v)[0:13]           # keep the mass and tank states
        _, d = dyn.evaluate(0.0, y)
        out[A.layer(alt)] = (d["rarefaction"], d["heat_flux"], float(np.linalg.norm(d["terms_trans"]["aero"])))
    assert out["troposphere"][0] == 0.0 and out["stratosphere"][0] == 0.0
    assert out["thermosphere"][0] == 1.0 and out["exosphere"][0] == 1.0
    assert out["exosphere"][2] < 1e-6                                 # collisionless: drag ≈ 0
    assert out["thermosphere"][2] > 1e3 * out["exosphere"][2]
    rho = A.properties(70e3)[2]
    L = 2 * math.sqrt(dyn.vehicle.body.ref_area / math.pi)
    assert out["mesosphere"][1] == pytest.approx(1.7415e-4 * math.sqrt(rho / (0.25 * L)) * 3000.0 ** 3, rel=0.05)
    assert out["exosphere"][1] == pytest.approx(0.5 * A.properties(700e3)[2] * 7500.0 ** 3, rel=1e-6)


def test_weather_acts_low_and_fades_by_the_mesopause():
    wx = Weather(surface_wind_mps=15.0, jet_mps=60.0, gust_sigma_mps=3.0)
    assert np.linalg.norm(wx.wind_enu(11e3)) > 50.0
    assert np.array_equal(wx.wind_enu(40e3), wx.mean_wind(40e3) + wx.gust(40e3))
    assert 0 < np.linalg.norm(wx.wind_enu(70e3)) < np.linalg.norm(wx.mean_wind(70e3))
    assert np.linalg.norm(wx.wind_enu(90e3)) == 0.0
    assert wx.properties(300e3, t_inf=T_MAX)[2] > wx.properties(300e3)[2]


# --- flight: telemetry, live frame, diagnostics ------------------------------------------------------

@pytest.fixture(scope="module")
def flight(m1):
    p = DesignParams.from_preset(m1.ref).with_(launch_lat_deg=40.0, target_perigee_km=200, target_apogee_km=400)
    scn = Scenario.for_design(p, t_end=900)
    return scn, scn.run()


def test_flight_telemetry_walks_up_the_layers(flight):
    scn, r = flight
    ts = np.arange(0.0, r.t[-1], 2.0)
    tel = series(ts, sample_states(r, ts), r.dynamics_at)
    seen = list(dict.fromkeys(A.LAYERS[i] for i in tel["layer"]))
    assert seen == ["troposphere", "stratosphere", "mesosphere", "thermosphere"]
    ex = layer_exposure(tel, ts)
    assert max(ex, key=lambda k: ex[k]["max_q_kpa"]) in ("troposphere", "stratosphere")
    assert ex["thermosphere"]["max_q_kpa"] < 0.5 and "free molecular" in ex["thermosphere"]["regimes"]
    assert ex["troposphere"]["regimes"] == ["continuum"]
    assert all(np.isfinite(tel[k]).all() for k in ("rho", "T_air", "kn", "heat_flux", "drag_accel"))


def test_live_frame_carries_the_air(flight):
    from ui.server import atmosphere_frame
    scn, r = flight
    i = int(np.searchsorted(r.t, 200.0))
    dyn = r.dynamics_at(r.t[i])
    _, d = dyn.evaluate(r.t[i], r.y[i])
    f = atmosphere_frame(dyn, d)
    assert f["layer"] == A.layer(d["alt"]) and f["rho"] == pytest.approx(d["rho"])
    assert f["regime"] in ("transitional", "free molecular") and f["T"] > 186


def test_spent_stage_and_satellite_carry_orbit_lifetime(flight):
    _, r = flight
    h = r.separation["handoff"]
    assert 1 < h["lifetime_days"] < 365
    up = [e for e in r.separation["entities"] if e["name"] == "upper stage"][0]
    if up["status"] == "orbiting":
        assert up["lifetime_days"] > 0


def test_diagnosis_reports_layers_and_onset_layer(flight):
    scn, r = flight
    rep = diagnose(r, r, scn, parametric=False)
    assert rep.atmosphere is not None and "thermosphere" in rep.atmosphere.layers
    assert "ATMOSPHERE LAYERS" in rep.text() and rep.to_dict()["atmosphere"]["onset_layer"] is None

    class Res:            # synthetic residuals: onset high in the exosphere with an aero-dominated budget
        times = np.array([0.0, 1.0, 2.0])
        tel = {"layer": np.array([3, 4, 4]), "alt": np.array([4e5, 6e5, 6e5]), "q_dyn": np.zeros(3),
               "heat_flux": np.zeros(3), "drag_accel": np.zeros(3), "mach": np.zeros(3), "kn": np.full(3, 1e4)}
        actual_tel = nominal_tel = tel
    a = assess(Res(), 1.5, {"dominant_translational": "aero", "dominant_rotational": None})
    assert a.onset_layer == "exosphere" and "collisionless" in a.mechanism and a.notes
    calm = assess(type("R", (), {"times": Res.times, "actual_tel": dict(Res.tel, layer=np.zeros(3, int)),
                                 "nominal_tel": dict(Res.tel, layer=np.zeros(3, int))})(), 0.5, {})
    assert "weather ruled out" in calm.mechanism


# --- low-end speed -----------------------------------------------------------------------------------

def test_atmosphere_is_cheap():
    z = np.linspace(0, 1000e3, 20000)
    for t_inf in (A.T_INF_REF, T_MAX):
        t0 = time.perf_counter()
        for x in z:
            A.properties(x, 5.0, 1.0, t_inf)
        per_call = (time.perf_counter() - t0) / len(z)
        assert per_call < 25e-6, per_call                         # µs-class even on a slow PC
    t0 = time.perf_counter()
    A._exobase.cache_clear()
    A.exobase_altitude(1234.0)
    assert time.perf_counter() - t0 < 0.05
