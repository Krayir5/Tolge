"""Wind on the UAV / drone (physics/uav.py) and its spinning propellers on the one clock:
v_rel = v_uav − v_wind in the aerodynamics, drift downwind, leaning into the wind, rotor drag,
higher rotor load in gusts, the wind-shift / gust log lines, rpm ∝ √thrust, and propeller
revolutions that follow the simulation clock (❚❚ holds them, 2× runs them twice as fast)."""
from __future__ import annotations

import json
import math
import threading
import time
import urllib.request

import numpy as np
import pytest

from physics import uav as U
from physics.environment import load as load_env
from physics.uav import UavSim, body_to_local, run_script, wind_from_deg

TAKEOFF = [(0.5, {"cmd": "takeoff"})]


def fly(script, t_end, **kw):
    kw.setdefault("birds", False)
    return run_script(UavSim(**kw), script, t_end)


def steady(w, t_end=60, **kw):
    return fly(TAKEOFF, t_end, weather=w, **kw)


# ------------------------------------------------------------------ v_rel and drift
def test_relative_air_is_drone_velocity_minus_wind():
    sim = fly(TAKEOFF + [(10, {"pitch": 0.6})], 20, weather="crosswind")
    f = sim.frame()
    v, w = np.array(f["vel"]), np.array(f["env"]["wind"])
    assert np.allclose(f["air"]["v_rel"], v - w)
    assert f["air"]["airspeed"] == pytest.approx(np.linalg.norm(v - w))
    assert 0 <= f["air"]["edgewise"] <= f["air"]["airspeed"] + 1e-9


def test_alt_hold_drifts_downwind_and_more_in_stronger_wind():
    script = TAKEOFF + [(8, {"mode": "alt_hold"})]
    drift = {}
    for w in ("moderate_crosswind", "crosswind"):
        sim = fly(script, 30, weather=w)
        wind = np.array(sim.frame()["env"]["mean_wind"][:2])
        d = sim.y[:2]
        assert np.dot(d, wind) / (np.linalg.norm(d) * np.linalg.norm(wind)) > 0.95, w   # downwind
        drift[w] = np.linalg.norm(d)
    assert drift["crosswind"] > 1.3 * drift["moderate_crosswind"] > 20


def test_rotor_drag_couples_the_drone_to_the_wind(monkeypatch):
    script = TAKEOFF + [(8, {"mode": "alt_hold"})]
    with_k = fly(script, 14, weather="crosswind")
    monkeypatch.setattr(U, "ROTOR_DRAG_K", 0.0)
    body_only = fly(script, 14, weather="crosswind")
    assert np.linalg.norm(with_k.y[3:5]) > 1.3 * np.linalg.norm(body_only.y[3:5])


def test_hover_leans_into_the_wind_and_works_harder():
    calm, mild, strong = steady("calm"), steady("moderate_crosswind"), steady("crosswind")
    tilt = [s.frame()["air"]["tilt_deg"] for s in (calm, mild, strong)]
    assert tilt[0] < 0.5 < tilt[1] < tilt[2]
    for s in (mild, strong):
        R = body_to_local(*s.y[6:9])
        wind = np.array(s.frame()["env"]["mean_wind"])
        assert float(R[:2, 2] @ wind[:2]) < 0                # thrust tilted upwind
        assert np.hypot(*s.y[:2]) < 3.5                       # and it holds its spot
    # averaged (gusts make the instant noisy); a light wind can even help a little (the tilted
    # rotor's drag has an upward part, like translational lift), a strong one costs power
    power = []
    for s in (calm, mild, strong):
        p = []
        for _ in range(20):
            run_script(s, [], s.t + 1.0)
            p.append(s.frame()["battery"]["power_w"])
        power.append(np.mean(p))
    assert power[2] > 1.03 * power[0] and power[2] > power[1]


def test_gusts_load_the_rotors_more():
    calm, storm = UavSim(birds=False), UavSim(birds=False, weather="storm_gusts")
    thrust = {id(calm): [], id(storm): []}
    for s in (calm, storm):
        run_script(s, TAKEOFF, 15)
        for _ in range(40):
            run_script(s, [], s.t + 1.0)
            thrust[id(s)].append(float(np.sum(s.y[12:12 + s.n])))
    assert np.std(thrust[id(storm)]) > 5 * max(np.std(thrust[id(calm)]), 1e-3)
    assert storm.peak["rotor1"] > calm.peak["rotor1"] + 0.05
    assert storm.peak["motors"] >= calm.peak["motors"]
    assert all(np.isfinite(storm.y))


# ------------------------------------------------------------------ log lines
def test_wind_shift_is_logged_once_per_change_and_throttled():
    w = load_env({"name": "_t_shift", "surface_wind_mps": 2.0,
                  "timeline": [{"t_s": 30.0, "ramp_s": 10.0, "label": "front", "surface_wind_mps": 12.0, "wind_from_deg": 270.0}]})
    sim = fly(TAKEOFF, 90, weather=w)
    shifts = [e for e in sim.log if e["key"] == "windshift"]
    assert 1 <= len(shifts) <= 3
    assert all(30 <= e["t"] <= 60 for e in shifts)
    assert all(b["t"] - a["t"] >= 10 for a, b in zip(shifts, shifts[1:]))
    assert shifts[-1]["level"] == "WARN" and "batıdan" in shifts[-1]["msg"]
    assert "12.0" in shifts[-1]["msg"]


def test_steady_wind_and_the_climb_through_shear_log_no_shift():
    for w in ("crosswind", "moderate_crosswind"):
        assert not [e for e in steady(w).log if e["key"] == "windshift"], w


def test_gusts_are_warned_and_throttled():
    sim = steady("storm_gusts", 90)
    g = [e for e in sim.log if e["key"] == "gust"]
    assert g and all(e["level"] == "WARN" for e in g)
    assert all(b["t"] - a["t"] >= 10 for a, b in zip(g, g[1:]))
    assert not [e for e in steady("calm").log if e["key"] in ("gust", "windshift")]


def test_wind_direction_is_where_it_blows_from():
    assert wind_from_deg([0.0, -5.0, 0.0]) == pytest.approx(0.0)      # blowing south: from the north
    assert wind_from_deg([5.0, 0.0, 0.0]) == pytest.approx(270.0)     # blowing east: from the west


# ------------------------------------------------------------------ rotor speed
def test_rpm_follows_thrust_and_stops_on_the_ground():
    sim = UavSim(birds=False)
    sim.step()
    assert np.all(sim.frame()["rpm"] == np.zeros(4)) or max(sim.frame()["rpm"]) == 0
    run_script(sim, TAKEOFF, 20)
    f = sim.frame()
    rpm = np.array(f["rpm"])
    thrust = np.maximum(sim.y[12:16], 0)
    expect = 60 * sim.rps_max * np.sqrt(thrust / sim.d.motor_max_thrust_n)
    assert np.allclose(rpm, expect)
    assert 3000 < rpm.mean() < 8000                         # a 15 in propeller hovering
    run_script(sim, [(20, {"cmd": "land"})], 50)
    assert sim.on_ground and max(sim.frame()["rpm"]) < 1.0


def test_revolutions_count_on_the_simulation_clock():
    sim = fly(TAKEOFF, 20)
    r0, t0, rps = sim.revs.copy(), sim.t, sim.rps.copy()
    run_script(sim, [], 25)
    assert np.allclose(sim.revs - r0, rps * (sim.t - t0), rtol=0.02)
    hit = fly(TAKEOFF + [(8, {"bird": "rotor2", "bird_mass": 3.0})], 9)   # a lost propeller stops
    assert hit.health["rotor2"] == 0 and hit.rps[1] == 0


# ------------------------------------------------------------------ server: pause and speed
@pytest.fixture()
def post():
    import ui.server as s
    srv = s.make_server(port=0)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{srv.server_address[1]}"

    def _post(path, body=None):
        req = urllib.request.Request(base + path, json.dumps(body or {}).encode(), {"Content-Type": "application/json"})
        return json.loads(urllib.request.urlopen(req, timeout=10).read())
    yield s, _post
    for r in list(s.RUNS.values()):
        r.stop_flag.set()
    srv.shutdown()


def _rate(run, wall=1.0):
    """Revolutions and simulated seconds per wall second."""
    r0, t0 = run.sim.revs.copy(), run.sim.t
    time.sleep(wall)
    return float(np.mean(run.sim.revs - r0)) / wall, (run.sim.t - t0) / wall


def test_propellers_hold_on_pause_and_scale_with_speed(post):
    s, call = post
    rid = call("/api/uav", {"speed": 3})["id"]
    run = s.RUNS[rid]
    call(f"/api/runs/{rid}/control", {"cmd": "takeoff"})
    t0 = time.time()
    while run.sim.t < 18:                                     # settled hover (at 3× to get there)
        assert time.time() - t0 < 20
        time.sleep(0.05)
    call(f"/api/runs/{rid}/clock", {"speed": 1})
    revs1, sim1 = _rate(run)
    call(f"/api/runs/{rid}/clock", {"paused": True})
    time.sleep(0.15)
    held = run.sim.revs.copy()
    time.sleep(0.5)
    assert np.array_equal(run.sim.revs, held)                 # ❚❚: not a single turn more
    frame = json.loads([m for m in run.messages if m.startswith("event: frame")][-1].split("data: ", 1)[1])
    assert len(frame["revs"]) == 4 and min(frame["rpm"]) > 1000   # the scene spins from these
    call(f"/api/runs/{rid}/clock", {"paused": False, "speed": 2})
    revs2, sim2 = _rate(run)
    assert sim2 == pytest.approx(2 * sim1, rel=0.3)
    assert revs2 == pytest.approx(2 * revs1, rel=0.3)         # 2×: twice the turns per wall second
    assert revs2 / sim2 == pytest.approx(revs1 / sim1, rel=0.05)   # the same per simulated second
    call(f"/api/runs/{rid}/stop")
