"""Controllable UAV / drone (physics/uav.py, ui/uav_run.py) and its facility in the main base
(visuals/src/scene/mainBase.js): takeoff, the pilot's inputs, hold modes, weather (wind, rain,
icing, a weather change during the flight), bird strikes and damage, battery, crash, the INFO /
WARN / CRIT log, the server session (controls, ❚❚ and 1×/2×/3×, bird trigger), the presets of
the Üretim builder, and the UAV pad's place in the single compact map.

Each flight is a few simulated minutes at most: the whole file runs in seconds."""
from __future__ import annotations

import json
import math
import re
import threading
import time
import urllib.request
from pathlib import Path

import numpy as np
import pytest

from config.schema import DesignError
from physics import uav as U
from physics.environment import load as load_env
from physics.uav import TAKEOFF_ALT_M, UavDesign, UavSim, run_script

ROOT = Path(__file__).resolve().parents[1]
MAIN_BASE = ROOT / "visuals" / "src" / "scene" / "mainBase.js"
PRESETS = ROOT / "visuals" / "src" / "design" / "uav_presets.js"


def fly(script, t_end, **kw):
    kw.setdefault("birds", False)
    design = kw.pop("design", None)
    sim = UavSim(design, **kw)
    return run_script(sim, script, t_end)


def levels(sim, level):
    return [e for e in sim.log if e["level"] == level]


def heading_deg(sim):
    return math.degrees(sim.y[8]) % 360.0


# ------------------------------------------------------------------ design
def test_design_numbers_and_validation():
    d = UavDesign()
    s = d.summary()
    assert s["mass_kg"] == pytest.approx(3.88)
    assert 2.5 < s["thrust_to_weight"] < 4.0
    assert 20 < s["hover_endurance_min"] < 40
    assert UavDesign.from_dict(d.to_dict()) == d
    for bad in ({"rotors": 5}, {"battery_wh": -1}, {"arm_m": float("nan")}, {"max_tilt_deg": 60}):
        with pytest.raises(DesignError):
            UavDesign.from_dict(bad)


def _presets():
    src = PRESETS.read_text()
    out = {}
    for key, body in re.findall(r"(\w+): \{\n(.*?)\n  \}", src, re.S):
        kv = {k: float(v) for k, v in re.findall(r"(\w+): ([\d.]+)", body)}
        kv["name"] = re.search(r"name: '([^']+)'", body).group(1)
        out[key] = UavDesign.from_dict(kv)
    return out


def test_builder_presets_parse_and_k4_is_the_physics_default():
    p = _presets()
    assert set(p) == {"k4_gozcu", "h6_tasiyici", "v4_kanatli"}
    k4 = p["k4_gozcu"]
    assert k4 == UavDesign()
    assert p["h6_tasiyici"].rotors == 6 and p["v4_kanatli"].wing_area_m2 > 0


@pytest.mark.parametrize("key", ["k4_gozcu", "h6_tasiyici", "v4_kanatli"])
def test_every_preset_takes_off_cruises_and_lands(key):
    d = _presets()[key]
    sim = fly([(0.5, {"cmd": "takeoff"}), (12, {"pitch": 0.8}), (22, {"pitch": 0}), (32, {"cmd": "land"})], 60, design=d)
    assert sim.terminal is None and sim.landings == 1 and not sim.armed
    assert sim.max_alt == pytest.approx(TAKEOFF_ALT_M, abs=1.0)
    assert sim.distance_m > 60
    assert np.all(np.isfinite(sim.y))


# ------------------------------------------------------------------ takeoff and control inputs
def test_takeoff_climbs_to_15_m_and_holds_the_spot():
    sim = fly([(0.5, {"cmd": "takeoff"})], 30)
    f = sim.frame()
    assert f["alt"] == pytest.approx(TAKEOFF_ALT_M, abs=0.3)
    assert np.hypot(*f["enu"][:2]) < 0.3
    assert f["mode"] == "hover" and f["armed"] and not f["on_ground"]
    assert [e["key"] for e in sim.log][:2] == ["takeoff", "liftoff"]


def test_stays_on_the_pad_until_takeoff():
    sim = fly([], 10)
    assert sim.y[2] == 0.0 and sim.on_ground and not sim.armed
    assert sim.frame()["battery"]["soc"] > 0.99


def test_pitch_moves_forward_roll_sideways_yaw_turns():
    base = [(0.5, {"cmd": "takeoff"})]
    fwd = fly(base + [(12, {"pitch": 0.8})], 20)
    assert fwd.y[1] > 40 and abs(fwd.y[0]) < 3          # heading north: forward = north
    back = fly(base + [(12, {"pitch": -0.8})], 20)
    assert back.y[1] < -40
    right = fly(base + [(12, {"roll": 0.8})], 20)
    assert right.y[0] > 40 and abs(right.y[1]) < 3      # right of north = east
    yaw = fly(base + [(12, {"yaw": 0.5}), (14, {"yaw": 0})], 18)
    assert 90 < heading_deg(yaw) < 150                  # 60 °/s for 2 s, plus the motor lag
    turned = fly(base + [(12, {"yaw": 0.5}), (13.5, {"yaw": 0}), (16, {"pitch": 0.8})], 24)
    assert turned.y[0] > 20                              # after turning right, forward is to the east


def test_throttle_climbs_in_alt_hold_and_holds_the_new_altitude():
    sim = fly([(0.5, {"cmd": "takeoff"}), (10, {"mode": "alt_hold", "throttle": 1.0}), (14, {"throttle": 0})], 25)
    assert 30 < sim.y[2] < 40
    z = sim.y[2]
    run_script(sim, [], 35)
    assert sim.y[2] == pytest.approx(z, abs=0.5)


def test_manual_mode_sticks_are_tilt_and_collective():
    sim = fly([(0.5, {"cmd": "takeoff"}), (10, {"mode": "manual"}), (10.5, {"pitch": 0.5})], 12)
    assert math.degrees(sim.y[7]) == pytest.approx(-15, abs=2)     # nose down 15° = half of 30°
    sim = fly([(0.5, {"cmd": "takeoff"}), (10, {"mode": "manual", "throttle": 0.5})], 14)
    assert sim.y[5] > 2                                              # collective above hover: climbing


def test_bad_inputs_are_rejected():
    sim = UavSim(birds=False)
    with pytest.raises(ValueError):
        sim.set_controls({"pitch": float("nan")})
    with pytest.raises(ValueError):
        sim.set_mode("autopilot")
    with pytest.raises(ValueError):
        sim.command("loop")
    sim.set_controls({"pitch": 7})
    assert sim.controls["pitch"] == 1.0


def test_land_descends_gently_and_disarms():
    sim = fly([(0.5, {"cmd": "takeoff"}), (15, {"cmd": "land"})], 45)
    assert sim.on_ground and not sim.armed and sim.landings == 1 and sim.terminal is None
    assert any(e["key"] == "landed" for e in sim.log)
    assert sim.health["frame"] == 1.0


# ------------------------------------------------------------------ weather
def test_hover_holds_position_in_a_crosswind():
    sim = fly([(0.5, {"cmd": "takeoff"})], 60, weather="crosswind")
    f = sim.frame()
    assert f["env"]["wind_mps"] > 10
    assert np.hypot(*f["enu"][:2]) < 3.0 and abs(f["alt"] - TAKEOFF_ALT_M) < 1.0


def test_alt_hold_drifts_with_the_wind_hover_does_not():
    drift = fly([(0.5, {"cmd": "takeoff"}), (8, {"mode": "alt_hold"})], 40, weather="crosswind")
    hold = fly([(0.5, {"cmd": "takeoff"})], 40, weather="crosswind")
    assert np.hypot(*drift.y[:2]) > 5 * max(np.hypot(*hold.y[:2]), 1.0)


def test_thinner_air_needs_more_power():
    lo = fly([(0.5, {"cmd": "takeoff"})], 20)
    hi = fly([(0.5, {"cmd": "takeoff"})], 20, elevation_m=3000)
    assert hi.frame()["battery"]["power_w"] > 1.1 * lo.frame()["battery"]["power_w"]


def test_rain_over_the_sealing_limit_damages_avionics_with_a_warning():
    sim = fly([(0.5, {"cmd": "takeoff"})], 60, weather="storm_gusts")
    assert sim.health["avionics"] < 1.0
    rain = [e for e in sim.log if e["key"] == "rain"]
    assert rain and rain[0]["level"] == "WARN" and rain[0]["part"] == "avionics"
    assert len(rain) <= 60 / 15 + 1                      # throttled: one line per 15 s
    calm = fly([(0.5, {"cmd": "takeoff"})], 60)
    assert calm.health["avionics"] == 1.0


def test_icing_in_cold_cloud_cuts_rotor_thrust():
    w = load_env({"name": "_t_ice", "cloud_base_m": 0.0, "cloud_top_m": 2000.0, "lwc_gm3": 0.8, "delta_T": -25.0})
    sim = fly([(0.5, {"cmd": "takeoff"})], 120, weather=w)
    assert sim.ice > 0.05
    assert any(e["key"] == "ice" and e["level"] == "WARN" for e in sim.log)


def test_cold_battery_holds_less_energy():
    warm = UavSim(birds=False)
    cold = UavSim(birds=False, weather=load_env({"name": "_t_cold", "delta_T": -30.0}))
    for s in (warm, cold):
        s.step()
    assert cold._capacity_wh() < 0.85 * warm._capacity_wh()


def test_weather_changing_during_the_flight_reaches_the_drone():
    w = load_env({"name": "_t_front", "surface_wind_mps": 0.0,
                  "timeline": [{"t_s": 30.0, "ramp_s": 10.0, "label": "front", "surface_wind_mps": 14.0,
                                "rain_rate_mmh": 30.0}]})
    sim = UavSim(birds=False, weather=w)
    run_script(sim, [(0.5, {"cmd": "takeoff"})], 25)
    assert sim.frame()["env"]["wind_mps"] < 0.5 and sim.frame()["env"]["rain_mmh"] == 0
    assert not [e for e in sim.log if e["level"] == "WARN"]
    run_script(sim, [], 80)
    f = sim.frame()
    assert f["env"]["wind_mps"] > 10 and f["env"]["rain_mmh"] == pytest.approx(30.0)
    assert any(e["key"] == "rain" for e in sim.log)
    assert np.hypot(*f["enu"][:2]) < 4.0                  # still holding its spot


# ------------------------------------------------------------------ bird strikes and damage
def test_bird_strike_damages_the_part_it_hits_and_logs():
    sim = fly([(0.5, {"cmd": "takeoff"}), (10, {"bird": "frame", "bird_mass": 0.6})], 15)
    assert sim.health["frame"] < 1.0 and sim.strikes[0]["part"] == "frame"
    e = [x for x in sim.log if "bird" in x][0]
    assert e["level"] == "WARN" and "Kuş çarpması" in e["msg"]
    row = [c for c in sim.components() if c["id"] == "frame"][0]
    assert row["peak"] > 0 and "Kuş çarpması" in row["cause"]


def test_heavy_bird_takes_a_rotor_quad_falls_hexa_lands():
    hit = [(0.5, {"cmd": "takeoff"}), (8, {"bird": "rotor2", "bird_mass": 2.0}), (12, {"cmd": "land"})]
    quad = fly(hit, 40)
    assert quad.health["rotor2"] == 0.0 and quad.terminal == "crash"
    crit = [e["msg"] for e in levels(quad, "CRIT")]
    assert any("Kuş çarpması" in m for m in crit) and any("düştü" in m for m in crit)
    hexa = fly(hit, 40, design=_presets()["h6_tasiyici"])
    assert hexa.health["rotor2"] == 0.0 and hexa.terminal is None and hexa.landings == 1


def test_random_birds_only_low_down(monkeypatch):
    monkeypatch.setattr(U, "BIRD_RATE_PER_KM", 50.0)
    low = fly([(0.5, {"cmd": "takeoff"}), (10, {"pitch": 0.6})], 30, birds=True, seed=3)
    assert len(low.strikes) >= 1 and all(s["t"] > 1 for s in low.strikes)
    high = fly([(0.5, {"cmd": "takeoff"}), (1, {"mode": "alt_hold", "throttle": 1.0}), (45, {"throttle": 0})], 46)
    assert high.y[2] > U.BIRD_TOP_M + 20
    high.birds = True                                     # birds on only now, above them
    run_script(high, [(46, {"pitch": 0.6})], 80)
    assert high.distance_m > 300 and not high.strikes
    with pytest.raises(ValueError):
        UavSim().bird("tail")


def test_hard_landing_and_crash():
    sim = fly([(0.5, {"cmd": "takeoff"}), (10, {"mode": "manual", "throttle": -1.0})], 20)
    assert sim.terminal == "crash" and not sim.armed
    assert all(sim.health[f"rotor{k}"] == 0 for k in range(1, 5))
    assert any(e["key"] == "crash" and e["level"] == "CRIT" for e in sim.log)
    s = sim.summary()
    assert s["terminal"] == "crash" and s["finite"]


def test_battery_drains_warns_and_runs_out():
    sim = fly([(0.5, {"cmd": "takeoff"})], 240, design=UavDesign(battery_wh=24.0))
    keys = [e["key"] for e in sim.log]
    assert "soc30" in keys and "soc15" in keys and "empty" in keys
    assert sim.terminal == "crash" or sim.on_ground
    assert np.all(np.isfinite(sim.y))


def test_log_lines_are_throttled_per_key():
    sim = UavSim(birds=False)
    for k in range(100):
        sim.t = k * 0.1
        sim._log("WARN", "x", "aynı uyarı")
    assert len(sim.log) == 2                              # t = 0 and t = 5 s


def test_long_flight_stays_finite_and_cheap():
    t0 = time.perf_counter()
    sim = fly([(0.5, {"cmd": "takeoff"}), (5, {"pitch": 0.7, "yaw": 0.2}), (200, {"pitch": 0, "yaw": 0})], 300,
              weather="squall_line", birds=True, seed=5)
    assert np.all(np.isfinite(sim.y)) and all(np.isfinite(c["load"]) for c in sim.components())
    assert time.perf_counter() - t0 < 10                  # 300 simulated seconds in a few wall seconds


# ------------------------------------------------------------------ server session
@pytest.fixture()
def server():
    import ui.server as s
    srv = s.make_server(port=0)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{srv.server_address[1]}"

    def post(path, body=None):
        req = urllib.request.Request(base + path, json.dumps(body or {}).encode(), {"Content-Type": "application/json"})
        try:
            return json.loads(urllib.request.urlopen(req, timeout=10).read())
        except urllib.error.HTTPError as exc:
            return {"status": exc.code, **json.loads(exc.read())}
    yield s, post
    for r in list(s.RUNS.values()):
        r.stop_flag.set()
    srv.shutdown()


def _wait(cond, timeout=10):
    t0 = time.time()
    while not cond():
        assert time.time() - t0 < timeout
        time.sleep(0.02)


def test_server_session_controls_clock_bird_and_stop(server):
    s, post = server
    rid = post("/api/uav", {"speed": 3, "weather": "calm"})["id"]
    run = s.RUNS[rid]
    assert post(f"/api/runs/{rid}/control", {"cmd": "takeoff"})["armed"]
    _wait(lambda: run.sim.y[2] > 14)
    r = post(f"/api/runs/{rid}/trigger", {"type": "bird", "part": "battery"})
    assert r["ok"] and r["strike"]["part"] == "battery"
    assert post(f"/api/runs/{rid}/control", {"pitch": 0.5, "mode": "hover"})["controls"]["pitch"] == 0.5
    st = post(f"/api/runs/{rid}/clock", {"paused": True})
    assert st["paused"]
    t1 = run.sim.t
    time.sleep(0.3)
    assert run.sim.t == t1                                # ❚❚ holds the physics
    st = post(f"/api/runs/{rid}/clock", {"paused": False, "speed": 10})
    assert st["speed"] == 3.0                             # 1× / 2× / 3×: capped at 3
    assert post(f"/api/runs/{rid}/control", {"pitch": "x"}).get("status") == 400
    post(f"/api/runs/{rid}/stop")
    _wait(lambda: run.finished)
    kinds = [m.split("\n")[0] for m in run.messages if m]
    assert kinds[0] == "event: uav" and "event: done" in kinds and "event: frame" in kinds
    done = json.loads([m for m in run.messages if m.startswith("event: done")][0].split("data: ", 1)[1])
    assert done["reason"] == "stopped" and len(done["strikes"]) == 1
    frame = json.loads([m for m in run.messages if m.startswith("event: frame")][-1].split("data: ", 1)[1])
    assert {c["id"] for c in frame["components"]} >= {"frame", "rotor1", "motors", "avionics", "battery"}
    events = [json.loads(m.split("data: ", 1)[1]) for m in run.messages if m.startswith("event: event")]
    assert any("Kuş çarpması" in e.get("msg", "") and e["level"] in ("WARN", "CRIT") for e in events)


def test_server_rejects_bad_requests_and_birds_on_the_ground(server):
    s, post = server
    assert post("/api/uav", {"design": {"rotors": 3}})["status"] == 400
    assert post("/api/uav", {"weather": "no_such_weather"})["status"] in (400, 404)
    rid = post("/api/uav", {})["id"]
    assert post(f"/api/runs/{rid}/trigger", {"type": "bird"})["ok"] is False
    assert post(f"/api/runs/{rid}/trigger", {"type": "debris"})["status"] == 400
    rid2 = post("/api/uav", {})["id"]                     # one run at a time: the first one ends
    assert rid2 != rid and rid not in s.RUNS


def test_crash_ends_the_session(server):
    s, post = server
    rid = post("/api/uav", {"speed": 3})["id"]
    run = s.RUNS[rid]
    post(f"/api/runs/{rid}/control", {"cmd": "takeoff"})
    _wait(lambda: run.sim.y[2] > 10)
    post(f"/api/runs/{rid}/control", {"mode": "manual", "throttle": -1})
    _wait(lambda: run.finished, timeout=15)
    done = json.loads([m for m in run.messages if m.startswith("event: done")][0].split("data: ", 1)[1])
    assert done["reason"] == "crash"


def test_old_frames_are_blanked_to_bound_memory(monkeypatch):
    from ui import uav_run
    monkeypatch.setattr(uav_run, "KEEP_FRAMES", 5)
    run = uav_run.UavRun(UavDesign(), load_env("calm"), 0.0, 1.0, False, False, 1, lambda x: x)
    for k in range(20):
        run.push("frame", {"k": k})
    run.push("event", {"e": 1})
    assert len(run.messages) == 21
    assert sum(1 for m in run.messages if m) == 6         # 5 frames + the event; indices kept


# ------------------------------------------------------------------ the facility in the main base
def _base_layout():
    src = MAIN_BASE.read_text()
    spots = [dict(id=i, e=float(e), n=float(n), r=float(r)) for i, e, n, r in
             re.findall(r"\{ id: '([\w-]+)', name: '[^']*', e: (-?[\d.]+), n: (-?[\d.]+), r: ([\d.]+) \}", src)]
    pad = re.search(r"export const UAV_PAD = \{ e: (-?[\d.]+), n: (-?[\d.]+), size: ([\d.]+) \}", src)
    hangar = re.search(r"export const UAV_HANGAR = \{ e: -?[\d.]+ \+ (\d+), n: (-?[\d.]+), w: (\d+), d: (\d+)", src)
    level = float(re.search(r"export const BASE_LEVEL_M = (\d+)", src).group(1))
    clear = src[src.index("export function baseClearings"):]
    lines = []
    for pts, r in re.findall(r"line\((\[\[.*?\]\]), (\d+)\);", clear):
        if "UAV_PAD" in pts:
            continue
        lines.append((json.loads(pts), float(r)))
    return spots, pad, hangar, level, lines


def _seg_dist(p, a, b):
    p, a, b = map(np.asarray, (p, a, b))
    ab = b - a
    t = np.clip(np.dot(p - a, ab) / max(np.dot(ab, ab), 1e-9), 0, 1)
    return float(np.linalg.norm(p - (a + t * ab)))


def test_uav_pad_is_inside_the_one_base_and_clear_of_everything():
    spots, pad, hangar, level, lines = _base_layout()
    assert pad and hangar
    e, n, size = map(float, pad.groups())
    uav = [s for s in spots if s["id"] == "uav"]
    assert len(uav) == 1 and (uav[0]["e"], uav[0]["n"]) == (e, n)
    # the hangar beside the pad, the whole facility inside the graded base
    dx, hn, hw, hd = map(float, hangar.groups())
    reach = max(np.hypot(e, n) + uav[0]["r"], np.hypot(e + dx, hn) + max(hw, hd))
    assert reach < level - 500
    assert dx - hw / 2 > size / 2                         # hangar does not overlap the pad
    # away from the rocket pad's hazard area and every other spot (no ground overlap)
    pad_a = [s for s in spots if s["id"] == "pad-a"][0]
    assert np.hypot(e - pad_a["e"], n - pad_a["n"]) > 800
    for s in spots:
        if s["id"] != "uav":
            assert np.hypot(e - s["e"], n - s["n"]) > s["r"] + uav[0]["r"] + 50, s["id"]
    # no road, crawlerway or runway runs across it
    for pts, r in lines:
        for a, b in zip(pts, pts[1:]):
            assert _seg_dist((e, n), a, b) > r + size, (pts, r)


def test_one_compact_map_is_kept():
    src = MAIN_BASE.read_text()
    assert src.count("export const BASE_SPOTS") == 1 and src.count("{ id: 'uav'") == 1
    assert "export function buildBaseMesh" in src         # the facility is part of the one base mesh
