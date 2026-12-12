import json
import threading
import urllib.request

import pytest

from ui.server import make_server


@pytest.fixture(scope="module")
def base_url():
    srv = make_server(port=0)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    yield f"http://127.0.0.1:{srv.server_address[1]}"
    srv.shutdown()


def _get(url):
    with urllib.request.urlopen(url, timeout=10) as r:
        return r.status, r.read()


def _post(url, body):
    req = urllib.request.Request(url, json.dumps(body).encode(), {"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=10) as r:
        return json.loads(r.read())


def _events(base, run_id, on_frame=None):
    """Yield (event, data) from the SSE stream until 'end'."""
    with urllib.request.urlopen(f"{base}/api/runs/{run_id}/stream", timeout=60) as r:
        ev = None
        for raw in r:
            line = raw.decode().rstrip("\n")
            if line.startswith("event: "):
                ev = line[7:]
            elif line.startswith("data: "):
                data = json.loads(line[6:])
                yield ev, data
                if ev == "end":
                    return


def test_static_and_config(base_url):
    status, html = _get(base_url + "/")
    assert status == 200 and b"<canvas" in html
    cfg = json.loads(_get(base_url + "/api/config")[1])
    assert "thrust_scale" in cfg["params"] and cfg["backend"]["name"] in ("numpy", "cupy")
    assert cfg["parts"] == ["fin_py", "fin_my", "fin_pz", "fin_mz"]


def test_path_traversal_blocked(base_url):
    with pytest.raises(urllib.error.HTTPError) as e:
        _get(base_url + "/../physics/guard.py")
    assert e.value.code == 404


def test_scheduled_run_streams_frames_events_and_report(base_url):
    rid = _post(base_url + "/api/runs", {"t_end": 10.0, "speed": 0, "parametric": False,
                                         "events": [{"type": "bird", "t": 8.0, "part": "fin_py"}]})["id"]
    seen = {}
    for ev, data in _events(base_url, rid):
        seen.setdefault(ev, []).append(data)
    assert "error" not in seen, seen.get("error")
    assert len(seen["frame"]) >= 90
    kinds = [e["kind"] for e in seen["event"]]
    assert kinds == ["impact", "detach"] and seen["event"][0]["fractured"]
    last = seen["frame"][-1]
    assert "fin_py" not in last["parts"]
    rep = seen["report"][0]
    assert rep["anomaly"] and rep["root_cause"]["design_parameter"] == "fin_strength"


def test_live_trigger_injects_detachment(base_url):
    rid = _post(base_url + "/api/runs", {"t_end": 4.0, "speed": 4.0, "parametric": False, "low_power": True})["id"]
    triggered = False
    events = []
    for ev, data in _events(base_url, rid):
        if ev == "frame" and not triggered and data["t"] > 1.0:
            _post(f"{base_url}/api/runs/{rid}/trigger", {"type": "detach", "part": "fin_mz"})
            triggered = True
        if ev == "event":
            events.append(data)
    assert triggered
    assert [e["kind"] for e in events] == ["detach"] and events[0]["t"] > 1.0


# ---------------------------------------------------------------- station mode

def test_station_page_and_config(base_url):
    status, html = _get(base_url + "/station")
    assert status == 200 and b"station.js" in html
    cfg = json.loads(_get(base_url + "/api/station/config")[1])
    assert {"thruster_offset_z", "radiator_area", "wheel_h_max"} <= set(cfg["params"])
    assert set(cfg["detachable"]) == {"array_p1", "array_p2", "array_s1", "array_s2", "radiator_p", "radiator_s"}
    assert cfg["period_s"] > 5000 and set(cfg["ports"]) == {"fwd", "aft", "nadir"}


def test_station_run_streams_frames_events_and_diagnosis(base_url):
    rid = _post(base_url + "/api/station/runs", {
        "orbits": 0.5, "speed": 0, "parametric": True, "params": {"thruster_offset_z": 0.1},
        "events": [{"type": "reboost", "t": 600, "duration": 600},
                   {"type": "dock", "t": 1200, "name": "cargo", "port": "nadir", "mass": 7000},
                   {"type": "detach", "t": 1800, "part": "radiator_s"}]})["id"]
    seen = {}
    for ev, data in _events(base_url, rid):
        seen.setdefault(ev, []).append(data)
    assert "error" not in seen, seen.get("error")
    assert len(seen["frame"]) >= 130 and seen["nominal"][0]["r_km"]
    assert [e["kind"] for e in seen["event"]] == ["reboost", "dock", "detach"]
    last = seen["frame"][-1]
    assert "radiator_s" not in last["parts"] and [v["name"] for v in last["visitors"]] == ["cargo"]
    assert last["mass"] > 120e3 and last["att_err"] > 2.0          # offset thrust line tumbles the station
    rc = seen["report"][0]["root_cause"]
    assert rc["design_parameter"] == "thruster_offset_z"            # planned dock is not blamed; detach is secondary


def test_station_live_trigger(base_url):
    rid = _post(base_url + "/api/station/runs", {"orbits": 0.25, "speed": 2000, "parametric": False, "low_power": True})["id"]
    triggered, events = False, []
    for ev, data in _events(base_url, rid):
        if ev == "frame" and not triggered and data["t"] > 200:
            r = _post(f"{base_url}/api/runs/{rid}/trigger", {"type": "detach", "part": "array_s2"})
            assert r["ok"] and r["t"] > 200
            triggered = True
        if ev == "event":
            events.append(data)
        if ev == "report":
            assert data["root_cause"]["kind"] == "event"
    assert triggered and [e["kind"] for e in events] == ["detach"] and events[0]["part"] == "array_s2"


def test_station_rejects_unknown_event(base_url):
    with pytest.raises(urllib.error.HTTPError) as e:
        _post(base_url + "/api/station/runs", {"events": [{"type": "warp", "t": 1}]})
    assert e.value.code == 400


def test_station_cli(tmp_path, capsys):
    from ui.station_cli import main
    out = tmp_path / "tel.csv"
    assert main(["--orbits", "0.3", "--set", "radiator_area=45", "--csv", str(out)]) == 0
    text = capsys.readouterr().out
    assert "thermal design" in text and out.read_text().startswith("t,alt,")


# ---------------------------------------------------------------- design files

def test_designs_listing_and_per_design_config(base_url):
    designs = json.loads(_get(base_url + "/api/designs?kind=rocket")[1])["designs"]
    names = {d["name"] for d in designs}
    assert {"sounding_rocket", "high_school_rocket", "university_rocket"} <= names
    cfg = json.loads(_get(base_url + "/api/config?design=high_school_rocket")[1])
    assert cfg["design"]["ref"] == "high_school_rocket" and cfg["t_end"] == 25.0
    assert cfg["params"]["fin_strength"]["default"] == 400.0 and cfg["params"]["fin_strength"]["max"] == 2000.0
    assert len(cfg["fins"]) == 4 and cfg["geometry"]["length"] == 1.6
    st = json.loads(_get(base_url + "/api/station/config?design=station_third_radiator")[1])
    assert "radiator_z" in st["detachable"] and st["params"]["radiator_area"]["default"] == 45.0
    with pytest.raises(urllib.error.HTTPError) as e:
        _get(base_url + "/api/config?design=space_station")         # wrong kind
    assert e.value.code == 400


def test_design_upload_validates_and_registers(base_url):
    bad = "schema: mergen.design/1\nname: up_bad\nextends: sounding_rocket\nparams:\n  thrust_scale: -1\n"
    with pytest.raises(urllib.error.HTTPError) as e:
        _post(base_url + "/api/designs", {"text": bad, "filename": "up_bad.yaml"})
    body = json.loads(e.value.read())
    assert e.value.code == 400 and body["problems"] == ["params.thrust_scale: must be > 0 (got -1)"]
    good = {"schema": "mergen.design/1", "name": "up_light", "extends": "sounding_rocket",
            "components": [{"name": "core", "mass": 700.0}]}
    r = _post(base_url + "/api/designs", {"doc": good, "filename": "up_light.json"})
    assert r["ok"] and r["design"]["kind"] == "rocket"
    rid = _post(base_url + "/api/runs", {"design": "up_light", "t_end": 2.0, "speed": 0, "parametric": False})["id"]
    frames = [d for ev, d in _events(base_url, rid) if ev == "frame"]
    assert frames and 2770.0 < frames[0]["mass"] < 2780.0          # 100 kg lighter core than the preset (2880 kg)


def test_crewed_run_streams_crew_events_and_report(base_url):
    cfg = json.loads(_get(base_url + "/api/config?design=crewed_hop")[1])
    assert [c["name"] for c in cfg["crew"]] == ["commander", "passenger"] and "chute_area_scale" in cfg["params"]
    assert "chute_area_scale" not in json.loads(_get(base_url + "/api/config")[1])["params"]   # uncrewed: no crew sliders
    rid = _post(base_url + "/api/runs", {"design": "crewed_hop", "params": {"pitch_kick_deg": 3.0}, "events": [],
                                         "t_end": 60.0, "speed": 0, "parametric": False})["id"]
    evs = list(_events(base_url, rid))
    kinds = [(d.get("kind"), d.get("event") or d.get("cause")) for ev, d in evs if ev == "event"]
    assert ("proximity", "collision") in kinds and ("crew", "collision") in kinds
    frames = [d for ev, d in evs if ev == "frame"]
    assert frames[-1]["t"] < 21.0 and frames[-1]["crew"]["worst"] == "fatal"
    rep = next(d for ev, d in evs if ev == "report")
    assert rep["crew"]["cause"]["design_parameter"] == "pitch_kick_deg"


def test_weather_listing_and_windy_run(base_url):
    wx = json.loads(_get(base_url + "/api/weather?kind=weather")[1])["weather"]
    assert {"calm", "storm_gusts", "icing"} <= {w["name"] for w in wx}
    sw = json.loads(_get(base_url + "/api/weather?kind=space_weather")[1])["weather"]
    assert "geomagnetic_storm" in {w["name"] for w in sw}
    with pytest.raises(urllib.error.HTTPError) as e:
        _post(base_url + "/api/runs", {"weather": "hurricane", "t_end": 5.0, "speed": 0})
    assert e.value.code == 400 and "no weather preset" in json.loads(e.value.read())["error"]
    rid = _post(base_url + "/api/runs", {"design": "high_school_rocket", "weather": "storm_gusts", "events": [],
                                         "t_end": 10.0, "speed": 0, "parametric": False})["id"]
    evs = list(_events(base_url, rid))
    assert any(ev == "event" and d["kind"] == "rail_exit" for ev, d in evs)
    frames = [d for ev, d in evs if ev == "frame"]
    assert frames[-1]["wind"] > 0
    rep = next(d for ev, d in evs if ev == "report")
    assert rep["weather"]["weather"] == "storm_gusts" and rep["weather"]["exceedances"]


def test_weather_editor_api_upload_and_inline_run(base_url):
    js = json.loads(_get(base_url + "/api/weather?kind=weather")[1])
    keys = {f["key"] for f in js["fields"]}
    assert {"surface_wind_mps", "discrete_gusts.0.amplitude_mps", "rain_rate_mmh"} <= keys
    calm = next(w for w in js["weather"] if w["name"] == "calm")
    assert calm["values"]["surface_wind_mps"] == 0.0
    up = _post(base_url + "/api/weather", {"filename": "my_gale.yaml",
                                           "text": "name: srv_gale\nextends: crosswind\nsurface_wind_mps: 21\n"})
    assert up["ok"] and up["kind"] == "weather"
    assert "srv_gale" in {w["name"] for w in json.loads(_get(base_url + "/api/weather?kind=weather")[1])["weather"]}
    with pytest.raises(urllib.error.HTTPError) as e:
        _post(base_url + "/api/weather", {"doc": {"name": "bad_wx", "surface_wind_mps": 500}})
    assert e.value.code == 400
    rid = _post(base_url + "/api/runs", {"design": "high_school_rocket", "events": [], "t_end": 5.0, "speed": 0,
                                         "parametric": False,
                                         "weather": {"extends": "srv_gale", "name": "srv_gale_custom", "delta_T": 10}})["id"]
    rep = next(d for ev, d in _events(base_url, rid) if ev == "report")
    assert rep["weather"]["weather"] == "srv_gale_custom" and rep["weather"]["exposure"]["delta_T_K"] == 10
    with pytest.raises(urllib.error.HTTPError) as e:
        _post(base_url + "/api/runs", {"weather": {"extends": "icing", "cloud_top_m": 1}, "t_end": 5.0, "speed": 0})
    assert e.value.code == 400
    rid = _post(base_url + "/api/station/runs", {"orbits": 0.25, "speed": 0, "parametric": False, "events": [],
                                                 "space_weather": {"extends": "quiet", "ap": 200}})["id"]
    rep = next(d for ev, d in _events(base_url, rid) if ev == "report")
    assert rep["space_weather"]["changed"]["density_scale"][1] > 2.0           # Ap 200 → denser thermosphere


def test_flight_pause_resume_and_rate_over_http(base_url):
    import time
    rid = _post(base_url + "/api/runs", {"t_end": 60.0, "speed": 1.0, "parametric": False, "low_power": True})["id"]
    url = f"{base_url}/api/runs/{rid}/clock"
    st = _post(url, {"paused": True})
    for _ in range(100):                                   # until the run's clock exists and holds
        if not st.get("pending") and st["paused"]:
            break
        time.sleep(0.05)
        st = _post(url, {"paused": True})
    t_held = st["t_sim"]
    time.sleep(0.4)
    st2 = _post(url, {"paused": True})
    assert st2["paused"] and st2["t_sim"] == t_held        # nothing advances while paused
    st3 = _post(url, {"paused": False, "speed": 3})
    assert st3["speed"] == 3.0 and not st3["paused"]
    time.sleep(0.5)
    st4 = _post(url, {"speed": 3})
    assert st4["t_sim"] > t_held + 0.5                     # running again, ~3 simulated s per wall s
    with pytest.raises(urllib.error.HTTPError) as e:
        _post(url, {"paused": "maybe"})
    assert e.value.code == 400
    _post(f"{base_url}/api/runs/{rid}/stop", {})
