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
