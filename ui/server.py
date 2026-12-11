"""Dependency-free web server: REST + Server-Sent Events telemetry stream.

    GET  /                          UI
    GET  /api/config                parameter specs, defaults, parts, compute backend
    POST /api/runs                  {params, events, t_end, speed, parametric, low_power} -> {id}
    GET  /api/runs/<id>/stream      SSE: nominal | frame | event | done | report | error
    POST /api/runs/<id>/trigger     {type: bird|debris|detach, part}  (applied at current sim time)
    POST /api/runs/<id>/stop
"""
from __future__ import annotations

import json
import math
import os
import threading
import time
import uuid
from collections import OrderedDict
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np

from diagnostics import diagnose
from physics.backend import select_backend
from physics.guard import RunGuard, SimulationAborted
from physics.scenario import FINS, PARAM_SPECS, DesignParams, Scenario, event_from_dict, pad_frame
from physics.telemetry import deviation_lvlh, enu_from_pad, sample_states
from physics.vehicle import M, Q, R, V, W

STATIC = Path(__file__).parent / "static"
MAX_T_END = 150.0
_NOMINAL_CACHE: "OrderedDict[tuple, object]" = OrderedDict()
_CACHE_LOCK = threading.Lock()


def clean(o):
    """JSON-safe: numpy → python, non-finite → None."""
    if isinstance(o, dict):
        return {str(k): clean(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [clean(v) for v in o]
    if isinstance(o, np.ndarray):
        return clean(o.tolist())
    if isinstance(o, (np.floating, float)):
        f = float(o)
        return f if math.isfinite(f) else None
    if isinstance(o, (np.integer,)):
        return int(o)
    if isinstance(o, (np.bool_,)):
        return bool(o)
    return o


def nominal_for(scn: Scenario):
    key = (tuple(sorted(scn.params.to_dict().items())), scn.t_end, scn.dt)
    with _CACHE_LOCK:
        if key in _NOMINAL_CACHE:
            _NOMINAL_CACHE.move_to_end(key)
            return _NOMINAL_CACHE[key]
    res = scn.nominal().run(guard=RunGuard(max_wall_s=30.0))
    with _CACHE_LOCK:
        _NOMINAL_CACHE[key] = res
        while len(_NOMINAL_CACHE) > 6:
            _NOMINAL_CACHE.popitem(last=False)
    return res


def event_summary(e: dict) -> dict:
    out = {"kind": e["kind"], "t": e["t"], "part": e.get("part")}
    if e["kind"] == "impact":
        r, f = e["result"], e["fracture"]
        out.update(label=e["label"], impulse=float(np.linalg.norm(r.impulse)), peak_force=r.peak_force,
                   grazing_deg=math.degrees(r.grazing_angle), d_omega=float(np.linalg.norm(r.delta_omega)),
                   fractured=bool(f and f.fractured), margin=f.margin if f else None)
    elif e["kind"] == "detach":
        out.update(dm=e["dm"], dcm_mm=np.asarray(e["dcm_B"]) * 1e3)
    return out


class Run:
    def __init__(self, scn: Scenario, speed: float, parametric: bool, low_power: bool):
        self.id = uuid.uuid4().hex[:10]
        self.scn, self.speed, self.parametric = scn, speed, parametric
        self.frame_dt = 0.25 if low_power else 0.1
        self.messages: list[str] = []
        self.cond = threading.Condition()
        self.finished = False
        self.stop_flag = threading.Event()
        self.sim = None
        self.thread = threading.Thread(target=self._run, daemon=True)

    def push(self, kind: str, data):
        msg = f"event: {kind}\ndata: {json.dumps(clean(data), separators=(',', ':'))}\n\n"
        with self.cond:
            self.messages.append(msg)
            self.cond.notify_all()

    def _finish(self):
        with self.cond:
            self.finished = True
            self.cond.notify_all()

    def _run(self):
        try:
            self._simulate()
        except SimulationAborted as exc:
            self.push("error", {"reason": exc.reason, "t": exc.t, "log": str(exc.log_path), "metrics": exc.metrics})
        except Exception as exc:  # surface to the UI instead of dying silently
            self.push("error", {"reason": f"{type(exc).__name__}: {exc}"})
        finally:
            self._finish()

    def _simulate(self):
        scn = self.scn
        nom = nominal_for(scn)
        r_pad0 = pad_frame(scn.params.launch_lat_deg)[0]
        tn = np.arange(0.0, nom.t[-1] + 1e-9, 0.5)
        yn = sample_states(nom, tn)
        self.push("nominal", {"t": tn, "alt": [enu_from_pad(t, y[R], r_pad0)[2] for t, y in zip(tn, yn)],
                              "enu": [enu_from_pad(t, y[R], r_pad0) for t, y in zip(tn, yn)]})

        guard = RunGuard(max_wall_s=30.0)
        sim = self.sim = scn.simulation(guard=guard)
        wall0 = time.perf_counter()
        next_frame, roll, p_prev, t_prev = 0.0, 0.0, 0.0, 0.0
        while sim.t < scn.t_end - 1e-12 and not self.stop_flag.is_set():
            applied = sim.step(scn.t_end)
            for e in applied:
                self.push("event", event_summary(e))
            p = sim.y[W][0]
            roll += 0.5 * (p + p_prev) * (sim.t - t_prev)
            p_prev, t_prev = p, sim.t
            if sim.t + 1e-9 >= next_frame or sim.t >= scn.t_end - 1e-12:
                self.push("frame", self._frame(sim, nom, r_pad0, math.degrees(roll)))
                next_frame += self.frame_dt
                if self.speed > 0:
                    lag = sim.t / self.speed - (time.perf_counter() - wall0)
                    if lag > 0:
                        with guard.paused():
                            self.stop_flag.wait(lag)
        result = sim.result()
        self.push("done", {"t": sim.t, "stopped": self.stop_flag.is_set(), "compute_s": guard.elapsed})
        if result.t[-1] > 1.0:
            rep = diagnose(nom, result, scn, parametric=self.parametric, sample_dt=0.2,
                           param_dt=0.05, budget_s=20.0)
            self.push("report", rep.to_dict())

    def _frame(self, sim, nom, r_pad0, roll_deg):
        t, y, dyn = sim.t, sim.y, sim.dyn
        _, d = dyn.evaluate(t, y)
        yn = sample_states(nom, np.array([min(t, nom.t[-1])]))[0]
        from physics.frames import quat_to_dcm
        C = quat_to_dcm(y[Q])
        up = y[R] / np.linalg.norm(y[R])
        vb = d["v_air_B"]
        F = d["force_B"]
        weight = y[M] * 9.80665
        Cn = quat_to_dcm(yn[Q])
        att = math.degrees(math.atan2(np.linalg.norm(np.cross(C[:, 0], Cn[:, 0])), C[:, 0] @ Cn[:, 0]))
        return {
            "t": t, "alt": d["alt"], "speed": d["airspeed"], "q_kpa": d["q_dyn"] / 1e3, "mass": y[M],
            "thrust_kn": d["thrust"] / 1e3, "rates": y[W], "roll_deg": roll_deg,
            "aoa_deg": math.degrees(math.atan2(math.hypot(vb[1], vb[2]), vb[0])) if d["airspeed"] > 1 else 0.0,
            "elev_deg": math.degrees(math.asin(max(-1.0, min(1.0, C[:, 0] @ up)))),
            "enu": enu_from_pad(t, y[R], r_pad0), "enu_nom": enu_from_pad(t, yn[R], r_pad0),
            "dev": deviation_lvlh(y[R], yn[R], yn[V]), "att_err": att,
            "load_y": F[1] / weight, "load_z": F[2] / weight,
            "cm_mm": d["cm"] * 1e3, "parts": [s.part for s in dyn.vehicle.surfaces],
        }


RUNS: dict[str, Run] = {}


def config():
    b = select_backend()
    return {"params": {k: {"label": v[0], "min": v[1], "max": v[2], "step": v[3], "unit": v[4],
                           "default": getattr(DesignParams(), k)} for k, v in PARAM_SPECS.items()},
            "parts": list(FINS), "max_t_end": MAX_T_END,
            "backend": {"name": b.name, "detail": b.detail, "cpus": os.cpu_count()}}


class Handler(BaseHTTPRequestHandler):
    server_version = "Mergen/0.1"

    def log_message(self, *a):  # quiet
        pass

    def _json(self, obj, code=200):
        body = json.dumps(clean(obj)).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _body(self):
        n = int(self.headers.get("Content-Length") or 0)
        return json.loads(self.rfile.read(n) or b"{}") if n else {}

    def do_GET(self):
        path = self.path.split("?")[0]
        if path == "/api/config":
            return self._json(config())
        if path.startswith("/api/runs/") and path.endswith("/stream"):
            return self._stream(path.split("/")[3])
        name = "index.html" if path == "/" else path.lstrip("/").removeprefix("static/")
        f = (STATIC / name).resolve()
        if STATIC.resolve() not in f.parents or not f.is_file():
            return self._json({"error": "not found"}, 404)
        ctype = {".html": "text/html", ".js": "text/javascript", ".css": "text/css"}.get(f.suffix, "application/octet-stream")
        data = f.read_bytes()
        self.send_response(200)
        self.send_header("Content-Type", ctype + "; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_POST(self):
        path = self.path.split("?")[0]
        try:
            body = self._body()
            if path == "/api/runs":
                scn = Scenario(DesignParams.from_dict(body.get("params")),
                               tuple(event_from_dict(e) for e in body.get("events", [])),
                               t_end=min(float(body.get("t_end", 60.0)), MAX_T_END), dt=0.02)
                for r in RUNS.values():          # one active run at a time (low-end friendly)
                    r.stop_flag.set()
                run = Run(scn, float(body.get("speed", 4.0)), bool(body.get("parametric", True)),
                          bool(body.get("low_power", False)))
                RUNS.clear()
                RUNS[run.id] = run
                run.thread.start()
                return self._json({"id": run.id})
            parts = path.split("/")
            if len(parts) == 5 and parts[1:3] == ["api", "runs"] and parts[3] in RUNS:
                run = RUNS[parts[3]]
                if parts[4] == "stop":
                    run.stop_flag.set()
                    return self._json({"ok": True})
                if parts[4] == "trigger" and run.sim is not None:
                    ev = event_from_dict(dict(body, t=0.0)).to_sim()
                    run.sim.inject(ev)
                    return self._json({"ok": True, "t": run.sim.t})
            return self._json({"error": "not found"}, 404)
        except (KeyError, ValueError, TypeError) as exc:
            return self._json({"error": str(exc)}, 400)

    def _stream(self, run_id):
        run = RUNS.get(run_id)
        if run is None:
            return self._json({"error": "unknown run"}, 404)
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        i = 0
        try:
            while True:
                with run.cond:
                    while i >= len(run.messages) and not run.finished:
                        if not run.cond.wait(timeout=10):
                            break
                    batch = run.messages[i:]
                    done = run.finished and i + len(batch) >= len(run.messages)
                i += len(batch)
                self.wfile.write("".join(batch).encode() if batch else b": keepalive\n\n")
                self.wfile.flush()
                if done:
                    self.wfile.write(b"event: end\ndata: {}\n\n")
                    self.wfile.flush()
                    return
        except (BrokenPipeError, ConnectionResetError):
            return


def make_server(host="127.0.0.1", port=8050) -> ThreadingHTTPServer:
    srv = ThreadingHTTPServer((host, port), Handler)
    srv.daemon_threads = True
    return srv
