"""Dependency-free web server: REST + Server-Sent Events telemetry stream.

    GET  /                          launch UI          GET /station   space-station UI
    GET  /api/config[?design=]      parameter specs, defaults, fins/geometry, compute backend
    GET  /api/station/config[?design=]  station parameter specs, part layout, ports, period
    GET  /api/designs[?kind=]       presets + custom design files (designs/), with load errors
    GET  /api/weather[?kind=]       weather / space-weather presets, custom files (designs/weather/custom/) and
                                    uploads, each with its full values; plus the editable field specs
    POST /api/weather               {doc} or {text, filename} upload a weather file (validated, kept in memory)
                                    runs take "weather" / "space_weather" as a name or an inline mapping
                                    ({"extends": "storm_gusts", "surface_wind_mps": 20, ...})
    POST /api/designs               {doc} or {text, filename} upload a custom design (validated, kept in memory)
    POST /api/designs/visual        {design} 3D designer rocket -> physics design {design, doc}
    POST /api/designs/visual/check  {design} -> {findings, blocked}: pre-launch checks (diagnostics.design_check)
    POST /api/runs                  {params, events, t_end, speed, parametric, low_power} -> {id}
    POST /api/station/runs          {params, events, orbits, speed, parametric, low_power} -> {id}
    GET  /api/runs/<id>/stream      SSE: nominal | frame | event | done | report | error
    POST /api/runs/<id>/trigger     launch: {type: bird|debris|detach, part}
                                    station: {type: mmod|debris|detach|dock|undock|reboost, ...}
    POST /api/runs/<id>/stop
    POST /api/runs/<id>/clock       {paused?: bool, speed?: simulated s per wall s} -> clock status
    POST /api/uav                   live UAV / drone session (ui/uav_run.py) -> {id}
    POST /api/runs/<id>/control     UAV sticks {throttle, pitch, roll, yaw: −1..1, mode, cmd}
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
from physics.clock import ClockControl, SimClock, drive
from physics.guard import RunGuard, SimulationAborted
from urllib.parse import parse_qs

from config import DesignError, list_designs, parse_text, register_design
from config.visual_design import to_visual_design
from physics.scenario import (CREW_PARAMS, PARAM_SPECS, PROPULSION_PARAMS, RECOVERY_PARAMS, SEPARATION_PARAMS, DesignParams, Scenario, event_from_dict,
                              pad_frame)
from physics.telemetry import deviation_lvlh, enu_from_pad, sample_states
from physics.vehicle import M, Q, R, V, W

from . import station as st

STATIC = Path(__file__).parent / "static"
MAX_T_END = 900.0         # crewed flights run to touchdown (they stop there)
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


def _terrain_of(d):
    """The run's terrain (physics/terrain.py) from the request, validated now (bad input → 400)."""
    from physics.terrain import Terrain
    return Terrain.from_dict(d)


def nominal_for(scn: Scenario):
    terr = scn.resolved_terrain()
    key = (tuple(sorted(scn.params.to_dict().items())), scn.t_end, scn.dt, terr.key if terr is not None else None,
           scn.elevation_m)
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


def propulsion_frame(dyn, d):
    """Compact effect / telemetry state for the UI (None for lumped-propellant designs)."""
    info = d.get("propulsion")
    if info is None:
        return None
    pr = dyn.vehicle.propulsion
    return {"regime": info["exhaust_regime"], "intensity": info["plume_intensity"],
            "expansion": info["plume_expansion_ratio"], "throttle": info["throttle"], "isp": info["isp"],
            "throttle_limit": info["throttle_limit"], "leak": info["leak_rate"], "slosh": info["slosh_amp"],
            "stage": pr.stage, "stages": pr.n_stages,
            "tanks": {t.name: {"role": t.role, "fill": info["tanks"][t.name] / t.capacity} for t in pr.tanks}}


def atmosphere_frame(dyn, d, t: float = 0.0) -> dict:
    """The air around the vehicle at time t: layer, T, p, ρ, Knudsen number, flow regime, heat flux."""
    from physics import atmosphere
    T, p, rho, _ = dyn.air(d["alt"], t) if dyn.atmosphere_on else (0.0, 0.0, 0.0, 0.0)
    kn = d.get("kn", float("inf"))
    return {"layer": atmosphere.layer(d["alt"], dyn.atm_t_inf), "T": T, "p": p, "rho": rho,
            "kn": kn if math.isfinite(kn) else None, "regime": atmosphere.flow_regime(kn),
            "heat_kw_m2": d.get("heat_flux", 0.0) / 1e3, "t_inf": dyn.atm_t_inf}


VISUAL_SOURCES: dict = {}     # physics design name -> the 3D designer's document it came from (thermal limits)

HEAVY_EVENT_KEYS = {"entities", "handoff", "inertia_before_B", "inertia_after_B", "cm_before_B", "cm_after_B"}


def event_summary(e: dict) -> dict:
    out = {"kind": e["kind"], "t": e["t"], "part": e.get("part")}
    if e["kind"] == "impact":
        r, f = e["result"], e["fracture"]
        out.update(label=e["label"], impulse=float(np.linalg.norm(r.impulse)), peak_force=r.peak_force,
                   grazing_deg=math.degrees(r.grazing_angle), d_omega=float(np.linalg.norm(r.delta_omega)),
                   fractured=bool(f and f.fractured), margin=f.margin if f else None)
        for k in ("zone", "alt_m", "rel_speed", "energy_kJ", "bird_mass", "severity", "cause"):   # physics/birds.py
            if k in e:
                out[k] = e[k]
    elif e["kind"] == "detach":
        out.update(dm=e["dm"], dcm_mm=np.asarray(e["dcm_B"]) * 1e3)
    elif e["kind"] in ("crew", "proximity", "recovery", "icing", "aero_overload", "rail_exit",
                       "leak", "cutoff", "flameout", "throttle", "exhaust", "noop", "staging", "orbit", "chute_command",
                       "separation", "deploy", "ignition", "weather", "breakup"):
        out.update({k: v for k, v in e.items() if k not in out and k not in HEAVY_EVENT_KEYS})
        if e.get("entities"):
            out["entities"] = [{"name": x["name"], "kind": x["kind"], "mass": x["mass"]} for x in e["entities"]]
        if e.get("handoff"):
            h = e["handoff"]
            out["handoff"] = {k: h[k] for k in ("mass", "perigee_km", "apogee_km", "inclination_deg", "tipoff_dps")}
    return out


class Run(ClockControl):
    def __init__(self, scn: Scenario, speed: float, parametric: bool, low_power: bool):
        self.id = uuid.uuid4().hex[:10]
        self.scn, self.speed, self.parametric = scn, speed, parametric
        self.frame_dt = 0.25 if low_power else 0.1
        self.low_power = low_power
        self.clock = None
        self.messages: list[str] = []
        self.cond = threading.Condition()
        self.finished = False
        self.stop_flag = threading.Event()
        self.sim = None
        self.thread = threading.Thread(target=self._run, daemon=True)

    def _done_extra(self, result, r_pad0) -> dict:
        """Extra keys of the "done" message (visuals/server.py: the spacecraft left in orbit)."""
        return {}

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

    def _nominal_extra(self, nom, tn, yn, r_pad0) -> dict:
        """More of the pre-computed nominal flight for a client (visuals/server.py adds its path)."""
        return {}

    def _simulate(self):
        scn = self.scn
        nom = nominal_for(scn)
        r_pad0 = pad_frame(scn.params.launch_lat_deg)[0]
        tn = np.arange(0.0, nom.t[-1] + 1e-9, 0.5)
        yn = sample_states(nom, tn)
        self.push("nominal", {"t": tn, "alt": [enu_from_pad(t, y[R], r_pad0)[2] for t, y in zip(tn, yn)],
                              "enu": [enu_from_pad(t, y[R], r_pad0) for t, y in zip(tn, yn)],
                              **self._nominal_extra(nom, tn, yn, r_pad0)})

        guard = RunGuard(max_wall_s=30.0)
        sim = self.sim = scn.simulation(guard=guard)
        # one clock (physics/clock.py): t_sim drives the vehicle, its attitude, the Earth's angle and
        # the weather; the speed only paces the loop (fixed physics steps at any time acceleration)
        clock = self._start_clock(SimClock(self.speed, frame_dt=self.frame_dt, low_power=self.low_power))
        st = {"roll": 0.0, "p_prev": 0.0, "t_prev": 0.0, "n_log": 0}

        def on_step(applied):
            for e in applied:
                self.push("event", event_summary(e))
            if len(sim.log) > st["n_log"]:     # crew / proximity / recovery entries logged during the step
                for e in sim.log[st["n_log"]:]:
                    if e["kind"] in ("crew", "proximity", "recovery", "icing", "aero_overload", "rail_exit", "flameout", "throttle",
                                     "exhaust", "orbit", "ignition", "weather", "breakup") \
                            or (e["kind"] == "detach" and e.get("cause") == "aero_overload") \
                            or (e["kind"] == "cutoff" and e.get("label") == "orbit insertion"):
                        self.push("event", event_summary(e))
                st["n_log"] = len(sim.log)
            for e in clock.drain():               # time-acceleration clamps and step anomalies
                self.push("event", e)
            p = sim.y[W][0]
            st["roll"] += 0.5 * (p + st["p_prev"]) * (sim.t - st["t_prev"])
            st["p_prev"], st["t_prev"] = p, sim.t

        def on_frame(sim):
            f = self._frame(sim, nom, r_pad0, math.degrees(st["roll"]))
            f["clock"] = clock.status(sim.t)
            self.push("frame", f)

        def wait(s):
            with guard.paused():
                self.stop_flag.wait(s)

        drive(sim, scn.t_end, clock, on_step=on_step, on_frame=on_frame, stop=self.stop_flag.is_set,
              wait=wait, q_slice=Q)
        result = sim.result()
        self.push("done", {**self._done_extra(result, r_pad0),
                           "t": sim.t, "stopped": self.stop_flag.is_set(), "compute_s": guard.elapsed,
                           "clock": {**clock.status(sim.t), "achieved_speed": clock.achieved_speed(sim.t),
                                     "rebased": clock.n_rebase,
                                     "anomalies": [a["text"] for a in clock.anomalies[:10]]}})
        if result.t[-1] > 1.0:
            rep = diagnose(nom, result, scn, parametric=self.parametric, sample_dt=0.2,
                           param_dt=0.05, budget_s=20.0)
            out = rep.to_dict()
            from diagnostics.design_check import flight_findings
            try:                     # advisory: a failure here must not cost the diagnosis report
                out["findings"] = flight_findings(rep, result, scn.params.design, VISUAL_SOURCES.get(scn.params.preset))
            except Exception as exc:  # noqa: BLE001
                out["findings"] = []
                out["findings_error"] = f"{type(exc).__name__}: {exc}"
            self.push("report", out)

    def trigger(self, body):
        if self.sim is None:
            raise ValueError("run not started")
        self.sim.inject(event_from_dict(dict(body, t=0.0)).to_sim(self.scn.params.design))
        return {"ok": True, "t": self.sim.t}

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
            "t": t, "alt": d["alt"], "speed": d["airspeed"], "q_kpa": d["q_dyn"] / 1e3, "mass": y[M], "mach": d["mach"],
            "thrust_kn": d["thrust"] / 1e3, "rates": y[W], "roll_deg": roll_deg,
            "aoa_deg": math.degrees(math.atan2(math.hypot(vb[1], vb[2]), vb[0])) if d["airspeed"] > 1 else 0.0,
            "elev_deg": math.degrees(math.asin(max(-1.0, min(1.0, C[:, 0] @ up)))),
            "enu": enu_from_pad(t, y[R], r_pad0), "enu_nom": enu_from_pad(t, yn[R], r_pad0),
            "dev": deviation_lvlh(y[R], yn[R], yn[V]), "att_err": att,
            "load_y": F[1] / weight, "load_z": F[2] / weight,
            "cm_mm": d["cm"] * 1e3, "parts": [s.part for s in dyn.vehicle.surfaces],
            "crew": self._crew_frame(sim),
            "wind": float(np.linalg.norm(dyn.weather.at(t).wind_enu(d["alt"]))) if dyn.weather is not None else None,
            "propulsion": propulsion_frame(dyn, d),
            "chute": dyn.chute_area(t),
            "recovery": self._recovery_frame(sim),
            "atm": atmosphere_frame(dyn, d, t),
        }

    @staticmethod
    def _recovery_frame(sim):
        """Parachute stages for the damage view: stowed | open | overload | torn, opening q vs limit."""
        m = sim.crew
        if m is None or not m.spec.recovery:
            return None
        out = []
        for s in m.spec.recovery:
            c = m.chutes.get(s.name)
            out.append({"name": s.name, "label": s.label or s.name, "state": c["state"] if c else "stowed",
                        "q_kpa": c["q_kpa"] if c else None,
                        "max_q_kpa": s.max_q_kpa if math.isfinite(s.max_q_kpa) else None,
                        "deploy": "apogee" if s.deploy_alt_m is None else s.deploy_alt_m})
        return {"stages": out, "apogee_t": m.apogee_t, "safe_mps": m.spec.safe_touchdown_mps}

    @staticmethod
    def _crew_frame(sim):
        m = sim.crew
        if m is None or not m.spec.passengers:
            return None
        return {"g": max(st.last_g for st in m.pax.values()), "dose": max(st.dose for st in m.pax.values()),
                "worst": max((st.severity for st in m.pax.values()), key=lambda v: ("ok", "injury", "fatal").index(v)),
                "chute": sim.dyn.chute_area(sim.t)}


RUNS: dict = {}          # one active run (launch or station) at a time


def _replace_run(run):
    for r in RUNS.values():
        r.stop_flag.set()
    RUNS.clear()
    RUNS[run.id] = run
    run.thread.start()
    return run


def propulsion_config(p):
    """Tanks and engine of a design with a propulsion section (None otherwise)."""
    from physics.propulsion import PropulsionSystem
    d = p.design
    pr = PropulsionSystem.from_design(d, p, d.section("engine"))
    if pr is None:
        return None
    return {"propellant": pr.propellant.get("label", pr.propellant.get("name")), "type": pr.kind,
            "isp_sl": pr.isp_sl, "isp_vac": pr.isp_vac, "throttleable": not pr.solid,
            "tanks": [{"name": t.name, "role": t.role, "capacity": t.capacity, "load": t.load} for t in pr.tanks]}


def _visual_of(p, d):
    """Scene model of a physics rocket design, with its real lift-off mass."""
    if d.kind != "rocket":
        return None
    from physics.scenario import build_vehicle, launch_state
    return to_visual_design(d, float(launch_state(p, build_vehicle(p))[13]))


def config(design: str | None = None):
    b = select_backend()
    p = DesignParams.from_preset(design) if design else DesignParams()
    d = p.design
    ranges = d.section("ui_ranges")
    params = {}
    for k, v in PARAM_SPECS.items():
        if (k in CREW_PARAMS and not d.crewed) or (k in RECOVERY_PARAMS and not d.section("recovery")) \
                or (k in PROPULSION_PARAMS and not d.section("propulsion")) \
                or (k in SEPARATION_PARAMS and not d.section("separation")):
            continue                               # sliders only for designs that have a crew / parachutes / tanks
        lo, hi, step = ranges.get(k, (v[1], v[2], v[3]))
        default = getattr(p, k)
        params[k] = {"label": v[0], "min": min(lo, default), "max": max(hi, default), "step": step, "unit": v[4],
                     "default": default}
    fins = [{"name": c["name"], "y": c["position"][1], "z": c["position"][2], "x": c["position"][0],
             "span": c["fin"]["span"], "chord": c["fin"]["chord"]} for c in d.components("fin")]
    g = d.section("geometry")
    return {"design": {**d.summary(), "ref": p.preset}, "params": params, "parts": list(d.names("fin")), "fins": fins,
            "targets": list(d.names("fin")) + list(d.names("core")), "core": d.names("core")[0],
            "geometry": {"nose_x": g["nose_x"], "length": g["length"],
                         "radius": float(np.sqrt(d.section("aero")["ref_area"] / np.pi))},
            "t_end": d.section("mission").get("t_end", 60.0), "max_t_end": MAX_T_END,
            "crew": [{"name": x["name"], "mass_kg": x["mass_kg"], "pos_m": x["pos_m"], "g_tol_max": x["g_tol_max"],
                      "g_dose_limit": x["g_dose_limit"]} for x in d.passengers()],
            "hazards": d.section("mission").get("hazards", []),
            "propulsion": propulsion_config(p),
            "visual": _visual_of(p, d),       # the scene draws the flown vehicle (config/visual_design.py)
            "weather": d.section("environment").get("weather") if isinstance(d.section("environment").get("weather"), str)
            else ("custom" if d.section("environment").get("weather") else "calm"),
            "backend": {"name": b.name, "detail": b.detail, "cpus": os.cpu_count()}}


class Handler(BaseHTTPRequestHandler):
    server_version = "Tolge/0.1"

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
        path, _, query = self.path.partition("?")
        q = {k: v[0] for k, v in parse_qs(query).items()}
        try:
            if path == "/api/config":
                return self._json(config(q.get("design")))
            if path == "/api/station/config":
                return self._json(st.station_config(q.get("design")))
            if path == "/api/designs":
                return self._json({"designs": list_designs(q.get("kind"))})
            if path == "/api/weather":
                from physics.environment import field_specs, list_weather
                kind = q.get("kind")
                return self._json({"weather": list_weather(kind),
                                   "fields": field_specs(kind) if kind else
                                   {k: field_specs(k) for k in ("weather", "space_weather")}})
        except DesignError as exc:
            return self._json({"error": str(exc), "problems": exc.problems}, 400)
        if path in ("/station", "/station/"):
            path = "/station.html"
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
                params = dict(body.get("params") or {})
                if body.get("design"):
                    params["preset"] = body["design"]
                scn = Scenario.for_design(DesignParams.from_dict(params),
                                          tuple(event_from_dict(e) for e in body.get("events", [])),
                                          t_end=min(float(body.get("t_end", 60.0)), MAX_T_END),
                                          weather=body.get("weather") or None,
                                          terrain=_terrain_of(body.get("terrain")),
                                          elevation_m=body.get("elevation_m") or 0.0)
                scn.resolved_weather()                       # unknown / invalid weather → 400 now
                run = _replace_run(Run(scn, float(body.get("speed", 4.0)), bool(body.get("parametric", True)),
                                       bool(body.get("low_power", False))))
                return self._json({"id": run.id})
            if path == "/api/designs/visual/check":
                # pre-launch checks of the 3D designer's rocket (diagnostics.design_check): a few ms
                from diagnostics.design_check import prelaunch_findings
                vd = body.get("design") or {}
                findings, summary = prelaunch_findings(vd)
                if summary:
                    VISUAL_SOURCES[summary["name"]] = vd
                return self._json({"ok": True, "findings": findings, "design": summary,
                                   "blocked": any(f["severity"] == "critical" for f in findings)})
            if path == "/api/designs/visual":
                # the 3D scene's designer rocket → physics design; the name carries a content hash so
                # an edited design never reuses a cached nominal flight of the old one
                import hashlib
                import json as _json
                from config.visual_design import _slug, to_physics_design
                vd = body.get("design") or {}
                h = hashlib.sha1(_json.dumps(vd, sort_keys=True).encode()).hexdigest()[:8]
                name = f"visual_{_slug(str(vd.get('name', 'design')))}_{h}"
                try:
                    doc = to_physics_design(vd, name, label=f"{vd.get('name', 'Tasarım')} (3B tasarım)")
                except ValueError as exc:
                    return self._json({"ok": False, "error": str(exc)}, 400)
                d = register_design(doc, source="<3D designer>")
                VISUAL_SOURCES[d.ref] = vd
                return self._json({"ok": True, "design": d.summary(), "doc": doc})
            if path == "/api/designs":
                name = str(body.get("filename") or "<uploaded>")
                doc = body.get("doc")
                if doc is None and isinstance(body.get("text"), str):
                    doc = parse_text(body["text"], name, yaml=not name.lower().endswith(".json"))
                d = register_design(doc, source=name)
                return self._json({"ok": True, "design": d.summary()})
            if path == "/api/weather":
                from physics.environment import register_weather
                name = str(body.get("filename") or "<uploaded>")
                doc = body.get("doc")
                if doc is None and isinstance(body.get("text"), str):
                    doc = parse_text(body["text"], name, yaml=not name.lower().endswith(".json"))
                w = register_weather(doc, source=name)
                kind = "weather" if type(w).__name__ == "Weather" else "space_weather"
                return self._json({"ok": True, "name": w.name, "kind": kind, "label": w.label})
            if path == "/api/uav":                    # live drone session (ui/uav_run.py)
                from ui import uav_run
                run = _replace_run(uav_run.start(body, clean))
                return self._json({"id": run.id})
            if path == "/api/station/runs":
                orbits = min(max(float(body.get("orbits", 1.0)), 0.1), st.MAX_ORBITS)
                events = [(st.event_from_dict(e), e.get("type")) for e in body.get("events", [])]
                params = dict(body.get("params") or {})
                if body.get("design"):
                    params["preset"] = body["design"]
                design = st.StationDesign.from_dict(params)
                if body.get("space_weather"):
                    from physics.environment import load as load_env
                    design = load_env(body["space_weather"], "space_weather").apply_station(design)
                run = _replace_run(st.StationRun(design, events, orbits * st.orbital_period(design.altitude),
                                                 float(body.get("speed", 300.0)), bool(body.get("parametric", True)),
                                                 bool(body.get("low_power", False)), clean))
                return self._json({"id": run.id})
            parts = path.split("/")
            if len(parts) == 5 and parts[1:3] == ["api", "runs"] and parts[3] in RUNS:
                run = RUNS[parts[3]]
                if parts[4] == "stop":
                    run.stop_flag.set()
                    return self._json({"ok": True})
                if parts[4] == "trigger" and run.sim is not None:
                    return self._json(run.trigger(body))
                if parts[4] == "clock":           # pause / resume / 1×, 2×, 3× (physics/clock.py)
                    return self._json(run.control_clock(body))
                if parts[4] == "control" and hasattr(run, "control"):   # UAV sticks / mode / takeoff, land
                    return self._json(run.control(body))
            return self._json({"error": "not found"}, 404)
        except DesignError as exc:
            return self._json({"error": str(exc), "problems": exc.problems}, 400)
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
