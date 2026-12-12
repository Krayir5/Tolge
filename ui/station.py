"""Station mode for the web UI: run sessions, frames, events, config.

Physics runs in a background thread (StationSim, RK4, dt = 2 s); frames are
pushed every ``frame_dt`` simulated seconds and paced to ``speed`` × real time.
The browser only draws what it receives (decoupled from the physics step).

Planned operations (reboost, dock, undock) scheduled before the run are also
flown by the nominal reference; impacts, detachments and anything triggered
live are anomalies that the diagnosis has to explain.
"""
from __future__ import annotations

import json
import math
from dataclasses import asdict
import threading
import time
import uuid
from collections import OrderedDict

import numpy as np

from diagnostics.station import diagnose_station
from physics.constants import OMEGA_EARTH, R_EARTH
from physics.frames import quat_to_dcm
from physics.clock import ClockControl, SimClock, drive
from physics.guard import RunGuard, SimulationAborted
from physics.satellite.environment import orbital_period
from physics.station import Detach, Dock, Impact, Reboost, StationDesign, StationModel, StationSim, Undock
from physics.station.attitude import lvlh_dcm
from physics.station.config import STATION_PARAM_SPECS, StationLimits, layout
from physics.station.sim import run_station
from physics.station.state import E, H, M, Q, R, T, V, W
from physics.telemetry import deviation_lvlh

DT = 2.0
RECORD_EVERY = 5
MAX_ORBITS = 4.0
PLANNED = {"reboost", "dock", "undock"}

# slider ranges for the UI (the fitting bounds in STATION_PARAM_SPECS are much wider)
UI_RANGES = {
    "cd": (1.5, 3.5, 0.05), "density_scale": (0.3, 3.0, 0.05), "reboost_thrust": (0, 1200, 10),
    "reboost_isp": (150, 450, 5), "thruster_offset_z": (-0.3, 0.3, 0.005), "wheel_torque_max": (10, 500, 5),
    "wheel_h_max": (200, 12000, 100), "ctrl_bandwidth": (0.005, 0.1, 0.001), "array_eff": (0.05, 0.2, 0.002),
    "battery_kwh": (10, 150, 1), "base_load_w": (10000, 50000, 500), "radiator_area": (20, 100, 1),
    "radiator_eps": (0.5, 0.95, 0.01), "loop_conductance": (300, 3000, 25),
    "cabin_heater_max_w": (0, 12000, 100), "beta_deg": (-70, 70, 1),
}


def footprint(c: dict) -> tuple:
    """Top-view (body x–y) size of a component: its ``draw`` box, else from its inertia shape."""
    if "draw" in c:
        return c["draw"]["lx"], c["draw"]["ly"]
    i = c["inertia"]
    if i.get("shape") == "cylinder":
        return i["length"], 2 * i["radius"]
    if i.get("shape") == "box":
        return i["size"][0], i["size"][1]
    if i.get("shape") == "sphere":
        return 2 * i["radius"], 2 * i["radius"]
    return 1.0, 1.0


def event_from_dict(d: dict):
    t = float(d.get("t", 0.0))
    kind = d.get("type")
    if kind == "reboost":
        return Reboost(t, float(d.get("duration", 600.0)))
    if kind == "dock":
        return Dock(t, name=d.get("name", "visitor"), mass=float(d.get("mass", 7000.0)), port=d.get("port", "fwd"),
                    closing_speed=float(d.get("closing_speed", 0.05)))
    if kind == "undock":
        return Undock(t, name=d.get("name", "visitor"), sep_speed=float(d.get("sep_speed", 0.1)))
    if kind == "mmod":
        return Impact(t, d.get("part", "array_p2"), mass=float(d.get("mass", 0.005)), speed=float(d.get("speed", 10e3)),
                      angle_deg=float(d.get("angle", 45.0)))
    if kind == "debris":
        return Impact(t, d.get("part", "array_p2"), mass=float(d.get("mass", 2.0)), speed=float(d.get("speed", 8e3)),
                      angle_deg=float(d.get("angle", 30.0)), label="debris")
    if kind == "detach":
        return Detach(t, d.get("part", "radiator_s"))
    raise ValueError(f"unknown station event type {kind!r}")


def station_config(design: str | None = None):
    d = StationDesign.from_preset(design) if design else StationDesign()
    des, lay = d.design, layout(d)
    nom = StationModel.nominal(d)
    cm0 = nom.props(nom.initial_state()[M]).cm
    parts = []
    for c in des.components():
        if c.get("type") == "propellant":
            continue
        lx, ly = footprint(c)
        parts.append({"name": c["name"], "kind": c.get("type", "structure"), "cm": c["position"], "lx": lx, "ly": ly,
                      "mass": des.value(c["mass"], d)})
    truss = des.names("truss")
    return {
        "design": {**des.summary(), "ref": d.preset},
        "params": _param_ui(d, des),
        "parts": parts, "targets": [p["name"] for p in parts if p["kind"] in ("array", "radiator", "module")],
        "detachable": [c["name"] for c in des.components() if c.get("joint_strength") is not None],
        "ports": {k: {"point": v[0], "normal": v[1]} for k, v in lay.ports.items()},
        "thruster_x": lay.thruster_x,
        "truss": des.component(truss[0])["position"] if truss else None, "cm0": cm0, "limits": asdict(StationLimits()), "period_s": orbital_period(d.altitude), "altitude_m": d.altitude, "max_orbits": MAX_ORBITS, "r_earth_km": R_EARTH / 1e3,
    }


def _param_ui(d: StationDesign, des) -> dict:
    ranges = des.section("ui_ranges")
    out = {}
    for k, v in STATION_PARAM_SPECS.items():
        lo, hi, step = ranges.get(k, UI_RANGES[k])
        default = getattr(d, k)
        out[k] = {"label": v[0], "subsystem": v[1], "unit": v[2], "min": min(lo, default), "max": max(hi, default),
                  "step": step, "default": default}
    return out


_NOMINAL: "OrderedDict[tuple, object]" = OrderedDict()
_LOCK = threading.Lock()


def nominal_for(design: StationDesign, planned: tuple, t_end: float):
    key = (tuple(sorted(design.to_dict().items())), planned, t_end)
    with _LOCK:
        if key in _NOMINAL:
            _NOMINAL.move_to_end(key)
            return _NOMINAL[key]
    res = run_station(design, t_end, DT, events=planned, record_every=RECORD_EVERY, guard=RunGuard(max_wall_s=30.0))
    with _LOCK:
        _NOMINAL[key] = res
        while len(_NOMINAL) > 4:
            _NOMINAL.popitem(last=False)
    return res


def latlon(r, t):
    """Geocentric latitude / longitude [deg] (Greenwich aligned with ECI x at t = 0)."""
    lon = math.atan2(r[1], r[0]) - OMEGA_EARTH * t
    lon = (lon + math.pi) % (2 * math.pi) - math.pi
    return math.degrees(math.asin(r[2] / math.sqrt(float(r @ r)))), math.degrees(lon)


def lvlh_euler(C, C_t):
    """Roll/pitch/yaw [deg] of the body relative to LVLH (3-2-1)."""
    Em = C_t.T @ C
    return [math.degrees(math.atan2(Em[2, 1], Em[2, 2])), math.degrees(-math.asin(max(-1.0, min(1.0, Em[2, 0])))),
            math.degrees(math.atan2(Em[1, 0], Em[0, 0]))]


def event_summary(lg: dict) -> dict:
    k = lg["kind"]
    out = {"kind": k, "t": lg.get("t", 0.0)}
    if k == "impact":
        res, frac = lg.get("result"), lg.get("fracture")
        out.update(part=lg["part"], label=lg.get("label"), missed=lg.get("missed", False))
        if res is not None:
            out.update(impulse=float(np.linalg.norm(res.impulse)), joint_load=lg["joint_load"],
                       energy_kj=lg["energy_J"] / 1e3, grazing_deg=math.degrees(res.grazing_angle),
                       d_omega=float(np.linalg.norm(res.delta_omega)), fractured=bool(frac and frac.fractured),
                       margin=frac.margin if frac else None)
    elif k == "damage":
        out.update(part=lg["part"], fraction=lg["fraction"])
    elif k in ("detach", "undock"):
        out.update(part=lg.get("part"), dm=lg["dm"], dcm_mm=np.asarray(lg["dcm_B"]) * 1e3,
                   rejected=lg.get("rejected"))
    elif k == "dock":
        out.update(name=lg["name"], port=lg["port"], rejected=lg.get("rejected"))
        if not lg.get("rejected"):
            out.update(dm=lg["dm"], dcm_mm=np.asarray(lg["dcm_B"]) * 1e3, peak_force=lg["peak_force"],
                       overload=bool(lg["port_overload"]), absorbed=lg["absorbed_energy"])
    elif k == "reboost":
        out.update(duration=lg["duration"], propellant=lg["propellant_kg"])
    return out


class StationRun(ClockControl):
    """Same interface as ui.server.Run (push/messages/cond/finished/stop_flag)."""

    def __init__(self, design: StationDesign, events: list, t_end: float, speed: float,
                 parametric: bool, low_power: bool, clean=lambda o: o):
        """events: [(event, type string)]"""
        self.id = uuid.uuid4().hex[:10]
        self.design, self.events, self.t_end = design, list(events), t_end
        self.speed, self.parametric = speed, parametric
        self.frame_dt = 60.0 if low_power else 20.0
        self.clean = clean
        self.messages: list[str] = []
        self.cond = threading.Condition()
        self.finished = False
        self.stop_flag = threading.Event()
        self.sim = None
        self.injected = []
        self.lock = threading.Lock()
        self.thread = threading.Thread(target=self.run, daemon=True)

    def push(self, kind: str, data):
        msg = f"event: {kind}\ndata: {json.dumps(self.clean(data), separators=(',', ':'))}\n\n"
        with self.cond:
            self.messages.append(msg)
            self.cond.notify_all()

    def _finish(self):
        with self.cond:
            self.finished = True
            self.cond.notify_all()

    # --- live triggers ------------------------------------------------------
    def trigger(self, body: dict):
        if self.sim is None:
            raise ValueError("run not started")
        with self.lock:
            ev = event_from_dict(dict(body, t=self.sim.t + DT))      # next step boundary
            self.sim.inject(ev)
            self.injected.append(ev)
        return {"ok": True, "t": ev.t}

    # --- main loop ------------------------------------------------------------
    def run(self):
        try:
            self._simulate()
        except SimulationAborted as exc:
            self.push("error", {"reason": exc.reason, "t": exc.t, "log": str(exc.log_path), "metrics": exc.metrics})
        except Exception as exc:  # surface to the UI
            self.push("error", {"reason": f"{type(exc).__name__}: {exc}"})
        finally:
            self._finish()

    def _simulate(self):
        planned = tuple(e for e, kind in self.events if kind in PLANNED)
        nom_design = StationDesign.from_preset(self.design.preset)
        nom = nominal_for(nom_design, planned, self.t_end)
        self._nominal_message(nom)

        guard = RunGuard(max_wall_s=30.0)
        model = StationModel.nominal(self.design)
        sim = self.sim = StationSim(model, dt=DT, events=[e for e, _ in self.events], guard=guard,
                                    record_every=RECORD_EVERY)
        self._nom = nom
        self._cm0 = StationModel.nominal(nom_design).props(nom.y[0, M]).cm
        clock = self._start_clock(SimClock(self.speed, frame_dt=self.frame_dt, low_power=self.frame_dt > 20.0))
        st = {"n_logs": 0}
        self.push("frame", self._frame(sim))

        def step():
            with self.lock:
                return sim.step(self.t_end)

        def on_step(_):
            while st["n_logs"] < len(sim.logs):
                self.push("event", event_summary(sim.logs[st["n_logs"]]))
                st["n_logs"] += 1
            for e in clock.drain():
                self.push("event", e)

        def on_frame(sim):
            f = self._frame(sim)
            f["clock"] = clock.status(sim.t)
            self.push("frame", f)

        def wait(s):
            with guard.paused():
                self.stop_flag.wait(s)

        clock.frame_due(0.0)                      # the t=0 frame went out above
        drive(sim, self.t_end, clock, step=step, on_step=on_step, on_frame=on_frame,
              stop=self.stop_flag.is_set, wait=wait, q_slice=Q)
        result = sim.run_until(sim.t)
        result.inputs = {"design": self.design, "events": tuple(e for e, _ in self.events) + tuple(self.injected),
                         "dt": DT, "t_end": sim.t, "record_every": RECORD_EVERY}
        self.push("done", {"t": sim.t, "stopped": self.stop_flag.is_set(), "compute_s": guard.elapsed,
                           "clock": {**clock.status(sim.t), "achieved_speed": clock.achieved_speed(sim.t),
                                     "anomalies": [a["text"] for a in clock.anomalies[:10]]}})
        if sim.t > 600.0:
            rep = diagnose_station(nom, result, parametric=self.parametric, budget_s=20.0)
            self.push("report", rep.to_dict())

    def _nominal_message(self, nom):
        tel = nom.telemetry(every=4)
        idx = range(0, len(nom.t), 4)
        r = nom.y[list(idx), R]
        ll = [latlon(r[i], tel["t"][i]) for i in range(len(r))]
        self.push("nominal", {"t": tel["t"], "alt_km": tel["alt"] / 1e3, "soc": tel["soc"] * 100,
                              "T_cabin": tel["T_cabin"] - 273.15, "r_km": r / 1e3,
                              "lat": [a for a, _ in ll], "lon": [b for _, b in ll],
                              "sun": nom.model.sun, "illum": tel["illum"]})

    def _nominal_state(self, t):
        nom = self._nom
        return np.array([np.interp(t, nom.t, nom.y[:, k]) for k in range(6)])

    def _frame(self, sim):
        t, y, mdl = sim.t, sim.y, sim.model
        _, d = mdl.evaluate(t, y)
        C = quat_to_dcm(y[Q])
        C_t, w_t = lvlh_dcm(y[R], y[V])
        yn = self._nominal_state(t)
        lat, lon = latlon(y[R], t)
        asm = mdl.assembly
        visitors = []
        for name, port in mdl.docked.items():
            p = asm.part(name)
            visitors.append({"name": name, "port": port, "cm": p.cm, "mass": p.mass})
        hmax = mdl.design.wheel_h_max
        return {
            "t": t, "alt_km": d["alt"] / 1e3, "lat": lat, "lon": lon, "r_km": y[R] / 1e3, "r_nom_km": yn[:3] / 1e3,
            "dev": deviation_lvlh(y[R], yn[:3], yn[3:6]), "att_err": math.degrees(d["att_err"]),
            "rpy": lvlh_euler(C, C_t), "rates": np.degrees(y[W] - C.T @ w_t), "h": y[H], "h_frac": y[H] / hmax,
            "soc": 100 * y[E] / mdl.battery_capacity, "p_gen_kw": d["p_gen"] / 1e3, "p_load_kw": d["p_load"] / 1e3,
            "illum": d["illum"], "T_c": y[T] - 273.15, "mass": y[M], "cm_mm": (d["cm"] - self._cm0) * 1e3,
            "tau_gg": float(np.linalg.norm(d["tau_gg"])), "tau_aero": float(np.linalg.norm(d["tau_aero"])),
            "tau_thr": float(np.linalg.norm(d["tau_thr"])), "burn": bool(d["burn"]),
            "parts": [p.name for p in asm.parts if p.name != layout(mdl.design).propellant and p.name not in mdl.docked],
            "damage": mdl.damage, "visitors": visitors, "unmet_kwh": y[18] / 3.6e6,
        }
