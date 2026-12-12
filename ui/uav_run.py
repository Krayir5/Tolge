"""Live UAV / drone session for the server (ui/server.py routes, physics/uav.py physics).

    POST /api/uav                     {design?, weather?, elevation_m?, speed?, low_power?, birds?, seed?} -> {id}
    POST /api/runs/<id>/control       {throttle?, pitch?, roll?, yaw?, mode?, cmd?} (sticks −1..1)
    POST /api/runs/<id>/trigger       {type: "bird", part?: rotorN|frame|camera|battery|wing, mass?}
    POST /api/runs/<id>/clock         {paused?, speed?}  ❚❚ and 1× / 2× / 3× (physics/clock.py)
    POST /api/runs/<id>/stop
    GET  /api/runs/<id>/stream        SSE: uav (start) | frame | event | done | error | end

It is one of the server's runs (RUNS holds one at a time): starting a rocket ends the drone
session and the other way round. The drone flies in real time (1×) unless the clock says otherwise;
it is not under the 30 s wall-time rule of a batch flight (the pilot decides how long it flies),
but a session ends by itself after MAX_SESSION_S of simulated time, on a crash, or when stopped.
Controls and triggers apply between physics steps (one lock), so a step never sees half an input.
"""
from __future__ import annotations

import threading
import uuid

from physics.clock import ClockControl, SimClock, drive
from physics.guard import SimulationAborted
from physics.uav import UavDesign, UavSim

MAX_SESSION_S = 3600.0
MAX_SPEED = 3.0                   # 1× / 2× / 3×: the drone is flown by hand
KEEP_FRAMES = 400                 # frames kept for a (re)connecting stream; older ones are blanked
CRASH_HOLD_S = 3.0                # simulated seconds shown after a crash before the session ends


class UavRun(ClockControl):
    kind = "uav"

    def __init__(self, design: UavDesign, weather, elevation_m: float, speed: float, low_power: bool,
                 birds: bool, seed: int, clean):
        self.id = uuid.uuid4().hex[:10]
        self.sim = UavSim(design, weather=weather, elevation_m=elevation_m, seed=seed, birds=birds)
        self.speed = max(0.25, min(float(speed), MAX_SPEED))
        self.low_power = low_power
        self.frame_dt = 0.1 if low_power else 0.05
        self.clean = clean
        self.clock = None
        self.messages: list[str] = []
        self.cond = threading.Condition()
        self.finished = False
        self.stop_flag = threading.Event()
        self.lock = threading.Lock()
        self._sent_log = 0
        self._crash_t = None
        self._frame_at: list[int] = []
        self.thread = threading.Thread(target=self._run, daemon=True)

    # same message plumbing as ui.server.Run
    def push(self, kind: str, data):
        import json
        msg = f"event: {kind}\ndata: {json.dumps(self.clean(data), separators=(',', ':'))}\n\n"
        with self.cond:
            if kind == "frame":
                # an hour at 20 Hz would hold ~100 MB: frames older than KEEP_FRAMES become "" (the
                # stream's indices stay valid; a client that late only needs the newest frame)
                self._frame_at.append(len(self.messages))
                if len(self._frame_at) > KEEP_FRAMES:
                    self.messages[self._frame_at.pop(0)] = ""
            self.messages.append(msg)
            self.cond.notify_all()

    def _run(self):
        try:
            self._simulate()
        except SimulationAborted as exc:
            self.push("error", {"reason": exc.reason, "t": exc.t})
        except Exception as exc:  # surface to the UI instead of dying silently
            self.push("error", {"reason": f"{type(exc).__name__}: {exc}"})
        finally:
            with self.cond:
                self.finished = True
                self.cond.notify_all()

    def _flush_log(self):
        log = self.sim.log
        while self._sent_log < len(log):
            self.push("event", log[self._sent_log])
            self._sent_log += 1

    def _step(self):
        with self.lock:
            r = self.sim.step()
        if self.sim.terminal == "crash" and self._crash_t is None:
            self._crash_t = self.sim.t
        return r

    def _stop(self):
        if self.stop_flag.is_set():
            return True
        return self._crash_t is not None and self.sim.t - self._crash_t >= CRASH_HOLD_S

    def _frame(self, sim):
        with self.lock:
            f = sim.frame()
            if self.clock is not None:
                f["clock"] = self.clock.status(sim.t)
            self._flush_log()
        self.push("frame", f)
        for e in self.clock.drain() if hasattr(self.clock, "drain") else []:
            self.push("event", e)

    def _simulate(self):
        sim = self.sim
        d = sim.d
        self.push("uav", {"design": d.to_dict(), "summary": d.summary(), "frame": sim.frame(),
                          "max_speed": MAX_SPEED, "session_s": MAX_SESSION_S})
        clock = self._start_clock(SimClock(self.speed, frame_dt=self.frame_dt, low_power=self.low_power,
                                           max_speed=MAX_SPEED))
        drive(sim, MAX_SESSION_S, clock, on_frame=self._frame, stop=self._stop, step=self._step)
        with self.lock:
            self._flush_log()
            self.push("frame", sim.frame())
            self.push("done", {**sim.summary(), "reason": "stopped" if self.stop_flag.is_set()
                               else sim.terminal or "time"})

    # --- live input (the HTTP thread) -----------------------------------------------------
    def control(self, body: dict) -> dict:
        if not isinstance(body, dict):
            raise ValueError("control: give a JSON object")
        with self.lock:
            if body.get("cmd"):
                self.sim.command(str(body["cmd"]))
            sticks = {k: body[k] for k in ("throttle", "pitch", "roll", "yaw", "mode") if k in body}
            if sticks:
                self.sim.set_controls(sticks)
            return {"ok": True, "mode": self.sim.mode, "armed": self.sim.armed, "controls": dict(self.sim.controls)}

    def trigger(self, body: dict) -> dict:
        if (body or {}).get("type", "bird") != "bird":
            raise ValueError("a UAV takes only bird strikes: {type: 'bird', part?}")
        with self.lock:
            if self.sim.on_ground:
                return {"ok": False, "error": "İHA yerde: kuş çarpması uçuşta olur"}
            e = self.sim.bird(body.get("part") or None, body.get("mass") or None)
        return {"ok": True, "strike": e}


def start(body: dict, clean):
    """A UavRun from the request body (raises ValueError / DesignError on bad input)."""
    design = UavDesign.from_dict(body.get("design") or {})
    weather = body.get("weather") or "calm"
    from physics.environment import load as load_env
    w = load_env(weather)
    if not hasattr(w, "at"):
        raise ValueError(f"weather {weather!r} is not an atmospheric weather")
    return UavRun(design, w, float(body.get("elevation_m") or 0.0), float(body.get("speed", 1.0)),
                  bool(body.get("low_power", False)), bool(body.get("birds", True)), int(body.get("seed", 7)), clean)
