"""One simulation clock for a live (paced) run.

Everything in a run follows the simulation time ``t_sim`` (``Simulation.t``): the vehicle's
translation and attitude (one RK4 state), the Earth's rotation angle (``OMEGA_EARTH * t``, the
pad frame and the ground under the vehicle), the solar geometry and the weather
(``Weather.at(t)``). Time acceleration (``speed``: simulated seconds per wall second) never
touches the physics step: the integrator always takes the scenario's fixed ``dt`` (``space_dt``
above 100 km), so a run at 1×, 50× or as fast as the CPU allows reaches bit-for-bit the same
state at the same ``t_sim``. Speed only decides when the server sleeps and how often it sends
a frame.

``SimClock`` does that pacing, with a budget for weak machines:

- a requested speed above ``MAX_SPEED`` (or not a finite number ≥ 0) is clamped and reported;
- frames go out at most ``FRAME_RATE`` times per wall second (the frame interval in simulated
  time grows with the speed) and at least every ``MAX_FRAME_GAP_S`` of wall time, so the browser
  gets a steady stream at any speed and on a CPU that cannot keep up;
- when the CPU cannot keep up, the backlog is not chased (that would stall the machine and the
  page): past ``max_backlog_s`` of wall time behind, the pace is re-based to what the CPU
  achieves, and the clamp is reported once with the achieved speed;
- after ``max_busy_s`` of computing without a pause it yields briefly so the page stays responsive;
- ``check`` watches every step for anomalies (time not advancing, a step longer than the fixed
  step, a non-unit attitude quaternion); a non-finite state is stopped by ``RunGuard``.

``SimClock.status(t)`` is what each frame carries (``frame["clock"]``): the browser drives its
scene clock (Earth spin, Sun) from the same ``t_sim``.
"""
from __future__ import annotations

import math
import time

import numpy as np

from .constants import OMEGA_EARTH

MAX_SPEED = 5000.0            # simulated seconds per wall second
FRAME_RATE = 30.0             # frames per wall second at most (12 in low-power mode)
LOW_POWER_FRAME_RATE = 12.0
MAX_BACKLOG_S = 0.5           # wall seconds behind the pace before it is re-based (CPU clamp)
MAX_BUSY_S = 0.05             # wall seconds of computing before a short pause (yield)
MAX_FRAME_GAP_S = 0.25        # a frame at least this often in wall time (0.5 s low power), whatever the speed
YIELD_S = 0.002


def earth_angle_deg(t: float) -> float:
    """The Earth's rotation since t = 0 [deg, 0–360]: the angle the scene turns the Earth by."""
    return math.degrees(OMEGA_EARTH * t) % 360.0


class SimClock:
    def __init__(self, speed, *, frame_dt: float = 0.1, low_power: bool = False, max_speed: float = MAX_SPEED,
                 max_backlog_s: float = MAX_BACKLOG_S, max_busy_s: float = MAX_BUSY_S,
                 wall=time.perf_counter, sleep=None):
        self.requested = speed
        self.clamp_reason = None
        self.events: list[dict] = []          # clock reports for the run's event stream (taken by drain())
        self.anomalies: list[dict] = []
        try:
            s = float(speed)
        except (TypeError, ValueError):
            s = float("nan")
        if not math.isfinite(s) or s < 0:
            self._report("speed", f"speed {speed!r} is not a number ≥ 0: running unpaced (as fast as possible)")
            self.clamp_reason = "speed"
            s = 0.0
        elif s > max_speed:
            self._report("max_speed", f"speed {s:g}× above the {max_speed:g}× cap: clamped to {max_speed:g}×",
                         requested_speed=s, speed=max_speed)
            self.clamp_reason = "max_speed"
            s = max_speed
        self.speed = s                         # 0: unpaced
        rate = self.rate = LOW_POWER_FRAME_RATE if low_power else FRAME_RATE
        self.base_frame_dt = frame_dt
        self.frame_dt = max(frame_dt, s / rate) if s > 0 else frame_dt
        self.max_frame_gap_s = MAX_FRAME_GAP_S * (2.0 if low_power else 1.0)
        self._last_frame_wall = None
        self.max_backlog_s, self.max_busy_s = max_backlog_s, max_busy_s
        self.wall = wall
        self.sleep = sleep                     # f(seconds) -> None; None: time.sleep
        self.cpu_clamped = False
        self.n_rebase = 0
        self._wall0 = self._busy0 = None
        self._t0 = 0.0
        self._next_frame = 0.0
        self._last_t = None

    # --- reporting -------------------------------------------------------------------------
    def _report(self, reason, text, **kw):
        e = {"kind": "clock", "reason": reason, "text": text, **kw}
        self.events.append(e)
        return e

    def drain(self) -> list[dict]:
        out, self.events = self.events, []
        return out

    # --- pacing ----------------------------------------------------------------------------
    def start(self, t: float = 0.0):
        self._wall0 = self._busy0 = self._last_frame_wall = self.wall()
        self._t0 = self._next_frame = t
        self._last_t = t
        return self

    def frame_due(self, t: float, final: bool = False) -> bool:
        """True when a frame should go out at simulated time t (and schedules the next one): on the
        simulated-time grid, or when the last frame is more than max_frame_gap_s of wall time ago."""
        late = self._last_frame_wall is not None and self.wall() - self._last_frame_wall >= self.max_frame_gap_s
        if final or late or t + 1e-9 >= self._next_frame:
            while self._next_frame <= t + 1e-9:
                self._next_frame += self.frame_dt
            self._last_frame_wall = self.wall()
            return True
        return False

    def wait_s(self, t: float) -> float:
        """Wall seconds to wait so t_sim keeps to the speed (0 when behind or unpaced).
        Re-bases the pace when the CPU has fallen more than max_backlog_s behind."""
        if self.speed <= 0:
            return 0.0
        now = self.wall()
        ahead = (t - self._t0) / self.speed - (now - self._wall0)
        if ahead < -self.max_backlog_s:
            achieved = (t - self._t0) / max(now - self._wall0, 1e-9)
            if not self.cpu_clamped:
                self._report("cpu", f"the CPU keeps {achieved:.3g}× of the requested {self.speed:g}×: "
                                    f"time acceleration clamped (the physics step is unchanged)",
                             requested_speed=self.speed, achieved_speed=achieved, t=t)
            self.cpu_clamped = True
            self.n_rebase += 1
            self.frame_dt = max(self.base_frame_dt, achieved / self.rate)   # frames at the achieved pace
            self._wall0, self._t0 = now, t       # drop the backlog: no catch-up stall
            return 0.0
        return max(ahead, 0.0)

    def pause(self, t: float, wait=None):
        """After a frame: sleep until t_sim is due, or yield briefly after a long busy stretch.
        ``wait(seconds)`` may be a stop event's wait (returns early on stop)."""
        w = self.wait_s(t)
        now = self.wall()
        if w <= 0 and now - self._busy0 < self.max_busy_s:
            return 0.0
        w = max(w, YIELD_S)
        (wait or self.sleep or time.sleep)(w)
        self._busy0 = self.wall()
        return w

    def achieved_speed(self, t: float) -> float:
        el = self.wall() - (self._wall0 if self._wall0 is not None else self.wall())
        return (t - self._t0) / el if el > 0 else float("inf")

    # --- consistency -----------------------------------------------------------------------
    def check(self, t: float, h_max: float, q=None) -> list[dict]:
        """Anomalies of the step that just ended at t (empty when all is well)."""
        found = []
        if self._last_t is not None:
            h = t - self._last_t
            if not h > 0:
                found.append({"what": "time", "t": t,
                              "text": f"simulation time went from {self._last_t:.6g} s to {t:.6g} s"})
            elif h > h_max + 1e-8:
                found.append({"what": "step", "t": t,
                              "text": f"a {h:.4g} s step is longer than the fixed {h_max:.4g} s step"})
        self._last_t = t
        if q is not None:
            n = float(np.linalg.norm(q))
            if not abs(n - 1.0) < 1e-6:
                found.append({"what": "attitude", "t": t,
                              "text": f"attitude quaternion norm {n:.9g} (≠ 1)"})
        for a in found:                        # reported (the first 3 of a kind), all counted
            a["kind"] = "clock"
            a["reason"] = "anomaly"
            self.anomalies.append(a)
            if sum(1 for x in self.anomalies if x["what"] == a["what"]) <= 3:
                self.events.append(a)
        return found

    def status(self, t: float) -> dict:
        """The clock as each frame carries it: the browser slaves its scene clock to t_sim."""
        return {"t_sim": t, "speed": self.speed, "frame_dt": self.frame_dt, "earth_deg": earth_angle_deg(t),
                "clamped": "cpu" if self.cpu_clamped else self.clamp_reason,
                "anomalies": len(self.anomalies)}


def drive(sim, t_end: float, clock: SimClock, *, on_step=None, on_frame=None, stop=None, wait=None,
          q_slice=None, step=None):
    """Run ``sim`` (fixed steps, ``sim.step(t_end)``) to ``t_end`` paced by ``clock``.
    ``on_step(applied)`` after every step, ``on_frame(sim)`` when a frame is due, ``stop()``
    -> True to end early, ``q_slice`` the attitude quaternion's slice of ``sim.y`` (checked),
    ``step()`` instead of ``sim.step(t_end)`` (e.g. under a lock)."""
    clock.start(sim.t)
    h_max = max(getattr(sim, "dt", 0.0) or 0.0, getattr(sim, "space_dt", 0.0) or 0.0)
    while sim.t < t_end - 1e-12 and not (stop and stop()) and not getattr(sim, "stopped", False):
        if not np.all(np.isfinite(sim.y)):     # corrupted between steps (an event, a trigger): stop cleanly
            sim.guard.check(sim.t, sim.y)
        applied = step() if step else sim.step(t_end)
        if applied is False:                   # the simulator could not advance (at t_end within roundoff)
            break
        clock.check(sim.t, h_max, sim.y[q_slice] if q_slice is not None else None)
        if on_step:
            on_step(applied)
        final = sim.t >= t_end - 1e-12 or getattr(sim, "stopped", False)
        if clock.frame_due(sim.t, final):
            if on_frame:
                on_frame(sim)
            clock.pause(sim.t, wait)
    return sim
