"""One simulation clock (physics/clock.py): time acceleration paces a run but never changes its
physics, the Earth's angle, the ground reference and the weather all follow the same t_sim, and
clamps / anomalies are reported."""
import json
import math

import numpy as np
import pytest

from physics.clock import FRAME_RATE, MAX_SPEED, SimClock, drive, earth_angle_deg
from physics.constants import OMEGA_EARTH
from physics.guard import SimulationAborted
from physics.scenario import DesignParams, Scenario
from physics.vehicle import Q, R

GUSTY_FRONT = {"name": "clock_front", "surface_wind_mps": 4.0, "seed": 2,
               "timeline": [{"t_s": 3.0, "ramp_s": 2.0, "surface_wind_mps": 16.0, "gust_sigma_mps": 3.0}]}


class FakeWall:
    """A wall clock the test controls: ``cost`` wall seconds pass per simulation step."""

    def __init__(self, cost=0.0):
        self.now, self.cost, self.slept = 0.0, cost, 0.0

    def __call__(self):
        return self.now

    def sleep(self, s):
        self.now += s
        self.slept += s


def _scn(t_end=8.0, weather=GUSTY_FRONT):
    return Scenario(DesignParams(), t_end=t_end, weather=weather, launch_rail=True)


def _drive(speed, wall=None, t_end=8.0, **kw):
    scn = _scn(t_end)
    sim = scn.simulation()
    wall = wall or FakeWall()
    clock = SimClock(speed, wall=wall, sleep=wall.sleep, **kw)
    frames = []
    step0 = sim.step

    def step():
        wall.now += wall.cost
        return step0(scn.t_end)

    drive(sim, scn.t_end, clock, step=step, q_slice=Q,
          on_frame=lambda s: frames.append((s.t, wall.now, s.y.copy())))
    return sim, clock, frames, wall


# ------------------------------------------------------------------ the physics ignores the speed

@pytest.mark.parametrize("speed", [0, 1.0, 37.5, 4000.0])
def test_any_time_acceleration_gives_the_same_flight(speed):
    ref = _scn().run()
    sim, clock, frames, wall = _drive(speed)
    assert sim.t == ref.t[-1]
    np.testing.assert_array_equal(sim.y, ref.y[-1])           # bit for bit: fixed physics steps
    assert clock.anomalies == []
    if speed > 0:                                              # paced: wall time = t_sim / speed
        assert wall.now == pytest.approx(sim.t / speed, rel=0.02, abs=0.01)


def test_a_slow_cpu_clamps_the_speed_not_the_physics():
    ref = _scn().run()
    wall = FakeWall(cost=0.05)                                 # 0.02 s steps take 0.05 s: 0.4× at most
    sim, clock, frames, _ = _drive(1000.0, wall)
    np.testing.assert_array_equal(sim.y, ref.y[-1])
    ev = clock.drain()
    cpu = [e for e in ev if e["reason"] == "cpu"]
    assert len(cpu) == 1 and cpu[0]["requested_speed"] == 1000.0 and 0.2 < cpu[0]["achieved_speed"] < 0.6
    assert clock.status(sim.t)["clamped"] == "cpu" and clock.n_rebase >= 1
    # no catch-up stall: it never sleeps once behind, and frames keep coming at a steady pace
    assert wall.slept < 0.1 * wall.now
    gaps = np.diff([w for _, w, _ in frames])
    assert gaps.max() < 0.35                                   # ≤ 0.25 s of wall time + one step
    assert clock.frame_dt < 1000.0 / FRAME_RATE                # frame interval follows the achieved pace


@pytest.mark.parametrize("speed, reason, effective", [
    (1e6, "max_speed", MAX_SPEED), (-3.0, "speed", 0.0), (float("nan"), "speed", 0.0), ("fast", "speed", 0.0),
])
def test_bad_or_excessive_speeds_are_clamped_and_reported(speed, reason, effective):
    c = SimClock(speed)
    ev = c.drain()
    assert c.speed == effective and [e["reason"] for e in ev] == [reason]
    assert c.status(0.0)["clamped"] == reason


def test_frames_stay_under_the_rate_cap_at_high_speed():
    sim, clock, frames, wall = _drive(60.0, t_end=60.0)        # 1 s of wall time
    per_wall_s = len(frames) / wall.now
    assert per_wall_s <= FRAME_RATE * 1.05
    assert clock.frame_dt == pytest.approx(60.0 / FRAME_RATE)
    low = SimClock(3000.0, low_power=True)
    assert low.frame_dt > clock.frame_dt
    assert SimClock(0).frame_dt == 0.1                         # unpaced: the run's own frame interval


def test_long_busy_stretches_yield_to_the_machine():
    wall = FakeWall(cost=0.01)
    sim, clock, frames, _ = _drive(0, wall, t_end=4.0)        # unpaced, 10 ms per step
    assert wall.slept > 0                                       # short pauses: the page keeps its CPU share
    assert wall.slept < 0.1 * wall.now


# ------------------------------------------------------------------ anomalies

def test_step_anomalies_are_reported_and_capped():
    c = SimClock(1.0).start(0.0)
    assert c.check(0.02, 0.02, np.array([1.0, 0, 0, 0])) == []
    assert [a["what"] for a in c.check(0.01, 0.02)] == ["time"]
    assert [a["what"] for a in c.check(0.5, 0.02)] == ["step"]
    assert [a["what"] for a in c.check(0.52, 0.02, np.array([1.0, 0.1, 0, 0]))] == ["attitude"]
    for k in range(10):
        c.check(0.53 + 0.01 * k, 0.02, np.array([2.0, 0, 0, 0]))
    ev = c.drain()
    assert sum(e["what"] == "attitude" for e in ev) == 3 and len(c.anomalies) == 13
    assert all(e["kind"] == "clock" and e["reason"] == "anomaly" for e in ev)
    assert c.status(1.0)["anomalies"] == 13


def test_a_non_finite_state_stops_the_run():
    scn = _scn(4.0)
    sim = scn.simulation()
    sim.step()
    sim.y = sim.y.copy()
    sim.y[3] = float("nan")
    with pytest.raises(SimulationAborted):
        drive(sim, scn.t_end, SimClock(0))


# ------------------------------------------------------------------ one t_sim for everything

def test_earth_angle_follows_t_sim():
    assert earth_angle_deg(0.0) == 0.0
    sidereal = 2 * math.pi / OMEGA_EARTH
    assert earth_angle_deg(sidereal / 4) == pytest.approx(90.0)
    assert earth_angle_deg(sidereal + 10.0) == pytest.approx(math.degrees(OMEGA_EARTH * 10.0))


def _server_frames(speed, t_end=6.0):
    from ui.server import Run
    run = Run(_scn(t_end), speed, parametric=False, low_power=False)
    run._run()                                                  # synchronously, in this thread
    out = {}
    for m in run.messages:
        kind = m.split("\n", 1)[0][len("event: "):]
        data = json.loads(m.split("\n", 2)[1][len("data: "):])
        out.setdefault(kind, []).append(data)
    assert "error" not in out, out.get("error")
    return run, out


def test_server_frames_share_one_clock_at_any_speed():
    from physics.environment import load
    from physics.scenario import pad_frame
    from physics.telemetry import enu_from_pad
    wx = load(GUSTY_FRONT)
    run0, slow = _server_frames(0)
    run1, fast = _server_frames(200.0)
    by_t = {round(f["t"], 9): f for f in slow["frame"]}
    common = [f for f in fast["frame"] if round(f["t"], 9) in by_t]
    assert len(common) >= 2                                     # fewer frames when faster, same t grid
    assert len(fast["frame"]) < len(slow["frame"])
    for f in common:
        g = by_t[round(f["t"], 9)]
        assert f["alt"] == g["alt"] and f["enu"] == g["enu"] and f["rates"] == g["rates"]
    for f in slow["frame"]:
        c = f["clock"]
        assert c["t_sim"] == f["t"] and c["earth_deg"] == pytest.approx(earth_angle_deg(f["t"]))
        if f["alt"] > 1.0:                                      # the wind in the frame is the weather at t_sim
            w = float(np.linalg.norm(wx.at(f["t"]).wind_enu(f["alt"])))
            assert f["wind"] == pytest.approx(w, rel=1e-9)
    # the ground reference: the pad-relative position is the Earth-fixed one at the same t_sim
    sim = run0.sim
    r_pad0 = pad_frame(run0.scn.params.launch_lat_deg)[0]
    last = slow["frame"][-1]
    assert np.allclose(last["enu"], enu_from_pad(sim.t, sim.y[R], r_pad0))
    assert slow["done"][0]["clock"]["anomalies"] == [] and fast["done"][0]["clock"]["anomalies"] == []
    assert fast["frame"][0]["clock"]["frame_dt"] == pytest.approx(200.0 / FRAME_RATE)


# ------------------------------------------------------------------ pause and 1× / 2× / 3×

def _drive_with_controls(controls, t_end=8.0):
    """Drive with the fake wall; ``controls(clock, sim, wall)`` runs at every frame."""
    scn = _scn(t_end)
    sim = scn.simulation()
    wall = FakeWall()
    clock = SimClock(1.0, wall=wall, sleep=wall.sleep)
    steps = []
    step0 = sim.step

    def step():
        steps.append(sim.t)
        return step0(scn.t_end)

    drive(sim, scn.t_end, clock, step=step, q_slice=Q, on_frame=lambda s: controls(clock, s, wall))
    return sim, clock, wall, steps


def test_pause_halts_everything_and_resume_changes_nothing():
    ref = _scn().run()
    held = {}

    def controls(clock, sim, wall):
        if "at" not in held and sim.t >= 2.0:
            held.update(at=sim.t, y=sim.y.copy(), wall=wall.now)
            clock.set_paused(True)
            # while paused the run only waits: resume after 30 s of wall time from the "UI"
            sleep0 = wall.sleep

            def sleep(s):
                sleep0(s)
                if wall.now - held["wall"] >= 30.0 and clock.paused:
                    held["resumed_t"] = sim.t
                    held["resumed_y"] = sim.y.copy()
                    clock.set_paused(False)
            wall.sleep = sleep
            clock.sleep = sleep

    sim, clock, wall, steps = _drive_with_controls(controls)
    assert held["resumed_t"] == held["at"]                               # no step while paused
    np.testing.assert_array_equal(held["resumed_y"], held["y"])          # attitude, position: held
    np.testing.assert_array_equal(sim.y, ref.y[-1])                      # and the flight is unchanged
    # 8 s of flight at 1× plus a 30 s pause; resuming does not race to catch the pause up
    assert wall.now == pytest.approx(8.0 + 30.0, abs=0.3)
    assert clock.status(sim.t)["paused"] is False


def test_speed_buttons_run_at_their_exact_rate():
    ref = _scn().run()
    marks = []

    def controls(clock, sim, wall):
        for t_at, rate in ((2.0, 2.0), (5.0, 3.0)):
            if sim.t >= t_at and rate not in [m[1] for m in marks]:
                clock.set_speed(rate)
                marks.append((sim.t, rate, wall.now))

    sim, clock, wall, _ = _drive_with_controls(controls)
    np.testing.assert_array_equal(sim.y, ref.y[-1])                      # physics untouched by the rate
    (t2, _, w2), (t3, _, w3) = marks
    assert w2 == pytest.approx(t2 / 1.0, abs=0.12)                        # 1× until the 2× press
    assert w3 - w2 == pytest.approx((t3 - t2) / 2.0, abs=0.12)            # 2× until the 3× press
    assert wall.now - w3 == pytest.approx((sim.t - t3) / 3.0, abs=0.12)   # then 3×
    assert clock.status(sim.t)["speed"] == 3.0


def test_clock_control_validates_and_queues_before_the_clock_exists():
    from physics.clock import ClockControl

    class R(ClockControl):
        pass

    r = R()
    with pytest.raises(ValueError):
        r.control_clock({})
    with pytest.raises(ValueError):
        r.control_clock({"paused": "yes"})
    assert r.control_clock({"paused": True})["pending"]
    assert r.control_clock({"speed": 2})["pending"]
    c = r._start_clock(SimClock(1.0))
    assert c.paused and c.speed == 2.0
    assert r.control_clock({"paused": False, "speed": 3})["speed"] == 3.0 and not c.paused
