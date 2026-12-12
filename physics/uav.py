"""Controllable UAV / drone: a multirotor (optionally with a lift-assist wing) flown live from the
main base's UAV pad.

Low-end friendly: a 6-DOF rigid body with small-angle Euler kinematics (tilt stays under the
controller's limit), first-order motor lag, fixed-step RK4 (10 ms), all numpy on a few dozen
floats. The simulator is the same shape as physics.simulator.Simulation for physics.clock.drive
(``t``, ``y``, ``dt``, ``step``, ``stopped``, ``guard``), so the server paces it with the one clock
(❚❚, 1×/2×/3×) like a rocket flight.

Frames
    local ENU about the UAV pad's H (x east, y north, z up, m); ground = the graded base (z = 0)
    body: x forward, y left, z up. Angles: roll φ (right side down +), pitch θ (nose up +),
    heading ψ (compass, clockwise from north). Body → local:  R = [fwd | left | up](ψ) · Ry(−θ) · Rx(φ)

Controls (−1..1, the pilot's sticks)
    throttle (up), pitch (forward), roll (right), yaw (turn right); modes:
      manual    stabilized: sticks → tilt angle, throttle → collective about hover
      alt_hold  sticks → tilt, throttle → climb rate; centred it holds the altitude
      hover     position hold: sticks → velocity in the heading frame; centred it holds the spot
    commands: takeoff (climb to 15 m and hold), land (descend and disarm), arm / disarm

Environment: density, temperature and wind from physics.environment (timeline weather changes as
the flight goes on), turbulence advected past the drone, rain (avionics water ingress), icing
in cloud below 0 °C (rotor efficiency), low-altitude bird strikes (random, or the player's).

Components and damage (the F1-style damage HUD, visuals/src/scene/uavStress.js)
    frame, rotor 1..n, motors / ESC, avionics + camera pod, battery, wing (if any): each a live load
    (fraction of what breaks or stops it: 1 = limit) and a health 0..1 that only goes down. Rotor
    health scales that rotor's thrust (the mixer does not know: a hit rotor tips the drone), motor
    health all of them; failed avionics drop position hold; battery health is capacity.
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass, fields, replace

import numpy as np

from . import atmosphere
from .constants import G0
from .guard import SimulationAborted

DT = 0.01
TAKEOFF_ALT_M = 15.0
RHO0 = 1.225
BIRD_TOP_M = 150.0                 # automatic strikes only below this height above the ground
BIRD_RATE_PER_KM = 0.15            # strikes per km flown at the ground (falls off with height)
LOG_THROTTLE_S = 5.0
GEOFENCE_M = 2800.0                # the graded main base: beyond it the ground is not modelled
ROTOR_DRAG_K = 0.01                # rotor "H-force": N of drag per N of thrust per m/s of edgewise air
TIP_SPEED_MPS = 200.0              # propeller tip speed at full thrust (sets the rpm: rpm ∝ √thrust)
EDGEWISE_REF_MPS = 25.0            # edgewise airflow that doubles the blade load (advancing / retreating blade)
WIND_SHIFT_MPS = 3.0               # a change of the mean wind this big since the last line is logged
GUST_WARN_MPS = 5.0                # a gust this strong (over the mean wind) is a WARN
BIRD_CRIT_J = {"rotor": 60.0, "frame": 400.0, "camera": 150.0, "battery": 300.0, "wing": 200.0}


@dataclass(frozen=True)
class UavDesign:
    """Airframe, rotors, motors, battery and payload. Units: m, kg, N, Wh, W."""
    name: str = "Tölge-K4 Gözcü"
    rotors: int = 4                     # 4 quad, 6 hexa, 8 octo (X layout)
    arm_m: float = 0.45                 # centre → motor
    rotor_d_m: float = 0.38             # propeller diameter
    motor_max_thrust_n: float = 32.0    # per rotor, sea level
    motor_mass_kg: float = 0.12         # each, with its propeller and ESC
    motor_tau_s: float = 0.05           # thrust response time
    motor_temp_limit_c: float = 110.0
    frame_mass_kg: float = 1.6
    battery_wh: float = 222.0           # 6S 10 Ah
    battery_mass_kg: float = 1.35
    battery_max_c: float = 25.0         # max discharge, × capacity per hour
    camera_mass_kg: float = 0.45        # sensor / camera pod (gimbal)
    camera_fov_deg: float = 84.0
    camera_w: float = 8.0
    avionics_w: float = 18.0
    rain_limit_mmh: float = 15.0        # avionics sealing (IP-style): water ingress above this
    wing_area_m2: float = 0.0           # lift-assist wing (VTOL hybrid); 0 = pure multirotor
    wing_cl: float = 0.6
    wing_mass_kg: float = 0.0
    cd_area_m2: float = 0.06            # drag area C_D·A
    max_tilt_deg: float = 30.0
    max_yaw_rate_dps: float = 120.0
    max_climb_mps: float = 5.0
    max_speed_mps: float = 16.0         # hover mode's velocity command at full stick
    limit_g: float = 4.0                # frame ultimate load factor

    def __post_init__(self):
        probs = []
        for f in fields(self):
            v = getattr(self, f.name)
            if f.name == "name":
                continue
            if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
                probs.append(f"{f.name}: must be a finite number (got {v!r})")
            elif v < 0 or (v == 0 and f.name not in ("wing_area_m2", "wing_mass_kg", "camera_mass_kg", "camera_w")):
                probs.append(f"{f.name}: must be > 0 (got {v!r})")
        if not probs and int(self.rotors) not in (4, 6, 8):
            probs.append(f"rotors: must be 4, 6 or 8 (got {self.rotors!r})")
        if not probs and self.max_tilt_deg > 45:
            probs.append("max_tilt_deg: at most 45")
        if probs:
            from config.schema import DesignError
            raise DesignError(f"UAV '{self.name}'", probs, what="UAV design")

    @classmethod
    def from_dict(cls, d: dict | None) -> "UavDesign":
        d = dict(d or {})
        names = {f.name for f in fields(cls)}
        kw = {k: (str(v) if k == "name" else (int(v) if k == "rotors" else float(v))) for k, v in d.items() if k in names}
        return cls(**kw)

    def to_dict(self):
        return asdict(self)

    @property
    def mass(self) -> float:
        return (self.frame_mass_kg + self.battery_mass_kg + self.camera_mass_kg + self.wing_mass_kg
                + self.rotors * self.motor_mass_kg)

    @property
    def max_thrust(self) -> float:
        return self.rotors * self.motor_max_thrust_n

    @property
    def thrust_to_weight(self) -> float:
        return self.max_thrust / (self.mass * G0)

    @property
    def disk_area(self) -> float:
        return math.pi * self.rotor_d_m ** 2 / 4

    def hover_power_w(self, rho: float = RHO0) -> float:
        f = self.mass * G0 / self.rotors
        return self.rotors * f ** 1.5 / math.sqrt(2 * rho * self.disk_area) / ETA + self.avionics_w + self.camera_w

    def summary(self) -> dict:
        p = self.hover_power_w()
        return {"name": self.name, "mass_kg": self.mass, "thrust_to_weight": self.thrust_to_weight,
                "hover_throttle": 1 / self.thrust_to_weight, "hover_power_w": p,
                "hover_endurance_min": 60 * 0.85 * self.battery_wh / p, "rotors": int(self.rotors)}


ETA = 0.62                          # figure of merit × motor/ESC efficiency


def rotor_layout(d: UavDesign):
    """[(x, y, spin)] of the rotors in the body frame (X layout, first rotor front-left)."""
    n = int(d.rotors)
    out = []
    for k in range(n):
        a = math.pi / n + 2 * math.pi * k / n            # 45°, 135°, … for a quad
        out.append((d.arm_m * math.cos(a), d.arm_m * math.sin(a), 1.0 if k % 2 == 0 else -1.0))
    return out


def body_to_local(phi, theta, psi):
    f = np.array([math.sin(psi), math.cos(psi), 0.0])
    l = np.array([-math.cos(psi), math.sin(psi), 0.0])
    u = np.array([0.0, 0.0, 1.0])
    cr, sr, cp, sp = math.cos(phi), math.sin(phi), math.cos(-theta), math.sin(-theta)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    return np.column_stack([f, l, u]) @ Ry @ Rx


def _wx(w, name, default=0.0):
    """A weather field, blended across a timeline ramp (physics.environment._WeatherBlend)."""
    if hasattr(w, "a") and hasattr(w, "s") and not hasattr(w, name):
        a, b = _wx(w.a, name, default), _wx(w.b, name, default)
        return a + (b - a) * w.s
    return float(getattr(w, name, default) or 0.0)


COMPONENTS = ("frame", "rotors", "motors", "avionics", "battery", "wing")
NAMES_TR = {"frame": "Gövde", "motors": "Motorlar / ESC", "avionics": "Aviyonik + kamera", "battery": "Batarya",
            "wing": "Kanat"}


class UavGuard:
    """NaN / Inf guard (physics.clock.drive calls check on a corrupted state)."""
    def check(self, t, y):
        if not np.all(np.isfinite(y)):
            raise SimulationAborted("non-finite UAV state", float(t), np.array(y), None, {})


class UavSim:
    """One UAV flight. ``set_controls``/``command``/``bird`` may be called between steps (the server
    holds a lock); ``frame()`` is the telemetry snapshot; ``log`` collects INFO / WARN / CRIT entries."""

    def __init__(self, design: UavDesign | None = None, weather=None, elevation_m: float = 0.0,
                 seed: int = 7, birds: bool = True, dt: float = DT):
        from .environment import load as load_env
        self.d = design or UavDesign()
        self.weather = load_env(weather) if not hasattr(weather, "at") else weather
        self.elevation_m = float(elevation_m)
        self.dt, self.t = float(dt), 0.0
        self.rng = np.random.default_rng(int(seed))
        self.birds = bool(birds)
        self.layout = rotor_layout(self.d)
        n = int(self.d.rotors)
        self.n = n
        self.B = np.array([[1.0] * n, [y for _, y, _ in self.layout], [-x for x, _, _ in self.layout],
                           [s * 0.02 for _, _, s in self.layout]])
        self.B_pinv = np.linalg.pinv(self.B)
        self.B3_pinv = np.linalg.pinv(self.B[:3])          # thrust, roll, pitch only (yaw given up)
        m_rot = self.d.motor_mass_kg
        r2 = self.d.arm_m ** 2
        body = self.d.mass - n * m_rot
        self.I = np.array([0.5 * n * m_rot * r2 + 0.02 * body, 0.5 * n * m_rot * r2 + 0.02 * body,
                           n * m_rot * r2 + 0.03 * body])
        # y = [p(3), v(3), (φ, θ, ψ), (φ', θ', ψ'), rotor thrusts(n), energy used Wh]
        self.y = np.zeros(12 + n + 1)
        self.stopped = False
        self.guard = UavGuard()
        self.controls = {"throttle": 0.0, "pitch": 0.0, "roll": 0.0, "yaw": 0.0}
        self.mode = "alt_hold"
        self.armed = False
        self.landing = False
        self.on_ground = True
        self.hold_z = 0.0
        self.hold_xy = np.zeros(2)
        self.health = {"frame": 1.0, "motors": 1.0, "avionics": 1.0, "battery": 1.0, "wing": 1.0,
                       **{f"rotor{k + 1}": 1.0 for k in range(n)}}
        self.load = {k: 0.0 for k in self.health}
        self.peak = {k: 0.0 for k in self.health}
        self.cause = {k: "" for k in self.health}
        self.motor_temp = None
        self.ice = 0.0
        self.distance_m = 0.0
        self.max_alt = 0.0
        self.f_cmd = np.zeros(n)
        self.log: list = []
        self._last_log: dict = {}
        self.terminal = None
        self.strikes = []
        self._env = None
        self.landings = 0
        self.i_att = np.zeros(2)                       # roll / pitch integrators (trim out a weak rotor)
        # rotor speed: revolutions turned so far (the scene spins the propellers from this, on the
        # physics clock: they stop when it is paused and run 2× / 3× with it) and rev/s now
        self.rps_max = TIP_SPEED_MPS / (math.pi * self.d.rotor_d_m)
        self.revs = np.zeros(n)
        self.rps = np.zeros(n)
        self.mean_wind = np.zeros(3)
        self.gust = np.zeros(3)
        self.wind10 = np.zeros(3)
        self._wind_ref = None                          # mean wind at the last "wind changed" line

    # ---------------------------------------------------------------- pilot input
    def set_controls(self, c: dict):
        for k in ("throttle", "pitch", "roll", "yaw"):
            if k in c:
                v = float(c[k])
                if not math.isfinite(v):
                    raise ValueError(f"control {k} must be finite")
                self.controls[k] = max(-1.0, min(1.0, v))
        if "mode" in c:
            self.set_mode(c["mode"])

    def set_mode(self, mode: str):
        if mode not in ("manual", "alt_hold", "hover"):
            raise ValueError("mode must be manual, alt_hold or hover")
        if mode == "hover" and self.health["avionics"] < 0.3:
            self._log("WARN", "nohover", "Aviyonik hasarlı: konum tutma kullanılamıyor", part="avionics")
            return
        if mode != self.mode:
            self.mode = mode
            self.hold_z, self.hold_xy = float(self.y[2]), self.y[0:2].copy()
            self._log("INFO", f"mode-{mode}", {"manual": "Mod: elle (dengeli)", "alt_hold": "Mod: irtifa tutma",
                                               "hover": "Mod: konum tutma (hover)"}[mode])

    def command(self, cmd: str):
        if cmd == "takeoff":
            if self.terminal:
                return
            self.armed, self.landing = True, False
            if self.mode == "manual" or (self.mode == "alt_hold" and self.health["avionics"] >= 0.3):
                self.mode = "hover"                     # take off holding the spot (GPS hold)
            self.hold_z = max(float(self.y[2]), TAKEOFF_ALT_M)
            self.hold_xy = self.y[0:2].copy()
            self._log("INFO", "takeoff", f"Kalkış: {TAKEOFF_ALT_M:.0f} m'ye tırmanıp bekleyecek")
        elif cmd == "land":
            self.landing = True
            self.hold_xy = self.y[0:2].copy()
            self._log("INFO", "land", "İniş: alçalıyor")
        elif cmd == "arm":
            self.armed = True
        elif cmd == "disarm":
            if self.on_ground:
                self.armed = False
                self._log("INFO", "disarm", "Motorlar durdu")
        else:
            raise ValueError("command must be takeoff, land, arm or disarm")

    # ---------------------------------------------------------------- environment
    def env(self, z: float):
        """(ρ, T °C, wind ENU, rain mm/h, lwc g/m³, cloud) at height z above the pad, time t."""
        w = self.weather.at(self.t)
        h = max(z, 0.0)
        T, _p, rho, _a = w.properties(h + self.elevation_m)
        mean = w.mean_wind(max(h, 2.0))
        U = float(np.linalg.norm(mean[:2]))
        s = (self.t * max(U, 3.0)) % 1500.0            # frozen turbulence blowing past the drone
        gust = w.gust(h + s) if h + s < 2900.0 else np.zeros(3)
        wind = mean + gust
        self.mean_wind, self.gust = mean, gust
        self.wind10 = w.mean_wind(10.0)                # the weather's own wind (10 m): changes only in time
        rain = _wx(w, "rain_rate_mmh") if h <= _wx(w, "rain_top_m", 0.0) + 1e-9 or _wx(w, "rain_top_m") == 0 else 0.0
        cb, ct = _wx(w, "cloud_base_m"), _wx(w, "cloud_top_m")
        in_cloud = ct > cb and cb <= h + self.elevation_m <= ct
        lwc = _wx(w, "lwc_gm3") if in_cloud else 0.0
        return float(rho), float(T) - 273.15, wind, float(rain), float(lwc)

    # ---------------------------------------------------------------- controller
    def _controller(self, y, rho):
        d, c = self.d, self.controls
        p, v, ang, rate = y[0:3], y[3:6], y[6:9], y[9:12]
        phi, theta, psi = ang
        m, g = d.mass, G0
        n = self.n
        if not self.armed or self.terminal:
            return np.zeros(n)
        dens = rho / RHO0
        tmax = d.max_thrust * dens
        fwd = np.array([math.sin(psi), math.cos(psi)])
        right = np.array([math.cos(psi), -math.sin(psi)])
        tilt = math.radians(d.max_tilt_deg)
        avion = self.health["avionics"]
        gain = 1.0 if avion >= 0.3 else 0.5           # damaged avionics: sloppier stabilization
        mode = self.mode if not (self.mode == "hover" and avion < 0.3) else "alt_hold"
        # horizontal: hover → velocity loop, else the sticks are tilt angles
        if mode == "hover" or self.landing:
            sticks = abs(c["pitch"]) > 0.05 or abs(c["roll"]) > 0.05
            if sticks and not self.landing:
                vd = fwd * c["pitch"] * d.max_speed_mps + right * c["roll"] * d.max_speed_mps
                self.hold_xy = p[0:2].copy()
            else:
                err = self.hold_xy - p[0:2]
                vd = 0.8 * err
                sp = float(np.linalg.norm(vd))
                if sp > 5.0:
                    vd *= 5.0 / sp
            ad = 1.8 * (vd - v[0:2])
            an = float(np.linalg.norm(ad))
            if an > 6.0:
                ad *= 6.0 / an
            th_d = -math.atan2(float(ad @ fwd), g)
            ph_d = math.atan2(float(ad @ right), g)
        else:
            th_d, ph_d = -c["pitch"] * tilt, c["roll"] * tilt
        th_d, ph_d = max(-tilt, min(tilt, th_d)), max(-tilt, min(tilt, ph_d))
        yaw_rate_d = c["yaw"] * math.radians(d.max_yaw_rate_dps)
        # vertical
        cosang = max(math.cos(phi) * math.cos(theta), 0.5)
        hover_frac = min(1.0, m * g / max(tmax, 1e-6))
        if self.landing:
            vz_d = -1.5 if p[2] > 4.0 else -0.6
            T = m * (g + max(-0.6 * g, min(0.6 * g, 2.5 * (vz_d - v[2])))) / cosang
        elif mode == "manual":
            u = c["throttle"]
            frac = hover_frac + u * (1 - hover_frac) if u >= 0 else hover_frac * (1 + u)
            T = frac * tmax / cosang
        else:
            if abs(c["throttle"]) > 0.05:
                vz_d = c["throttle"] * d.max_climb_mps
                self.hold_z = float(p[2])
            else:
                vz_d = max(-d.max_climb_mps, min(d.max_climb_mps, 1.2 * (self.hold_z - p[2])))
            T = m * (g + max(-0.6 * g, min(0.6 * g, 2.5 * (vz_d - v[2])))) / cosang
        T = max(0.0, min(T, tmax))
        # attitude: PD on the angles, P on the yaw rate → torques → rotor thrusts (mixer)
        kp, kd, ki = 60.0 * gain, 12.0 * gain, 40.0 * gain
        e_phi, e_th = ph_d - phi, th_d - theta
        if self.on_ground:
            self.i_att[:] = 0.0
        else:
            self.i_att = np.clip(self.i_att + self.dt * np.array([e_phi, e_th]), -0.3, 0.3)
        a_phi = kp * e_phi - kd * rate[0] + ki * self.i_att[0]
        a_th = kp * e_th - kd * rate[1] + ki * self.i_att[1]
        a_psi = 4.0 * (yaw_rate_d - rate[2])
        u = np.array([T, self.I[0] * a_phi, -self.I[1] * a_th, -self.I[2] * a_psi])
        # fault-aware mixer (ESC RPM telemetry tells the controller a rotor is weak or gone): the
        # effectiveness matrix scaled by each rotor's health; out of thrust, yaw is given up first
        h = np.array([self.health[f"rotor{k + 1}"] for k in range(n)])
        fmax = d.motor_max_thrust_n * dens
        if np.all(h > 0.999):
            P3, Py = self.B3_pinv, self.B_pinv[:, 3]
        else:
            Be = self.B * h
            P3, Py = np.linalg.pinv(Be[:3]), np.linalg.pinv(Be)[:, 3]
        # thrust, roll and pitch first; yaw gets what headroom is left (a multirotor's weakest axis)
        f0 = P3 @ u[:3]
        dy = Py * u[3]
        s = 1.0
        for a, b in zip(f0, dy):
            if b > 1e-12:
                s = min(s, max(0.0, (fmax - a) / b))
            elif b < -1e-12:
                s = min(s, max(0.0, a / -b))
        f = f0 + s * dy
        return np.clip(f, 0.0, fmax)

    # ---------------------------------------------------------------- dynamics
    def _rhs(self, env):
        d = self.d
        rho, _T, wind, _rain, _lwc = env
        n = self.n
        m = d.mass
        cap_scale = self._capacity_wh()
        rotor_h = np.array([self.health[f"rotor{k + 1}"] for k in range(n)])
        ice = max(0.0, 1.0 - self.ice)
        motors = self.health["motors"]
        xs = np.array([x for x, _, _ in self.layout])
        ys = np.array([yy for _, yy, _ in self.layout])
        ss = np.array([s for _, _, s in self.layout])

        def f(t, y):
            v, ang, rate, fr = y[3:6], y[6:9], y[9:12], y[12:12 + n]
            used = y[12 + n]
            soc = 1.0 - used / cap_scale
            volt = 0.0 if soc <= 0 else 0.85 + 0.15 * min(1.0, soc)
            target = self.f_cmd * rotor_h * motors * ice * volt
            dfr = (target - fr) / d.motor_tau_s
            fr_eff = np.maximum(fr, 0.0)
            R = body_to_local(*ang)
            thrust = R[:, 2] * float(fr_eff.sum())
            va = v - wind                              # air relative to the drone: v_rel = v_uav − v_wind
            van = float(np.linalg.norm(va))
            drag = -0.5 * rho * d.cd_area_m2 * van * va
            # rotor drag (H-force): spinning rotors in edgewise air push back along it, ∝ thrust; the
            # main reason a multirotor drifts with a gust and must lean into the wind to hold
            up = R[:, 2]
            edge = va - float(va @ up) * up
            drag = drag - ROTOR_DRAG_K * float(fr_eff.sum()) * edge
            lift = np.zeros(3)
            if d.wing_area_m2 > 0 and self.health["wing"] > 0:
                u_fwd = -float(va @ R[:, 0])           # air flowing back over the wing as it flies forward
                if u_fwd > 0:
                    lift = 0.5 * rho * u_fwd * u_fwd * d.wing_area_m2 * d.wing_cl * self.health["wing"] * R[:, 2]
            acc = (thrust + drag + lift) / m - np.array([0.0, 0.0, G0])
            tx = float(ys @ fr_eff)
            ty = -float(xs @ fr_eff)
            tz = float((ss * 0.02) @ fr_eff)
            dmp = 0.6
            arate = np.array([tx / self.I[0] - dmp * rate[0], -ty / self.I[1] - dmp * rate[1],
                              -tz / self.I[2] - dmp * rate[2]])
            power = float(np.sum(fr_eff ** 1.5)) / math.sqrt(2 * rho * d.disk_area) / ETA + d.avionics_w + d.camera_w
            dE = power / 3600.0 if self.armed or fr_eff.sum() > 0 else (d.avionics_w + d.camera_w) / 3600.0
            return np.concatenate([v, acc, rate, arate, dfr, [dE]])
        return f

    def _capacity_wh(self):
        env = self._env
        temp = env[1] if env else 15.0
        cold = max(0.0, 15.0 - temp) * 0.01          # Li-ion: about 1 %/K below 15 °C
        return max(1e-6, self.d.battery_wh * self.health["battery"] * max(0.3, 1.0 - cold))

    def step(self, t_end=None):
        if self.stopped:
            return False
        h = self.dt
        y = self.y
        env = self._env = self.env(float(y[2]))
        rho, temp, wind, rain, lwc = env
        if self.motor_temp is None:
            self.motor_temp = temp
        self.f_cmd = self._controller(y, rho)
        f = self._rhs(env)
        k1 = f(self.t, y)
        k2 = f(self.t + h / 2, y + h / 2 * k1)
        k3 = f(self.t + h / 2, y + h / 2 * k2)
        k4 = f(self.t + h, y + h * k3)
        y2 = y + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        self.t += h
        if not np.all(np.isfinite(y2)):
            self.guard.check(self.t, y2)
        self.distance_m += float(np.linalg.norm(y2[0:2] - y[0:2]))
        acc = (y2[3:6] - y[3:6]) / h
        self.y = y2
        fmax0 = self.d.motor_max_thrust_n
        self.rps = self.rps_max * np.sqrt(np.clip(y2[12:12 + self.n], 0.0, None) / fmax0)
        self.rps *= np.array([self.health[f"rotor{k + 1}"] > 0.05 for k in range(self.n)])   # a lost rotor
        self.revs = (self.revs + self.rps * h) % 1e6
        self._ground(acc)
        self._wear(h, env, acc)
        if self.birds and not self.on_ground and not self.terminal:
            self._maybe_bird(h, float(np.linalg.norm(y2[0:3] - y[0:3])))
        self.max_alt = max(self.max_alt, float(self.y[2]))
        return []

    def _ground(self, acc):
        y = self.y
        n = self.n
        if y[2] > 0.0:
            if self.on_ground and y[2] > 0.3:
                self.on_ground = False
                self._log("INFO", "liftoff", "Yerden kesildi")
            return
        vz = float(y[5])
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, math.cos(y[6]) * math.cos(y[7])))))
        if not self.on_ground:
            self.on_ground = True
            hs = float(np.linalg.norm(y[3:5]))
            if -vz > 4.0 or tilt > 45.0 or hs > 6.0:
                self._damage("frame", min(1.0, 0.3 + (-vz) / 10), "Çarpma (düşüş)", f"dikey {-vz:.1f} m/s, eğim {tilt:.0f}°")
                for k in range(n):
                    self._damage(f"rotor{k + 1}", 1.0, "Çarpma (düşüş)", "pervaneler yere vurdu")
                self._damage("avionics", 0.5, "Çarpma (düşüş)", f"dikey {-vz:.1f} m/s")
                self._log("CRIT", "crash", f"İHA düştü: dikey {-vz:.1f} m/s, yatay {hs:.1f} m/s, eğim {tilt:.0f}°")
                self.terminal = "crash"
                self.armed = False
            elif -vz > 2.0:
                self._damage("frame", (-vz - 2.0) / 4.0, "Sert iniş", f"dikey {-vz:.1f} m/s")
                self._log("WARN", "hard", f"Sert iniş: dikey {-vz:.1f} m/s")
            else:
                self.landings += 1
                self._log("INFO", "touchdown", f"Yere indi: dikey {-vz:.1f} m/s")
            if self.landing:
                self.landing = False
                self.armed = False
                self._log("INFO", "landed", "İniş tamam, motorlar durdu")
        y[2] = 0.0
        y[5] = max(0.0, y[5])
        thrust_up = float(np.sum(y[12:12 + n]))
        if thrust_up < self.d.mass * G0:              # resting: level, no slide, no spin
            y[3:5] *= math.exp(-8.0 * self.dt)
            y[6:8] = 0.0
            y[9:12] = 0.0
            self.hold_z = max(self.hold_z, 0.0) if self.armed else 0.0

    # ---------------------------------------------------------------- wear, weather, damage
    def _wear(self, h, env, acc):
        d, y, n = self.d, self.y, self.n
        rho, temp, wind, rain, lwc = env
        fr = np.maximum(y[12:12 + n], 0.0)
        fmax = d.motor_max_thrust_n
        # blade load: thrust, raised by edgewise air (wind and speed across the rotor disc)
        R = body_to_local(*y[6:9])
        va = y[3:6] - wind
        v_edge = float(np.linalg.norm(va - float(va @ R[:, 2]) * R[:, 2]))
        edge_f = 1.0 + (v_edge / EDGEWISE_REF_MPS) ** 2
        for k in range(n):
            self._set_load(f"rotor{k + 1}", 0.9 * fr[k] / fmax * edge_f, "Pervane yükü",
                           f"{fr[k]:.1f} N / {fmax:.0f} N, yandan hava {v_edge:.1f} m/s")
        # motors: first-order temperature, heat ∝ throttle²
        thr = float(np.max(fr)) / fmax if n else 0.0
        self.motor_temp += h * ((temp + 80.0 * thr * thr) - self.motor_temp) / 60.0
        r = self.motor_temp / d.motor_temp_limit_c
        self._set_load("motors", r, "Motor sıcaklığı", f"{self.motor_temp:.0f} °C / {d.motor_temp_limit_c:.0f} °C")
        if r > 1.0:
            self._hurt("motors", h * 0.01 * (r - 1.0) * 10, "Aşırı ısınma")
            self._log("WARN", "hot", f"Motorlar aşırı ısındı: {self.motor_temp:.0f} °C", part="motors")
        # frame: load factor
        # load factor from the rotors' thrust (not the finite-difference acceleration: a ground
        # contact's velocity reset would read as a spike)
        g_load = float(np.sum(fr)) / (d.mass * G0)
        self._set_load("frame", g_load / d.limit_g, "Yük çarpanı", f"{g_load:.1f} g / {d.limit_g:.1f} g")
        # battery: C-rate, charge
        used = float(y[12 + n])
        cap = self._capacity_wh()
        soc = 1.0 - used / cap
        power = float(np.sum(fr ** 1.5)) / math.sqrt(2 * rho * d.disk_area) / ETA + d.avionics_w + d.camera_w
        crate = power / max(d.battery_wh, 1e-6)
        self._set_load("battery", max(crate / d.battery_max_c, 1.0 - soc if soc < 0.15 else 0.0),
                       "Deşarj hızı" if soc >= 0.15 else "Batarya bitiyor", f"{crate:.1f} C, şarj %{max(soc, 0) * 100:.0f}")
        if soc <= 0.0 and self.armed:
            self._log("CRIT", "empty", "Batarya bitti: motorlar duruyor", part="battery")
        elif soc < 0.15 and self.armed:
            self._log("CRIT", "soc15", f"Batarya %{soc * 100:.0f}: hemen in", part="battery")
        elif soc < 0.30 and self.armed:
            self._log("WARN", "soc30", f"Batarya %{soc * 100:.0f}: dönüşe geç", part="battery")
        # avionics / camera: rain (water ingress), cold
        ri = rain / d.rain_limit_mmh if not self.on_ground or self.armed else 0.0
        self._set_load("avionics", ri, "Yağmur (su girişi)", f"{rain:.0f} mm/sa / sızdırmazlık {d.rain_limit_mmh:.0f} mm/sa")
        if ri > 1.0:
            self._hurt("avionics", h * 0.004 * (ri - 1.0), "Su girişi")
            self._log("WARN", "rain", f"Yağmur sızdırmazlık sınırının üstünde ({rain:.0f} mm/sa): aviyonik ıslanıyor", part="avionics", every=15.0)
        elif rain > 0 and not self.on_ground:
            self._log("INFO", "rain-ok", f"Yağmur: {rain:.0f} mm/sa (sızdırmazlık içinde)", every=120.0)
        # icing: supercooled cloud water on the props
        if lwc > 0 and temp < 0 and not self.on_ground:
            self.ice = min(0.6, self.ice + h * 0.002 * lwc * min(1.0, -temp / 5))
            if self.ice > 0.05:
                self._log("WARN", "ice", f"Pervanelerde buzlanma: itki %{self.ice * 100:.0f} azaldı", part="rotors")
        # wind: a shift of the mean wind (weather timeline, height), gusts over it
        if not self.on_ground or self.armed:
            mw = self.wind10                           # not the climb through the wind's shear
            if self._wind_ref is None:
                self._wind_ref = mw.copy()
            elif float(np.linalg.norm(mw[:2] - self._wind_ref[:2])) > WIND_SHIFT_MPS:
                old, new = float(np.linalg.norm(self._wind_ref[:2])), float(np.linalg.norm(mw[:2]))
                lvl = "WARN" if new > 0.6 * d.max_speed_mps else "INFO"
                if self._log(lvl, "windshift", f"Rüzgâr değişti: {old:.1f} → {new:.1f} m/s, {wind_from_tr(mw)}",
                             every=10.0):
                    self._wind_ref = mw.copy()
            g = float(np.linalg.norm(self.gust[:2]))
            if g > GUST_WARN_MPS and not self.on_ground:
                self._log("WARN", "gust", f"Sert hamle: +{g:.1f} m/s, motorlar dengelemek için zorlanıyor", every=10.0)
        wn = float(np.linalg.norm(wind[:2]))
        if wn > 0.7 * d.max_speed_mps and not self.on_ground:
            self._log("WARN", "wind", f"Rüzgâr {wn:.1f} m/s: İHA'nın hız sınırına yakın ({d.max_speed_mps:.0f} m/s)", every=15.0)
        if d.wing_area_m2 > 0:
            va = float(np.linalg.norm(y[3:6] - wind))
            q = 0.5 * rho * va * va
            self._set_load("wing", q * d.wing_area_m2 * 1.2 / (d.limit_g * d.mass * G0), "Kanat yükü", f"q {q:.0f} Pa")
        # geofence: the graded main base
        if float(np.linalg.norm(y[0:2])) > GEOFENCE_M and not self.on_ground:
            self._log("WARN", "fence", f"Ana üs sınırının dışında ({np.linalg.norm(y[0:2]) / 1000:.1f} km): geri dön")

    def _set_load(self, k, ratio, cause, detail):
        r = max(0.0, float(ratio)) if math.isfinite(ratio) else 0.0
        self.load[k] = r
        if r > self.peak[k] and self.health[k] >= 1.0:   # a damaged part keeps its damage's cause
            self.peak[k], self.cause[k] = r, f"{cause}: {detail}"

    def _hurt(self, k, amount, cause):
        before = self.health[k]
        self.health[k] = max(0.0, before - max(0.0, amount))
        if self.health[k] <= 0.05 < before:
            self._log("CRIT", f"fail-{k}", f"{self.part_name(k)} devre dışı ({cause})", part=k)

    def _damage(self, k, amount, cause, detail):
        self._hurt(k, amount, cause)
        # damage names its cause on the part (the HUD), even under an earlier higher load
        self.peak[k] = max(self.peak[k], 1.0 - self.health[k])
        self.cause[k] = f"{cause}: {detail}"

    def part_name(self, k):
        return f"Rotor {k[5:]}" if k.startswith("rotor") else NAMES_TR.get(k, k)

    def _maybe_bird(self, h, ds):
        z = float(self.y[2])
        if z > BIRD_TOP_M:
            return
        lam = BIRD_RATE_PER_KM * (ds / 1000.0) * math.exp(-z / 80.0)
        if self.rng.random() < lam:
            self.bird()

    def bird(self, zone: str | None = None, mass_kg: float | None = None):
        """A bird strike now: zone rotorN | frame | camera | battery | wing (None: by exposed area)."""
        n = self.n
        if zone is None:
            r = self.rng.random()
            zone = (f"rotor{int(self.rng.integers(n)) + 1}" if r < 0.55 else "frame" if r < 0.8
                    else "camera" if r < 0.92 else "battery")
        if zone == "rotor":
            zone = f"rotor{int(self.rng.integers(n)) + 1}"
        if zone == "wing" and self.d.wing_area_m2 <= 0:
            zone = "frame"
        if not (zone in ("frame", "camera", "battery", "wing") or (zone.startswith("rotor") and zone[5:].isdigit()
                                                                    and 1 <= int(zone[5:]) <= n)):
            raise ValueError(f"bird zone must be rotor1..rotor{n}, frame, camera, battery or wing (got {zone!r})")
        mb = float(mass_kg) if mass_kg else float(self.rng.uniform(0.3, 1.2))
        ang = self.rng.uniform(0, 2 * math.pi)
        vb = 10.0 * np.array([math.cos(ang), math.sin(ang), 0.0])
        vrel = self.y[3:6] - vb
        vr = max(float(np.linalg.norm(vrel)), 8.0)
        E = 0.5 * mb * vr * vr
        kind = "rotor" if zone.startswith("rotor") else zone
        frac = E / BIRD_CRIT_J[kind]
        part = "avionics" if zone == "camera" else zone
        u = vrel / max(float(np.linalg.norm(vrel)), 1e-6)
        self.y[3:6] -= u * mb * vr / (self.d.mass + mb) * 0.5     # momentum shared (bird bounces off)
        self.y[9:12] += self.rng.normal(0, 0.6, 3)                  # knocked about
        lvl = "CRIT" if frac >= 1.0 else "WARN"
        where = self.part_name(part) if zone != "camera" else "Kamera kapsülü"
        e = {"t": self.t, "zone": zone, "part": part, "mass_kg": mb, "v_rel": vr, "energy_j": E, "damage": min(frac, 1.0)}
        self.strikes.append(e)
        self.log.append({"kind": "uav", "level": lvl, "key": f"bird{len(self.strikes)}", "t": self.t, "part": part,
                         "msg": f"Kuş çarpması: {where}, {mb:.1f} kg kuş, {vr:.0f} m/s, {E:.0f} J"
                                + (" — parça kaybedildi" if frac >= 1.0 else f" — hasar %{min(frac, 1) * 100:.0f}"),
                         "bird": e})
        self._damage(part, frac, "Kuş çarpması", f"{mb:.1f} kg, {vr:.0f} m/s, {E:.0f} J")
        return e

    def _log(self, level, key, msg, part=None, every=LOG_THROTTLE_S):
        last = self._last_log.get(key)
        if last is not None and self.t - last < every:
            return False
        self._last_log[key] = self.t
        self.log.append({"kind": "uav", "level": level, "key": key, "t": self.t, "msg": msg, "part": part})
        return True

    # ---------------------------------------------------------------- telemetry
    def components(self):
        """Damage-HUD rows: [{id, name, type, load, peak, health, cause, status}]."""
        out = []
        keys = ["frame"] + [f"rotor{k + 1}" for k in range(self.n)] + ["motors", "avionics", "battery"]
        if self.d.wing_area_m2 > 0:
            keys.append("wing")
        for k in keys:
            hl = self.health[k]
            out.append({"id": k, "name": self.part_name(k), "type": "rotor" if k.startswith("rotor") else k,
                        "load": self.load[k], "peak": max(self.peak[k], 1.0 - hl), "health": hl,
                        "cause": self.cause[k], "status": "failed" if hl <= 0.05 else "ok"})
        return out

    def frame(self) -> dict:
        y, d, n = self.y, self.d, self.n
        rho, temp, wind, rain, lwc = self._env or self.env(float(y[2]))
        R = body_to_local(*y[6:9])
        cap = self._capacity_wh()
        soc = max(0.0, 1.0 - float(y[12 + n]) / cap)
        fr = np.maximum(y[12:12 + n], 0.0)
        power = float(np.sum(fr ** 1.5)) / math.sqrt(2 * rho * d.disk_area) / ETA + d.avionics_w + d.camera_w
        return {
            "t": self.t, "uav": True, "enu": y[0:3].tolist(), "vel": y[3:6].tolist(),
            "speed": float(np.linalg.norm(y[3:6])), "alt": float(y[2]),
            "att": {"roll": math.degrees(y[6]), "pitch": math.degrees(y[7]), "heading": math.degrees(y[8]) % 360.0},
            "axes_enu": [R[:, 0].tolist(), R[:, 1].tolist(), R[:, 2].tolist()],
            "rotors": (fr / d.motor_max_thrust_n).tolist(),
            "rpm": (60.0 * self.rps).tolist(), "revs": self.revs.tolist(),
            "mode": self.mode, "armed": self.armed, "landing": self.landing, "on_ground": self.on_ground,
            "battery": {"soc": soc, "wh_left": soc * cap, "power_w": power,
                        "minutes_left": 60.0 * soc * cap / max(power, 1.0)},
            "air": self.air(wind, R),
            "env": {"rho": rho, "temp_c": temp, "wind": wind.tolist(), "wind_mps": float(np.linalg.norm(wind[:2])),
                    "mean_wind": self.mean_wind.tolist(), "gust_mps": float(np.linalg.norm(self.gust[:2])),
                    "wind_from_deg": wind_from_deg(self.mean_wind),
                    "rain_mmh": rain, "lwc_gm3": lwc, "ice": self.ice},
            "motor_temp_c": self.motor_temp, "distance_m": self.distance_m,
            "components": self.components(), "terminal": self.terminal,
        }

    def air(self, wind=None, R=None) -> dict:
        """The drone's air: v_rel = v_uav − v_wind (ENU), airspeed, the edgewise part across the rotors,
        and the tilt (deg) it holds against it."""
        y = self.y
        if wind is None:
            wind = (self._env or self.env(float(y[2])))[2]
        R = body_to_local(*y[6:9]) if R is None else R
        va = y[3:6] - wind
        edge = va - float(va @ R[:, 2]) * R[:, 2]
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
        return {"v_rel": va.tolist(), "airspeed": float(np.linalg.norm(va)), "edgewise": float(np.linalg.norm(edge)),
                "tilt_deg": tilt}

    def summary(self) -> dict:
        return {"t": self.t, "max_alt_m": self.max_alt, "distance_m": self.distance_m, "terminal": self.terminal,
                "landings": self.landings, "strikes": list(self.strikes), "health": dict(self.health),
                "finite": bool(np.all(np.isfinite(self.y)))}


_FROM_TR = ["kuzeyden", "kuzeydoğudan", "doğudan", "güneydoğudan", "güneyden", "güneybatıdan", "batıdan", "kuzeybatıdan"]


def wind_from_deg(w) -> float:
    """Meteorological direction the wind blows FROM (0 north, 90 east) of an ENU wind vector."""
    return math.degrees(math.atan2(-float(w[0]), -float(w[1]))) % 360.0


def wind_from_tr(w) -> str:
    return _FROM_TR[int(round(wind_from_deg(w) / 45.0)) % 8]


def run_script(sim: UavSim, script, t_end: float):
    """Fly ``sim`` to t_end following [(t, {controls / mode / cmd / bird})] (tests, demos)."""
    script = sorted(script, key=lambda s: s[0])
    i = 0
    while sim.t < t_end - 1e-9 and not sim.stopped:
        while i < len(script) and script[i][0] <= sim.t + 1e-9:
            c = dict(script[i][1])
            if "cmd" in c:
                sim.command(c.pop("cmd"))
            if "bird" in c:
                sim.bird(c.pop("bird"), c.pop("bird_mass", None))
            if c:
                sim.set_controls(c)
            i += 1
        sim.step()
        if sim.terminal == "crash" and sim.on_ground:
            break
    return sim
