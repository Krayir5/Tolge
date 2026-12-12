"""Derived telemetry from raw states (shared by diagnostics and the UI)."""
from __future__ import annotations

import numpy as np

from . import atmosphere
from .constants import OMEGA_EARTH, R_EARTH
from .frames import quat_to_dcm
from .vehicle import M, Q, R, V, W


def rotz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def enu_from_pad(t, r_I, r_pad0):
    """Earth-fixed East/North/Up position relative to the pad (m)."""
    r_ecef = rotz(-OMEGA_EARTH * t) @ r_I
    up = r_pad0 / np.linalg.norm(r_pad0)
    east = np.cross([0, 0, 1.0], up)
    east /= np.linalg.norm(east)
    north = np.cross(up, east)
    d = r_ecef - r_pad0
    return np.array([d @ east, d @ north, np.linalg.norm(r_ecef) - R_EARTH])


def deviation_lvlh(r, r_nom, v_nom):
    """Position deviation in the nominal local frame: radial, along-track, cross-track."""
    rh = r_nom / np.linalg.norm(r_nom)
    h = np.cross(r_nom, v_nom)
    ch = h / np.linalg.norm(h)
    ah = np.cross(ch, rh)
    d = r - r_nom
    return np.array([d @ rh, d @ ah, d @ ch])


def sample_states(result, times):
    """Linearly interpolate a SimResult's states onto ``times`` (unit quaternions)."""
    ys = np.column_stack([np.interp(times, result.t, result.y[:, k]) for k in range(result.y.shape[1])])
    ys[:, 6:10] /= np.linalg.norm(ys[:, 6:10], axis=1, keepdims=True)
    return ys


def series(ts, ys, dyn_at):
    """Per-sample telemetry arrays; dyn_at(t) -> Dynamics active at t."""
    n = len(ts)
    out = {k: np.zeros(n) for k in ("alt", "speed", "q_dyn", "aoa_deg", "p", "q", "r", "mass", "thrust", "elev_deg",
                                    "rho", "T_air", "mach", "kn", "heat_flux", "drag_accel")}
    out["layer"] = np.zeros(n, int)          # index into physics.atmosphere.LAYERS
    out["nose_I"] = np.zeros((n, 3))
    for i, (t, y) in enumerate(zip(ts, ys)):
        dyn = dyn_at(t)
        _, d = dyn.evaluate(t, y)
        vb = d["v_air_B"]
        C = quat_to_dcm(y[Q])
        up = y[R] / np.linalg.norm(y[R])
        out["alt"][i] = d["alt"]
        out["speed"][i] = d["airspeed"]
        out["q_dyn"][i] = d["q_dyn"]
        out["aoa_deg"][i] = np.degrees(np.arctan2(np.hypot(vb[1], vb[2]), vb[0])) if d["airspeed"] > 1 else 0.0
        out["p"][i], out["q"][i], out["r"][i] = y[W]
        out["mass"][i] = y[M]
        out["thrust"][i] = d["thrust"]
        out["rho"][i], out["T_air"][i], out["mach"][i] = d["rho"], d.get("T_air", 0.0), d["mach"]
        out["kn"][i], out["heat_flux"][i] = min(d.get("kn", 0.0), 1e12), d.get("heat_flux", 0.0)
        out["drag_accel"][i] = float(np.linalg.norm(d["terms_trans"]["aero"]))
        out["layer"][i] = atmosphere.layer_index(d["alt"], dyn.atm_t_inf)
        out["nose_I"][i] = C[:, 0]
        out["elev_deg"][i] = np.degrees(np.arcsin(np.clip(C[:, 0] @ up, -1, 1)))
    out["roll_deg"] = np.degrees(np.concatenate([[0.0], np.cumsum(0.5 * (out["p"][1:] + out["p"][:-1]) * np.diff(ts))]))
    return out
