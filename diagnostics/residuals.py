"""Residuals between nominal and actual flights on a common time grid."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from physics.telemetry import deviation_lvlh, sample_states, series
from physics.vehicle import R, V

# channel -> (unit, detection threshold). Residual / threshold > 1 ⇒ anomalous.
CHANNELS = {
    "pos_radial": ("m", 5.0),
    "pos_along": ("m", 5.0),
    "pos_cross": ("m", 5.0),
    "speed": ("m/s", 1.0),
    "att_err": ("deg", 0.5),
    "roll_angle": ("deg", 2.0),
    "roll_rate": ("rad/s", 0.02),
    "pitch_rate": ("rad/s", 0.02),
    "yaw_rate": ("rad/s", 0.02),
    "mass": ("kg", 1.0),
}
ROTATIONAL = {"att_err", "roll_angle", "roll_rate", "pitch_rate", "yaw_rate"}


@dataclass
class Residuals:
    times: np.ndarray
    values: dict           # channel -> residual array (actual − nominal)
    nominal_tel: dict
    actual_tel: dict
    nominal_states: np.ndarray
    actual_states: np.ndarray

    def normalized(self, ch):
        return self.values[ch] / CHANNELS[ch][1]

    def stacked(self, channels=None) -> np.ndarray:
        """Normalised residual vector (for regression)."""
        return np.concatenate([self.normalized(c) for c in (channels or CHANNELS)])

    def onset(self):
        """(time, channel) of the first threshold crossing, or (None, None)."""
        best = (None, None)
        for ch in CHANNELS:
            idx = np.flatnonzero(np.abs(self.normalized(ch)) > 1.0)
            if idx.size and (best[0] is None or self.times[idx[0]] < best[0]):
                best = (float(self.times[idx[0]]), ch)
        return best

    def summary(self):
        out = {}
        for ch, (unit, thr) in CHANNELS.items():
            v = self.values[ch]
            i = int(np.argmax(np.abs(v)))
            out[ch] = {"unit": unit, "threshold": thr, "max_abs": float(abs(v[i])), "t_max": float(self.times[i]),
                       "final": float(v[-1]), "rms": float(np.sqrt(np.mean(v * v)))}
        return out


def common_times(nom, act, sample_dt):
    t_end = min(nom.t[-1], act.t[-1])
    n = int(np.floor(t_end / sample_dt + 1e-9))
    return np.linspace(0.0, n * sample_dt, n + 1)


def compute_residuals(nominal, actual, sample_dt: float = 0.2, times=None) -> Residuals:
    times = common_times(nominal, actual, sample_dt) if times is None else times
    yn, ya = sample_states(nominal, times), sample_states(actual, times)
    tn = series(times, yn, nominal.dynamics_at)
    ta = series(times, ya, actual.dynamics_at)
    dev = np.array([deviation_lvlh(a[R], n[R], n[V]) for a, n in zip(ya, yn)])
    # atan2(|a×b|, a·b): accurate near 0 (arccos loses ~1e-6 deg to roundoff)
    att = np.arctan2(np.linalg.norm(np.cross(tn["nose_I"], ta["nose_I"]), axis=1),
                     np.sum(tn["nose_I"] * ta["nose_I"], axis=1))
    vals = {
        "pos_radial": dev[:, 0], "pos_along": dev[:, 1], "pos_cross": dev[:, 2],
        "speed": ta["speed"] - tn["speed"],
        "att_err": np.degrees(att),
        "roll_angle": ta["roll_deg"] - tn["roll_deg"],
        "roll_rate": ta["p"] - tn["p"], "pitch_rate": ta["q"] - tn["q"], "yaw_rate": ta["r"] - tn["r"],
        "mass": ta["mass"] - tn["mass"],
    }
    return Residuals(times, vals, tn, ta, yn, ya)
