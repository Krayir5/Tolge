"""Attitude: LVLH hold with a momentum-exchange actuator cluster (CMG / wheels).

Target frame (body → inertial columns): x̂ = ŷ × ẑ, ŷ = −(r×v)/|r×v|, ẑ = −r̂,
target rate ω_t = (r × v)/|r|².
Error from E = C_tᵀ C ≈ I + [θ×]:  θ = ½ vee(E − Eᵀ),  ω_e = ω − Cᵀ ω_t.
Control (gains on the NOMINAL inertia I₀, Kp = ω_n² I₀, Kd = 2ζω_n I₀):
    u = −Kp θ − Kd ω_e + ω × (I₀ ω + h)
Actuators: |u_i| ≤ τ_max; the cluster momentum obeys ḣ = −u and saturates at
|h_i| = h_max (torque toward further saturation tapered to 0 over the last 10 %).
Body: I ω̇ = τ_gg + τ_aero + τ_thr + u − ω × (I ω + h)
Gravity gradient: τ_gg = 3μ/|r|⁵ · r_B × (I r_B).
Total angular momentum H = I ω + h (body) is changed only by external torques.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from ..constants import MU_EARTH
from ..vec import cross

TAPER = 0.10   # torque toward saturation fades over the last 10 % of h_max


def lvlh_dcm(r, v):
    z = -r / np.linalg.norm(r)
    hv = cross(r, v)
    y = -hv / np.linalg.norm(hv)
    x = cross(y, z)
    return np.column_stack([x, y, z]), hv / float(r @ r)


def attitude_error(C, C_t):
    E = C_t.T @ C
    vee = 0.5 * np.array([E[2, 1] - E[1, 2], E[0, 2] - E[2, 0], E[1, 0] - E[0, 1]])
    angle = math.atan2(float(np.linalg.norm(vee)), 0.5 * (E[0, 0] + E[1, 1] + E[2, 2] - 1.0))
    return vee, angle


@dataclass(frozen=True)
class Controller:
    Kp: np.ndarray
    Kd: np.ndarray
    I0: np.ndarray
    tau_max: float
    h_max: float


def design_controller(I_nominal, bandwidth, damping, tau_max, h_max) -> Controller:
    I0 = np.asarray(I_nominal, float)
    return Controller(bandwidth**2 * I0, 2 * damping * bandwidth * I0, I0, tau_max, h_max)


def actuate(u_cmd, h, tau_max, h_max):
    """Saturate torque and momentum. Returns (torque on body u, ḣ)."""
    u = np.clip(u_cmd, -tau_max, tau_max)
    hdot = -u
    for i in range(3):
        if h[i] * hdot[i] > 0.0:                          # moving toward saturation
            s = (h_max - abs(h[i])) / (TAPER * h_max)
            if s < 1.0:
                s = max(s, 0.0)
                hdot[i] *= s
                u[i] *= s
    return u, hdot


def control_torque(ctrl: Controller, theta, w_err, w, h):
    return -ctrl.Kp @ theta - ctrl.Kd @ w_err + cross(w, ctrl.I0 @ w + h)


def gravity_gradient(r_B, I, mu=MU_EARTH):
    rn = math.sqrt(float(r_B @ r_B))
    return (3.0 * mu / rn**5) * cross(r_B, I @ r_B)
