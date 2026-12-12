"""Fine-pointing stability with reaction-wheel PID control (bounded torque).

The controller is designed on the NOMINAL inertia I₀ (as built pre-launch):
    K_p = ω_n² I₀,  K_d = 2ζω_n I₀,  K_i = 0.25 ω_n³ I₀
while the plant uses the ACTUAL mass properties (m, r_cm, I) inherited from
flight/detachment events:
    I ω̇ = sat(u) + τ_gg + τ_srp + τ_snap − ω × I ω
    u = −(K_p e + K_i ∫e + K_d ω) − τ̂_gg(I₀),  e = 2 sgn(q_w) q_v  (anti-windup: ∫e frozen while saturated)
    τ̂_gg(I₀): gravity-gradient feedforward from the NOMINAL inertia — exact for the
    as-built vehicle, mismatched (→ pointing bias) once I has changed.
Disturbances:
    gravity gradient  τ_gg = 3 n² r̂_b × (I r̂_b)
    solar pressure    τ_srp = Σ (r_k − r_cm) × [−P A_k (1+ρ_k) ŝ_b]
    terminator snap   rectangular torque pulse per remaining array wing
High-frequency wheel imbalance is evaluated in the frequency domain:
    θ(jω) = (−ω² I + jω K_d + K_p + K_i/(jω))⁻¹ τ
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from ..frames import quat_derivative, quat_from_axis_angle, quat_to_dcm
from ..integrators import rk4_step
from ..vec import cross
from .environment import SRP_PRESSURE

ARCSEC = math.pi / 180 / 3600


@dataclass(frozen=True)
class Controller:
    Kp: np.ndarray
    Ki: np.ndarray
    Kd: np.ndarray
    tau_max: float


def design_controller(I_nominal, bandwidth, damping, tau_max, ki_ratio=0.25) -> Controller:
    I0 = np.asarray(I_nominal, float)
    return Controller(bandwidth**2 * I0, ki_ratio * bandwidth**3 * I0, 2 * damping * bandwidth * I0, tau_max)


def gravity_gradient(r_hat_b, I, n_orbit):
    return 3.0 * n_orbit**2 * cross(r_hat_b, I @ r_hat_b)


def srp_torque(surfaces, cm, sun_b):
    tau = np.zeros(3)
    for area, centroid, refl in surfaces:
        tau += cross(centroid - cm, -SRP_PRESSURE * area * (1.0 + refl) * sun_b)
    return tau


def error_angle(q):
    """Rotation angle of the error quaternion [rad]."""
    return 2.0 * math.atan2(math.sqrt(q[1] ** 2 + q[2] ** 2 + q[3] ** 2), abs(q[0]))


@dataclass
class PointingRun:
    t: np.ndarray
    err_arcsec: np.ndarray
    saturated: np.ndarray
    settle_time: float          # acquisition settling (before the snap); the window length if never settled
    snap_recovery: float        # time back inside the band after the terminator snap (same rule)
    jitter_rms_arcsec: float
    jitter_peak_arcsec: float
    bias_arcsec: float
    wheel_jitter_arcsec: float
    settled: bool = True        # False: still outside the band at the end of the acquisition window
    recovered: bool = True      # False: never back inside the band after the snap


def simulate_pointing(mp, ctrl: Controller, *, surfaces, n_orbit, sun_I, w0=(0, 0, 0), acq_error_deg=0.1,
                      snap_torque=0.0, n_arrays=2, snap_time=300.0, snap_duration=0.3,
                      duration=400.0, dt=0.1, settle_tol_arcsec=0.007, hold_window=100.0,
                      wheel=(3000.0, 5e-6), I_feedforward=None, guard=None) -> PointingRun:
    I, Iinv, cm = mp.inertia, mp.inertia_inv, mp.cm
    sun_I = np.asarray(sun_I, float)
    tmax = ctrl.tau_max
    I_ff = I if I_feedforward is None else np.asarray(I_feedforward, float)
    snap = np.array([0.0, snap_torque * n_arrays, 0.0])   # wings bend about the array (y) axis

    def r_hat_body(t, q):
        ang = n_orbit * t
        return quat_to_dcm(q).T @ np.array([math.cos(ang), math.sin(ang), 0.0])

    def control(t, q, w, ie):
        e = 2.0 * math.copysign(1.0, q[0]) * q[1:4]
        u = -(ctrl.Kp @ e + ctrl.Ki @ ie + ctrl.Kd @ w) - gravity_gradient(r_hat_body(t, q), I_ff, n_orbit)
        us = np.clip(u, -tmax, tmax)
        return e, us, bool(np.any(us != u))

    def f(t, y):
        q, w, ie = y[0:4], y[4:7], y[7:10]
        e, u, sat = control(t, q, w, ie)
        C = quat_to_dcm(q)
        tau = u + gravity_gradient(r_hat_body(t, q), I, n_orbit) + srp_torque(surfaces, cm, C.T @ sun_I)
        if snap_time <= t < snap_time + snap_duration:
            tau = tau + snap
        dy = np.empty(10)
        dy[0:4] = quat_derivative(q, w)
        dy[4:7] = Iinv @ (tau - cross(w, I @ w))
        dy[7:10] = 0.0 if sat else e
        return dy

    y = np.zeros(10)
    y[0:4] = quat_from_axis_angle([0.3, 1.0, 0.5], math.radians(acq_error_deg))
    y[4:7] = w0
    n = int(round(duration / dt))
    ts = np.arange(n + 1) * dt
    err = np.empty(n + 1)
    satf = np.zeros(n + 1, bool)
    err[0] = error_angle(y[0:4])
    for k in range(n):
        y = rk4_step(f, ts[k], y, dt)
        y[0:4] /= np.linalg.norm(y[0:4])
        if guard is not None:
            guard.check(ts[k + 1], y)
        err[k + 1] = error_angle(y[0:4])
        satf[k + 1] = control(ts[k + 1], y[0:4], y[4:7], y[7:10])[2]
    err_as = err / ARCSEC

    def settle_in(mask, t0):
        """(time to stay inside the band, did it). Never settled: the window length (a finite lower
        bound, so reports and JSON stay finite) and False."""
        idx = np.flatnonzero(mask)
        out = idx[err_as[idx] > settle_tol_arcsec]
        if out.size == 0:
            return 0.0, True
        if out[-1] == idx[-1]:
            return float(ts[idx[-1]] - t0), False
        return float(ts[out[-1] + 1] - t0), True

    settle, settled = settle_in(ts < snap_time, 0.0)
    recovery, recovered = settle_in(ts >= snap_time, snap_time) if snap_time < duration else (0.0, True)
    hold = ts >= max(duration - hold_window, min(settle if settled else math.inf, duration - hold_window))
    seg = err_as[hold]
    bias = float(np.mean(seg))
    wheel_rms = wheel_jitter(I, ctrl, *wheel)
    jit = math.sqrt(float(np.mean((seg - bias) ** 2)) + wheel_rms**2)
    return PointingRun(ts, err_as, satf, settle, recovery, jit, float(np.max(seg)), bias, wheel_rms, settled, recovered)


def wheel_jitter(I, ctrl: Controller, rpm: float, dyn_imbalance: float) -> float:
    """RMS pointing error [arcsec] from a wheel dynamic imbalance U_d (kg·m²):
    rotating torque of amplitude U_d Ω² through the closed-loop rigid-body response."""
    W = rpm * 2 * math.pi / 60
    tau = dyn_imbalance * W**2
    H = -W**2 * I + 1j * W * ctrl.Kd + ctrl.Kp + ctrl.Ki / (1j * W)
    theta = np.linalg.solve(H, np.array([tau, tau, 0.0], complex) / math.sqrt(2))
    return float(np.linalg.norm(np.abs(theta)) / math.sqrt(2) / ARCSEC)
