"""Reduced-order optical alignment metric for a Ritchey–Chrétien telescope.

    focal shift         Δz = m_s² Δd                       (secondary despace Δd)
    defocus wavefront   W₀₂₀ = Δz / (8 N²),  σ_def = |W₀₂₀| / √12
    depth of focus      |Δz| ≤ 2 λ N²                      (λ/4 PV, Rayleigh)
    Strehl (WFE)        S_w = exp(−(2π σ_def / λ)²)         (Maréchal)
    Strehl (jitter)     S_j = 1 / (1 + (π²/2)(σ_θ / (λ/D))²)
    total               S = S_w S_j ;  fault if S < S_min, |Δz| > DoF, or tilt > tilt_max
"""
from __future__ import annotations

import math
from dataclasses import dataclass

ARCSEC = math.pi / 180 / 3600


@dataclass(frozen=True)
class Telescope:
    aperture: float = 2.4            # m
    f_number: float = 24.0
    secondary_mag: float = 10.4
    wavelength: float = 632.8e-9     # m (HST image-quality spec wavelength)


def alignment(despace_m: float, tilt_rad: float, jitter_rms_arcsec: float, tel: Telescope = Telescope()):
    N, lam = tel.f_number, tel.wavelength
    dz = tel.secondary_mag**2 * despace_m
    w020 = dz / (8 * N**2)
    sigma_w = abs(w020) / math.sqrt(12.0)
    s_w = math.exp(-((2 * math.pi * sigma_w / lam) ** 2))
    s_j = 1.0 / (1.0 + 0.5 * math.pi**2 * (jitter_rms_arcsec * ARCSEC / (lam / tel.aperture)) ** 2)
    dof = 2 * lam * N**2
    return {"focal_shift_m": dz, "depth_of_focus_m": dof, "defocus_rms_nm": sigma_w * 1e9,
            "strehl_wfe": s_w, "strehl_jitter": s_j, "strehl": s_w * s_j,
            "tilt_urad": tilt_rad * 1e6, "focus_margin": 1.0 - abs(dz) / dof}
