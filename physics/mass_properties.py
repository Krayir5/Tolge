"""Rigid-assembly mass properties: total mass, centre of mass and inertia
tensor about the CM, built from parts with the parallel axis theorem, plus
propellant depletion and structural detachment (Δm, Δr_cm, ΔI).

Parallel axis theorem (tensor form), for a part of mass m whose CM is offset
by d from the reference point:
    I_ref = I_cm + m (|d|² E − d dᵀ)
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Iterable

import numpy as np

_EYE = np.eye(3)


def parallel_axis(inertia_cm, mass: float, d):
    """Shift an inertia tensor from the part CM to a point offset by -d (d = r_part - r_ref)."""
    d = np.asarray(d, float)
    return np.asarray(inertia_cm, float) + mass * (d @ d * _EYE - np.outer(d, d))


def box_inertia(m, lx, ly, lz):
    return np.diag([m * (ly**2 + lz**2), m * (lx**2 + lz**2), m * (lx**2 + ly**2)]) / 12.0


def cylinder_inertia(m, radius, length):
    """Solid cylinder with symmetry axis along body x."""
    ia = 0.5 * m * radius**2
    it = m * (3 * radius**2 + length**2) / 12.0
    return np.diag([ia, it, it])


def validate_inertia(I, tol=1e-9):
    I = np.asarray(I, float)
    scale = max(np.max(np.abs(I)), 1.0)
    if not np.allclose(I, I.T, atol=tol * scale):
        raise ValueError("inertia tensor must be symmetric")
    p = np.linalg.eigvalsh(I)
    if p[0] < -tol * scale:
        raise ValueError("inertia tensor must be positive semi-definite")
    if p[2] > p[0] + p[1] + tol * scale:
        raise ValueError("inertia violates triangle inequality")
    return I


@dataclass(frozen=True)
class Part:
    name: str
    mass: float
    cm: np.ndarray                       # body frame [m]
    inertia_cm: np.ndarray = field(default_factory=lambda: np.zeros((3, 3)))
    joint_strength: float = np.inf       # [N] load that fractures the attachment
    propellant: bool = False             # mass scales with remaining propellant

    def __post_init__(self):
        if not (self.mass > 0 and np.isfinite(self.mass)):
            raise ValueError(f"part {self.name}: mass must be positive")
        object.__setattr__(self, "cm", np.asarray(self.cm, float).reshape(3))
        object.__setattr__(self, "inertia_cm", validate_inertia(self.inertia_cm))


@dataclass(frozen=True)
class MassProperties:
    mass: float
    cm: np.ndarray
    inertia: np.ndarray                  # about the CM, body axes

    @property
    def inertia_inv(self):
        return np.linalg.inv(self.inertia)


@dataclass(frozen=True)
class MassDelta:
    """after − before."""
    dm: float
    dcm: np.ndarray
    dI: np.ndarray


def _moments(parts):
    m = sum(p.mass for p in parts)
    s = sum((p.mass * p.cm for p in parts), np.zeros(3))
    i = sum((parallel_axis(p.inertia_cm, p.mass, p.cm) for p in parts), np.zeros((3, 3)))
    return m, s, i


class Assembly:
    """Immutable collection of parts. Propellant parts are scaled linearly by
    remaining-propellant fraction (fixed tank geometry, uniform fill)."""

    def __init__(self, parts: Iterable[Part]):
        self.parts = tuple(parts)
        names = [p.name for p in self.parts]
        if len(set(names)) != len(names):
            raise ValueError("part names must be unique")
        if not self.parts:
            raise ValueError("assembly needs at least one part")
        dry = [p for p in self.parts if not p.propellant]
        prop = [p for p in self.parts if p.propellant]
        # first/second moments about the body origin, cached for speed
        self._dry = _moments(dry) if dry else (0.0, np.zeros(3), np.zeros((3, 3)))
        self._prop = _moments(prop) if prop else (0.0, np.zeros(3), np.zeros((3, 3)))

    @property
    def dry_moments(self):
        """(mass, first moment, inertia) of the non-propellant parts about the body origin."""
        return self._dry

    @property
    def dry_mass(self) -> float:
        return self._dry[0]

    @property
    def propellant_capacity(self) -> float:
        return self._prop[0]

    def part(self, name: str) -> Part:
        for p in self.parts:
            if p.name == name:
                return p
        raise KeyError(name)

    def properties(self, propellant_mass: float | None = None) -> MassProperties:
        md, sd, idd = self._dry
        mp0, sp0, ip0 = self._prop
        if propellant_mass is None:
            propellant_mass = mp0
        f = 0.0 if mp0 == 0 else min(max(propellant_mass / mp0, 0.0), 1.0)
        m = md + f * mp0
        cm = (sd + f * sp0) / m
        i_origin = idd + f * ip0
        # inverse parallel axis: move from body origin to the CM
        inertia = i_origin - m * (cm @ cm * _EYE - np.outer(cm, cm))
        return MassProperties(m, cm, 0.5 * (inertia + inertia.T))

    def detach(self, name: str, propellant_mass: float | None = None):
        """Remove a part. Returns (remaining Assembly, detached Part, MassDelta)."""
        part = self.part(name)
        remaining = Assembly(p for p in self.parts if p.name != name)
        if part.propellant:
            raise ValueError("detaching a propellant part is not supported; model the tank shell")
        before = self.properties(propellant_mass)
        after = remaining.properties(propellant_mass)
        return remaining, part, MassDelta(after.mass - before.mass, after.cm - before.cm,
                                          after.inertia - before.inertia)

    def attach(self, part: Part, propellant_mass: float | None = None):
        """Add a part (docking / berthing). Returns (new Assembly, MassDelta)."""
        if part.propellant:
            raise ValueError("attaching a propellant part is not supported; model it as dry mass")
        if any(p.name == part.name for p in self.parts):
            raise ValueError(f"part {part.name!r} already attached")
        new = Assembly(self.parts + (part,))
        before = self.properties(propellant_mass)
        after = new.properties(propellant_mass)
        return new, MassDelta(after.mass - before.mass, after.cm - before.cm, after.inertia - before.inertia)
