"""Surface elevation for ground contact: a coarse heightmap around the pad.

The physics Earth is a sphere with the pad on it (``|r| = R_E`` standing on the pad, see
physics/ground.py). Real ground is not flat: hills downrange are hit earlier, valleys and the sea
later. ``Terrain`` carries the elevation of the 3D scene's terrain (visuals/src/terrain) sampled on
one or more lat/lon grids around the pad and answers "how high is the ground under this point,
relative to the pad?" in metres. The sea surface is solid ground at sea level.

Grids are in the pad frame of ``scenario.pad_frame``: latitude, and longitude east of the pad
(the pad sits at longitude 0 in the Earth-fixed frame at t = 0). A grid is

    {"lat0": deg, "lat_half_deg": deg, "lon_half_deg": deg, "n": cells per side, "heights_m": n*n}

row j at latitude lat0 − half + 2·half·j/(n−1), column i at longitude −half + 2·half·i/(n−1),
heights above sea level (negative = sea floor, read as the sea surface). The finest grid that
contains a point wins; outside every grid the ground is at sea level. ``pad_m`` is the pad's
elevation above sea level, so ``height_rel`` is 0 on the pad.

Cost: one bilinear lookup per call (a few µs); ``Hull.lowest`` only calls it within
``max_rel`` + a margin of the ground, so a flight in space never pays for it.
"""
from __future__ import annotations

import hashlib
import math

import numpy as np

from .constants import OMEGA_EARTH

MAX_N = 129
MAX_GRIDS = 3


class Terrain:
    def __init__(self, grids, pad_m: float):
        self.pad_m = float(pad_m)
        self.grids = sorted(grids, key=lambda g: g["lat_half_deg"])     # finest first
        tops = [float(np.max(g["h"])) for g in self.grids]
        self.max_rel = max(max(tops, default=0.0), 0.0) - self.pad_m     # highest ground above the pad
        h = hashlib.sha1(repr(round(self.pad_m, 3)).encode())
        for g in self.grids:
            h.update(np.round(g["h"], 2).tobytes())
            h.update(repr((g["lat0"], g["lat_half"], g["lon_half"])).encode())
        self.key = h.hexdigest()[:12]

    @classmethod
    def from_dict(cls, d) -> "Terrain | None":
        """Validated terrain from a JSON-like dict ({"pad_m", "grids": [...]}) or None."""
        if d is None or isinstance(d, Terrain):
            return d
        if not isinstance(d, dict):
            raise ValueError("terrain: must be an object")
        pad = float(d.get("pad_m", 0.0))
        if not math.isfinite(pad) or abs(pad) > 9000:
            raise ValueError("terrain.pad_m: must be a finite elevation (m)")
        raw = d.get("grids") or []
        if not isinstance(raw, list) or not 1 <= len(raw) <= MAX_GRIDS:
            raise ValueError(f"terrain.grids: 1..{MAX_GRIDS} grids")
        grids = []
        for k, g in enumerate(raw):
            n = int(g.get("n", 0))
            if not 2 <= n <= MAX_N:
                raise ValueError(f"terrain.grids[{k}].n: 2..{MAX_N}")
            h = np.asarray(g.get("heights_m", []), dtype=float)
            if h.size != n * n or not np.all(np.isfinite(h)) or np.max(np.abs(h)) > 12000:
                raise ValueError(f"terrain.grids[{k}].heights_m: {n}×{n} finite heights (m)")
            lat0, lah, loh = float(g.get("lat0", 0.0)), float(g.get("lat_half_deg", 0.0)), float(g.get("lon_half_deg", 0.0))
            if not (abs(lat0) <= 90 and 0 < lah <= 45 and 0 < loh <= 90):
                raise ValueError(f"terrain.grids[{k}]: lat0 within ±90°, 0 < lat_half_deg ≤ 45, 0 < lon_half_deg ≤ 90")
            grids.append({"lat0": lat0, "lat_half": lah, "lon_half": loh, "lat_half_deg": lah, "n": n,
                          "h": np.maximum(h.reshape(n, n), 0.0)})      # sea surface, not the sea floor
        return cls(grids, pad)

    def height_abs(self, lat_deg: float, dlon_deg: float) -> float:
        """Ground elevation above sea level (m) at a latitude and a longitude east of the pad."""
        dlon = (dlon_deg + 180.0) % 360.0 - 180.0
        for g in self.grids:
            n = g["n"]
            u = (lat_deg - (g["lat0"] - g["lat_half"])) / (2.0 * g["lat_half"]) * (n - 1)
            v = (dlon + g["lon_half"]) / (2.0 * g["lon_half"]) * (n - 1)
            if not (0.0 <= u <= n - 1 and 0.0 <= v <= n - 1):
                continue
            j, i = min(int(u), n - 2), min(int(v), n - 2)
            fu, fv = u - j, v - i
            h = g["h"]
            return float((h[j, i] * (1 - fv) + h[j, i + 1] * fv) * (1 - fu) + (h[j + 1, i] * (1 - fv) + h[j + 1, i + 1] * fv) * fu)
        return 0.0

    def height_rel(self, t: float, r_I) -> float:
        """Ground height under the inertial position r_I at time t, relative to the pad (m)."""
        a = -OMEGA_EARTH * t                       # inertial -> Earth-fixed (pad at lon 0 at t = 0)
        c, s = math.cos(a), math.sin(a)
        x, y, z = float(r_I[0]), float(r_I[1]), float(r_I[2])
        xe, ye = c * x - s * y, s * x + c * y
        lat = math.degrees(math.atan2(z, math.hypot(xe, ye)))
        lon = math.degrees(math.atan2(ye, xe))
        return self.height_abs(lat, lon) - self.pad_m
