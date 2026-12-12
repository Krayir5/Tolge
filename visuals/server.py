"""Görsel sahne + fizik motoru tek sunucuda.

    .venv/bin/python visuals/server.py [--port 8060] [--host 127.0.0.1] [--cpu]

visuals/ klasörünü önbelleksiz sunar ve ui/server.py'nin API'sini (/api/config, /api/runs,
SSE akışı, canlı olaylar) aynen kullanır. physics/, ui/, diagnostics/ değişmez: yalnızca her
telemetri karesine aracın eksenleri eklenir (rampa merkezli doğu/kuzey/yukarı çerçevesinde),
sahne roketi bu eksenlerle döndürür.
"""
from __future__ import annotations

import argparse
import math
import os
import sys
from pathlib import Path
from urllib.parse import unquote

ROOT = Path(__file__).resolve().parent.parent
VISUALS = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "VECLIB_MAXIMUM_THREADS"):
    os.environ.setdefault(_v, "1")  # low-end default, before NumPy loads (as ui/__main__.py)

import numpy as np  # noqa: E402

import ui.server as base  # noqa: E402
from physics.constants import OMEGA_EARTH  # noqa: E402
from physics.frames import quat_to_dcm  # noqa: E402
from physics.telemetry import rotz  # noqa: E402
from physics.vehicle import Q  # noqa: E402

TYPES = {".html": "text/html", ".js": "text/javascript", ".mjs": "text/javascript", ".css": "text/css",
         ".json": "application/json", ".png": "image/png", ".svg": "image/svg+xml"}


def enu_axes(t, q, r_pad0):
    """Body x (nose) and y (starboard) in the pad's East/North/Up frame (Earth-fixed),
    same frame as physics.telemetry.enu_from_pad."""
    C = rotz(-OMEGA_EARTH * t) @ quat_to_dcm(q)   # body -> ECEF
    up = r_pad0 / np.linalg.norm(r_pad0)
    east = np.cross([0, 0, 1.0], up)
    east /= np.linalg.norm(east)
    north = np.cross(up, east)
    A = np.array([east, north, up]) @ C          # columns: body axes in ENU
    return [A[:, 0], A[:, 1]]


def enu_offset(t, r_I, r_pad0):
    """Straight-line Earth-fixed offset of the CM from the pad, in the pad's East/North/Up axes
    (telemetry's ``enu`` uses the altitude as its third value, which bends with the Earth: fine for
    plots, wrong for drawing a vehicle thousands of km downrange)."""
    r_ecef = rotz(-OMEGA_EARTH * t) @ r_I
    up = r_pad0 / np.linalg.norm(r_pad0)
    east = np.cross([0, 0, 1.0], up)
    east /= np.linalg.norm(east)
    north = np.cross(up, east)
    d = r_ecef - r_pad0
    return [float(d @ east), float(d @ north), float(d @ up)]


def kepler_state(t, r_I, v_I, r_pad0):
    """Earth-centred position and *inertial* velocity in the pad's East/North/Up axes (axes frozen
    to the Earth at time t): the browser propagates the free-fall orbit from it (scene/trajectory.js)."""
    C = rotz(-OMEGA_EARTH * t)
    up = r_pad0 / np.linalg.norm(r_pad0)
    east = np.cross([0, 0, 1.0], up)
    east /= np.linalg.norm(east)
    north = np.cross(up, east)
    A = np.array([east, north, up])
    return {"r": [float(x) for x in A @ (C @ r_I)], "v": [float(x) for x in A @ (C @ v_I)]}


class FlightRun(base.Run):
    NOMINAL_PATH_N = 600       # the nominal path the browser draws during powered flight, sent once

    def _nominal_extra(self, nom, tn, yn, r_pad0):
        """The pre-computed nominal flight as pad East/North/Up offsets (≤ 600 points, sent once
        at the start): the browser draws it as the planned path instead of predicting every frame."""
        k = max(1, -(-len(tn) // self.NOMINAL_PATH_N))
        idx = list(range(0, len(tn), k))
        if idx[-1] != len(tn) - 1:
            idx.append(len(tn) - 1)
        return {"path_t": [float(tn[i]) for i in idx],
                "path_enu3": [enu_offset(float(tn[i]), yn[i][0:3], r_pad0) for i in idx]}

    def _frame(self, sim, nom, r_pad0, roll_deg):
        f = super()._frame(sim, nom, r_pad0, roll_deg)
        f["axes_enu"] = enu_axes(sim.t, sim.y[Q], r_pad0)
        f["enu3"] = enu_offset(sim.t, sim.y[0:3], r_pad0)
        f["kep"] = kepler_state(sim.t, sim.y[0:3], sim.y[3:6], r_pad0)
        terr = self.scn.resolved_terrain()
        # standard elevation: alt is above the pad-height ground, msl adds the site's elevation;
        # with a terrain grid (physics/terrain.py) agl is above the ground under the vehicle
        f["msl"] = float(f["alt"]) + self.scn.elevation_m
        f["agl"] = float(f["alt"]) - (terr.height_rel(sim.t, sim.y[0:3]) if terr is not None else 0.0)
        f["stress"] = self._stress(sim, f)
        sep = sim.monitor("separation")
        if sep is not None and len(sep.entities):      # separated pieces (physics.separation), a few floats each
            ents = sep.entities
            f["pieces"] = [{"name": m["name"], "kind": m["kind"],
                            "enu3": enu_offset(float(ents.t[i]), ents.r[i], r_pad0)}
                           for i, m in enumerate(ents.meta) if m["status"] == "flying"]
        return f


    def _done_extra(self, result, r_pad0):
        """A deployed satellite or station module stays in orbit after the run (physics/orbiter.py):
        its handoff state in the pad's East/North/Up axes (as the frames' ``kep``), its kind, power
        model and one orbit followed on (eclipse, battery), for scene/orbiters.js."""
        try:
            from physics.orbiter import deployed_orbiter
            doc = self.scn.params.design.doc if hasattr(self.scn.params.design, "doc") else None
            o = deployed_orbiter(result, doc, t_inf=getattr(result.dynamics, "atm_t_inf", None) or 1000.0)
        except Exception as exc:          # noqa: BLE001 — advisory: the flight itself already finished
            return {"orbiter_error": f"{type(exc).__name__}: {exc}"}
        if o is None:
            return {}
        f = o.pop("followed")
        o["kep"] = kepler_state(o["t"], np.asarray(o.pop("r")), np.asarray(o.pop("v")), r_pad0)
        o["spec"] = f["spec"]
        o["orbit"] = {k: f[k] for k in ("period_s", "inclination_deg", "eccentricity", "sunlit_fraction",
                                        "eclipses", "soc_min", "alt_min_km", "alt_max_km", "body", "in_orbit")}
        return {"orbiter": o}

    def _nose_limit(self):
        """(material, service temperature K, skin heat capacity J/(m² K)) of the flown design's
        nose, or None."""
        if not hasattr(self, "_nose_lim"):
            from config.visual_design import MATERIALS
            from diagnostics.design_check import MAX_SERVICE_K
            self._nose_lim = None
            try:
                p = self.scn.params
                vd = base.VISUAL_SOURCES.get(p.preset) or base._visual_of(p, p.design)
                nose = next((c for c in (vd or {}).get("components") or [] if c.get("type") == "nose"), None)
                m = nose and nose.get("material")
                if m in MAX_SERVICE_K and m in MATERIALS and m in SPECIFIC_HEAT:
                    cap = MATERIALS[m] * max(float(nose.get("wall") or 1.0), 0.1) / 1000.0 * SPECIFIC_HEAT[m]
                    self._nose_lim = (m, float(MAX_SERVICE_K[m]), cap)
            except Exception:                 # noqa: BLE001 — advisory: no thermal ratio then
                self._nose_lim = None
        return self._nose_lim

    def _nose_wall(self, t, heat, T_air, speed, cap):
        """Nose skin temperature, K: a thin wall of heat capacity ``cap`` heated by the stagnation
        flux toward the air's recovery temperature T + V²/2cₚ (the flux model's cold-wall value
        scaled by (T_r − T_w) / (T_r − 300 K)) and cooled by re-radiation, integrated between
        frames. Starts at the pad's air temperature; never above the recovery temperature."""
        from diagnostics.design_check import EMISSIVITY, SIGMA_SB
        sk = getattr(self, "_skin", None)
        if sk is None:
            sk = self._skin = {"T": T_air if T_air > 0 else 288.15, "t": t}
        dt, sk["t"] = max(t - sk["t"], 0.0), t
        Tr = T_air + speed * speed / (2.0 * CP_AIR) if T_air > 0 else 0.0
        h = max(heat, 0.0) / max(Tr - 300.0, 50.0) if Tr > 0 else 0.0
        T_env = max(T_air, 200.0)                 # what the skin radiates against (air, else Earth / sky)
        n = max(1, math.ceil(dt / 0.25))
        T = sk["T"]
        for _ in range(n):
            q_in = h * (Tr - T)
            T += (q_in - EMISSIVITY * SIGMA_SB * (T ** 4 - T_env ** 4)) / cap * (dt / n)
            if q_in > 0:
                T = min(T, Tr)
            T = max(T, 3.0)
        sk["T"] = T
        return T

    def _stress(self, sim, f):
        """Live load of each part as a fraction of its failure limit (1 = fails), for the damage
        schematic: fin aero load / joint strength and nose root bending / allowable (the models of
        physics/structure.py), nose wall temperature / its material's service temperature (the
        heat flux of the flight's atmosphere model, through a thin-skin heat balance: _nose_wall),
        axial load factor / the
        design's max_g, and the breakup entry once the vehicle broke up. A few floats."""
        from physics.structure import load_fractions
        mon = sim.monitor("structure")
        lf = load_fractions(sim.dyn, sim.t, sim.y, mon.nose_length if mon else 0.0, mon.nose_max if mon else 0.0)
        out = {"fins": lf["fins"], "nose_bending": lf["nose_bending"], "alpha_deg": lf["alpha_deg"],
               "q_kpa": lf["q_pa"] / 1e3, "nose_thermal": None, "wall_K": None, "limit_K": None,
               "g_axial": None, "max_g": None, "breakup": mon.breakup if mon else None}
        lim = self._nose_limit()
        heat = float((f.get("atm") or {}).get("heat_kw_m2") or 0.0) * 1e3
        if lim:
            atm = f.get("atm") or {}
            wall = self._nose_wall(sim.t, heat, float(atm.get("T") or 0.0), float(f.get("speed") or 0.0), lim[2])
            out.update(nose_thermal=wall / lim[1], wall_K=wall, limit_K=lim[1])
        weight = float(sim.y[13]) * 9.80665
        if weight > 0:
            _, d = sim.dyn.evaluate(sim.t, sim.y)
            out["g_axial"] = float(d["force_B"][0]) / weight
        pr = sim.dyn.vehicle.propulsion
        mg = getattr(pr, "max_g", None) if pr is not None else None      # design limit load (throttle target)
        if mg is not None and math.isfinite(mg) and mg > 0:
            out["max_g"] = float(mg)
        return out


CP_AIR = 1005.0               # J/(kg K): recovery temperature T + V²/2cₚ caps the nose wall
SPECIFIC_HEAT = {"al2219": 864, "al2195": 900, "ti64": 526, "ss304l": 500, "cfrp": 900, "gfrp": 1000,
                 "inconel718": 435}   # J/(kg K), room-temperature handbook values: nose skin heat capacity


# shortcut: ui.server.Handler.do_POST builds `Run` by module name; swapping it keeps that
# endpoint's validation and run handling as is. Upgrade if ui/server.py takes a run factory.
base.Run = FlightRun


class Handler(base.Handler):
    server_version = "MergenVisuals/0.1"

    def do_GET(self):
        path = unquote(self.path.split("?")[0])
        if path.startswith("/api/"):
            return super().do_GET()
        f = (VISUALS / ("index.html" if path.endswith("/") else path.lstrip("/"))).resolve()
        if VISUALS not in f.parents or not f.is_file() or f.suffix not in TYPES:
            return self._json({"error": "not found"}, 404)
        data = f.read_bytes()
        self.send_response(200)
        self.send_header("Content-Type", TYPES[f.suffix] + "; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)


def main():
    ap = argparse.ArgumentParser(description="Mergen görsel sahne + fizik sunucusu")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8060)
    ap.add_argument("--cpu", action="store_true", help="GPU taraması yapma")
    a = ap.parse_args()
    if a.cpu:
        os.environ["MERGEN_FORCE_CPU"] = "1"
    srv = base.ThreadingHTTPServer((a.host, a.port), Handler)
    srv.daemon_threads = True
    print(f"Mergen görsel + fizik: http://{a.host}:{srv.server_address[1]}  (Ctrl+C ile çık)")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
