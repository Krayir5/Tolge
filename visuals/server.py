"""Görsel sahne + fizik motoru tek sunucuda.

    .venv/bin/python visuals/server.py [--port 8060] [--host 127.0.0.1] [--cpu]

visuals/ klasörünü önbelleksiz sunar ve ui/server.py'nin API'sini (/api/config, /api/runs,
SSE akışı, canlı olaylar) aynen kullanır. physics/, ui/, diagnostics/ değişmez: yalnızca her
telemetri karesine aracın eksenleri eklenir (rampa merkezli doğu/kuzey/yukarı çerçevesinde),
sahne roketi bu eksenlerle döndürür.
"""
from __future__ import annotations

import argparse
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
        sep = sim.monitor("separation")
        if sep is not None and len(sep.entities):      # separated pieces (physics.separation), a few floats each
            ents = sep.entities
            f["pieces"] = [{"name": m["name"], "kind": m["kind"],
                            "enu3": enu_offset(float(ents.t[i]), ents.r[i], r_pad0)}
                           for i, m in enumerate(ents.meta) if m["status"] == "flying"]
        return f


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
