"""Headless station run (no browser): telemetry CSV + diagnosis text.

    python -m ui.station_cli --design space_station --orbits 1 --set thruster_offset_z=0.1 \
        --event '{"type": "reboost", "t": 600, "duration": 900}' --csv out.csv

Planned events (reboost/dock/undock) are flown by the nominal reference too;
impacts and detachments are anomalies for the diagnosis.
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import sys

for _v in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "VECLIB_MAXIMUM_THREADS"):
    os.environ.setdefault(_v, "1")


def main(argv=None):
    ap = argparse.ArgumentParser(description="Mergen space-station run (headless)")
    ap.add_argument("--design", default="space_station",
                    help="preset name, custom design name (designs/custom/) or path to a .json/.yaml file")
    ap.add_argument("--orbits", type=float, default=1.0)
    ap.add_argument("--space-weather", default=None,
                    help="space-weather preset or file (designs/weather/), e.g. geomagnetic_storm")
    ap.add_argument("--set", action="append", default=[], metavar="PARAM=VALUE", help="design parameter override")
    ap.add_argument("--event", action="append", default=[], metavar="JSON",
                    help='e.g. {"type":"mmod","t":2700,"part":"array_p2"}')
    ap.add_argument("--csv", help="write telemetry (every 20 s) to this CSV file")
    ap.add_argument("--no-diagnose", action="store_true")
    a = ap.parse_args(argv)

    from config import DesignError
    from diagnostics.station import diagnose_station
    from physics.guard import RunGuard, SimulationAborted
    from physics.station import StationDesign, run_station
    from physics.satellite.environment import orbital_period
    from .station import DT, PLANNED, RECORD_EVERY, event_from_dict

    over = {}
    for kv in a.set:
        k, _, v = kv.partition("=")
        over[k.strip()] = float(v)
    try:
        nominal = StationDesign.from_preset(a.design)
    except DesignError as exc:
        print(exc, file=sys.stderr)
        return 2
    unknown = set(over) - set(nominal.to_dict()) | ({"preset"} & set(over))
    if unknown:
        print(f"unknown design parameter(s): {', '.join(sorted(unknown))}", file=sys.stderr)
        return 2
    design = nominal.with_(**over)
    if a.space_weather:
        from physics.environment import load as load_env
        try:
            sw = load_env(a.space_weather, "space_weather")
        except DesignError as exc:
            print(exc, file=sys.stderr)
            return 2
        design = sw.apply_station(design)
        print(f"space weather: {sw.label} (thermospheric density × {sw.density_scale(design.altitude):.2f})")
    specs = [json.loads(e) for e in a.event]
    events = [event_from_dict(e) for e in specs]
    planned = [ev for ev, s in zip(events, specs) if s["type"] in PLANNED]
    t_end = a.orbits * orbital_period(nominal.altitude)
    print(f"design: {nominal.design.label} [{nominal.design.source}]")
    try:
        nom = run_station(nominal, t_end, DT, events=planned, record_every=RECORD_EVERY,
                          guard=RunGuard(max_wall_s=30.0))
        act = run_station(design, t_end, DT, events=events, record_every=RECORD_EVERY,
                          guard=RunGuard(max_wall_s=30.0))
    except SimulationAborted as exc:
        print(f"ABORTED: {exc.reason} at t={exc.t:.1f}s; log: {exc.log_path}", file=sys.stderr)
        return 2
    tel = act.telemetry(every=2)
    print(f"simulated {act.t[-1]:.0f} s in {act.elapsed_s:.2f} s · {len(act.events)} events")
    for lg in act.events:
        print(f"  t={lg.get('t', 0):7.0f}s  {lg['kind']:8s} {lg.get('part') or lg.get('name') or ''}")
    if a.csv:
        keys = ["t"] + [k for k, v in tel.items() if k != "t" and getattr(v, "ndim", 0) == 1]
        with open(a.csv, "w", newline="") as fh:
            w = csv.writer(fh)
            w.writerow(keys)
            for i in range(len(tel["t"])):
                w.writerow([f"{float(tel[k][i]):.6g}" for k in keys])
        print(f"telemetry: {a.csv} ({len(tel['t'])} rows: {', '.join(keys)})")
    if not a.no_diagnose:
        print()
        print(diagnose_station(nom, act).text())
    return 0


if __name__ == "__main__":
    sys.exit(main())
