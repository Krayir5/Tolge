"""Ground contact on real elevation (physics/terrain.py): hills downrange are hit earlier, valleys
and the sea later; flat terrain at pad height changes nothing."""
import numpy as np
import pytest

from physics.constants import R_EARTH
from physics.scenario import DesignParams, Scenario
from physics.terrain import Terrain

N, HALF = 41, 0.05         # 41×41 cells over ±0.05° (~280 m cells); the university rocket lands ~1.2 km out
LAT = DesignParams.from_preset("university_rocket").launch_lat_deg


def grid(fn, lat0=LAT, half=HALF):
    """A terrain grid around the pad; fn(dlat, dlon) -> metres above sea level."""
    la = np.linspace(-half, half, N)
    h = [[fn(a, b) for b in la] for a in la]
    return {"lat0": lat0, "lat_half_deg": half, "lon_half_deg": half, "n": N, "heights_m": np.ravel(h).tolist()}


def flat_pad_then(level, pad=0.0, ring=0.004):
    """Ground at ``pad`` near the pad (within ``ring`` deg), ``level`` beyond it."""
    return lambda a, b: pad if np.hypot(a, b) < ring else level


def run(terrain, preset="university_rocket", t_end=600):
    return Scenario.for_design(DesignParams.from_preset(preset), t_end=t_end, terrain=terrain).run()


def touchdown(r):
    td = [e for e in r.events if e["kind"] == "proximity" and e.get("event") == "touchdown"]
    assert len(td) == 1
    return td[0]


@pytest.fixture(scope="module")
def flat():
    return run(None)


def test_lookup_is_bilinear_clamps_the_sea_and_is_sea_level_outside():
    t = Terrain.from_dict({"pad_m": 100.0, "grids": [grid(lambda a, b: 1000.0 * (b + 0.5), lat0=28.5, half=0.5)]})
    assert t.height_abs(28.5, 0.0) == pytest.approx(500.0, abs=1e-6)          # linear in longitude: exact
    assert t.height_abs(28.5, 0.25) == pytest.approx(750.0, abs=1e-6)
    assert t.height_abs(28.5, 5.0) == 0.0                                       # outside every grid
    assert t.height_rel(0.0, [R_EARTH * np.cos(np.radians(28.5)), 0, R_EARTH * np.sin(np.radians(28.5))]) \
        == pytest.approx(400.0, abs=1e-3)                                       # pad at lon 0, t = 0
    sea = Terrain.from_dict({"pad_m": 0.0, "grids": [grid(lambda a, b: -3000.0, lat0=28.5)]})
    assert sea.height_abs(28.5, 0.1) == 0.0 and sea.max_rel == 0.0             # the sea surface, not its floor


@pytest.mark.parametrize("bad", [
    {"grids": []},
    {"grids": [{"n": 3, "heights_m": [0] * 8, "lat0": 0, "lat_half_deg": 1, "lon_half_deg": 1}]},
    {"grids": [{"n": 2, "heights_m": [0, 0, 0, float("nan")], "lat0": 0, "lat_half_deg": 1, "lon_half_deg": 1}]},
    {"grids": [{"n": 2, "heights_m": [0] * 4, "lat0": 0, "lat_half_deg": 0, "lon_half_deg": 1}]},
    {"pad_m": 1e6, "grids": [{"n": 2, "heights_m": [0] * 4, "lat0": 0, "lat_half_deg": 1, "lon_half_deg": 1}]},
])
def test_bad_terrain_is_refused(bad):
    with pytest.raises(ValueError):
        Terrain.from_dict(bad)


def test_flat_terrain_at_pad_height_changes_nothing(flat):
    r = run({"pad_m": 250.0, "grids": [grid(lambda a, b: 250.0)]})
    assert touchdown(r)["t"] == pytest.approx(touchdown(flat)["t"], abs=1e-6)
    assert np.allclose(r.y[-1], flat.y[-1])


def test_a_plateau_downrange_is_hit_earlier_and_the_rocket_rests_on_it(flat):
    r = run({"pad_m": 0.0, "grids": [grid(flat_pad_then(400.0))]})
    assert touchdown(r)["t"] < touchdown(flat)["t"] - 1.0
    alt = np.linalg.norm(r.y[-1, 0:3]) - R_EARTH
    assert 395.0 < alt < 430.0                         # on the plateau (reference point above the lowest hull point)


def test_the_sea_below_a_high_pad_is_hit_later(flat):
    r = run({"pad_m": 300.0, "grids": [grid(flat_pad_then(-50.0, pad=300.0))]})
    assert touchdown(r)["t"] > touchdown(flat)["t"] + 1.0
    alt = np.linalg.norm(r.y[-1, 0:3]) - R_EARTH
    assert -305.0 < alt < -270.0                       # down at sea level, 300 m below the pad


def test_crewed_flights_land_on_the_terrain_too():
    base = run(None, "crewed_hop", 900)
    hill = run({"pad_m": 0.0, "grids": [grid(flat_pad_then(600.0, ring=0.02), lat0=DesignParams.from_preset("crewed_hop").launch_lat_deg, half=0.3)]},
               "crewed_hop", 900)
    assert base.crew is not None and base.crew["landing"] is not None
    assert hill.crew["landing"]["t"] < base.crew["landing"]["t"] - 1.0
    assert np.linalg.norm(hill.y[-1, 0:3]) - R_EARTH > 590.0
