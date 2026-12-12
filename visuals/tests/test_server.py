# Run: .venv/bin/python -m pytest visuals/tests
import importlib.util
from pathlib import Path

import numpy as np

from physics.frames import dcm_to_quat, quat_to_dcm
from physics.guard import RunGuard
from physics.scenario import DesignParams, Scenario, launch_state, make_dynamics, pad_frame
from physics.telemetry import enu_from_pad

_spec = importlib.util.spec_from_file_location("visuals_server", Path(__file__).parent.parent / "server.py")
server = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(server)


def test_pad_axes_at_liftoff():
    p = DesignParams(launch_lat_deg=-23.0, pitch_kick_deg=2.0)
    y = launch_state(p, make_dynamics(p).vehicle)
    nose, side = server.enu_axes(0.0, y[6:10], pad_frame(p.launch_lat_deg)[0])
    k = np.radians(2.0)
    np.testing.assert_allclose(nose, [np.sin(k), 0, np.cos(k)], atol=1e-12)  # kicked east
    np.testing.assert_allclose(side, [0, 1, 0], atol=1e-12)                  # starboard = north


def test_axes_ride_with_the_pad():
    # A vehicle held still on the rotating Earth keeps its ENU axes and position over time.
    p = DesignParams(launch_lat_deg=40.0)
    y = launch_state(p, make_dynamics(p).vehicle)
    r_pad0 = pad_frame(p.launch_lat_deg)[0]
    t = 600.0
    rot = server.rotz(server.OMEGA_EARTH * t)
    q_t = dcm_to_quat(rot @ quat_to_dcm(y[6:10]))
    np.testing.assert_allclose(server.enu_axes(t, q_t, r_pad0), server.enu_axes(0.0, y[6:10], r_pad0), atol=1e-9)
    np.testing.assert_allclose(enu_from_pad(t, rot @ y[0:3], r_pad0), [0, 0, 0], atol=1e-6)


def test_frames_carry_axes():
    scn = Scenario(DesignParams(), t_end=1.0)
    nom = scn.nominal().run(guard=RunGuard(max_wall_s=30.0))
    sim = scn.simulation(guard=RunGuard(max_wall_s=30.0))
    sim.step(scn.t_end)
    f = server.FlightRun(scn, 0.0, False, True)._frame(sim, nom, pad_frame(scn.params.launch_lat_deg)[0], 0.0)
    nose, side = f["axes_enu"]
    assert abs(np.linalg.norm(nose) - 1) < 1e-9 and abs(np.dot(nose, side)) < 1e-9
    assert nose[2] > 0.99  # still near vertical right after liftoff


def test_scene_wind_weather_is_valid_physics_weather():
    # Same shape as visuals/src/scene/placements.js windToWeather: 12 m/s from 300° up to 500 m.
    from physics.environment import from_dict
    doc = {"label": "Sahnedeki rüzgâr", "surface_wind_mps": 12.0, "wind_from_deg": 300.0, "shear_exponent": 0,
           "boundary_layer_m": 10, "gust_sigma_mps": 3.0,
           "shear_layers": [{"alt_m": 450.0, "thickness_m": 100.0, "delta_mps": -12.0, "from_deg": 300.0}]}
    w = from_dict(doc, kind="weather")
    a = np.radians(300.0)
    np.testing.assert_allclose(w.mean_wind(100.0)[:2], 12.0 * np.array([-np.sin(a), -np.cos(a)]), atol=1e-3)  # tanh tail of the top layer
    assert np.linalg.norm(w.mean_wind(2000.0)) < 1e-6      # gone above the zone top
    assert 5.0 < np.linalg.norm(w.mean_wind(450.0)) < 7.0  # half way through the fade
