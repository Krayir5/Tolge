"""Space station simulation (orbit + attitude + events + power/thermal).

Layout
    config.py        StationDesign parameters, reference station parts/surfaces, limits
    orbit.py         drag over the remaining surfaces, reboost thrust, orbit helpers
    attitude.py      LVLH target frame, momentum-wheel/CMG control with saturation,
                     gravity-gradient and aerodynamic torques
    power_thermal.py eclipse, array power (damage / lost wings), battery, 3-node thermal net
    events.py        MMOD impact/graze, detachment, docking/undocking, reboost burns
    sim.py           StationModel, coupled RHS, steppable RK4 StationSim, telemetry

    from physics.station import StationDesign, run_station
    res = run_station(StationDesign(), t_end=5600.0)
"""
from .config import StationDesign, StationLimits, build_station  # noqa: F401
from .events import Detach, Dock, Impact, Reboost, Undock  # noqa: F401
from .sim import StationModel, StationResult, StationSim, run_station, trajectory_deviation  # noqa: F401
