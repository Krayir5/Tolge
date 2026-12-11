import numpy as np
import pytest

from physics.aero import AeroSurface, BodyAero
from physics.mass_properties import Assembly, Part, box_inertia, cylinder_inertia
from physics.vehicle import Engine, Vehicle

FIN_ARM = 0.9


def make_rocket(fin_strength=5e4):
    parts = [Part("core", 800.0, [0.5, 0, 0], cylinder_inertia(800.0, 0.6, 10.0)),
             Part("prop", 2000.0, [-1.0, 0, 0], cylinder_inertia(2000.0, 0.55, 5.0), propellant=True)]
    surfaces = []
    # fins at ±y (normal z) and ±z (normal y)
    for name, pos, nrm in [("fin_py", [0, FIN_ARM, 0], [0, 0, 1]), ("fin_my", [0, -FIN_ARM, 0], [0, 0, 1]),
                           ("fin_pz", [0, 0, FIN_ARM], [0, 1, 0]), ("fin_mz", [0, 0, -FIN_ARM], [0, 1, 0])]:
        cp = np.array([-4.5, *pos[1:]])
        parts.append(Part(name, 20.0, cp, box_inertia(20.0, 0.8, 0.6, 0.02), joint_strength=fin_strength))
        surfaces.append(AeroSurface(name, name, cp, nrm, chord=0.8, span=0.6, cn_alpha=4.0))
    return Vehicle(Assembly(parts), tuple(surfaces),
                   BodyAero(ref_area=np.pi * 0.6**2, cd=0.3, cp=[1.0, 0, 0]),
                   Engine(thrust=60e3, isp=250.0, nozzle=[-5.0, 0, 0]))


@pytest.fixture
def rocket():
    return make_rocket()
