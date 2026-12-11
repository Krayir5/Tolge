"""Fast 3-vector helpers. np.cross carries heavy axis-handling overhead for
single vectors; this is ~10x faster on (3,) arrays (hot path of the RK4 loop)."""
import numpy as np


def cross(a, b):
    return np.array([a[1] * b[2] - a[2] * b[1],
                     a[2] * b[0] - a[0] * b[2],
                     a[0] * b[1] - a[1] * b[0]])
