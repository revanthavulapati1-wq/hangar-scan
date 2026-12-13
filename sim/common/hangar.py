"""Hangar model helpers shared by truth and pipeline (the hangar STL is public).

The overhead crane is part of the hangar STL (parked at x = -12 m, trolley y = 6 m).
Our system moves it, so the crane triangles are split out and re-placed for the
current bridge / trolley position."""
import numpy as np

PARK_X, PARK_Y = -12.0, 6.0


def split_crane(h):
    x, y, z = h[:, :, 0], h[:, :, 1], h[:, :, 2]
    crane = (np.abs(x - PARK_X).max(1) <= 2.6) & (z.min(1) >= 19.0)
    trolley = crane & (np.abs(y - PARK_Y).max(1) <= 2.5)
    return h[~crane], h[crane & ~trolley], h[trolley]


def place_crane(bridge, trolley, bx, ty):
    b = bridge.copy(); b[:, :, 0] += bx - PARK_X
    t = trolley.copy(); t[:, :, 0] += bx - PARK_X; t[:, :, 1] += ty - PARK_Y
    return np.concatenate([b, t])
