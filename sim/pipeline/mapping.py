"""PIPELINE SIDE. The published hangar STL is the map (allowed by the brief).

`MapModel` predicts, for any ray from an estimated scanner pose, the range the
hangar (plus the surveyed spheres) would give. A return that is clearly shorter
than that prediction comes from something that is not in the map: the object.
"""
import numpy as np
from ..common.stlio import load_stl
from ..common.raycaster import Mesh
from ..common.geometry import icosphere



class MapModel:
    def __init__(self, hangar_stl, targets_w, target_radius):
        from ..common.hangar import split_crane, PARK_X, PARK_Y
        self.static, self.bridge, self.trolley = split_crane(load_stl(hangar_stl))   # the map: hangar only
        self.sph = np.concatenate([icosphere(c, target_radius, 2) for c in targets_w])
        self.set_crane(PARK_X, PARK_Y)

    def set_crane(self, bx, ty):
        """Crane position from its own encoders / laser distance sensors."""
        from ..common.hangar import place_crane
        tris = np.concatenate([self.static, place_crane(self.bridge, self.trolley, bx, ty), self.sph])
        self.hangar = tris
        self.mesh = Mesh(tris)
        nrm = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
        self.normals = nrm / (np.linalg.norm(nrm, axis=1)[:, None] + 1e-12)

    def expected_range(self, t, dirs_w, tmax=60.0):
        r, tri = self.mesh.cast(t, dirs_w, tmax)
        r = np.where(tri >= 0, r, np.inf)
        return r

    def not_in_map(self, t, dirs_w, r_meas, margin=0.05, chunk=4_000_000):
        out = np.empty(len(r_meas), bool)
        for i in range(0, len(r_meas), chunk):
            sl = slice(i, i + chunk)
            out[sl] = r_meas[sl] < self.expected_range(t, dirs_w[sl]) - margin
        return out
