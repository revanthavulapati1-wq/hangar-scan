"""PIPELINE SIDE: the object model that the planner builds from sensed points only.

* `ObjectModel` keeps 10 cm surface voxels (centroid, normal, best view quality)
  built from registered scan points that the hangar map cannot explain.
* A voxel is "done" when some scan saw it at an effective range R / cos(theta)
  short enough that the scanner's point spacing there is below the coverage target.
"""
import numpy as np
from scipy.spatial import cKDTree
from ..common.raycaster import Mesh

VOX = 0.10


def _keys(ijk):
    ijk = ijk.astype(np.int64) + (1 << 20)
    return ijk[:, 0] | (ijk[:, 1] << 21) | (ijk[:, 2] << 42)


def _unkeys(k):
    m = (1 << 21) - 1
    return np.stack([(k & m), (k >> 21) & m, (k >> 42) & m], 1) - (1 << 20)


class ObjectModel:
    def __init__(self):
        self.keys = np.zeros(0, np.int64)
        self.cent = np.zeros((0, 3))
        self.cnt = np.zeros(0)
        self.normal = np.zeros((0, 3))
        self.best = np.zeros(0) + np.inf          # best effective range seen so far
        self._mesh = None

    # ------------------------------------------------------------- updates
    def add_scan(self, P, scanner_t):
        """P: registered object points from one scan (world). Updates voxels + view quality."""
        if len(P) == 0:
            return 0
        ijk = np.floor(P / VOX).astype(np.int64)
        k = _keys(ijk)
        uk, inv, cnt = np.unique(k, return_inverse=True, return_counts=True)
        sums = np.zeros((len(uk), 3)); np.add.at(sums, inv, P)
        c_new = sums / cnt[:, None]
        # merge with existing
        allk = np.concatenate([self.keys, uk])
        allc = np.concatenate([self.cent * self.cnt[:, None], sums])
        alln = np.concatenate([self.cnt, cnt.astype(float)])
        allb = np.concatenate([self.best, np.full(len(uk), np.inf)])
        ok, inv2 = np.unique(allk, return_inverse=True)
        S = np.zeros((len(ok), 3)); np.add.at(S, inv2, allc)
        N = np.zeros(len(ok)); np.add.at(N, inv2, alln)
        B = np.full(len(ok), np.inf); np.minimum.at(B, inv2, allb)
        n_before = len(self.keys)
        self.keys, self.cnt, self.cent, self.best = ok, N, S / N[:, None], B
        self._normals()
        # view quality of this scan for the voxels it saw
        seen = np.isin(self.keys, uk)
        d = self.cent[seen] - scanner_t
        R = np.linalg.norm(d, axis=1)
        cos = np.abs((d / R[:, None] * self.normal[seen]).sum(1))
        eff = R / np.maximum(cos, 0.15)
        self.best[seen] = np.minimum(self.best[seen], eff)
        self._mesh = None
        return len(self.keys) - n_before

    def _normals(self):
        tree = cKDTree(self.cent)
        nb = tree.query(self.cent, k=min(12, len(self.cent)))[1]
        Q = self.cent[nb] - self.cent[nb].mean(1, keepdims=True)
        C = np.einsum('nki,nkj->nij', Q, Q)
        w, v = np.linalg.eigh(C)
        self.normal = v[:, :, 0]

    # ------------------------------------------------------------- queries
    def mesh(self):
        """Voxel-cube mesh of sensed surfaces, used for line-of-sight in planning."""
        if self._mesh is None:
            # 20 cm occupancy cells are enough for line of sight (4x fewer triangles)
            c = (np.unique(np.floor(self.cent / 0.2).astype(np.int64), axis=0) + 0.5) * 0.2
            h = 0.1
            o = np.array([[-1, -1, -1], [1, -1, -1], [1, 1, -1], [-1, 1, -1], [-1, -1, 1], [1, -1, 1], [1, 1, 1], [-1, 1, 1]]) * h
            F = np.array([[0, 1, 2], [0, 2, 3], [4, 6, 5], [4, 7, 6], [0, 4, 5], [0, 5, 1], [1, 5, 6], [1, 6, 2],
                          [2, 6, 7], [2, 7, 3], [3, 7, 4], [3, 4, 0]])
            V = c[:, None, :] + o[None]                       # (n,8,3)
            T = V[:, F]                                       # (n,12,3,3)
            self._mesh = Mesh(T.reshape(-1, 3, 3))
        return self._mesh

    def bounds(self):
        return self.cent.min(0), self.cent.max(0)

    def done_mask(self, l_good):
        return self.best <= l_good

    def coverage_estimate(self, l_good):
        return float(self.done_mask(l_good).mean()) if len(self.best) else 0.0
