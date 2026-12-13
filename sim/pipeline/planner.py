"""PIPELINE SIDE: next-best-view planning for the AMR scanners and the crane scanner.

The planner sees only: the hangar map (published), the object model built from
sensed points, the hardware limits, and its own unit states. It never sees the
object STL.
"""
import heapq
import numpy as np
from scipy.spatial import cKDTree
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

FLOOR_X, FLOOR_Y = 40.0, 36.0


class FloorPlanner:
    """2D grid path planner for the AMRs (0.5 m cells)."""

    def __init__(self, hangar_tris, res=0.5, robot_r=0.55, margin=0.45, max_h=2.4):
        self.res = res
        self.nx, self.ny = int(2 * FLOOR_X / res), int(2 * FLOOR_Y / res)
        self.static = np.zeros((self.nx, self.ny), bool)
        # hangar structure that a 2.4 m tall robot can hit (stairs, posts, walls)
        T = hangar_tris
        m = (T[:, :, 2].max(1) > 0.05) & (T[:, :, 2].min(1) < max_h)
        pts = []
        for tri in T[m]:
            a, b, c = tri
            n = int(max(np.linalg.norm(b - a), np.linalg.norm(c - a), 0.01) / 0.25) + 2
            u, v = np.meshgrid(np.linspace(0, 1, n), np.linspace(0, 1, n))
            s = (u + v) <= 1
            pts.append(a + np.outer(u[s], b - a) + np.outer(v[s], c - a))
        P = np.concatenate(pts)
        P = P[(P[:, 2] > 0.05) & (P[:, 2] < max_h)]
        self._mark(self.static, P[:, :2], robot_r + margin)
        # never drive within 1.0 m of the walls
        ix = np.arange(self.nx); iy = np.arange(self.ny)
        X = -FLOOR_X + (ix + 0.5) * res; Y = -FLOOR_Y + (iy + 0.5) * res
        self.static[np.abs(X) > FLOOR_X - 1.0, :] = True
        self.static[:, np.abs(Y) > FLOOR_Y - 1.0] = True
        self.robot_r, self.margin, self.max_h = robot_r, margin, max_h
        self.seen_free = np.zeros((self.nx, self.ny), bool)    # unknown space counts as occupied
        self._own = np.zeros((self.nx, self.ny), bool)
        self.obj_blocked = np.zeros((self.nx, self.ny), bool)
        self.blocked = self.static | ~self.seen_free

    def set_free_columns(self, free3):
        """Drivable only where the whole 0.5-2.5 m band of the column was seen empty
        (overhangs such as nacelles or wings below 2.5 m keep the cell unknown)."""
        # at least 3 of the 4 layers between 0.5 and 2.5 m seen empty (sensed surfaces are
        # blocked separately with a 1 m margin)
        col = free3[:, :, 1:5].sum(axis=2) >= 3
        k = int(np.ceil(self.robot_r / self.res))
        er = col.copy()
        for dx in range(-k, k + 1):
            for dy in range(-k, k + 1):
                er &= np.roll(np.roll(col, dx, 0), dy, 1)
        self.seen_free = er | self._own
        self.blocked = self.static | self.obj_blocked | ~self.seen_free

    def add_free(self, cells_half_m, origin_xy=None):
        """cells in 0.5 m units (floor(x/0.5), floor(y/0.5)) observed empty below 2.6 m."""
        ix = cells_half_m[:, 0] + int(FLOOR_X / self.res); iy = cells_half_m[:, 1] + int(FLOOR_Y / self.res)
        m = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        free = np.zeros_like(self.seen_free); free[ix[m], iy[m]] = True
        # a cell is drivable only if the robot footprint around it was seen free: erode by robot radius
        k = int(np.ceil(self.robot_r / self.res))
        er = free.copy()
        for dx in range(-k, k + 1):
            for dy in range(-k, k + 1):
                er &= np.roll(np.roll(free, dx, 0), dy, 1)
        self.seen_free |= er
        if origin_xy is not None:      # the robot's own footprint is known free
            c = self.cell(origin_xy); self._own[max(0, c[0]-2):c[0]+3, max(0, c[1]-2):c[1]+3] = True
            self.seen_free |= self._own
        self.blocked = self.static | self.obj_blocked | ~self.seen_free

    def _mark(self, grid, xy, rad):
        if len(xy) == 0:
            return
        k = int(np.ceil(rad / self.res))
        ix = np.floor((xy[:, 0] + FLOOR_X) / self.res).astype(int)
        iy = np.floor((xy[:, 1] + FLOOR_Y) / self.res).astype(int)
        cells = np.unique(np.stack([ix, iy], 1), axis=0)
        for dx in range(-k, k + 1):
            for dy in range(-k, k + 1):
                if (dx * dx + dy * dy) * self.res ** 2 > (rad + self.res) ** 2:
                    continue
                a = np.clip(cells[:, 0] + dx, 0, self.nx - 1); b = np.clip(cells[:, 1] + dy, 0, self.ny - 1)
                grid[a, b] = True

    def update_obstacles(self, obj_pts):
        self.obj_blocked = np.zeros_like(self.static)
        P = obj_pts[obj_pts[:, 2] < self.max_h + 0.3]
        self._mark(self.obj_blocked, P[:, :2], self.robot_r + self.margin)
        self.blocked = self.static | self.obj_blocked | ~self.seen_free

    def cell(self, xy):
        return (int(np.clip((xy[0] + FLOOR_X) // self.res, 0, self.nx - 1)),
                int(np.clip((xy[1] + FLOOR_Y) // self.res, 0, self.ny - 1)))

    def center(self, c):
        return np.array([-FLOOR_X + (c[0] + 0.5) * self.res, -FLOOR_Y + (c[1] + 0.5) * self.res])

    def distances_from(self, xy):
        """Dijkstra over free cells (8-connected). Returns (dist grid, predecessor)."""
        free = ~self.blocked
        idx = -np.ones((self.nx, self.ny), int); idx[free] = np.arange(free.sum())
        rows, cols, w = [], [], []
        I, J = np.nonzero(free)
        for dx, dy in [(1, 0), (0, 1), (1, 1), (1, -1)]:
            I2, J2 = I + dx, J + dy
            v = (I2 >= 0) & (I2 < self.nx) & (J2 >= 0) & (J2 < self.ny)
            I1, J1, I2, J2 = I[v], J[v], I2[v], J2[v]
            m = free[I2, J2]
            ia, ib = idx[I1[m], J1[m]], idx[I2[m], J2[m]]
            d = self.res * np.hypot(dx, dy)
            rows += [ia, ib]; cols += [ib, ia]; w += [np.full(2 * len(ia), d)]
        G = csr_matrix((np.concatenate(w), (np.concatenate(rows), np.concatenate(cols))),
                       shape=(free.sum(), free.sum()))
        s = self.cell(xy)
        if not free[s] and free.any():
            # robot is inside an inflated cell (e.g. just after the map grew): start from nearest free cell
            fi = np.argwhere(free); s = tuple(fi[np.argmin(((fi - np.array(s)) ** 2).sum(1))])
        dist, pred = dijkstra(G, indices=idx[s], return_predecessors=True)
        D = np.full((self.nx, self.ny), np.inf); D[free] = dist
        return D, pred, idx

    def path(self, xy_from, xy_to, D, pred, idx):
        inv = np.argwhere(idx >= 0)
        c = self.cell(xy_to); node = idx[c]
        if node < 0 or not np.isfinite(D[c]):
            return None
        out = []
        while node >= 0:
            out.append(self.center(inv[node])); node = pred[node]
        out = out[::-1]
        out[0] = np.asarray(xy_from)[:2]; out[-1] = np.asarray(xy_to)[:2]
        return np.array(out)


def view_gain(model, cand, targets_idx, l_good, el_ok, extra_mesh=None, min_r=0.8):
    """Number of target voxels that a scan from `cand` would see with good quality."""
    C = model.cent[targets_idx]
    d = C - cand; R = np.linalg.norm(d, axis=1)
    u = d / R[:, None]
    cos = np.abs((u * model.normal[targets_idx]).sum(1))
    ok = (R >= min_r) & (R / np.maximum(cos, 0.15) <= l_good) & el_ok(u)
    if not ok.any():
        return 0, ok
    # line of sight against the sensed surface itself (stop 0.15 m short of the voxel)
    o = np.broadcast_to(cand, (ok.sum(), 3)).astype(np.float32)
    t, tri = model.mesh().cast(o, u[ok], 1e9)
    vis = (tri < 0) | (t >= R[ok] - 0.25)
    if extra_mesh is not None and vis.any():
        t2, tri2 = extra_mesh.cast(o[vis], u[ok][vis], 1e9)
        v2 = (tri2 < 0) | (t2 >= R[ok][vis] - 0.05)
        vv = vis.copy(); vv[vis] = v2; vis = vv
    res = np.zeros(len(R), bool); res[np.nonzero(ok)[0][vis]] = True
    return int(res.sum()), res
