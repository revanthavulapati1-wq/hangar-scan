"""TRUTH SIDE. The only module family that opens the object STL.

It builds the scene (hangar + object + registration spheres), simulates the
raw measurements of each real sensor (with datasheet noise), and checks
collisions. The pipeline never imports this package; the executor passes
only raw measurements across the boundary.
"""
import numpy as np
from ..common.stlio import load_stl
from ..common.raycaster import Mesh
from ..common.geometry import icosphere


class TruthScene:
    """Ground-truth world. Tri index ranges tell which part a ray hit."""

    def __init__(self, hangar_stl, object_stl, targets_xyz, target_radius):
        from ..common.hangar import split_crane, PARK_X, PARK_Y
        self.hangar_static, self.crane_bridge, self.crane_trolley = split_crane(load_stl(hangar_stl))
        self.object = load_stl(object_stl)          # ground truth: never leaves this package
        spheres = [icosphere(c, target_radius, 3) for c in targets_xyz]
        self.targets = np.concatenate(spheres) if spheres else np.zeros((0, 3, 3))
        self.set_crane(PARK_X, PARK_Y)

    def set_crane(self, bx, ty):
        from ..common.hangar import place_crane
        self.crane_xy = (bx, ty)
        self.hangar = np.concatenate([self.hangar_static, place_crane(self.crane_bridge, self.crane_trolley, bx, ty)])
        parts = [self.hangar, self.targets, self.object]
        self.ranges = np.cumsum([0] + [len(p) for p in parts])
        self.mesh = Mesh(np.concatenate(parts))

    def part_of(self, tri):
        """0 = hangar, 1 = target sphere, 2 = object, -1 = no hit."""
        out = np.full(tri.shape, -1, np.int8)
        for k in range(3):
            out[(tri >= self.ranges[k]) & (tri < self.ranges[k + 1])] = k
        return out

    # ------------------------------------------------------------------ sensors
    def tls_scan(self, R, t, cfg, az_lim, el_lim, rng, calib):
        """Terrestrial laser scanner (FARO Focus Premium class).

        R, t: TRUE scanner pose (scanner frame -> world).
        az_lim / el_lim: sector in the scanner frame (radians), as set on the scanner.
        Returns raw polar measurements in the scanner frame, as the device gives them.
        """
        step = cfg['angular_step_rad']
        az = np.arange(az_lim[0], az_lim[1], step)
        el = np.arange(max(el_lim[0], cfg['el_min_rad']), min(el_lim[1], cfg['el_max_rad']), step)
        n_rays = az.size * el.size
        # Render culling: only directions whose 0.5-deg cell can contain the object or a
        # sphere are ray-cast. The other directions can only return hangar map points,
        # which the pipeline removes anyway. This changes compute time, not the data.
        cells, crange = self._cells(R, t)
        # Ray stride per cell: near surfaces the real scanner over-samples far below the
        # 3 mm coverage grid that the pipeline keeps, so we cast every k-th ray only
        # (k chosen so spacing <= sim_spacing_m at the nearest surface in the cell).
        kcell = np.maximum(1, np.floor(cfg.get('sim_spacing_m', 0.002) / (np.maximum(crange, 0.3) * step))).astype(np.int32)
        bw = np.deg2rad(0.5)
        ia_c = np.floor((az + np.pi) / bw).astype(int) % cells.shape[0]
        ie_c = np.clip(np.floor((el + np.pi / 2) / bw).astype(int), 0, cells.shape[1] - 1)
        out_ia, out_ie, out_r, out_p = [], [], [], []
        n_cast = 0
        CB = max(1, 3_000_000 // max(1, el.size))
        for c0 in range(0, az.size, CB):
            sel = cells[ia_c[c0:c0 + CB, None], ie_c[None, :]].copy()
            kk = kcell[ia_c[c0:c0 + CB, None], ie_c[None, :]]
            ai_full = np.arange(c0, min(c0 + CB, az.size))[:, None]
            sel &= ((ai_full % kk) == 0) & ((np.arange(el.size)[None, :] % kk) == 0)
            # plus a sparse 1-in-16 x 1-in-16 grid over the whole sector, so the scan keeps
            # enough wall / floor / catwalk returns for map registration
            cols = (np.arange(c0, min(c0 + CB, az.size)) % 16) == 0
            sel[cols, ::16] = True
            ai, ei = np.nonzero(sel)
            if ai.size == 0:
                continue
            ai = ai + c0; n_cast += ai.size
            a = az[ai] + calib['az0'] + rng.normal(0, cfg['ang_noise_rad'], ai.size)
            e = el[ei] + calib['el0'] + rng.normal(0, cfg['ang_noise_rad'], ai.size)
            d_s = np.stack([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)], 1)
            tt, tri = self.mesh.cast(t, d_s @ R.T, cfg['max_range_m'])
            ok = (tri >= 0) & (tt >= cfg['min_range_m'])
            r = tt[ok].astype(np.float64)
            r = r + calib['range_bias_m'] + cfg['range_ppm'] * 1e-6 * r + \
                rng.normal(0, 1, r.size) * (cfg['range_noise_m_at_10m'] * np.sqrt(np.maximum(r, 1) / 10))
            out_ia.append(ai[ok].astype(np.uint16)); out_ie.append(ei[ok].astype(np.uint16))
            out_r.append(r.astype(np.float32)); out_p.append(self.part_of(tri[ok]))
        cat = lambda L, dt: np.concatenate(L) if L else np.zeros(0, dt)
        # Raw scanner output: encoder angle indices + range (what the device records).
        return dict(az0=float(az[0]), el0=float(el[0]), step=float(step),
                    ia=cat(out_ia, np.uint16), ie=cat(out_ie, np.uint16), r=cat(out_r, np.float32),
                    n_rays=n_rays, n_cast=n_cast,
                    _part=cat(out_p, np.int8))   # _part: dev scorer/viewer only, never given to pipeline

    def _cells(self, R, t):
        """Boolean (720 x 360) grid of 0.5-deg az/el cells that may see object or spheres."""
        if not hasattr(self, '_cull_pts'):
            from ..common.geometry import sample_surface
            obj = sample_surface(self.object, 0.08, seed=7)
            tgt = self.targets.reshape(-1, 3)
            self._cull_pts = np.concatenate([obj, tgt, self.object.reshape(-1, 3)])
        p = (self._cull_pts - t) @ R            # world -> scanner frame
        r = np.linalg.norm(p, axis=1); r[r < 1e-6] = 1e-6
        az = np.arctan2(p[:, 1], p[:, 0]); el = np.arcsin(np.clip(p[:, 2] / r, -1, 1))
        bw = np.deg2rad(0.5)
        ia = np.floor((az + np.pi) / bw).astype(int) % 720
        ie = np.clip(np.floor((el + np.pi / 2) / bw).astype(int), 0, 359)
        rad = np.ceil(np.arctan(0.12 / r) / bw).astype(int) + 1
        grid = np.zeros((720, 360), bool)
        rmin = np.full((720, 360), np.inf)
        np.minimum.at(rmin, (ia, ie), r)
        for k in np.unique(rad):
            m = rad == k
            k = min(k, 60)
            for da in range(-k, k + 1):
                for de in range(-k, k + 1):
                    grid[(ia[m] + da) % 720, np.clip(ie[m] + de, 0, 359)] = True
        # nearest range per cell, spread to neighbours (conservative)
        rr = rmin.copy()
        for da in (-1, 0, 1):
            for de in (-1, 0, 1):
                rr = np.minimum(rr, np.roll(np.roll(rmin, da, 0), de, 1))
        return grid, rr

    # --------------------------------------------------------------- collisions
    def segment_hits(self, a, b):
        """Which segments a->b intersect scene geometry. Returns part id per segment (-1 none)."""
        d = b - a
        tt, tri = self.mesh.cast(a, d, 1.0)
        return self.part_of(tri)
