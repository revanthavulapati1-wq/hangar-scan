"""PIPELINE SIDE: turn one raw TLS scan into registered object points."""
import numpy as np
from .registration import scan_to_map, resect_from_spheres


def voxel_keys(P, v):
    k = np.floor(P / v).astype(np.int64) + (1 << 20)
    return k[:, 0] | (k[:, 1] << 21) | (k[:, 2] << 42)


def voxel_thin(P, v, extra=None):
    """Keep one point per v-sized voxel (the one nearest the voxel centre)."""
    from .cloud import select_nearest_center
    idx = select_nearest_center(np.asarray(P, np.float64), v)
    return P[idx], (None if extra is None else extra[idx])


def unit_dirs(az, el):
    ce = np.cos(el)
    return np.stack([ce * np.cos(az), ce * np.sin(az), np.sin(el)], 1).astype(np.float32)


def _angle_cells(az, el, bw):
    return (np.floor((az + np.pi) / bw).astype(np.int32) % 720) * 400 + \
           np.clip(np.floor((el + np.pi / 2) / bw).astype(np.int32), 0, 399)


def _expected_map_grid(meas, R, t, mapm, k=4):
    """Hangar-map range on every k-th ray of the scan grid, then a 3x3 minimum filter."""
    if not len(meas['ia']):
        return np.full((2, 2), np.inf, np.float32)
    na = int(meas['ia'].max()) // k + 2
    ne = int(meas['ie'].max()) // k + 2
    # unique coarse cells (memory-lean: chunked, int32 keys)
    keys = []
    for i in range(0, len(meas['ia']), 4_000_000):
        gi = meas['ia'][i:i + 4_000_000].astype(np.int32) // k
        gj = meas['ie'][i:i + 4_000_000].astype(np.int32) // k
        keys.append(np.unique(gi * ne + gj))
    u = np.unique(np.concatenate(keys))
    gi, gj = u // ne, u % ne
    need = np.zeros((na, ne), bool)
    for da in (-1, 0, 1):
        for de in (-1, 0, 1):
            need[np.clip(gi + da, 0, na - 1), np.clip(gj + de, 0, ne - 1)] = True
    I, J = np.nonzero(need)
    a = meas['az0'] + I * k * meas['step']; e = meas['el0'] + J * k * meas['step']
    d = unit_dirs(a, e) @ R.T.astype(np.float32)
    E = np.full((na, ne), np.inf, np.float32)
    E[I, J] = mapm.expected_range(t, d)
    M = E.copy()
    for da in (-1, 0, 1):
        for de in (-1, 0, 1):
            M = np.minimum(M, np.roll(np.roll(E, da, 0), de, 1))
    return M


def process_scan(meas, prior_R, prior_t, mapm, targets_w, sphere_r, thin_m, rng, chunk=3_000_000):
    r = meas['r']
    az = (meas['az0'] + meas['ia'].astype(np.float64) * meas['step']).astype(np.float32)
    el = (meas['el0'] + meas['ie'].astype(np.float64) * meas['step']).astype(np.float32)
    n = len(r)
    # 1) register the scan to the hangar map (walls, floor, catwalks, crane), sampled rays
    grid = np.nonzero(((meas['ia'] % 16) == 0) & ((meas['ie'] % 16) == 0))[0]   # even 1/256 subsample
    s = grid if len(grid) <= 80000 else rng.choice(grid, 80000, replace=False)
    R, t, icp = scan_to_map(unit_dirs(az[s], el[s]), r[s], mapm.mesh, mapm.normals, prior_R, prior_t, rng=rng)
    # 2) refine with the surveyed spheres: only rays in 0.5-deg cells around predicted spheres
    bw = np.deg2rad(0.5)
    want = []
    for c in targets_w:
        pc = R.T @ (c - t); d = np.linalg.norm(pc)
        if d < 35:
            a0, e0 = np.arctan2(pc[1], pc[0]), np.arcsin(pc[2] / d)
            k = int(np.ceil(np.arctan(0.2 / d) / bw)) + 1
            for da in range(-k, k + 1):
                for de in range(-k, k + 1):
                    want.append(_angle_cells(np.array([a0 + da * bw]), np.array([e0 + de * bw]), bw)[0])
    near = np.zeros(n, bool)
    if want:
        wu = np.unique(want)
        for i in range(0, n, 4_000_000):
            near[i:i + 4_000_000] = np.isin(_angle_cells(az[i:i + 4_000_000], el[i:i + 4_000_000], bw), wu)
    sph = dict(ok=False, n_targets=0)
    if near.sum() > 100:
        pts_n = unit_dirs(az[near], el[near]).astype(np.float64) * r[near, None]
        R2, t2, sph = resect_from_spheres(pts_n, R, t, targets_w, sphere_r, search_m=0.12, min_pts=40)
        if sph.get('ok') and sph['n_targets'] >= 4:
            R, t = R2, t2
    # 3) keep only returns the map cannot explain (= the object), chunk by chunk
    out = []
    Rf = R.astype(np.float32)
    exp = _expected_map_grid(meas, R, t, mapm)
    for i in range(0, n, chunk):
        sl = slice(i, i + chunk)
        d_s = unit_dirs(az[sl], el[sl])
        dw = d_s @ Rf.T
        # expected map range = min over the 3x3 neighbourhood of a 4x-coarser ray grid
        gi = (meas['ia'][sl] // 4).astype(np.int64); gj = (meas['ie'][sl] // 4).astype(np.int64)
        obj = r[sl] < exp[gi, gj] - 0.05
        P = (dw[obj].astype(np.float64) * r[sl][obj, None]) + t
        if len(P):
            out.append(voxel_thin(P, thin_m)[0].astype(np.float32))
    P = np.concatenate(out) if out else np.zeros((0, 3), np.float32)
    P = voxel_thin(P, thin_m)[0]
    # 4) free-space carving for the AMR planner: along the even ray grid, the space
    #    between the scanner and each return is empty. Keep samples below 2.6 m.
    g = grid if len(grid) <= 250000 else rng.choice(grid, 250000, replace=False)
    dg = unit_dirs(az[g], el[g]).astype(np.float64) @ R.T
    rg = r[g].astype(np.float64)
    free, free3 = [], []
    for f in np.arange(0.02, 1.0, 0.015):
        q = t + dg * (rg * f - 0.3)[:, None]
        ok = rg * f > 0.6
        m = ok & (q[:, 2] > 0.05) & (q[:, 2] < 2.6)
        if m.any():
            free.append(np.unique(np.floor(q[m, :2] / 0.5).astype(np.int32), axis=0))
        if ok.any():
            free3.append(np.unique(np.floor(q[ok] / 0.5).astype(np.int32), axis=0))
    free = np.unique(np.concatenate(free), axis=0) if free else np.zeros((0, 2), np.int32)
    free3 = np.unique(np.concatenate(free3), axis=0) if free3 else np.zeros((0, 3), np.int32)
    return R, t, dict(icp=icp, spheres=sph, free_cells=free, free3=free3), P
