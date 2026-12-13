"""PIPELINE SIDE. Uses only raw scanner measurements, the published hangar map
and the surveyed sphere coordinates. Never reads the object STL."""
import numpy as np
from scipy.spatial import cKDTree


def polar_to_xyz(az, el, r):
    ce = np.cos(el)
    return np.stack([r * ce * np.cos(az), r * ce * np.sin(az), r * np.sin(el)], 1)


def rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.]])


def rigid_fit(P, Q, w=None):
    """Least-squares R,t with Q ~ R P + t (Kabsch)."""
    w = np.ones(len(P)) if w is None else w
    w = w / w.sum()
    mp, mq = (w[:, None] * P).sum(0), (w[:, None] * Q).sum(0)
    H = ((P - mp) * w[:, None]).T @ (Q - mq)
    U, S, Vt = np.linalg.svd(H)
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    return R, mq - R @ mp


def fit_sphere_known_radius(P, radius, c0, iters=15):
    """Gauss-Newton fit of a sphere centre with known radius."""
    c = c0.copy()
    for _ in range(iters):
        d = P - c; n = np.linalg.norm(d, axis=1); n[n == 0] = 1e-9
        res = n - radius
        J = -d / n[:, None]
        dc, *_ = np.linalg.lstsq(J, -res, rcond=None)
        c += dc
        if np.linalg.norm(dc) < 1e-7:
            break
    d = P - c; res = np.linalg.norm(d, axis=1) - radius
    return c, float(np.sqrt((res ** 2).mean()))


def resect_from_spheres(pts_s, R0, t0, targets_w, radius, search_m=0.6, min_pts=60):
    """Find surveyed spheres in a scan (scanner frame points) and solve the scanner pose.

    R0,t0: prior pose (odometry / crane encoders). Returns (R, t, info)."""
    tree = cKDTree(pts_s)
    R, t = R0.copy(), t0.copy()
    used = []
    for it in range(3):
        cs, cw = [], []
        for cwi in targets_w:
            pred = R.T @ (cwi - t)                      # predicted centre in scanner frame
            rng_ = np.linalg.norm(pred)
            if rng_ > 35:
                continue
            idx = tree.query_ball_point(pred, search_m if it == 0 else 0.15)
            if len(idx) < min_pts:
                continue
            P = pts_s[idx]
            # keep points on the near side cap that lie ~radius from a robust centre
            c0 = P.mean(0) + pred / rng_ * radius * 0.5
            c, rms = fit_sphere_known_radius(P, radius, c0)
            keep = np.abs(np.linalg.norm(P - c, axis=1) - radius) < 0.01
            if keep.sum() < min_pts:
                continue
            c, rms = fit_sphere_known_radius(P[keep], radius, c)
            if rms > 0.004 or np.linalg.norm(c - pred) > (search_m if it == 0 else 0.1):
                continue
            cs.append(c); cw.append(cwi)
        if len(cs) < 3:
            return R0, t0, dict(ok=False, n_targets=len(cs))
        cs, cw = np.array(cs), np.array(cw)
        R, t = rigid_fit(cs, cw)
        res = np.linalg.norm(cs @ R.T + t - cw, axis=1)
        # drop gross outliers and refit
        good = res < max(0.003, 3 * np.median(res))
        if good.sum() >= 3:
            R, t = rigid_fit(cs[good], cw[good]); cs, cw = cs[good], cw[good]
            res = np.linalg.norm(cs @ R.T + t - cw, axis=1)
        used = cw
    return R, t, dict(ok=True, n_targets=len(used), rms_m=float(np.sqrt((res ** 2).mean())),
                      targets=np.asarray(used).tolist())


def _skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def _expm(w):
    th = np.linalg.norm(w)
    if th < 1e-12:
        return np.eye(3) + _skew(w)
    K = _skew(w / th)
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K


def scan_to_map(dirs_s, r, map_mesh, map_normals, R0, t0, iters=8, trim0=0.5, n_sample=40000, rng=None):
    """Projective point-to-plane ICP of one scan against the hangar map.

    dirs_s: unit ray directions (scanner frame), r: measured ranges.
    For each ray, the map predicts the hit along the same ray from the current pose;
    the residual is the signed distance of the measured point to the predicted plane.
    Returns refined (R, t) and stats. Object returns are rejected by the trim gate."""
    rng = rng or np.random.default_rng(0)
    idx = np.arange(len(r)) if len(r) <= n_sample else rng.choice(len(r), n_sample, replace=False)
    D, rr = dirs_s[idx].astype(np.float64), r[idx].astype(np.float64)
    R, t = R0.copy(), t0.copy()
    trim = trim0
    for it in range(iters):
        dw = D @ R.T
        rexp, tri = map_mesh.cast(t, dw, 80.0)
        ok = tri >= 0
        n = map_normals[tri[ok]]
        p = t + dw[ok] * rr[ok, None]             # measured point (world, current pose)
        q = t + dw[ok] * rexp[ok, None]           # map point on same ray
        res = ((p - q) * n).sum(1)
        g = np.abs(res) < trim
        if g.sum() < 100:
            break
        s = dw[ok][g] * rr[ok][g, None]           # R*s_vec (world-oriented, from scanner origin)
        J = np.hstack([np.cross(s, n[g]), n[g]])  # d res / d [omega, delta]
        x, *_ = np.linalg.lstsq(J, -res[g], rcond=None)
        R = _expm(x[:3]) @ R; t = t + x[3:]
        trim = max(0.01, trim * 0.4)
        if np.linalg.norm(x[3:]) < 1e-5 and np.linalg.norm(x[:3]) < 1e-7:
            break
    return R, t, dict(n_inliers=int(g.sum()), rms_m=float(np.sqrt((res[g] ** 2).mean())))
