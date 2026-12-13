"""DEV / JUDGE-STYLE scorer (truth side). Not imported by the pipeline.

Rule (brief): a surface sample is covered when a cloud point is within 3 mm of it;
cloud points more than 100 mm from the surface are not used. Also reports the 100 mm
coverage (the sample score card's computed value), per-region-free.
Streams the PLY in 4 m x-slabs so it works on large clouds.
usage: python tools/score.py object.stl scan.ply [sample_spacing_m]"""
import sys, os, numpy as np
from scipy.spatial import cKDTree
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from sim.common.stlio import load_stl
from sim.common.geometry import sample_surface


def ply_memmap(path):
    with open(path, 'rb') as f:
        head = b''
        while not head.endswith(b'end_header\n'):
            head += f.readline()
    hdr = head.decode(); n = int(hdr.split('element vertex ')[1].split()[0])
    tm = {'float': '<f4', 'double': '<f8', 'uchar': 'u1', 'int': '<i4', 'uint': '<u4'}
    props = [l.split() for l in hdr.splitlines() if l.startswith('property')]
    dt = np.dtype([(p[2], tm[p[1]]) for p in props])
    return np.memmap(path, dt, 'r', offset=len(head), shape=(n,))


def score(stl, ply, spacing=0.02, seed=0, slab=4.0):
    t = load_stl(stl)
    S = sample_surface(t, spacing, seed)
    a = ply_memmap(ply)
    x = np.asarray(a['x'])
    ds = np.full(len(S), np.inf); acc = 0; npts = len(a)
    for x0 in np.arange(np.floor(S[:, 0].min()), S[:, 0].max() + slab, slab):
        ms = (S[:, 0] >= x0) & (S[:, 0] < x0 + slab)
        mp = (x >= x0 - 0.15) & (x < x0 + slab + 0.15)
        if not ms.any() or not mp.any():
            continue
        P = np.stack([x[mp], np.asarray(a['y'][mp]), np.asarray(a['z'][mp])], 1).astype(np.float64)
        # discard points > 100 mm from the surface (distance to dense surface samples)
        Sloc = S[(S[:, 0] >= x0 - 0.15) & (S[:, 0] < x0 + slab + 0.15)]
        dp, _ = cKDTree(Sloc).query(P, distance_upper_bound=0.2, workers=-1)
        P = P[dp <= 0.100 + spacing]
        inside = (P[:, 0] >= x0) & (P[:, 0] < x0 + slab); acc += int(inside.sum())
        if len(P):
            ds[ms], _ = cKDTree(P).query(S[ms], workers=-1)
    return dict(points=int(npts), accepted=acc, samples=int(len(S)),
                cov_3mm=float((ds <= 0.003).mean() * 100), cov_100mm=float((ds <= 0.100).mean() * 100))


if __name__ == '__main__':
    print(score(sys.argv[1], sys.argv[2], float(sys.argv[3]) if len(sys.argv) > 3 else 0.02))
