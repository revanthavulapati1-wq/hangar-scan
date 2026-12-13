"""PIPELINE SIDE: memory-bounded stitching of registered scan points into one PLY.

Points are appended to 4 m x-slab tile files on disk while the run goes on. At the
end each tile is thinned on a voxel grid, keeping the point nearest to each voxel
centre (a near-regular point lattice: best coverage per point), and streamed into
one binary PLY with a sensor tag.
"""
import os
import numpy as np

REC = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('sensor', 'u1')])
TILE = 4.0


def select_nearest_center(P, v):
    k = np.floor(P / v).astype(np.int64)
    c = (k + 0.5) * v
    d = ((P - c) ** 2).sum(1)
    key = (k[:, 0] + (1 << 20)) | ((k[:, 1] + (1 << 20)) << 21) | ((k[:, 2] + (1 << 20)) << 42)
    order = np.lexsort((d, key))
    ks = key[order]
    first = np.ones(len(ks), bool); first[1:] = ks[1:] != ks[:-1]
    return order[first]


class TileCloud:
    def __init__(self, folder, voxel):
        self.dir = folder; self.v = voxel
        os.makedirs(folder, exist_ok=True)
        for f in os.listdir(folder):
            os.remove(os.path.join(folder, f))
        self.sizes = {}

    @classmethod
    def reopen(cls, folder, voxel):
        o = cls.__new__(cls); o.dir = folder; o.v = voxel
        o.sizes = {int(f[5:9]): os.path.getsize(os.path.join(folder, f)) for f in os.listdir(folder) if f.startswith('tile_')}
        return o

    def add(self, P, tag):
        if not len(P):
            return
        ti = np.floor(P[:, 0] / TILE).astype(np.int32)
        for t in np.unique(ti):
            m = ti == t
            a = np.empty(m.sum(), REC)
            a['x'], a['y'], a['z'] = P[m, 0], P[m, 1], P[m, 2]; a['sensor'] = tag
            fn = os.path.join(self.dir, f'tile_{t:+04d}.bin')
            with open(fn, 'ab') as f:
                f.write(a.tobytes())
            self.sizes[t] = self.sizes.get(t, 0) + a.nbytes
            if self.sizes[t] > 200e6:
                self._compact(t)

    def _load(self, t):
        return np.fromfile(os.path.join(self.dir, f'tile_{t:+04d}.bin'), REC)

    def _compact(self, t):
        """Thin one tile in 2 m y-bands so peak memory stays small."""
        fn = os.path.join(self.dir, f'tile_{t:+04d}.bin')
        a = np.memmap(fn, REC, 'r')
        yb = np.floor(np.asarray(a['y']) / 2.0).astype(np.int16)
        parts = []
        for b in np.unique(yb):
            sub = np.asarray(a[yb == b])
            P = np.stack([sub['x'], sub['y'], sub['z']], 1).astype(np.float64)
            parts.append(sub[select_nearest_center(P, self.v)])
            del P, sub
        del a
        out = np.concatenate(parts) if parts else np.zeros(0, REC)
        out.tofile(fn)
        self.sizes[t] = out.nbytes

    def finalize(self, ply_path):
        n = 0
        tmp = ply_path + '.body'
        with open(tmp, 'wb') as out:
            for t in sorted(self.sizes):
                self._compact(t)
                a = self._load(t)
                out.write(a.tobytes()); n += len(a)
        hdr = ('ply\nformat binary_little_endian 1.0\ncomment Hangar Scan Challenge stitched point cloud, world frame (m)\n'
               'comment sensor: 1 = AMR 1 FARO, 2 = AMR 2 FARO, 3 = crane FARO\n'
               f'element vertex {n}\nproperty float x\nproperty float y\nproperty float z\nproperty uchar sensor\nend_header\n')
        with open(ply_path, 'wb') as f:
            f.write(hdr.encode())
            with open(tmp, 'rb') as b:
                while True:
                    chunk = b.read(64 << 20)
                    if not chunk:
                        break
                    f.write(chunk)
        os.remove(tmp)
        for f in os.listdir(self.dir):
            os.remove(os.path.join(self.dir, f))
        return n
