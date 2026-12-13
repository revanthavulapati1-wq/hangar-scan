import numpy as np

def write_ply(path, P, tag=None):
    n = len(P)
    dt = [('x', '<f4'), ('y', '<f4'), ('z', '<f4')] + ([('sensor', 'u1')] if tag is not None else [])
    a = np.empty(n, dt); a['x'], a['y'], a['z'] = P[:, 0], P[:, 1], P[:, 2]
    if tag is not None: a['sensor'] = tag
    hdr = 'ply\nformat binary_little_endian 1.0\ncomment Hangar Scan Challenge stitched point cloud\n'
    hdr += f'element vertex {n}\nproperty float x\nproperty float y\nproperty float z\n'
    if tag is not None: hdr += 'property uchar sensor\n'
    hdr += 'end_header\n'
    with open(path, 'wb') as f:
        f.write(hdr.encode()); f.write(a.tobytes())

def read_ply(path):
    d = open(path, 'rb').read(); i = d.index(b'end_header\n') + 11
    hdr = d[:i].decode(); n = int(hdr.split('element vertex ')[1].split()[0])
    props = [l.split() for l in hdr.splitlines() if l.startswith('property')]
    tm = {'float': '<f4', 'double': '<f8', 'uchar': 'u1', 'int': '<i4', 'uint': '<u4'}
    dt = np.dtype([(p[2], tm[p[1]]) for p in props])
    a = np.frombuffer(d[i:i + n * dt.itemsize], dt)
    return np.stack([a['x'], a['y'], a['z']], 1).astype(np.float64), a
