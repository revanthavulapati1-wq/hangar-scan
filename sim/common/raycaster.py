"""ctypes wrapper around the C BVH ray caster. TRUTH SIDE ONLY."""
import ctypes, os, numpy as np
_here = os.path.dirname(os.path.abspath(__file__))
_lib = ctypes.CDLL(os.path.join(_here, '..', 'native', 'libraycast.so'))
_f = np.ctypeslib.ndpointer(np.float32, flags='C')
_i = np.ctypeslib.ndpointer(np.int32, flags='C')
_lib.bvh_build.restype = ctypes.c_void_p; _lib.bvh_build.argtypes = [_f, ctypes.c_int]
_lib.bvh_right.restype = ctypes.POINTER(ctypes.c_int); _lib.bvh_right.argtypes = [ctypes.c_void_p]
_lib.bvh_cast.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_int), ctypes.c_int, _f, _f, ctypes.c_float, _f, _i]
_lib.bvh_free.argtypes = [ctypes.c_void_p]
_lib.bvh_free_right.argtypes = [ctypes.POINTER(ctypes.c_int)]

class Mesh:
    def __init__(self, tris):
        self.tris = np.ascontiguousarray(tris, np.float32).reshape(-1, 9)
        self._b = _lib.bvh_build(self.tris, len(self.tris))
        self._r = _lib.bvh_right(self._b)
    def cast(self, orig, dirs, tmax=1e9):
        """orig: (n,3) or (3,), dirs: (n,3). Returns (t, tri_id); t=-1 for miss."""
        dirs = np.ascontiguousarray(dirs, np.float32); n = len(dirs)
        orig = np.ascontiguousarray(np.broadcast_to(orig, (n, 3)), np.float32)
        t = np.empty(n, np.float32); tri = np.empty(n, np.int32)
        _lib.bvh_cast(self._b, self._r, n, orig, dirs, float(tmax), t, tri)
        return t, tri
    def __del__(self):
        try:
            _lib.bvh_free(self._b); _lib.bvh_free_right(self._r)
        except Exception:
            pass
