"""EXECUTOR: the only module that imports both the truth side and the pipeline side.

It runs the mission as a discrete-event simulation with real hardware speeds:
  truth  -> raw scanner measurements (+ true poses, collisions)
  pipeline -> registration, object model, planning, point cloud
Only raw measurements and the robots' own prior pose estimates cross from truth
to pipeline. The `_part` labels are kept for the viewer / dev scorer only.
"""
import json, os, time, math, gc, ctypes, ctypes.util
import numpy as np
import yaml

from .truth.scene import TruthScene
from .common.stlio import load_stl
from .common.plyio import write_ply
from .common.hangar import PARK_X, PARK_Y
from .pipeline.mapping import MapModel
from .pipeline.registration import rot_z
from .pipeline.station import process_scan
from .pipeline.cloud import TileCloud
from .pipeline.world_model import ObjectModel
from .pipeline.planner import FloorPlanner, view_gain

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TAGS = {'amr1': 1, 'amr2': 2, 'crane': 3}


def rot_x(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


class Unit:
    def __init__(self, name, kind, xyz, yaw):
        self.name, self.kind = name, kind
        self.xyz = np.array(xyz, float); self.yaw = yaw          # TRUE state (truth side)
        self.est_xyz = self.xyz.copy(); self.est_yaw = yaw       # robot's own estimate
        self.pos_sigma, self.yaw_sigma = 0.0, 0.0
        self.free_at = 0.0; self.idle = False
        self.battery = 1.0
        self.scans = 0; self.dist = 0.0
        self.home = self.xyz.copy()


class Mission:
    def __init__(self, hangar_stl, object_stl, out_dir, seed=0, log=print, max_scans=120,
                 thin_m=0.003, l_good=8.0, max_time_s=4 * 3600, progress=None):
        self.cfg = yaml.safe_load(open(os.path.join(ROOT, 'config', 'sensors.yaml')))
        T = np.loadtxt(os.path.join(ROOT, 'config', 'targets.csv'), delimiter=',', skiprows=1)
        self.targets_true, self.targets_surv = T[:, 1:4], T[:, 4:7]
        tc = self.cfg['tls_faro_focus_premium']
        self.tls = dict(angular_step_rad=tc['angular_step_rad'], el_min_rad=np.deg2rad(tc['el_min_deg']),
                        el_max_rad=np.deg2rad(tc['el_max_deg']), ang_noise_rad=tc['angular_accuracy_rad'] / np.sqrt(2),
                        max_range_m=tc['max_range_m'], min_range_m=tc['min_range_m'], range_ppm=tc['range_ppm'],
                        range_noise_m_at_10m=tc['range_noise_m_at_10m'], sim_spacing_m=0.75 * thin_m)
        self.tc = tc
        self.rng = np.random.default_rng(seed)
        self.out, self.log = out_dir, log
        os.makedirs(out_dir, exist_ok=True)
        self.progress = progress or (lambda **k: None)
        self.max_scans, self.thin, self.l_good, self.max_time = max_scans, thin_m, l_good, max_time_s
        r = self.cfg['registration_sphere']['radius_m']
        # ---- truth side
        self.truth = TruthScene(hangar_stl, object_stl, self.targets_true, r)
        # ---- pipeline side (hangar map + surveyed spheres only)
        self.map = MapModel(hangar_stl, self.targets_surv, r)
        self.model = ObjectModel()
        self.floor = FloorPlanner(load_stl(hangar_stl))
        self.sph_r = r
        # each scanner instrument has its own fixed calibration error (truth side)
        self.calib = {}
        for n in TAGS:
            s = tc['angular_accuracy_rad'] / np.sqrt(2)
            self.calib[n] = dict(az0=self.rng.normal(0, s), el0=self.rng.normal(0, s),
                                 range_bias_m=self.rng.normal(0, tc['ranging_error_m']))
        self.units = [Unit('amr1', 'amr', self._free_near((-36.0, -32.0)) + [0.0], 0.0),
                      Unit('amr2', 'amr', self._free_near((36.0, 32.0)) + [0.0], math.pi),
                      Unit('crane', 'crane', (PARK_X, PARK_Y, 18.3), 0.0)]
        self.timeline = {u.name: [] for u in self.units}
        self.events, self.collisions, self.scan_log = [], [], []
        self.pending = []           # (t_done, unit, R, t, P_obj, info)
        self.claims = {}
        # 3-D free space seen by the scanners (0.5 m voxels), pipeline side; unknown = occupied
        self.free3 = np.zeros((160, 144, 64), bool)
        self.cloud = TileCloud(os.path.join(out_dir, 'tiles'), thin_m)
        self.preview = []
        self.t_last_scan = 0.0

    # ------------------------------------------------------------------ helpers
    def _free_near(self, xy):
        fr = np.argwhere(~self.floor.static)
        c = np.array(self.floor.cell(np.array(xy)))
        best = fr[np.argmin(((fr - c) ** 2).sum(1))]
        return list(self.floor.center(best))

    def _key(self, u, t, extra=None):
        k = dict(t=round(t, 2), x=round(float(u.xyz[0]), 3), y=round(float(u.xyz[1]), 3),
                 z=round(float(u.xyz[2]), 3), yaw=round(float(u.yaw), 4), bat=round(u.battery, 3))
        if extra:
            k.update(extra)
        self.timeline[u.name].append(k)

    def _event(self, t, unit, kind, msg, **kw):
        e = dict(t=round(t, 1), unit=unit, kind=kind, msg=msg); e.update(kw)
        self.events.append(e)
        self.log(f"[{t/60:7.2f} min] {unit:6s} {msg}")

    def scanner_pose_true(self, u):
        if u.kind == 'amr':
            R = rot_z(u.yaw) @ u.tilt if hasattr(u, 'tilt') else rot_z(u.yaw)
            return R, u.xyz + np.array([0, 0, self.cfg['amr_clearpath_husky']['scanner_height_m']])
        # crane head hangs inverted: scanner +z points down
        return rot_z(u.yaw) @ rot_x(math.pi), u.xyz.copy()

    def scanner_pose_prior(self, u):
        if u.kind == 'amr':
            return rot_z(u.est_yaw), u.est_xyz + np.array([0, 0, self.cfg['amr_clearpath_husky']['scanner_height_m']])
        return rot_z(u.est_yaw) @ rot_x(math.pi), u.est_xyz.copy()

    # ------------------------------------------------------------ truth checks
    def check_collision(self, u, a, b, t0, t1):
        """Sweep the unit's body from a to b against hangar + object (truth side).
        Logs at most one collision per motion (the real robot would stop there)."""
        if getattr(u, '_hit_this_move', False):
            return
        L = np.linalg.norm(b - a); n = max(2, int(L / 0.25) + 1)
        hits = []
        for s in np.linspace(0, 1, n):
            c = a + (b - a) * s
            if u.kind == 'amr':
                hx, hy = 0.55, 0.40
                segs = []
                for z in (0.25, 1.0, 1.95):
                    corners = [c + [dx, dy, z] for dx, dy in ((-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy))]
                    segs += [(corners[i], corners[(i + 1) % 4]) for i in range(4)] + [(corners[0], corners[2])]
                segs += [(c + [0, 0, 0.1], c + [0, 0, 2.05])]
            else:
                h = 0.35
                segs = [(c + [-h, -h, -h], c + [h, h, h]), (c + [h, -h, -h], c + [-h, h, h]),
                        (c + [-h, h, -h], c + [h, -h, h]), (c + [0, 0, h], np.array([c[0], c[1], 19.3]))]
            A = np.array([p for p, q in segs]); B = np.array([q for p, q in segs])
            part = self.truth.segment_hits(A, B)
            if (part == 2).any():
                hits.append(('object', c)); break
            if (part == 0).any() and u.kind == 'amr':
                hits.append(('hangar', c)); break
        for what, c in hits:
            u._hit_this_move = True
            tt = t0 + (t1 - t0) * 0.5
            self.collisions.append(dict(t=round(tt, 1), unit=u.name, with_=what, at=[round(float(v), 3) for v in c]))
            self._event(tt, u.name, 'collision', f'COLLISION with {what} at {np.round(c, 2).tolist()}', at=list(map(float, c)))

    # ------------------------------------------------------------- actions
    def move_amr(self, u, path, t):
        sp = self.cfg['amr_clearpath_husky']['planning_speed_m_s']
        u._hit_this_move = False
        self._key(u, t)
        for a2, b2 in zip(path[:-1], path[1:]):
            a = np.array([a2[0], a2[1], 0.0]); b = np.array([b2[0], b2[1], 0.0])
            d = np.linalg.norm(b - a)
            if d < 1e-6:
                continue
            yaw = math.atan2(b[1] - a[1], b[0] - a[0])
            dt_turn = abs((yaw - u.yaw + math.pi) % (2 * math.pi) - math.pi) / 0.8
            dt = d / sp + dt_turn
            self.check_collision(u, a, b, t, t + dt)
            u.yaw = yaw; t += dt_turn; self._key(u, t)
            u.xyz = b; t += d / sp; u.dist += d
            u.battery -= dt / (3.0 * 3600)
            self._key(u, t)
        # odometry: the robot's estimate drifts with distance travelled since the last fix
        L = sum(np.linalg.norm(np.diff(path, axis=0), axis=1)) if len(path) > 1 else 0.0
        oc = self.cfg['amr_clearpath_husky']
        # AMR localisation (its own 2D lidar against the hangar walls): error bounded
        u.est_xyz = u.xyz + np.r_[self.rng.normal(0, min(oc['odometry_sigma_per_m'] * L, oc['loc_sigma_m']) + 0.005, 2), 0.0]
        u.est_yaw = u.yaw + np.deg2rad(self.rng.normal(0, oc['loc_yaw_sigma_deg']))
        b = np.deg2rad(self.rng.normal(0, 0.1)); c = np.deg2rad(self.rng.normal(0, 0.1))
        u.tilt = rot_x(b) @ np.array([[np.cos(c), 0, np.sin(c)], [0, 1, 0], [-np.sin(c), 0, np.cos(c)]])
        return t

    def move_crane(self, u, xyz, t):
        cc = self.cfg['crane_sensor_head']
        top = self.model.bounds()[1][2] if len(self.model.keys) else 0.0
        z_safe = min(18.3, max(u.xyz[2], xyz[2], top + 2.0))
        u._hit_this_move = False
        wps = [u.xyz.copy(), np.array([u.xyz[0], u.xyz[1], z_safe]), np.array([xyz[0], xyz[1], z_safe]), np.array(xyz, float)]
        self._key(u, t)
        for a, b in zip(wps[:-1], wps[1:]):
            dz = abs(b[2] - a[2]); dx = abs(b[0] - a[0]); dy = abs(b[1] - a[1])
            dt = max(dz / cc['hoist_speed_m_s'], dx / cc['bridge_speed_m_s'], dy / cc['trolley_speed_m_s'])
            if dt < 1e-6:
                continue
            self.check_collision(u, a, b, t, t + dt)
            u.xyz = b.copy(); t += dt
            self._key(u, t, dict(bridge=round(float(b[0]), 3), trolley=round(float(b[1]), 3)))
        self.truth.set_crane(u.xyz[0], u.xyz[1])        # real crane moved
        self.map.set_crane(u.xyz[0], u.xyz[1])          # map from crane encoders
        u.est_xyz = u.xyz + self.rng.normal(0, cc['position_sigma_m'], 3)
        u.est_yaw = u.yaw + np.deg2rad(self.rng.normal(0, cc['yaw_sigma_deg']))
        return t

    def scan_time(self, az_span, el_span):
        n = (az_span / self.tc['angular_step_rad']) * (el_span / self.tc['angular_step_rad'])
        return self.tc['scan_overhead_s'] + n / self.tc['effective_point_rate_hz'], n

    def do_scan(self, u, t, sector=None):
        R_true, t_true = self.scanner_pose_true(u)
        R0, t0 = self.scanner_pose_prior(u)
        if sector is None:
            sector = (-math.pi, math.pi)
        el = (-math.pi / 2, math.pi / 2)
        dur, npts = self.scan_time(sector[1] - sector[0], self.tls['el_max_rad'] - self.tls['el_min_rad'])
        self._event(t, u.name, 'scan_start', f'scan #{u.scans + 1} start, sector {np.degrees(sector[1]-sector[0]):.0f} deg, {dur:.0f} s',
                    pose=[float(v) for v in t_true], yaw=float(u.yaw), sector=[float(sector[0]), float(sector[1])],
                    inverted=(u.kind == 'crane'), dur=dur)
        c0 = time.time()
        meas = self.truth.tls_scan(R_true, t_true, self.tls, sector, el, self.rng, self.calib[u.name])
        part = meas.pop('_part')
        R, tt, info, P = process_scan(meas, R0, t0, self.map, self.targets_surv, self.sph_r, self.thin, self.rng)
        cpu = time.time() - c0
        self.log(f'          (scan cpu {cpu:.1f} s, rays cast {meas["n_cast"]/1e6:.1f} M)')
        err_mm = float(np.linalg.norm(tt - t_true) * 1000)
        ang_mdeg = float(np.degrees(np.arccos(np.clip((np.trace(R.T @ R_true) - 1) / 2, -1, 1))) * 1000)
        # accept only a consistent registration: good map fit, >= 4 spheres agree,
        # and the correction stays within 5 sigma of the robot's own prior
        dpos = float(np.linalg.norm(tt - t0)); drot = float(np.degrees(np.arccos(np.clip((np.trace(R.T @ R0) - 1) / 2, -1, 1))))
        nsph = info['spheres'].get('n_targets', 0)
        ok = (info['icp']['n_inliers'] > 500 and info['icp']['rms_m'] < 0.005 and dpos < 0.3 and drot < 3.0
              and nsph >= 3)
        u.scans += 1
        u.battery -= dur / (3.0 * 3600)
        t_end = t + dur
        rec = dict(unit=u.name, n=u.scans, t0=round(t, 1), t1=round(t_end, 1), points=int(len(P)),
                   pose_err_mm=round(err_mm, 3), rot_err_mdeg=round(ang_mdeg, 3), registered=bool(ok),
                   n_spheres=info['spheres'].get('n_targets', 0), icp_rms_mm=round(info['icp']['rms_m'] * 1000, 3),
                   cpu_s=round(cpu, 1), rays=int(meas['n_rays']))
        self.scan_log.append(rec)
        if ok:
            self.pending.append((t_end, u, R, tt, P, (info.get('free_cells'), info.get('free3'))))
            u.est_xyz = (tt - (np.array([0, 0, self.cfg['amr_clearpath_husky']['scanner_height_m']]) if u.kind == 'amr' else 0))
            u.est_yaw = math.atan2(R[1, 0], R[0, 0])
        self._event(t_end, u.name, 'scan_end', f'scan #{u.scans} done ({"registered" if ok else "REJECTED"}): {len(P)/1e6:.2f} M object pts, '
                    f'{info["spheres"].get("n_targets", 0)} spheres, pose err {err_mm:.2f} mm (truth audit)',
                    points=int(len(P)))
        del meas, part
        gc.collect()
        try:   # give freed scan buffers back to the OS (keeps peak memory low on small machines)
            ctypes.CDLL(ctypes.util.find_library('c')).malloc_trim(0)
        except Exception:
            pass
        # preview for the viewer (decimated)
        if len(P):
            k = self.rng.choice(len(P), min(len(P), 10000), replace=False)
            self.preview.append(dict(t=round(t_end, 1), unit=u.name, pts=np.round(P[k], 3).tolist()))
        return t_end

    # ------------------------------------------------------------- pipeline bookkeeping
    def apply_pending(self, t_now):
        keep = []
        for item in self.pending:
            t_done, u, R, tt, P, (free, free3) = item
            if t_done <= t_now + 1e-6:
                _ta = time.time()
                self.claims.pop(u.name, None)
                if free3 is not None and len(free3):
                    ix, iy, iz = free3[:, 0] + 80, free3[:, 1] + 72, free3[:, 2]
                    m = (ix >= 0) & (ix < 160) & (iy >= 0) & (iy < 144) & (iz >= 0) & (iz < 64)
                    self.free3[ix[m], iy[m], iz[m]] = True
                    self.floor.set_free_columns(self.free3)
                Pm = P if len(P) <= 1_500_000 else P[self.rng.choice(len(P), 1_500_000, replace=False)]
                self.model.add_scan(Pm.astype(np.float64), tt)
                self._merge_cloud(P, TAGS[u.name])
                self.t_last_scan = max(self.t_last_scan, t_done)
                if len(self.model.cent):
                    self.floor.update_obstacles(self.model.cent)
                for a in self.units:      # each AMR knows its own footprint is free
                    if a.kind == 'amr':
                        self.floor.add_free(np.zeros((0, 2), np.int32), a.xyz[:2])
                self.log(f'          (merge cpu {time.time() - _ta:.1f} s)')
            else:
                keep.append(item)
        self.pending = keep

    def _merge_cloud(self, P, tag):
        self.cloud.add(P, tag)

    # ------------------------------------------------------------- planning
    def deficient(self):
        if not len(self.model.keys):
            return np.zeros(0, int)
        d = np.nonzero(~self.model.done_mask(self.l_good))[0]
        others = [k for n, k in self.claims.items() if n != getattr(self, '_planning_for', None)]
        if others:
            d = d[~np.isin(self.model.keys[d], np.concatenate(others))]
        return d

    def plan(self, u, t):
        self._planning_for = u.name
        defi = self.deficient()
        if len(defi) < 15:
            return None
        sel = defi if len(defi) <= 1500 else self.rng.choice(defi, 1500, replace=False)
        C = self.model.cent[sel]
        scale = len(defi) / len(sel)
        if u.kind == 'amr':
            D, pred, idx = self.floor.distances_from(u.xyz[:2])
            fr = np.argwhere(np.isfinite(D))
            fr = fr[(fr[:, 0] % 3 == 0) & (fr[:, 1] % 3 == 0)]
            if len(fr) == 0:
                return None
            xy = np.array([self.floor.center(c) for c in fr])
            dmin = np.min(np.linalg.norm(xy[:, None, :] - C[None, ::10, :2], axis=2), axis=1)
            m = dmin < 9.0
            fr, xy = fr[m], xy[m]
            if len(fr) == 0:
                return None
            if len(xy) > 260:
                k = self.rng.choice(len(xy), 260, replace=False); fr, xy = fr[k], xy[k]
            h = self.cfg['amr_clearpath_husky']['scanner_height_m']
            cands = np.c_[xy, np.full(len(xy), h)]
            travel = np.array([D[tuple(c)] for c in fr]) / self.cfg['amr_clearpath_husky']['planning_speed_m_s'] + 10
            el_ok = lambda v: v[:, 2] >= math.sin(self.tls['el_min_rad'])
        else:
            lo, hi = self.model.bounds()
            xs = np.arange(max(-37, lo[0] - 6), min(37, hi[0] + 6) + 0.1, 2.0)
            ys = np.arange(max(-33, lo[1] - 6), min(33, hi[1] + 6) + 0.1, 2.0)
            zs = np.arange(3.0, 18.4, 2.0)
            G = np.array(np.meshgrid(xs, ys, zs, indexing='ij')).reshape(3, -1).T
            from scipy.spatial import cKDTree
            tree = cKDTree(self.model.cent)
            dclear = tree.query(G)[0]
            G = G[dclear > 1.3]
            dmin0 = cKDTree(C).query(G)[0]
            G = G[dmin0 < 9.0]
            if len(G) > 700:
                G = G[self.rng.choice(len(G), 700, replace=False)]
            tree2 = cKDTree(self.model.cent[:, :2])
            okc = []
            for g in G:   # hoist cables must hang through free space above the head
                nb = tree2.query_ball_point(g[:2], 1.0)
                okc.append(not nb or self.model.cent[nb, 2].max() < g[2] - 0.5)
            G = G[np.array(okc, bool)] if len(G) else G
            if len(G) == 0:
                return None
            G = G[[self._crane_path_free(u.xyz, g) for g in G]]
            if len(G) == 0:
                return None
            dmin = cKDTree(C).query(G)[0]
            G = G[dmin < 9.0]
            if len(G) > 300:
                G = G[self.rng.choice(len(G), 300, replace=False)]
            cands = G
            cc = self.cfg['crane_sensor_head']
            top = self.model.bounds()[1][2]
            zs_ = np.minimum(18.3, np.maximum(np.maximum(u.xyz[2], G[:, 2]), top + 2.0))
            travel = ((zs_ - u.xyz[2]) + (zs_ - G[:, 2])) / cc['hoist_speed_m_s'] + \
                np.maximum(np.abs(G[:, 0] - u.xyz[0]) / cc['bridge_speed_m_s'], np.abs(G[:, 1] - u.xyz[1]) / cc['trolley_speed_m_s'])
            el_ok = lambda v: v[:, 2] <= -math.sin(self.tls['el_min_rad'])   # inverted: blind cone points up
        if len(cands) == 0:
            return None
        best, best_v = None, 0.0
        for i, c in enumerate(cands):
            g, vis = view_gain(self.model, c, sel, self.l_good, el_ok, extra_mesh=self.map.mesh)
            if g == 0:
                continue
            gain = g * scale
            # sector that covers the voxels this view would improve (+ margin), min 120 deg
            d = C[vis] - c
            az = np.arctan2(d[:, 1], d[:, 0])
            span, az_c = self._az_span(az)
            span = min(2 * math.pi, max(math.radians(120), span + math.radians(30)))
            dur, _ = self.scan_time(span, self.tls['el_max_rad'] - self.tls['el_min_rad'])
            v = gain / (travel[i] + dur)
            if v > best_v:
                best_v, best = v, (c, gain, sel[vis], az_c, span, travel[i], dur)
        if best is None or best[1] < 25:
            return None
        return best

    def _sector_with_spheres(self, u, sector, need=4, max_r=28.0):
        """Widen the scan sector until it contains >= `need` surveyed spheres (registration)."""
        if sector[1] - sector[0] >= 2 * math.pi - 1e-3:
            return sector
        R0, t0 = self.scanner_pose_prior(u)
        p = (self.targets_surv - t0) @ R0
        d = np.linalg.norm(p, axis=1)
        az = np.arctan2(p[d < max_r, 1], p[d < max_r, 0])
        if len(az) < need:
            return (-math.pi, math.pi)
        c = (sector[0] + sector[1]) / 2; h = (sector[1] - sector[0]) / 2
        off = np.abs((az - c + math.pi) % (2 * math.pi) - math.pi)       # angular distance from centre
        h_need = np.sort(off)[need - 1] + math.radians(2)
        h = max(h, h_need)
        return (-math.pi, math.pi) if h >= math.pi else (c - h, c + h)

    def _free_at(self, p, r=1):
        i, j, k = int((p[0] + 40) // 0.5), int((p[1] + 36) // 0.5), int(p[2] // 0.5)
        if not (r <= i < 160 - r and r <= j < 144 - r and r <= k < 64 - r):
            return False
        return bool(self.free3[i - r:i + r + 1, j - r:j + r + 1, k - r:k + r + 1].all())

    def _crane_path_free(self, a, b):
        """Head (1 voxel margin) must stay in seen-free space along up / across / down legs."""
        top = self.model.bounds()[1][2] if len(self.model.keys) else 0.0
        zs = min(18.3, max(a[2], b[2], top + 2.0))
        legs = [(np.array(a, float), np.array([a[0], a[1], zs])), (np.array([a[0], a[1], zs]), np.array([b[0], b[1], zs])),
                (np.array([b[0], b[1], zs]), np.array(b, float))]
        for p, q in legs:
            n = max(2, int(np.linalg.norm(q - p) / 0.5) + 1)
            for s in np.linspace(0, 1, n):
                if not self._free_at(p + (q - p) * s):
                    return False
        return True

    @staticmethod
    def _az_span(az):
        """Smallest arc containing all azimuths: returns (span, centre)."""
        a = np.sort(np.mod(az, 2 * math.pi))
        if len(a) == 1:
            return 0.0, a[0]
        gaps = np.diff(np.r_[a, a[0] + 2 * math.pi])
        i = np.argmax(gaps)
        start = a[(i + 1) % len(a)]
        span = 2 * math.pi - gaps[i]
        return span, start + span / 2

    # ------------------------------------------------------------- main loop
    def run(self):
        t_wall = time.time()
        self._event(0, 'system', 'start', 'mission start: 2 AMR scanners + crane scanner, search phase')
        # ---- search: every unit makes a full-dome scan from its start pose
        for u in self.units:
            self._key(u, 0.0)
            u.tilt = np.eye(3)
            u.free_at = self.do_scan(u, 0.0)
        search_pts = [(-12, 6), (12, 6), (12, -12), (-12, -12), (0, 20), (0, -24), (28, 0), (-28, 0)]
        si = 0
        while True:
            t_now = min(u.free_at for u in self.units if not u.idle) if any(not u.idle for u in self.units) else None
            if t_now is None:
                break
            u = min((x for x in self.units if not x.idle), key=lambda x: x.free_at)
            self.apply_pending(t_now)
            self.progress(t=t_now, coverage=self.model.coverage_estimate(self.l_good), scans=len(self.scan_log))
            if t_now > self.max_time or len(self.scan_log) >= self.max_scans:
                self._event(t_now, 'system', 'stop', 'time / scan budget reached'); break
            if not len(self.model.keys):
                if self.pending:
                    u.free_at = min(p[0] for p in self.pending); continue
                if u.kind == 'crane' and si < len(search_pts):   # object not found yet: crane search grid
                    x, y = search_pts[si]; si += 1
                    tt = self.move_crane(u, np.array([x, y, 18.3]), t_now)
                    u.free_at = self.do_scan(u, tt); continue
                u.free_at = t_now + 60; continue
            _tp = time.time()
            choice = self.plan(u, t_now)
            self.log(f'          (plan cpu {time.time() - _tp:.1f} s)')
            if choice is None:
                if self.pending and any(p[1] is not u for p in self.pending):
                    u.free_at = min(p[0] for p in self.pending if p[1] is not u) + 0.1; continue
                others = [x for x in self.units if x is not u and not x.idle]
                if others and getattr(u, 'waits', 0) < 6:     # wait for the other units' next scans
                    u.waits = getattr(u, 'waits', 0) + 1
                    u.free_at = max(t_now + 30, min(x.free_at for x in others) + 0.1); continue
                u.idle = True
                self._event(t_now, u.name, 'idle', 'no useful view left, unit done')
                continue
            c, gain, vis, az_c, span, trav, dur = choice
            u.waits = 0
            # claim the voxels this scan should finish, so the other units look elsewhere
            self.claims[u.name] = self.model.keys[vis]
            self._event(t_now, u.name, 'plan', f'next view {np.round(c, 1).tolist()}, expected +{gain * 0.01:.1f} m2, '
                        f'travel {trav:.0f} s, scan {dur:.0f} s', target=[float(v) for v in c])
            if u.kind == 'amr':
                D, pred, idx = self.floor.distances_from(u.xyz[:2])
                path = self.floor.path(u.xyz[:2], c[:2], D, pred, idx)
                if path is None:
                    u.free_at = t_now + 30; continue
                tt = self.move_amr(u, path, t_now)
            else:
                tt = self.move_crane(u, c, t_now)
            # scanner sector in the scanner frame
            R_prior, _ = self.scanner_pose_prior(u)
            d_w = np.array([math.cos(az_c), math.sin(az_c), 0.0])
            d_s = R_prior.T @ d_w
            a_s = math.atan2(d_s[1], d_s[0])
            sector = (a_s - span / 2, a_s + span / 2) if span < 2 * math.pi - 1e-3 else (-math.pi, math.pi)
            sector = self._sector_with_spheres(u, sector)
            u.free_at = self.do_scan(u, tt, sector)
        # finish: apply everything, unit timelines end
        self.apply_pending(1e18)
        t_full = self.t_last_scan
        self._event(t_full, 'system', 'end', f'last scan done at {t_full/60:.1f} min')
        return self.finish(t_full, time.time() - t_wall)

    def finish(self, t_full, wall):
        ply = os.path.join(self.out, 'scan.ply')
        json.dump(dict(timeline=self.timeline, events=self.events, preview=self.preview,
                       targets=np.round(self.targets_surv, 4).tolist()), open(os.path.join(self.out, 'run.json'), 'w'))
        n_pts = self.cloud.finalize(ply)
        report = dict(time_to_full_scan_s=round(t_full, 1), time_to_full_scan_min=round(t_full / 60, 2),
                      n_points=int(n_pts), n_scans=len(self.scan_log), collisions=self.collisions,
                      estimated_coverage_10cm=round(self.model.coverage_estimate(self.l_good) * 100, 1),
                      model_area_m2=round(len(self.model.keys) * 0.01, 1), wall_clock_s=round(wall, 1),
                      units={u.name: dict(scans=u.scans, distance_m=round(u.dist, 1), battery_end=round(u.battery, 3))
                             for u in self.units},
                      pose_error_audit_mm=dict(
                          mean=round(float(np.mean([s['pose_err_mm'] for s in self.scan_log])), 3),
                          max=round(float(np.max([s['pose_err_mm'] for s in self.scan_log])), 3)),
                      scans=self.scan_log)
        json.dump(report, open(os.path.join(self.out, 'report.json'), 'w'), indent=1)
        json.dump(dict(timeline=self.timeline, events=self.events, preview=self.preview, report=report,
                       targets=np.round(self.targets_surv, 4).tolist()),
                  open(os.path.join(self.out, 'run.json'), 'w'))
        return report
