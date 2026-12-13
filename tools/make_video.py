"""Render a demo video of a run (top view + side view) from run.json.
usage: python tools/make_video.py out_dir/run.json object.stl demo.mp4 [seconds]"""
import json, sys, os, subprocess, numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from sim.common.stlio import load_stl
from sim.common.geometry import sample_surface

COL = {'amr1': '#3fa7ff', 'amr2': '#ff6ad5', 'crane': '#57e39b'}


def interp(keys, t):
    ts = np.array([k['t'] for k in keys])
    i = np.searchsorted(ts, t)
    if i <= 0: k = keys[0]; return k['x'], k['y'], k['z']
    if i >= len(keys): k = keys[-1]; return k['x'], k['y'], k['z']
    a, b = keys[i - 1], keys[i]; f = (t - a['t']) / max(1e-6, b['t'] - a['t'])
    return a['x'] + (b['x'] - a['x']) * f, a['y'] + (b['y'] - a['y']) * f, a['z'] + (b['z'] - a['z']) * f


def main(run_json, stl, out, seconds=40, fps=20):
    R = json.load(open(run_json))
    for k in R['timeline']: R['timeline'][k].sort(key=lambda e: e['t'])
    obj = sample_surface(load_stl(stl), 0.25, 1)
    T = max(e['t'] for e in R['events'])
    frames = int(seconds * fps)
    tmp = '/tmp/vid_frames'; os.makedirs(tmp, exist_ok=True)
    pv = [(p['t'], p['unit'], np.array(p['pts'])[::3]) for p in R['preview']]
    scans = [e for e in R['events'] if e['kind'] == 'scan_start']
    rep = R.get('report') or {}
    for fi in range(frames):
        t = T * fi / (frames - 1)
        fig = plt.figure(figsize=(12.8, 7.2), dpi=100, facecolor='#0e0f12')
        ax = fig.add_axes([0.02, 0.08, 0.6, 0.84]); ax2 = fig.add_axes([0.65, 0.45, 0.33, 0.47])
        for a in (ax, ax2):
            a.set_facecolor('#0e0f12'); a.tick_params(colors='#777'); [s.set_color('#333') for s in a.spines.values()]
        ax.plot([-40, 40, 40, -40, -40], [-36, -36, 36, 36, -36], color='#666', lw=1)
        ax.plot([-38.5, 38.5, 38.5, -38.5, -38.5], [-34.5, -34.5, 34.5, 34.5, -34.5], color='#444', lw=0.6, ls='--')
        ax.scatter(obj[:, 0], obj[:, 1], s=0.2, c='#ff8a2a', alpha=0.25)
        ax2.scatter(obj[:, 0], obj[:, 2], s=0.2, c='#ff8a2a', alpha=0.25)
        for tt, u, P in pv:
            if tt <= t:
                ax.scatter(P[:, 0], P[:, 1], s=0.15, c=COL[u], alpha=0.5)
                ax2.scatter(P[:, 0], P[:, 2], s=0.15, c=COL[u], alpha=0.5)
        for u, keys in R['timeline'].items():
            past = [k for k in keys if k['t'] <= t]
            if past:
                xs = [k['x'] for k in past] + [interp(keys, t)[0]]; ys = [k['y'] for k in past] + [interp(keys, t)[1]]
                ax.plot(xs, ys, color=COL[u], lw=1)
            x, y, z = interp(keys, t)
            ax.scatter([x], [y], s=60, c=COL[u], edgecolors='white', zorder=5)
            ax2.scatter([x], [z if u == 'crane' else 1.8], s=40, c=COL[u], edgecolors='white', zorder=5)
            if u == 'crane':
                ax.plot([x, x], [-36, 36], color='#d9a400', lw=2, alpha=0.6)
                ax2.plot([x, x], [z, 20], color='#ddd', lw=0.8)
        for e in scans:
            if e['t'] <= t <= e['t'] + e['dur']:
                yaw = e['yaw']; a0, a1 = e['sector']
                th = np.linspace(a0, a1, 40) + yaw if not e['inverted'] else -np.linspace(a0, a1, 40) + yaw
                px, py = e['pose'][0], e['pose'][1]
                ax.fill(np.r_[px, px + 6 * np.cos(th)], np.r_[py, py + 6 * np.sin(th)], color=COL[e['unit']], alpha=0.18)
        for e in R['events']:
            if e['kind'] == 'collision' and e['t'] <= t:
                ax.scatter([e['at'][0]], [e['at'][1]], s=200, facecolors='none', edgecolors='red', lw=2)
        ax.set_xlim(-42, 42); ax.set_ylim(-38, 38); ax.set_aspect('equal')
        ax2.set_xlim(-42, 42); ax2.set_ylim(0, 24); ax2.set_aspect('equal')
        ax.set_title('Top view – paths, scanner fields of view, registered points', color='#ddd', fontsize=10)
        ax2.set_title('Side view (x–z)', color='#ddd', fontsize=10)
        h, m, s = int(t // 3600), int(t // 60) % 60, int(t) % 60
        done = sum(1 for e in R['events'] if e['kind'] == 'scan_end' and e['t'] <= t)
        txt = (f"sim time {h:02d}:{m:02d}:{s:02d}\nscans done {done}\n\n"
               "● AMR 1 – Husky A300 + FARO Focus Premium\n● AMR 2 – Husky A300 + FARO Focus Premium\n● Crane – FARO Focus Premium (inverted)\n")
        if rep and t >= T * 0.999:
            txt += f"\nTime to full scan: {rep['time_to_full_scan_min']} min\nPoints: {rep['n_points']:,}\nCollisions: {len(rep['collisions'])}"
        fig.text(0.66, 0.38, txt, color='#ddd', fontsize=10, va='top', family='monospace')
        fig.text(0.02, 0.96, 'Hangar Scan Challenge – autonomous scan of an unknown object', color='#f5c518', fontsize=13, weight='bold')
        fig.savefig(f'{tmp}/f{fi:05d}.png', facecolor=fig.get_facecolor()); plt.close(fig)
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-framerate', str(fps), '-i', f'{tmp}/f%05d.png', '-c:v', 'libx264',
                    '-preset', 'veryfast', '-pix_fmt', 'yuv420p', out], check=True)
    print(out)


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2], sys.argv[3], float(sys.argv[4]) if len(sys.argv) > 4 else 40)
