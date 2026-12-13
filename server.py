"""Web front end for the Hangar Scan simulation (stdlib only).

  GET  /                      viewer + upload page
  POST /api/run?mode=live|background   body = object STL bytes  -> {"job": id}
  GET  /api/job/<id>          status (progress, events so far, sim time)
  GET  /api/job/<id>/run.json timeline for the 3D viewer (partial while running)
  GET  /api/job/<id>/scan.ply stitched point cloud (PLY)
  GET  /api/job/<id>/report   run report (HTML) ; /report.json
  GET  /assets/hangar.stl     the challenge hangar
"""
import json, os, sys, threading, queue, time, uuid, traceback, html
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler
from urllib.parse import urlparse, parse_qs

ROOT = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, ROOT)
HANGAR = os.path.join(ROOT, 'assets', 'hangar.stl')
JOBS_DIR = os.environ.get('JOBS_DIR', os.path.join(ROOT, 'jobs'))
os.makedirs(JOBS_DIR, exist_ok=True)
MAX_STL = 200 * 1024 * 1024

jobs = {}
q = queue.Queue()


def worker():
    from sim.executor import Mission
    while True:
        jid = q.get()
        J = jobs[jid]
        J['state'] = 'running'; J['started'] = time.time()
        d = os.path.join(JOBS_DIR, jid)
        try:
            def log(msg):
                J['log'].append(msg); J['log'] = J['log'][-400:]

            def progress(**k):
                J['progress'] = k

            m = Mission(HANGAR, os.path.join(d, 'object.stl'), d, seed=int(J.get('seed', 0)), log=log,
                        progress=progress, thin_m=float(os.environ.get('THIN_M', '0.005')))
            J['mission'] = m
            rep = m.run()
            J['mission'] = None
            if os.environ.get('AUDIT', '1') == '1':
                # Truth-side audit AFTER the run (like the judges' scoring). Never fed back to the pipeline.
                J['log'].append('running truth-side coverage audit ...')
                from tools.score import score
                rep['audit_truth'] = score(os.path.join(d, 'object.stl'), os.path.join(d, 'scan.ply'), 0.03)
                json.dump(rep, open(os.path.join(d, 'report.json'), 'w'), indent=1)
            J['report'] = {k: v for k, v in rep.items() if k != 'scans'}
            J['state'] = 'done'
        except Exception as e:
            J['state'] = 'error'; J['error'] = repr(e); J['log'].append(traceback.format_exc())
        finally:
            J['mission'] = None
            J['finished'] = time.time()


threading.Thread(target=worker, daemon=True).start()


def live_run_json(J):
    """Partial timeline while the mission runs (live mode)."""
    m = J.get('mission')
    if m is None:
        return None
    return dict(timeline=m.timeline, events=m.events, preview=m.preview[-60:], report=None, partial=True,
                targets=m.targets_surv.round(4).tolist(),
                sim_time=max((u.free_at for u in m.units), default=0))


class H(BaseHTTPRequestHandler):
    def _send(self, code, body, ctype='application/json', extra=None):
        if isinstance(body, (dict, list)):
            body = json.dumps(body).encode()
        elif isinstance(body, str):
            body = body.encode()
        self.send_response(code)
        self.send_header('Content-Type', ctype); self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        for k, v in (extra or {}).items():
            self.send_header(k, v)
        self.end_headers(); self.wfile.write(body)

    def _file(self, path, ctype, name=None):
        if not os.path.exists(path):
            return self._send(404, {'error': 'not found'})
        size = os.path.getsize(path)
        self.send_response(200)
        self.send_header('Content-Type', ctype); self.send_header('Content-Length', str(size))
        if name:
            self.send_header('Content-Disposition', f'attachment; filename="{name}"')
        self.end_headers()
        with open(path, 'rb') as f:
            while True:
                b = f.read(1 << 20)
                if not b:
                    break
                self.wfile.write(b)

    def log_message(self, *a):
        pass

    def do_GET(self):
        u = urlparse(self.path); p = u.path
        if p in ('/', '/index.html'):
            return self._file(os.path.join(ROOT, 'web', 'index.html'), 'text/html; charset=utf-8')
        if p.startswith('/web/'):
            f = os.path.normpath(os.path.join(ROOT, p.lstrip('/')))
            if f.startswith(os.path.join(ROOT, 'web')):
                ct = 'application/javascript' if f.endswith('.js') else 'text/xml' if f.endswith('.urdf') else 'text/plain'
                return self._file(f, ct)
        if p in ('/assets/hangar.stl', '/assets/sample_object.stl'):
            return self._file(os.path.join(ROOT, p.lstrip('/')), 'application/octet-stream')
        if p.startswith('/urdf/'):
            f = os.path.normpath(os.path.join(ROOT, p.lstrip('/')))
            if f.startswith(os.path.join(ROOT, 'urdf')):
                return self._file(f, 'text/xml')
        if p == '/api/sample':      # precomputed 787 run shipped with the app (if present)
            return self._file(os.path.join(ROOT, 'assets', 'sample_run.json'), 'application/json')
        if p.startswith('/api/job/'):
            parts = p.split('/')
            jid = parts[3]
            J = jobs.get(jid)
            d = os.path.join(JOBS_DIR, jid)
            if J is None and not os.path.isdir(d):
                return self._send(404, {'error': 'unknown job'})
            sub = parts[4] if len(parts) > 4 else ''
            if sub == '':
                st = {k: v for k, v in (J or {}).items() if k not in ('mission',)}
                st['queue_position'] = list(q.queue).index(jid) + 1 if jid in list(q.queue) else 0
                return self._send(200, st or {'state': 'done'})
            if sub == 'run.json':
                if J and J['state'] == 'running':
                    lj = live_run_json(J)
                    if lj:
                        return self._send(200, lj)
                return self._file(os.path.join(d, 'run.json'), 'application/json')
            if sub == 'scan.ply':
                return self._file(os.path.join(d, 'scan.ply'), 'application/octet-stream', f'scan_{jid}.ply')
            if sub == 'object.stl':
                return self._file(os.path.join(d, 'object.stl'), 'application/octet-stream')
            if sub == 'report.json':
                return self._file(os.path.join(d, 'report.json'), 'application/json', f'report_{jid}.json')
            if sub == 'report':
                return self._send(200, report_html(jid, d), 'text/html; charset=utf-8')
        return self._send(404, {'error': 'not found'})

    def do_POST(self):
        u = urlparse(self.path)
        if u.path == '/api/run':
            n = int(self.headers.get('Content-Length', 0))
            if n <= 84 or n > MAX_STL:
                return self._send(400, {'error': 'send an STL file (binary or ASCII) as the request body'})
            data = self.rfile.read(n)
            qs = parse_qs(u.query)
            jid = uuid.uuid4().hex[:10]
            d = os.path.join(JOBS_DIR, jid); os.makedirs(d)
            open(os.path.join(d, 'object.stl'), 'wb').write(data)
            jobs[jid] = dict(id=jid, state='queued', mode=qs.get('mode', ['live'])[0], log=[], progress={},
                             created=time.time(), name=qs.get('name', ['object.stl'])[0][:80])
            q.put(jid)
            return self._send(200, {'job': jid})
        return self._send(404, {'error': 'not found'})


def report_html(jid, d):
    try:
        r = json.load(open(os.path.join(d, 'report.json')))
    except Exception:
        return '<p>Report not ready yet.</p>'
    rows = ''.join(f"<tr><td>{s['unit']}</td><td>{s['n']}</td><td>{s['t0']/60:.1f}</td><td>{s['t1']/60:.1f}</td>"
                   f"<td>{s['points']:,}</td><td>{s['n_spheres']}</td><td>{s['icp_rms_mm']}</td>"
                   f"<td>{'yes' if s['registered'] else 'rejected'}</td><td>{s['pose_err_mm']}</td></tr>" for s in r['scans'])
    col = ''.join(f"<li>{html.escape(str(c))}</li>" for c in r['collisions']) or '<li>none</li>'
    return f"""<!doctype html><meta charset=utf-8><title>Run report {jid}</title>
<style>body{{font:14px system-ui;background:#111;color:#ddd;max-width:1000px;margin:auto;padding:20px}}td,th{{padding:4px 8px;border-bottom:1px solid #333}}a{{color:#f5c518}}</style>
<h1>Hangar scan run report</h1><p>Job <b>{jid}</b></p>
<ul><li>Time to full scan (simulated): <b>{r['time_to_full_scan_min']} min</b></li>
<li>Scans: {r['n_scans']} &nbsp; Points in PLY: {r['n_points']:,}</li>
<li>Planner estimate of surface done (10 cm voxels): {r['estimated_coverage_10cm']} %</li>
{('<li>Truth-side audit after the run (judges rule): <b>' + format(r['audit_truth']['cov_3mm'], '.1f') + ' % within 3 mm</b>, ' + format(r['audit_truth']['cov_100mm'], '.1f') + ' % within 100 mm</li>') if 'audit_truth' in r else ''}
<li>Pose error vs. simulator truth (audit only): mean {r['pose_error_audit_mm']['mean']} mm, max {r['pose_error_audit_mm']['max']} mm</li>
<li>Collisions:<ul>{col}</ul></li></ul>
<p><a href="/api/job/{jid}/scan.ply">Download stitched point cloud (PLY)</a> · <a href="/api/job/{jid}/report.json">report.json</a> · <a href="/?job={jid}">open 3D playback</a></p>
<h2>Scans</h2><table><tr><th>unit</th><th>#</th><th>start min</th><th>end min</th><th>object pts</th><th>spheres</th><th>map fit rms mm</th><th>registered</th><th>pose err mm (audit)</th></tr>{rows}</table>"""


if __name__ == '__main__':
    port = int(os.environ.get('PORT', 7860))
    print(f'serving on :{port}')
    ThreadingHTTPServer(('0.0.0.0', port), H).serve_forever()
