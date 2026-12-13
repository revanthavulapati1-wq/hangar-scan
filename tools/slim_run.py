"""Make a small copy of run.json for the website sample (fewer preview points)."""
import json, sys, numpy as np
r = json.load(open(sys.argv[1])); rng = np.random.default_rng(0)
for p in r['preview']:
    pts = p['pts']
    if len(pts) > int(sys.argv[3]):
        idx = rng.choice(len(pts), int(sys.argv[3]), replace=False); p['pts'] = [pts[i] for i in sorted(idx)]
if len(sys.argv) > 4:
    r['report'] = json.load(open(sys.argv[4]))
    r['report'].pop('scans', None)
json.dump(r, open(sys.argv[2], 'w'), separators=(',', ':'))
