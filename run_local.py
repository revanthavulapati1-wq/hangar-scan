"""Run the full simulation locally:  python run_local.py HANGAR.stl OBJECT.stl OUT_DIR"""
import sys, json, faulthandler
faulthandler.enable()
from sim.executor import Mission
if __name__ == '__main__':
    m = Mission(sys.argv[1], sys.argv[2], sys.argv[3] if len(sys.argv) > 3 else 'out',
                max_scans=int(sys.argv[4]) if len(sys.argv) > 4 else 120,
                thin_m=float(sys.argv[5]) if len(sys.argv) > 5 else 0.003)
    r = m.run()
    print(json.dumps({k: v for k, v in r.items() if k != 'scans'}, indent=1))
