"""Writes fus_data.json for the Fusion loader (BuildSmallModel312): fixed parts once + every pose in POSES.
Each body carries its part type 'p', so the loader can leave fasteners out (PIN, HEAD, NUT, SPACER).
Run from anywhere:  python export_fus_all.py      (needs numpy, shapely)"""
import json, os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import parts
from export_fus import body          # same body encoding as Lucas's export_fus.py
POSES = [-2, 0, 10, 20, 30]           # flap angles in degrees (any whole number -2..30)
out = [body(b) for b in parts.fixed_parts()]
for d in POSES:
    out += [body(b, 'Pose %+03d/' % d) for b in parts.moving_parts(d)]
meta = {'model': '1:5.5 wind-tunnel model (phase7m)', 'units': 'mm', 'poses': POSES,
        'fastener_parts': ['PIN', 'HEAD', 'NUT', 'SPACER']}
path = os.path.join(HERE, 'fus_data.json')
json.dump({'meta': meta, 'bodies': out}, open(path, 'w'), separators=(',', ':'))
print(len(out), 'bodies ->', path)
