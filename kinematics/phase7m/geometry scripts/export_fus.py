import json, zlib, base64, math, parts, geo
import numpy as np
STYLE = {'AL3': 'alu', 'AL10': 'alu', 'PLA': 'pla', 'TPU': 'tpu', 'RUB': 'rubber', 'STD': 'steel', 'BUY': 'dark'}
LINKSTYLE = {'AB': 'AB', 'L3': 'L3', 'L4': 'L4', 'CD': 'CD', 'LUGA': 'AB', 'BAR': 'bar', 'TPU-U': 'tpu', 'TPU-L': 'tpu', 'RUB': 'rubber'}
def circ(ring):
    a = np.asarray(ring.coords)[:-1]
    c = a.mean(0); r = np.hypot(*(a - c).T)
    if len(a) >= 12 and r.std() < 0.02 * max(r.mean(), 1): return [round(c[0], 3), round(c[1], 3), round(r.mean(), 3)]
    return None
def ring_pts(ring, tol=0.01):
    from shapely.geometry import LinearRing
    r = LinearRing(ring.coords).simplify(tol)
    return [[round(x, 3), round(y, 3)] for x, y in list(r.coords)[:-1]]
def body(b, comp_prefix=''):
    P = b['poly']
    if P.geom_type == 'MultiPolygon': P = parts.biggest(P)
    d = dict(c=comp_prefix + b['comp'], n=b['name'], s=LINKSTYLE.get(b['part'], STYLE[b['kind']]), z=[round(b['z'][0], 3), round(b['z'][1], 3)], p=b['part'])
    oc = circ(P.exterior)
    if oc: d['oc'] = oc
    else: d['o'] = ring_pts(P.exterior)
    H = []
    for i in P.interiors:
        cc = circ(i)
        H.append({'c': cc} if cc else {'p': ring_pts(i)})
    if H: d['h'] = H
    return d
if __name__ == '__main__':
    out = [body(b) for b in parts.fixed_parts()] + [body(b, 'Pose +00/') for b in parts.moving_parts(0)]
    mv30 = [b for b in parts.moving_parts(30) if b['part'] not in ('HEAD', 'NUT', 'SPACER', 'PIN')]
    out += [body(b, 'Pose +30/') for b in mv30]
    js = json.dumps(out, separators=(',', ':'))
    z = base64.b64encode(zlib.compress(js.encode(), 9)).decode()
    open('fus_data.json', 'w').write(js); open('fus_b64.txt', 'w').write(z)
    print(len(out), 'bodies', len(js), 'json', len(z), 'b64')
    import hashlib; print(hashlib.sha256(z.encode()).hexdigest()[:12])
