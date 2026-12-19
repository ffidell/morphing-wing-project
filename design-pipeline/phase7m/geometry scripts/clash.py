import parts, geo, itertools, sys
from shapely.geometry import Point
F = parts.fixed_parts()
IGN = {('TPU-U', 'COV-U'), ('TPU-L', 'COV-L'), ('RUB', 'ROD'), ('TPU-U', 'TAIL'), ('TPU-L', 'TAIL'), ('RUB', 'TAIL'),
       ('ROD', 'TAIL'), ('PIN', 'HEAD'), ('PIN', 'NUT'), ('PIN', 'SPACER'), ('L4', 'TAIL'), ('TPU-U', 'RUB'), ('TPU-L', 'RUB'),
       ('SEG-B', 'SPAR-TUBE'), ('L12', 'PIN'), ('L12', 'CHEEK'), ('SEG-A', 'SEG-B'), ('SEG-B', 'SPAR-R'), ('COV-U', 'SPAR-R'), ('COV-L', 'SPAR-R'),
       ('BAR', 'LUGA'), ('L12', 'BAR'), ('COV-U', 'RIB'), ('COV-L', 'RIB'), ('SEG-B', 'COV-U'), ('SEG-B', 'COV-L')}
def key(p): return 'TAIL' if p.startswith('TAIL') else 'RIB' if p.startswith('RIB') else p
def ign(a, b):
    a, b = key(a), key(b)
    return (a, b) in IGN or (b, a) in IGN
total = 0
for deg in range(-2, 31):
    B = F + parts.moving_parts(deg)
    hits = []
    for a, b in itertools.combinations(B, 2):
        if ign(a['part'], b['part']): continue
        zo = min(a['z'][1], b['z'][1]) - max(a['z'][0], b['z'][0])
        if zo <= 0.05: continue
        ar = a['poly'].intersection(b['poly']).area
        if ar > 0.05:
            # pins in their own holes are fine (hole d = pin d)
            if 'PIN' in (a['part'], b['part']) and ar < 0.5: continue
            hits.append((round(ar, 2), round(zo, 2), a['name'], b['name']))
    print(deg, len(hits))
    total += len(hits)
    for h in sorted(hits, reverse=True)[:25]: print('   ', h)
print('clashes, all angles:', total)
sys.exit(1 if total else 0)
