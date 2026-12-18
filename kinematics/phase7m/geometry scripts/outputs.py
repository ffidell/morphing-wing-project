import os, math, numpy as np, trimesh, ezdxf
from shapely.geometry import Polygon, box, Point, MultiPolygon
from shapely import affinity
from shapely.ops import unary_union
import geo, parts, hw
G = geo; C = G.model()
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out')   # was a hardcoded Linux path
for d in ('dxf', 'stl'): os.makedirs(os.path.join(OUT, d), exist_ok=True)
foil, inner = C['foil'], C['inner']
J0 = G.joints(0.0)
# ------------------------------------------------------------------ flat aluminium parts (part frame)
def orient(P, a, b):
    """rotate so a->b is +x, then move bbox min to the origin. returns poly and transform fn."""
    ang = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
    R = affinity.rotate(P, -ang, origin=a, use_radians=False)
    x0, y0 = R.bounds[0], R.bounds[1]
    T = affinity.translate(R, -x0, -y0)
    def f(p):
        q = affinity.translate(affinity.rotate(Point(p), -ang, origin=a), -x0, -y0)
        return (q.x, q.y)
    return T, f
AL = {}
def add_al(key, P, pins, qty, note, thick=3.0, mat='EN AW-6082-T6'):
    AL[key] = dict(poly=P, pins=pins, qty=qty, note=note, t=thick, mat=mat)
Jm = J0
for nm, (a, b), pinlist in (('AB', ('A', 'B'), ['A', 'B']), ('L3', ('O', 'P'), ['O', 'B', 'P']), ('CD', ('C', 'D'), ['C', 'D'])):
    P, f = orient(G.link_poly(nm, Jm), Jm[a], Jm[b])
    add_al(nm, P, {k: f(Jm[k]) for k in pinlist}, 2, 'pivot holes 4 H9 (waterjet 3.6, ream)')
L4 = G.link_poly('L4', Jm)
P, f = orient(L4, Jm['P'], Jm['D'])
tabh = [tuple(G.to_global(Jm, [h])[0]) for h in C['TABholes']]
add_al('L4', P, {'P': f(Jm['P']), 'D': f(Jm['D']), 'tail1': f(tabh[0]), 'tail2': f(tabh[1])}, 2, 'P, D: 4 H9 (ream); tail holes 3.2')
la = G.luga_poly(Jm); P, f = orient(la, (la.bounds[0], Jm['A'][1]), Jm['A'])
add_al('LUGA', P, {'A': f(Jm['A'])}, 2, 'A: 4 H9; 2x 3.2 csk 90 deg x 6.3 (M3 ISO 10642), csk on opposite sides for mech 1 / mech 2')
for i, rt in ((0, 'RIB-E'), (1, 'RIB-O'), (2, 'RIB-CS'), (3, 'RIB-OS'), (4, 'RIB-C')):
    rp = parts.rib_poly(i); x0, y0 = rp.bounds[:2]
    add_al(rt, affinity.translate(rp, -x0, -y0), {nm: (c[0] - x0, c[1] - y0) for nm, c, d in parts.rib_holes(i)}, 2 if rt == 'RIB-E' else 1,
           'O/C pivot 4 H9; other holes 3.2', )
    AL[rt]['origin'] = (x0, y0)
ch = parts.cheek_poly(); x0, y0 = ch.bounds[:2]
add_al('CHEEK', affinity.translate(ch, -x0, -y0), {'clevis': (parts.act_rear_x() - x0, J0['A'][1] - y0)}, 2, 'clevis 3.2 H11; 2 slots 3.2 x 9.2')
AL['CHEEK']['origin'] = (x0, y0)
# rear spar plate drawn in (z, y)
yu = min(parts.y_at(inner, x, True) for x in np.linspace(parts.XR0, parts.XR1, 5)) - 0.2
yl = max(parts.y_at(inner, x, False) for x in np.linspace(parts.XR0, parts.XR1, 5)) + 0.2
sp = box(3.0, yl, 207.0, yu)
holes = [(a['z_spar_hole'], a['y']) for a in hw.spar_angles()] + [(c['z_spar_hole'], y) for c in hw.cheek_angles() for y in c['y']] + list(hw.spar_segB_holes())
for z, y in holes: sp = sp.difference(Point(z, y).buffer(1.6, 32))
add_al('SPAR-R', affinity.translate(sp, -3.0, -yl), {'h%d' % i: (z - 3.0, y - yl) for i, (z, y) in enumerate(holes)}, 1, 'all holes 3.2; plate in the y-z plane (x = 345.5)')
AL['SPAR-R']['origin'] = (3.0, yl)

def dxf_write(path, P, label, t, qty, mat):
    doc = ezdxf.new('R2010'); doc.units = ezdxf.units.MM
    for ln, col in (('CUT', 7), ('HOLES', 1), ('TEXT', 3)): doc.layers.add(ln, color=col)
    msp = doc.modelspace()
    polys = P.geoms if P.geom_type == 'MultiPolygon' else [P]
    for Q in polys:
        msp.add_lwpolyline(list(Q.exterior.coords), close=True, dxfattribs={'layer': 'CUT'})
        for r in Q.interiors:
            a = np.asarray(r.coords)[:-1]; c = a.mean(0); rr = np.hypot(*(a - c).T)
            if len(a) >= 12 and rr.std() < 0.02 * rr.mean():
                msp.add_circle(tuple(c), float(rr.mean()), dxfattribs={'layer': 'HOLES'})
            else:
                msp.add_lwpolyline(list(r.coords), close=True, dxfattribs={'layer': 'CUT'})
    msp.add_text('%s  t=%.0f mm  %s  qty %d  (1:5.5 model)' % (label, t, mat, qty), height=2.5,
                 dxfattribs={'layer': 'TEXT'}).set_placement((0, -6))
    doc.saveas(path)
for k, v in AL.items():
    dxf_write(os.path.join(OUT, 'dxf', 'A312-%s.dxf' % k), v['poly'], k, v['t'], v['qty'], v['mat'])
# rubber cut pattern
L0 = 136.0 / G.S; OVL = 8.0
rub = box(0, 0, L0 + 2 * OVL, G.SPAN)
dxf_write(os.path.join(OUT, 'dxf', 'A312-RUBBER-cut.dxf'), rub, 'RUBBER natural latex 0.5 (free length %.1f + 2x8 bond)' % L0, 0.5, 1, 'NR/latex sheet')

# ------------------------------------------------------------------ printed parts (STL)
def prism(P, z0, z1):
    polys = P.geoms if P.geom_type == 'MultiPolygon' else [P]
    ms = []
    for Q in polys:
        m = trimesh.creation.extrude_polygon(Q, z1 - z0); m.apply_translation((0, 0, z0)); ms.append(m)
    return trimesh.util.concatenate(ms) if len(ms) > 1 else ms[0]
def cyl(p0, p1, r, sec=40):
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    return trimesh.creation.cylinder(radius=r, segment=[p0, p1], sections=sec)
def U(*ms): return trimesh.boolean.union(list(ms), engine='manifold')
def D(a, *ms): return trimesh.boolean.difference([a] + list(ms), engine='manifold')
STL = {}
xc = G.X_SEG_AB; XR0 = parts.XR0
ysp = 0.5 * (parts.y_at(inner, G.X_SPAR_TUBE, True) + parts.y_at(inner, G.X_SPAR_TUBE, False))
def segment(x0, x1, wall_lo, wall_hi, tube):
    ring = foil.intersection(box(x0, -200, x1, 200)).difference(inner.intersection(box(x0 + wall_lo - 1e-3 if x0 > 0 else -1, -200, x1 - wall_hi, 200)))
    solid = foil.intersection(box(x0, -200, x1, 200))
    ms = [prism(ring, 0, G.SPAN), prism(solid, 0, 2.0), prism(solid, G.SPAN - 2.0, G.SPAN)]
    for zb in hw.BULKHEAD_Z: ms.append(prism(solid, zb - 1.0, zb + 1.0))
    m = U(*ms)
    if tube:
        m = D(m, cyl((G.X_SPAR_TUBE, ysp, -5), (G.X_SPAR_TUBE, ysp, G.SPAN + 5), 10.2, 64))
    return m
segA = segment(0.0, xc, 0, 2.0, False)
segA = D(segA, *[cyl((xc - 8, y, z), (xc + 0.1, y, z), 2.05, 24) for z in (35.0, 175.0) for y in (ysp,)])   # dowel holes 4 H8 (ISO 2338 4m6 x 12)
segB = segment(xc, XR0, 2.0, 2.0, True)
segB = D(segB, *[cyl((xc - 0.1, y, z), (xc + 8, y, z), 2.05, 24) for z in (35.0, 175.0) for y in (ysp,)])
boss = [cyl((XR0 - 7.0, y, z), (XR0, y, z), 4.0, 32) for z, y in hw.spar_segB_holes()]
segB = U(segB, *boss)
segB = D(segB, *[cyl((XR0 - 6.5, y, z), (XR0 + 0.1, y, z), 2.0, 24) for z, y in hw.spar_segB_holes()])   # M3 heat-set inserts (4.0 x 6)
STL['SEG-A'] = segA; STL['SEG-B'] = segB
F = {f['part']: f for f in parts.fixed_parts()}
for key, top in (('COV-U', True), ('COV-L', False)):
    m = prism(F[key]['poly'], 0, G.SPAN)
    yo = parts.y_at(foil, hw.X_LAP, top); s = -1 if top else 1
    y_lap_in = yo + s * (1.0 + 1.2)
    bosses = [cyl((hw.X_LAP, y_lap_in, z), (hw.X_LAP, y_lap_in + s * 5.0, z), 3.5, 32) for z in hw.ANCHOR_Z]
    m = U(m, *bosses)
    holes = [cyl((hw.X_LAP, yo + 0.5 * -s, z), (hw.X_LAP, y_lap_in + s * 5.5, z), 2.0, 24) for z in hw.ANCHOR_Z]   # M3 insert 4.0
    holes += [cyl((c['x'], c['yscrew'] + 2 * -s, c['zscrew']), (c['x'], c['yscrew'] + s * 4, c['zscrew']), 1.65, 24) for c in hw.cleats() if c['top'] == top]
    STL[key] = D(m, *holes)
# tail segments with tab pockets and screw holes along z
tp = G.tail_poly(J0); l4 = G.link_poly('L4', J0)
z1a, z1b = G.ZM[0] + 6.5, G.ZM[0] + 9.5; z2a, z2b = G.ZM[1] + 6.5, G.ZM[1] + 9.5
t1 = prism(tp, 0, z1a)
t2 = U(prism(tp, z1b, z2a), prism(parts.biggest(tp.difference(l4.buffer(0.2))), z1a, z1b), prism(parts.biggest(tp.difference(l4.buffer(0.2))), z2a, z2b))
t3 = prism(tp, z2b, G.SPAN)
for (hx, hy) in tabh:
    t1 = D(t1, cyl((hx, hy, -1), (hx, hy, z1a + 1), 1.7, 24), cyl((hx, hy, -1), (hx, hy, 20.0), 3.25, 32))
    t3 = D(t3, cyl((hx, hy, z2b - 1), (hx, hy, G.SPAN + 1), 1.7, 24), cyl((hx, hy, G.SPAN - 20.0), (hx, hy, G.SPAN + 1), 3.25, 32))
    t2 = D(t2, cyl((hx, hy, z1a - 1), (hx, hy, z1b + 8.0), 2.0, 24), cyl((hx, hy, z2a - 8.0), (hx, hy, z2b + 1), 2.0, 24))
STL['TAIL-1'], STL['TAIL-2'], STL['TAIL-3'] = t1, t2, t3
# TPU belts printed flat: length along x, span along y, thickness z; tip end stepped to 0.5 over 8 mm for the rubber lap
LAP = 10.0
for key, Lc in (('TPU-U', C['M']['Cu'] / G.S), ('TPU-L', C['M']['Cl'] / G.S)):
    Ltot = LAP + Lc
    m = U(trimesh.creation.box(extents=(Ltot - OVL, G.SPAN, 1.0)).apply_translation(((Ltot - OVL) / 2, G.SPAN / 2, 0.5)),
          trimesh.creation.box(extents=(OVL, G.SPAN, 0.5)).apply_translation((Ltot - OVL / 2, G.SPAN / 2, 0.25)))
    m = D(m, *[cyl((LAP / 2, z, -1), (LAP / 2, z, 2), 1.7, 24) for z in hw.ANCHOR_Z])
    STL[key] = m
    STL[key].metadata['L'] = Ltot
for k, m in STL.items():
    m.export(os.path.join(OUT, 'stl', 'A312-%s.stl' % k))
    pass
#print('AL', {k: (round(v['poly'].bounds[2], 1), round(v['poly'].bounds[3], 1)) for k, v in AL.items()})
