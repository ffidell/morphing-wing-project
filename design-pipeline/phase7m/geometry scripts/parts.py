"""All parts of the 1:5.5 model as xy-prisms (z extrusion). Units mm."""
import math, numpy as np
from shapely.geometry import Polygon, box, Point, LineString, MultiPolygon
from shapely.ops import unary_union
import geo
G = geo
C = G.model(); M = C['M']
foil, inner, xs, xl = C['foil'], C['inner'], C['xs'], C['xl']
XR0, XR1 = G.X_REAR_SPAR, G.X_REAR_SPAR + G.T_AL
def biggest(g):
    if g.geom_type in ('MultiPolygon', 'GeometryCollection'):
        g = max([x for x in g.geoms if x.geom_type == 'Polygon'], key=lambda q: q.area)
    return g
def y_at(P, x, top=True):
    seg = P.intersection(LineString([(x, -500), (x, 500)]))
    ys = [c[1] for c in seg.coords] if seg.geom_type == 'LineString' else [c[1] for gg in seg.geoms for c in gg.coords]
    return max(ys) if top else min(ys)

# ---------------- pin stacks (z relative to the mechanism plane), all M4
PIN = {
 'A': dict(plates=[('LUGA', -13.5, -10.5), ('AB', -9.5, -6.5)], head='+', spacers=[]),
 'B': dict(plates=[('AB', -9.5, -6.5), ('L3', -1.5, 1.5)], head='-', spacers=[(-6.5, -1.5)]),
 'O': dict(plates=[('RIB', -26.0, -23.0), ('L3', -1.5, 1.5)], head='-', spacers=[(-23.0, -1.5)]),
 'P': dict(plates=[('L3', -1.5, 1.5), ('L4', 6.5, 9.5)], head='-', spacers=[(1.5, 6.5)]),
 'D': dict(plates=[('L4', 6.5, 9.5), ('CD', 13.5, 16.5)], head='-', spacers=[(9.5, 13.5)]),
 'C': dict(plates=[('CD', 13.5, 16.5), ('RIB', 22.5, 25.5)], head='+', spacers=[(16.5, 22.5)]),
}
WASH, HEAD_H, HEAD_D, NUT_H, NUT_D = 0.8, 4.0, 7.0, 5.0, 7.7
STD_L = [8, 10, 12, 14, 16, 20, 25, 30, 35, 40, 45, 50, 60]
def pin_stack(k):
    s = PIN[k]; lo = min(p[1] for p in s['plates']); hi = max(p[2] for p in s['plates'])
    if s['head'] == '-':
        head = (lo - WASH - HEAD_H, lo - WASH); nut = (hi + WASH, hi + WASH + NUT_H)
        grip = nut[1] - head[1]; L = next(l for l in STD_L if l >= grip + 0.5); shank = (head[1], head[1] + L)
    else:
        head = (hi + WASH, hi + WASH + HEAD_H); nut = (lo - WASH - NUT_H, lo - WASH)
        grip = head[0] - nut[0]; L = next(l for l in STD_L if l >= grip + 0.5); shank = (head[0] - L, head[0])
    return dict(head=head, nut=nut, shank=shank, L=L, grip=grip, washers=[(lo - WASH, lo), (hi, hi + WASH)])

# ---------------- fixed parts
def fixed_parts():
    out = []
    ring = foil.difference(inner)
    xc = G.X_SEG_AB
    segA = foil.intersection(box(0, -200, xc, 200)).difference(inner.intersection(box(-1, -200, xc - 2, 200)))
    segB = foil.intersection(box(xc, -200, XR0, 200)).difference(inner.intersection(box(xc + 2, -200, XR0 - 2, 200)))
    capA = foil.intersection(box(0, -200, xc, 200)); capB = foil.intersection(box(xc, -200, XR0, 200))
    ysp = 0.5 * (y_at(inner, G.X_SPAR_TUBE, True) + y_at(inner, G.X_SPAR_TUBE, False))
    tube_hole = Point(G.X_SPAR_TUBE, ysp).buffer(10.2, 64)
    capB_h = capB.difference(tube_hole)
    out += [dict(part='SEG-A', name='Front segment A (LE-25 %)', poly=segA, z=(2, 208), kind='PLA', comp='Fixed wing'),
            dict(part='SEG-A', name='Seg A end cap z0', poly=capA, z=(0, 2), kind='PLA', comp='Fixed wing'),
            dict(part='SEG-A', name='Seg A end cap z210', poly=capA, z=(208, 210), kind='PLA', comp='Fixed wing'),
            dict(part='SEG-B', name='Front segment B (25-50 %)', poly=segB.difference(tube_hole), z=(2, 208), kind='PLA', comp='Fixed wing'),
            dict(part='SEG-B', name='Seg B end cap z0', poly=capB_h, z=(0, 2), kind='PLA', comp='Fixed wing'),
            dict(part='SEG-B', name='Seg B end cap z210', poly=capB_h, z=(208, 210), kind='PLA', comp='Fixed wing')]
    tube = Point(G.X_SPAR_TUBE, ysp).buffer(10, 64).difference(Point(G.X_SPAR_TUBE, ysp).buffer(8, 64))
    out.append(dict(part='SPAR-TUBE', name='Spar tube Al 20x2 (tunnel mount)', poly=tube, z=(-40, 250), kind='STD', comp='Fixed wing'))
    # covers (bay 50-70 %) + joggled laps for the belt anchor
    cov = ring.intersection(box(XR0, -200, xl, 200))
    pcs = sorted(cov.geoms, key=lambda g: g.centroid.y) if cov.geom_type == 'MultiPolygon' else [cov]
    lapU, lapL = G.poly(M['lapU']), G.poly(M['lapL'])
    covU = unary_union([pcs[-1], lapU]).buffer(0); covL = unary_union([pcs[0], lapL]).buffer(0)
    out += [dict(part='COV-U', name='Bay cover upper', poly=covU, z=(0, 210), kind='PLA', comp='Fixed wing'),
            dict(part='COV-L', name='Bay cover lower', poly=covL, z=(0, 210), kind='PLA', comp='Fixed wing')]
    # rear spar plate
    yu = min(y_at(inner, x, True) for x in np.linspace(XR0, XR1, 5)) - 0.2
    yl = max(y_at(inner, x, False) for x in np.linspace(XR0, XR1, 5)) + 0.2
    out.append(dict(part='SPAR-R', name='Rear spar plate', poly=box(XR0, yl, XR1, yu), z=(3, 207), kind='AL3', comp='Fixed wing',
                    yz=dict(y=(yl, yu), z=(3, 207))))
    # ribs
    for i, (z0, z1) in enumerate(G.RIBS):
        out.append(dict(part=rib_type(i), name='Rib %d' % (i + 1), poly=rib_poly(i), z=(z0, z1), kind='AL3', comp='Fixed wing'))
    # actuator clevis cheeks + angles
    J0 = G.joints(-2.0)
    for zz in ((G.Z_ACT - 12.0, G.Z_ACT - 9.0), (G.Z_ACT + 9.0, G.Z_ACT + 12.0)):
        out.append(dict(part='CHEEK', name='Actuator clevis cheek', poly=cheek_poly(), z=zz, kind='AL3', comp='Actuator mount'))
    return out

def rib_type(i):
    return {0: 'RIB-E', 5: 'RIB-E', 1: 'RIB-O', 3: 'RIB-OS', 2: 'RIB-CS', 4: 'RIB-C'}[i]
ALLOWED = None
def allowed_fixed():
    global ALLOWED
    if ALLOWED is None:
        a = None
        for d, pz in C['poses'].items():
            belt = unary_union([G.poly(pz['carbonU']), G.poly(pz['carbonL']), G.poly(pz['rubber'])])
            cav = unary_union([inner.intersection(box(0, -200, xs, 200)), G.poly(pz['inside_belt'])]).buffer(0)
            r = cav.difference(belt.buffer(1.0)).difference(G.tail_poly(G.joints(float(d))).buffer(1.0))
            a = r if a is None else a.intersection(r)
        ALLOWED = a
    return ALLOWED
def bar_slot():
    J0, J1 = G.joints(-2.0), G.joints(30.0)
    b0, b1 = G.bar_rect(J0).bounds, G.bar_rect(J1).bounds
    return box(b0[0] - 0.5, b0[1] - 0.2, b1[2] + 0.5, b0[3] + 0.2)
def rib_holes(i):
    """centres and diameters of the small holes (for drawings / DXF)."""
    J = G.joints(0.0); t = rib_type(i); H = []
    if t in ('RIB-O', 'RIB-OS'): H.append(('O pivot', J['O'], 4.0))
    if t in ('RIB-C', 'RIB-CS'): H.append(('C pivot', J['C'], 4.0))
    for x in (356.0,):
        H.append(('angle to rear spar', (x, y_at(inner, x, True) - 7.0), 3.2))
        H.append(('angle to rear spar', (x, y_at(inner, x, False) + 7.0), 3.2))
    for x in (385.0, 420.0):
        H.append(('cover cleat', (x, y_at(inner, x, True) - 6.0), 3.2))
        H.append(('cover cleat', (x, y_at(inner, x, False) + 6.0), 3.2))
    return H
def rib_poly(i):
    t = rib_type(i)
    R = inner.buffer(-0.3).intersection(box(XR1, -200, 497.0, 200)).intersection(allowed_fixed())
    R = biggest(R)
    J = G.joints(0.0)
    if t in ('RIB-O', 'RIB-OS'):   # boss round pivot O
        R = unary_union([R, Point(J['O']).buffer(7.9, 48).intersection(allowed_fixed())])
    R = R.intersection(box(XR1, -200, 492.0 if t in ('RIB-O', 'RIB-OS') else 486.0, 200))
    if t in ('RIB-CS', 'RIB-OS'): R = R.difference(bar_slot())
    for nm, c, d in rib_holes(i): R = R.difference(Point(c).buffer(d / 2, 32))
    # lightening hole
    lh = Point(400.0, 0.5 * (y_at(inner, 400, True) + y_at(inner, 400, False)) - 6).buffer(9, 48)
    if R.contains(lh.buffer(4)): R = R.difference(lh)
    return biggest(R)

def cheek_poly():
    J0 = G.joints(-2.0); yA = J0['A'][1]
    xr = act_rear_x()
    P = unary_union([box(XR1, yA - 9, xr + 6, yA + 9), Point(xr, yA).buffer(6, 48)])
    P = P.difference(Point(xr, yA).buffer(1.6, 32))
    for x in (XR1 + 4.0, XR1 + 11.0):
        P = P.difference(box(x - 1.6, yA - 5 - 1.6, x + 1.6, yA - 5 + 1.6).buffer(0))   # placeholder replaced below
    P = unary_union([box(XR1, yA - 9, xr + 6, yA + 9), Point(xr, yA).buffer(6, 48)])
    P = P.difference(Point(xr, yA).buffer(1.6, 32))
    for c in cheek_slots(): P = P.difference(c)
    return P
def cheek_slots():   # 2 slots 3.2 x 9 for the angle bolts: lets the clevis move +-3 mm in x to suit the actuator
    J0 = G.joints(-2.0); yA = J0['A'][1]; out = []
    for y in (yA - 5.0, yA + 5.0):
        out.append(LineString([(XR1 + 5.0, y), (XR1 + 11.0, y)]).buffer(1.6, 16))
    return out
def act_rear_x():
    J0 = G.joints(-2.0)
    return G.act_geom(J0) - (G.L12['L_closed'] + 0.5)   # rod-end face on the bar, 0.5 mm extended at -2 deg

# ---------------- moving parts at a pose
def moving_parts(deg):
    J = G.joints(float(deg)); pz = C['poses'][int(deg)]; out = []
    for mi, zm in enumerate(G.ZM):
        for nm in ('AB', 'L3', 'L4', 'CD'):
            lo, hi = [p for p in PIN['B' if nm == 'AB' else 'P' if nm == 'L4' else 'C' if nm == 'CD' else 'O']['plates'] if p[0] == nm][0][1:]
            out.append(dict(part=nm, name='%s mech %d' % (nm, mi + 1), poly=G.link_poly(nm, J), z=(zm + lo, zm + hi), kind='AL3', comp='Mechanism %d' % (mi + 1)))
        out.append(dict(part='LUGA', name='Pin-A lug mech %d' % (mi + 1), poly=G.luga_poly(J), z=(zm - 13.5, zm - 10.5), kind='AL3', comp='Mechanism %d' % (mi + 1)))
        for k in ('A', 'B', 'O', 'P', 'D', 'C'):
            st = pin_stack(k); c = J[k]
            out.append(dict(part='PIN', name='M4x%d pin %s mech %d' % (st['L'], k, mi + 1), poly=Point(c).buffer(2.0, 24), z=(zm + st['shank'][0], zm + st['shank'][1]), kind='STD', comp='Mechanism %d' % (mi + 1)))
            out.append(dict(part='HEAD', name='head %s %d' % (k, mi + 1), poly=Point(c).buffer(HEAD_D / 2, 24).difference(Point(c).buffer(1.5, 12)), z=(zm + st['head'][0], zm + st['head'][1]), kind='STD', comp='Mechanism %d' % (mi + 1)))
            out.append(dict(part='NUT', name='nut %s %d' % (k, mi + 1), poly=hexagon(c, 7.0).difference(Point(c).buffer(2.0, 12)), z=(zm + st['nut'][0], zm + st['nut'][1]), kind='STD', comp='Mechanism %d' % (mi + 1)))
            for (a, b) in PIN[k]['spacers']:
                out.append(dict(part='SPACER', name='spacer %s %d' % (k, mi + 1), poly=Point(c).buffer(4.0, 24).difference(Point(c).buffer(2.1, 16)), z=(zm + a, zm + b), kind='STD', comp='Mechanism %d' % (mi + 1)))
    # cross bar + actuator
    out.append(dict(part='BAR', name='Cross bar 20x10', poly=G.bar_rect(J), z=(G.ZM[0] - 10.5, G.ZM[1] - 13.5), kind='AL10', comp='Cross bar + actuator'))
    xb = G.act_geom(J); yA = J['A'][1]; xr = act_rear_x()
    ext = xb - G.L12['L_closed'] - xr
    body = box(xr - 5, yA - G.L12['h'] / 2, xr + G.L12['body_len'], yA + G.L12['h'] / 2)
    rod = box(xr + G.L12['body_len'], yA - 2, xb, yA + 2)
    out.append(dict(part='L12', name='Actuonix L12-10-210-12-P body', poly=body, z=(G.Z_ACT - G.L12['w'] / 2, G.Z_ACT + G.L12['w'] / 2), kind='BUY', comp='Cross bar + actuator'))
    out.append(dict(part='L12', name='L12 rod (ext %.1f mm)' % ext, poly=rod, z=(G.Z_ACT - 2, G.Z_ACT + 2), kind='BUY', comp='Cross bar + actuator'))
    out.append(dict(part='PIN', name='M3x25 clevis pin', poly=Point(xr, yA).buffer(1.5, 24), z=(G.Z_ACT - 12.8, G.Z_ACT + 12.8), kind='STD', comp='Cross bar + actuator'))
    # tail (3 printed segments split at the link-4 planes), roller, belt
    tp = G.tail_poly(J); tab = G.l2g_poly(J, C['TABloc'])
    cuts = [G.ZM[0] + 6.5, G.ZM[0] + 9.5, G.ZM[1] + 6.5, G.ZM[1] + 9.5]
    segs = [(0, cuts[0]), (cuts[1], cuts[2]), (cuts[3], G.SPAN)]
    for i, (a, b) in enumerate(segs):
        out.append(dict(part='TAIL-%d' % (i + 1), name='Tail segment %d' % (i + 1), poly=tp, z=(a, b), kind='PLA', comp='Tail + belt'))
    for zm in G.ZM:   # tail material beside the tab inside the link-4 plane (tab pocket)
        out.append(dict(part='TAIL-2', name='tail fill at link-4 plane', poly=biggest(tp.difference(G.link_poly('L4', J).buffer(0.2))), z=(zm + 6.5, zm + 9.5), kind='PLA', comp='Tail + belt'))
    cr = G.roller_c(deg)
    out.append(dict(part='ROD', name='Roller rod 3 h9', poly=Point(cr).buffer(G.ROD_D / 2, 32), z=(0, G.SPAN), kind='STD', comp='Tail + belt'))
    out.append(dict(part='TPU-U', name='TPU belt upper 1.0', poly=G.poly(pz['carbonU']), z=(0, G.SPAN), kind='TPU', comp='Tail + belt'))
    out.append(dict(part='TPU-L', name='TPU belt lower 1.0', poly=G.poly(pz['carbonL']), z=(0, G.SPAN), kind='TPU', comp='Tail + belt'))
    out.append(dict(part='RUB', name='Rubber tip 0.5', poly=G.poly(pz['rubber']), z=(0, G.SPAN), kind='RUB', comp='Tail + belt'))
    return out

def hexagon(c, af):
    r = af / math.sqrt(3)
    return Polygon([(c[0] + r * math.cos(math.radians(30 + 60 * k)), c[1] + r * math.sin(math.radians(30 + 60 * k))) for k in range(6)])
