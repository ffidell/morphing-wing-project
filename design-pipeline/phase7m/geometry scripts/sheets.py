import os
import math, numpy as np
from shapely.geometry import Polygon, box, Point, LineString
from shapely.ops import unary_union
from shapely import affinity
import dwg, geo, parts, hw, bom
import outputs as O
from dwg import txt, dim, hdim, leader, balloon, table, View
G = geo; C = G.model(); M = C['M']
J0, J2, J30 = G.joints(0.0), G.joints(-2.0), G.joints(30.0)
N_SHEETS = 6
COL = {'AB': '#e6b928', 'L3': '#c83c37', 'L4': '#3ca055', 'CD': '#9655c8', 'LUGA': '#e6b928', 'BAR': '#6e737d'}
F = {}
for f in parts.fixed_parts(): F.setdefault(f['part'], f)
MV = {}
for b in parts.moving_parts(0): MV.setdefault(b['part'], b)
CH = 690.9
def tmax():
    xs = np.linspace(5, 680, 600)
    t = [parts.y_at(C['foil'], x, True) - parts.y_at(C['foil'], x, False) for x in xs]
    i = int(np.argmax(t)); return xs[i], t[i]

def sheet1():
    fig, ax = dwg.sheet('General assembly - section at mechanism 1 (z = 52.5)', 'A312-001', 1, N_SHEETS, '1:2 (detail 3:1)',
                        'see BOM (A312-006)', 'Flap shown at 0 deg (solid); belt + tail at -2 deg and +30 deg dashed. Model = 1:5.5 of the 3.8 m chord station. Friction neglected (pure roller).')
    V = View(ax, 0.5, 40, 200)
    foil = C['foil']
    V.poly(foil, fc='#f4f4f0', ec='k', lw=0.6)
    for k in ('SEG-A', 'SEG-B'): V.poly(F[k]['poly'], fc='#e8e6dd', ec='k', lw=0.35)
    for k in ('COV-U', 'COV-L'): V.poly(F[k]['poly'], fc='#d8d6cc', ec='k', lw=0.35)
    V.poly(F['SPAR-R']['poly'], fc='#b8bcc4', ec='k', lw=0.4)
    V.poly(parts.rib_poly(1), fc='none', ec='0.45', lw=0.35, ls=(0, (4, 2)))
    V.poly(F['SPAR-TUBE']['poly'], fc='#9aa0a8', ec='k', lw=0.4)
    for d, J, ls in ((-2, J2, (0, (3, 2))), (30, J30, (0, (3, 2)))):
        pz = C['poses'][d]
        for key in ('carbonU', 'carbonL', 'rubber'): V.poly(G.poly(pz[key]), fc='none', ec='0.5', lw=0.3, ls=ls)
        V.poly(G.tail_poly(J), fc='none', ec='0.5', lw=0.3, ls=ls)
    for nm in ('CD', 'L4', 'L3', 'AB'):
        V.poly(MV[nm]['poly'], fc=COL[nm], ec='k', lw=0.3, alpha=0.9, z=3)
    V.poly(MV['LUGA']['poly'], fc=COL['LUGA'], ec='k', lw=0.3, alpha=0.5, z=2)
    V.poly(MV['BAR']['poly'], fc=COL['BAR'], ec='k', lw=0.3, z=2)
    for b in parts.moving_parts(0):
        if b['part'] == 'L12': V.poly(b['poly'], fc='none', ec='k', lw=0.35, ls=(0, (5, 2)))
    pz = C['poses'][0]
    V.poly(G.tail_poly(J0), fc='#e8e6dd', ec='k', lw=0.4)
    V.poly(G.poly(pz['carbonU']), fc='#222', ec='k', lw=0.2, z=4); V.poly(G.poly(pz['carbonL']), fc='#222', ec='k', lw=0.2, z=4)
    V.poly(G.poly(pz['rubber']), fc='#eb781e', ec='k', lw=0.2, z=4)
    cr = G.roller_c(0); V.poly(Point(cr).buffer(1.5, 24), fc='#7d7f85', ec='k', lw=0.2, z=5)
    for k in ('A', 'B', 'O', 'P', 'D', 'C'): V.center(*J0[k], 2)
    # dimensions (x stations from the leading edge, along the chord line y = 0)
    xm, tm = tmax()
    yb = parts.y_at(foil, 0.5, False)
    y0 = -55
    stations = [(G.X_SEG_AB, 'seg A/B 172'), (G.X_SPAR_TUBE, 'tube 207.3 (30 %)'), (parts.XR0, 'rear spar 345.5 (50 %)'), (C['xs'], 'belt anchor 483.6 (70 %)'), (J0['E'][0], 'tail 587.3 (85 %)')]
    for i, (x, s) in enumerate(stations):
        off = -8 - 6 * i
        dim(V, (0, y0), (x, y0), off, s)
        V.line([(x, y0), (x, y0 - (8 + 6 * i) * 2 - 2)], lw=0.2, c='0.4')
    V.line([(0, 0), (0, y0 - 2)], lw=0.2, c='0.4'); V.line([(CH, 0), (CH, y0 + 10)], lw=0.2, c='0.4')
    dim(V, (0, 62), (CH, 62), 3, 'chord 690.9 (= 3800 / 5.5)')
    V.line([(0, 0), (0, 64)], lw=0.2, c='0.4'); V.line([(CH, 0), (CH, 64)], lw=0.2, c='0.4')
    yu, yl = parts.y_at(foil, xm, True), parts.y_at(foil, xm, False)
    dim(V, (xm, yl), (xm, yu), -4, 't max %.1f (14 %%) at x %.0f' % (tm, xm))
    V.line([(-8, 0), (CH + 8, 0)], lw=0.2, c='0.3', ls=(0, (8, 2, 1, 2)))
    txt(ax, V.p(CH + 9, 0)[0], V.p(0, 0)[1] - 1, 'chord line', 1.8)
    # balloons
    P = lambda x, y: V.p(x, y)
    bl = [(1, (80, 30), (60, 80)), (2, (260, 38), (250, 85)), (26, (G.X_SPAR_TUBE, parts.y_at(C['inner'], G.X_SPAR_TUBE, True) * 0 + 0), (200, -80)),
          (3, (420, 40), (400, 85)), (4, (420, parts.y_at(foil, 420, False) + 0.5), (400, -80)), (12, (347, 20), (330, 85)), (14, (370, -10), (360, -80)),
          (25, (380, 30), (380, 85)), (23, (442, 30), (440, 85)), (18, (473, 32), (470, 85)), (22, (455, 34), (455, 85)), (19, (500, 18), (505, 85)),
          (21, (470, -2), (470, -80)), (20, (545, 12), (545, 85)), (6, (620, 10), (615, 85)), (8, (560, 28), (580, 85)), (9, (560, -15), (560, -80)),
          (10, (687, 2), (670, 85)), (11, (690.5, 0.2), (690, -80))]
    for n, a, b in bl: balloon(ax, P(*a), P(*b), n)
    # detail TE 5:1
    D = View(ax, 3.0, 255, 118, 676, 0)
    clip = box(668, -12, 692, 12)
    for key, fc in (('carbonU', '#222'), ('carbonL', '#222'), ('rubber', '#eb781e')):
        D.poly(G.poly(pz[key]).intersection(clip), fc=fc, ec='k', lw=0.3)
    D.poly(G.tail_poly(J0).intersection(clip), fc='#e8e6dd', ec='k', lw=0.4)
    D.poly(Point(cr).buffer(1.5, 48), fc='#7d7f85', ec='k', lw=0.3)
    ax.add_patch(dwg.Rectangle(D.p(668, -12), 24 * 3, 24 * 3, fill=False, lw=0.3, ls=(0, (4, 2))))
    txt(ax, D.p(668, 12)[0], D.p(668, 12)[1] + 1.5, 'DETAIL TE (3:1) - roller seat', 2.4, w='bold')
    dwg.leader(ax, D.p(cr[0], cr[1]), (D.p(668, 0)[0] - 4, D.p(0, -14)[1]), 'roller 3 h9 (item 11)', 2.0, ha='right')
    dwg.leader(ax, D.p(685, 2.0), (D.p(668, 0)[0] - 4, D.p(0, 14)[1]), 'rubber 0.5 (item 10)', 2.0, ha='right')
    dwg.leader(ax, D.p(675, -1.0), (D.p(668, 0)[0] - 4, D.p(0, 4)[1]), 'tail seat 3.1, open to the TE', 2.0, ha='right')
    te_t = 2 * (1.5 + 0.5)
    dim(D, (cr[0] + 1.6, cr[1] - 2.0), (cr[0] + 1.6, cr[1] + 2.0), -6, 'TE %.1f' % te_t)
    # notes
    notes = ['NOTES', '1. Belt = TPU 95A 1.0 printed flat (items 8, 9); stiffness matched to the IM7/8552 belt: EI/(q c^3) equal at ~15 m/s (sheet A312-006).',
             '2. Belt rolls over the tail and the 3 mm roller; it is NOT fixed to the tail. Only the laps at 70 % chord are bonded + screwed.',
             '3. Mechanism 1 at z = 52.5, mechanism 2 at z = 157.5 (same orientation). Single actuator at z = 105 pushes the cross bar.',
             '4. Actuator stroke used 9.0 of 10 mm (-2 deg = 0.5 mm extended, +30 deg = 9.5 mm). Clash check: none, -2..30 deg in 1 deg steps.',
             '5. Minimum running clearance links-to-belt/covers 0.8 mm, bar-to-cover 2.3 mm (CAD check).']
    for i, s in enumerate(notes): txt(ax, 24, 120 - i * 5, s, 2.0, w='bold' if i == 0 else 'normal')
    return fig
def save(fig, name):
    fig.savefig(name, dpi=150); import matplotlib.pyplot as plt; plt.close(fig)
if __name__ == '__main__':
    all_pdf(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out', 'model drawings.pdf'))

def sheet2():
    fig, ax = dwg.sheet('Plan layout - span positions (view from above, covers removed)', 'A312-002', 2, N_SHEETS, '1:2',
                        'see BOM', 'z = span from the z0 end. All z values are model mm. Mechanism planes: layers AB -8, L3 0, L4 +8, CD +15, lug A -12 (plate 3).')
    V = View(ax, 0.5, 40, 120)   # x right, z up on paper
    R = lambda x0, z0, x1, z1, **k: V.poly(box(x0, z0, x1, z1), **k)
    R(0, 0, G.X_SEG_AB, 210, fc='#f0efe8', ec='k', lw=0.4); R(G.X_SEG_AB, 0, parts.XR0, 210, fc='#e8e6dd', ec='k', lw=0.4)
    R(parts.XR0, 3, parts.XR1, 207, fc='#b8bcc4', ec='k', lw=0.4)
    for i, (z0, z1) in enumerate(G.RIBS):
        x1 = parts.rib_poly(i).bounds[2]; R(parts.XR1, z0, x1, z1, fc='#9aa0a8', ec='k', lw=0.3)
    R(G.X_SPAR_TUBE - 10, -40, G.X_SPAR_TUBE + 10, 250, fc='#c9cdd3', ec='k', lw=0.4)
    for zb in hw.BULKHEAD_Z: R(0, zb - 1, parts.XR0, zb + 1, fc='none', ec='0.5', lw=0.25, ls=(0, (3, 2)))
    b = MV['BAR']['poly'].bounds; R(b[0], 42, b[2], 144, fc=COL['BAR'], ec='k', lw=0.4)
    for bb in parts.moving_parts(0):
        if bb['part'] == 'L12': R(bb['poly'].bounds[0], bb['z'][0], bb['poly'].bounds[2], bb['z'][1], fc='#3c3e44' if 'body' in bb['name'] else '#777', ec='k', lw=0.3)
        if bb['part'] in ('AB', 'L3', 'L4', 'CD', 'LUGA'):
            p = bb['poly'].bounds; R(p[0], bb['z'][0], p[2], bb['z'][1], fc=COL[bb['part']], ec='k', lw=0.2)
    for f in parts.fixed_parts():
        if f['part'] == 'CHEEK': p = f['poly'].bounds; R(p[0], f['z'][0], p[2], f['z'][1], fc='#b8bcc4', ec='k', lw=0.3)
    xt0 = J0['E'][0]
    cuts = [0, G.ZM[0] + 6.5, G.ZM[1] + 9.5, 210]
    R(xt0, 0, 690.9, 210, fc='none', ec='k', lw=0.4)
    for z in cuts[1:3]: V.line([(xt0, z), (690.9, z)], lw=0.3, ls=(0, (4, 2)))
    for z in hw.ANCHOR_Z: V.center(hw.X_LAP, z, 1.7)
    R(C['xl'], 0, C['xs'], 210, fc='none', ec='0.3', lw=0.3, ls=(0, (2, 2)))
    # z dims on the right
    zs = sorted(set([0, 210] + [z for r in G.RIBS for z in r] + [G.ZM[0], G.ZM[1], G.Z_ACT, 42, 144, cuts[1], cuts[2]]))
    for z in zs:
        V.line([(700, z), (712, z)], lw=0.2, c='0.4'); txt(ax, V.p(714, z)[0], V.p(0, z)[1] - 0.9, '%.1f' % z, 1.8)
    txt(ax, V.p(700, 225)[0], V.p(0, 225)[1], 'z positions', 2.2, w='bold')
    lab = [((G.X_SPAR_TUBE, 245), 'tube 20x2 (item 26), 40 beyond each face for the tunnel mount'),
           ((parts.XR0, 212), 'rear spar plate (12)'), ((440, 93), 'cross bar 20x10, z 42-144 (23), runs in slots of ribs 3 + 4'),
           ((380, 105), 'L12 actuator z = 105 (25)'), ((480, 52.5), 'mechanism 1  z = 52.5'), ((480, 157.5), 'mechanism 2  z = 157.5'),
           ((478.6, 190), 'belt-lap screws M3 at z 15/85/105/125/190, x 478.6 (upper + lower)'), ((640, 30), 'tail segment 1 (5)'),
           ((640, 110), 'tail segment 2 (6)'), ((640, 190), 'tail segment 3 (7)'), ((150, 70), 'printed bulkheads z 70 / 140')]
    for (x, z), s in lab:
        p = V.p(x, z); leader(ax, p, (p[0] + 6, p[1] + 5 + (2 if z > 150 else 0)), s, 1.9)
    table(ax, 24, 62, [('Rib', 12), ('z from-to', 26), ('Type / item', 34), ('Holds', 50)],
          [(i + 1, '%.1f-%.1f' % r, t, h) for i, (r, t, h) in enumerate(zip(G.RIBS, ['RIB-E (13)', 'RIB-O (14)', 'RIB-CS (15)', 'RIB-OS (16)', 'RIB-C (17)', 'RIB-E (13)'],
          ['end', 'pin O mech 1 (cantilever)', 'pin C mech 1, bar slot', 'pin O mech 2, bar slot', 'pin C mech 2', 'end']))], h=1.8, rh=3.8)
    return fig

def sheet3():
    fig, ax = dwg.sheet('Mechanism - link geometry, pin positions and pin stacks', 'A312-003', 3, N_SHEETS, '1:1',
                        'EN AW-6082-T6 t3 (links)', 'Pin coordinates: model mm from the leading edge, y from the chord line. Both mechanisms identical. Same kinematics as Attempt 3.1 new D1, scaled 1:5.5.')
    V = View(ax, 1.0, 30, 175, 425, 0)
    V.poly(C['foil'].intersection(box(425, -60, 600, 60)), fc='none', ec='0.6', lw=0.3)
    for d, J, ls in ((30, J30, (0, (3, 2))),):
        for nm in ('AB', 'L3', 'L4', 'CD'): V.poly(G.link_poly(nm, J), fc='none', ec='0.45', lw=0.3, ls=ls)
    for nm in ('CD', 'L4', 'L3', 'AB'): V.poly(MV[nm]['poly'], fc=COL[nm], ec='k', lw=0.35, alpha=0.85)
    V.poly(MV['BAR']['poly'], fc=COL['BAR'], ec='k', lw=0.3)
    for k in ('A', 'B', 'O', 'P', 'D', 'C'):
        V.center(*J0[k], 2); p = V.p(*J0[k]); txt(ax, p[0] + 3, p[1] + 3, k, 3.0, w='bold')
    dim(V, J0['A'], J0['B'], 8); dim(V, J0['O'], J0['B'], -8); dim(V, J0['O'], J0['P'], -10); dim(V, J0['B'], J0['P'], 10)
    dim(V, J0['P'], J0['D'], 8); dim(V, J0['C'], J0['D'], -8)
    txt(ax, 30, 245, 'solid = 0 deg, dashed = +30 deg', 2.0)
    rows = []
    for k in ('A', 'B', 'O', 'C', 'P', 'D'):
        rows.append((k,) + tuple('%.2f / %.2f' % G.joints(float(d))[k] for d in (-2, 0, 30)))
    y = table(ax, 220, 280, [('Pin', 10), ('x / y at -2 deg', 38), ('x / y at 0 deg', 38), ('x / y at +30 deg', 38)], rows, h=1.9, rh=4.0)
    srow = []
    for k in ('A', 'B', 'O', 'P', 'D', 'C'):
        s = parts.pin_stack(k); pl = ', '.join('%s %+.1f..%+.1f' % p for p in parts.PIN[k]['plates'])
        sp = ', '.join('%.1f' % (b - a) for a, b in parts.PIN[k]['spacers']) or '-'
        srow.append((k, pl, sp, 'M4x%d %s' % (s['L'], 'ISO 4014' if k == 'O' else 'ISO 4762'), 'head %s' % ('-z' if parts.PIN[k]['head'] == '-' else '+z')))
    y = table(ax, 220, y - 6, [('Pin', 10), ('Plates (z rel. mech plane)', 66), ('Spacer', 14), ('Bolt', 30), ('Side', 18)], srow, h=1.8, rh=4.0)
    fits = [('Pivot holes, links + ribs', '4 H9 (+0.030/0): waterjet 3.6, then ream'), ('Pivot bolt shank', 'M4 plain shank, clearance 0.0-0.2'),
            ('Clevis cheek hole (actuator)', '3.2 H11, M3x25 ISO 4762 + nyloc'), ('Roller rod / tail seat', '3 h9 in printed 3.1 seat (clearance)'),
            ('Cross bar in rib slot', 'slot height 10.4 on 10 bar (+0.2/side)'), ('General, waterjet parts', 'ISO 2768-m, edges deburred'),
            ('Washers', 'ISO 7089 4 at every plate/head/nut face')]
    y = table(ax, 220, y - 6, [('Feature', 52), ('Fit / tolerance (ISO 286)', 86)], fits, h=1.8, rh=4.0)
    txt(ax, 220, y - 7, 'Layers (z rel. mech plane): lug A -12, AB -8, L3 0, L4 +8, CD +15; outer rib -26..-23, inner rib +22.5..+25.5.', 1.9)
    txt(ax, 220, y - 12, 'Pin O is cantilevered from the outer rib (link CD crosses the O axis, as in the full-size flap).', 1.9)
    return fig

def sheet4():
    fig, ax = dwg.sheet('Waterjet aluminium parts (t = 3, DXF = master contour)', 'A312-004', 4, N_SHEETS, '1:1 (ribs + spar 1:2)',
                        'EN AW-6082-T6, 3 mm sheet', 'Contours from DXF files A312-<part>.dxf. Waterjet pivot holes at 3.6 and ream to 4 H9. All other holes 3.2. Deburr. ISO 2768-mK.')
    slots = [('AB', 25, 255, 1.0), ('LUGA', 75, 255, 1.0), ('L3', 125, 240, 1.0), ('CD', 205, 255, 1.0), ('CHEEK', 330, 250, 1.0), ('L4', 25, 165, 1.0),
             ('RIB-O', 120, 150, 0.5), ('RIB-CS', 205, 150, 0.5), ('RIB-E', 120, 95, 0.5), ('RIB-OS', 205, 95, 0.5), ('RIB-C', 290, 150, 0.5), ('SPAR-R', 290, 95, 0.5)]
    for key, x, y, k in slots:
        a = O.AL[key]; V = View(ax, k, x, y)
        V.poly(a['poly'], fc='#dfe2e6', ec='k', lw=0.4)
        b = a['poly'].bounds
        dim(V, (0, 0), (b[2], 0), -4 if k == 1 else -3)
        dim(V, (0, 0), (0, b[3]), 4 if k == 1 else 3)
        for nm, c in a['pins'].items():
            V.center(c[0], c[1], 2)
        txt(ax, x, y + b[3] * k + 3, '%s  (item %s)  qty %d' % (key, {'AB': 18, 'L3': 19, 'L4': 20, 'CD': 21, 'LUGA': 22, 'CHEEK': 24, 'RIB-E': 13, 'RIB-O': 14, 'RIB-CS': 15, 'RIB-OS': 16, 'RIB-C': 17, 'SPAR-R': 12}[key], a['qty']), 2.1, w='bold')
    rows = []
    for key in ('AB', 'L3', 'L4', 'CD', 'LUGA', 'CHEEK'):
        for nm, c in O.AL[key]['pins'].items():
            d = '3.2' if nm.startswith('tail') or key == 'CHEEK' else '4 H9'
            rows.append((key, nm, '%.2f' % c[0], '%.2f' % c[1], d))
    table(ax, 24, 145, [('Part', 16), ('Hole', 14), ('x', 16), ('y', 16), ('Dia', 14)], rows, h=1.7, rh=3.4)
    return fig

def sheet5():
    fig, ax = dwg.sheet('Printed and flexible parts - sections, flat patterns, print data', 'A312-005', 5, N_SHEETS, '1:2 / 1:1',
                        'PLA, TPU 95A, NR latex', 'STL files A312-<part>.stl (model coordinates, mm). Heat-set inserts M3: hole 4.0 x 6. FDM: 0.4 nozzle, 0.2 layers. Printed tolerances ISO 2768-c.')
    V = View(ax, 0.5, 30, 222)
    for k, fc in (('SEG-A', '#f0efe8'), ('SEG-B', '#e8e6dd'), ('COV-U', '#d8d6cc'), ('COV-L', '#d8d6cc')): V.poly(F[k]['poly'], fc=fc, ec='k', lw=0.35)
    V.poly(G.tail_poly(J0), fc='#e8e6dd', ec='k', lw=0.35)
    txt(ax, 30, 258, 'Sections (1:2): seg A, seg B, covers, tail. Wall 1.2; caps 2 at z 0 / 210; bulkheads 2 at z 70 / 140.', 2.0)
    dim(V, (0, -50), (G.X_SEG_AB, -50), -3); dim(V, (G.X_SEG_AB, -50), (parts.XR0, -50), -3); dim(V, (parts.XR0, -50), (C['xl'], -50), -3, 'cover %.1f' % (C['xl'] - parts.XR0))
    dim(V, (J0['E'][0], -50), (690.9, -50), -3, 'tail %.1f' % (690.9 - J0['E'][0]))
    # TPU flat patterns 1:2
    W2 = View(ax, 0.5, 30, 70)
    Lu = O.LAP + M['Cu'] / G.S; Ll = O.LAP + M['Cl'] / G.S
    for i, (L, nm) in enumerate(((Lu, 'TPU-U (8)'), (Ll, 'TPU-L (9)'))):
        x0 = i * 240
        W2.poly(box(x0, 0, x0 + L - O.OVL, 210), fc='#3a3a40', ec='k', lw=0.3, alpha=0.85); W2.poly(box(x0 + L - O.OVL, 0, x0 + L, 210), fc='#77777f', ec='k', lw=0.3)
        for z in hw.ANCHOR_Z: W2.center(x0 + O.LAP / 2, z, 1.7)
        dim(W2, (x0, 0), (x0 + L, 0), -3); dim(W2, (x0, 0), (x0, 210), 3)
        dim(W2, (x0 + L - O.OVL, 210), (x0 + L, 210), 3, '8 (t 0.5)')
        txt(ax, W2.p(x0, 215)[0], W2.p(0, 215)[1], '%s flat, t 1.0, holes 3.4 at 5 from lap end, z 15/85/105/125/190' % nm, 1.9, w='bold')
    W3 = View(ax, 0.5, 280, 70)
    rl = O.L0 + 2 * O.OVL
    W3.poly(box(0, 0, rl, 210), fc='#eb781e', ec='k', lw=0.3); dim(W3, (0, 0), (rl, 0), -3); dim(W3, (0, 0), (0, 210), 3)
    txt(ax, W3.p(0, 215)[0], W3.p(0, 215)[1], 'RUB (10): latex/NR 0.5, free %.1f + 2 x 8 bond' % O.L0, 1.9, w='bold')
    # TPU thickness justification + print table
    E_c, t_c = 14.9e9, 1.83e-3; EI_c = E_c * t_c ** 3 / 12; q_f = 0.5 * 1.225 * (136 * 0.514444) ** 2; c_f = 3.8
    q_m = 0.5 * 1.225 * 15 ** 2; c_m = 3.8 / G.S; E_t = 30e6
    t_m = (12 * EI_c / (q_f * c_f ** 3) * q_m * c_m ** 3 / E_t) ** (1 / 3)
    lines = ['TPU THICKNESS (stiffness similarity, belt bending vs air load):',
             'Full scale: IM7/8552 +-45, 14 plies, t 1.83, Ex = 14.9 GPa -> EI = %.2f N m per m span; approach q = %.0f Pa, c = 3.8 m.' % (EI_c, q_f),
             'Keep EI / (q c^3) equal. Model: c = 0.691 m, test q = %.0f Pa (15 m/s), TPU 95A E = 30 MPa (datasheets 9-67 MPa).' % q_m,
             't = (12 EI / E)^(1/3) = %.2f mm  ->  print 1.0 mm (5 x 0.2 layers). Matches at 15-17 m/s; for a stiffer TPU (E 60 MPa) use 0.8 mm.' % (t_m * 1000),
             'Belt peak bending strain in the model ~1 %: far below TPU limits. Rubber tension is relatively higher than full scale: keep pre-stretch at 5 %.']
    for i, s in enumerate(lines): txt(ax, 24, 281 - i * 4.0, s, 1.8, w='bold' if i == 0 else 'normal')
    pr = [('SEG-A, SEG-B', 'PLA', 'span along X, 2 walls 1.2, 15 % gyroid', 'epoxy A to B + 2 dowels'), ('COV-U / COV-L', 'PLA', 'outer face down, 3 walls', 'inserts at lap bosses'),
          ('TAIL-1..3', 'PLA/PETG', 'side down, 100 % around holes', 'M3 counterbore 6.5 x 20'), ('TPU-U / TPU-L', 'TPU 95A', 'flat, 100 %, 20 mm/s, bed >= 250 x 220', 'tip step 8 x 0.5'),
          ('RUB', 'latex 0.5', 'knife cut', 'bond flexible CA / contact adh.')]
    table(ax, 252, 283, [('Part', 26), ('Material', 16), ('Orientation / settings', 64), ('Note', 46)], pr, h=1.7, rh=4.0)
    return fig

def sheet6():
    fig, ax = dwg.sheet('Bill of materials and assembly notes', 'A312-006', 6, N_SHEETS, '-', 'see list', 'Standard parts: ISO 4762, 4014, 7380, 10642, 10511, 4035, 7089, 2338. Profiles: EN 755. Actuator: Actuonix L12-10-210-12-P (buy).')
    rows = [(i, p, d, m, q) for i, p, d, m, q in bom.BOM]
    table(ax, 24, 285, [('Item', 10), ('Part no. / std', 32), ('Description', 92), ('Material / standard', 70), ('Qty', 10)], rows[:42], h=1.75, rh=4.6)
    notes = ['ASSEMBLY ORDER', '1 Bond seg A to seg B (epoxy, 2 dowels); bond tube in the caps and bulkheads.',
             '2 Screw rear spar plate to seg B (4 x M3 into inserts).', '3 Fit angles and ribs to the spar plate; fit cleats on the ribs.',
             '4 Build both linkages on the ribs (pin stacks sheet A312-003); bar + lug A plates; actuator in the cheeks.',
             '5 Fit upper cover. Join tail segments with link-4 tabs (M3x50 / M3x35).', '6 Bond rubber to both TPU belts (8 mm steps), wrap over tail + roller,',
             '   bond + screw the laps on the covers (5 % rubber pre-stretch at -2 deg).', '7 Fit lower cover last (cleat screws from outside).',
             '8 Run -2..+30 deg slowly with the L12 position feedback; check 0.5 mm stroke margin at both ends.',
             '', 'TEST LIMITS', 'L12-10-210: 80 N max. Estimated screw load at 15 m/s ~75-90 N (upper estimate).', 'Start at 10 m/s; do not exceed 15 m/s without a load check.']
    for i, s in enumerate(notes): txt(ax, 245, 280 - i * 4.8, s, 1.9, w='bold' if s.isupper() and s else 'normal')
    return fig

def all_pdf(path):
    from matplotlib.backends.backend_pdf import PdfPages
    import matplotlib.pyplot as plt
    with PdfPages(path) as pdf:
        for f in (sheet1, sheet2, sheet3, sheet4, sheet5, sheet6):
            fig = f(); pdf.savefig(fig); fig.savefig(os.path.join(os.path.dirname(path) or '.', '%s.png' % f.__name__), dpi=110); plt.close(fig)
