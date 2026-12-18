"""Phase 7m - 1:5.5 wind-tunnel model geometry (model mm). x chord from LE, y up, z span 0..210."""
import math, json
import numpy as np
from shapely.geometry import Polygon, LineString, Point, box, MultiPolygon
from shapely.ops import unary_union
import base
S = base.S
SPAN = 210.0
T_AL = 3.0          # aluminium plate for links, ribs, mount
T_TPU = 1.0
T_RUB = 0.5
T_COVER = 1.2
PIN_D = 4.0         # all pivots M4 (ISO 4014, plain shank), holes 4 H9
HOLE_D = 4.0
LUG_MIN = 6.0
W_MIN = 6.0
ROD_D = 3.0         # roller Ø3 h9
X_SPAR_TUBE = 0.30 * 3800 / S
TUBE_D = 20.0
X_REAR_SPAR = 0.50 * 3800 / S          # 345.45 front face of rear spar plate
X_SEG_AB = 172.0
LAYER = {'AB': -8.0, 'L3': 0.0, 'L4': 8.0, 'CD': 15.0, 'LUGA': -12.0}
ZM = [SPAN * 0.25, SPAN * 0.75]        # 52.5, 157.5 (two mechanisms, same orientation)
RIBS = [(0, 3), (ZM[0] - 26, ZM[0] - 23), (ZM[0] + 22.5, ZM[0] + 25.5),
        (ZM[1] - 26, ZM[1] - 23), (ZM[1] + 22.5, ZM[1] + 25.5), (SPAN - 3, SPAN)]
BAR = {'h': 10.0, 'd': 20.0, 'front_gap': 10.0}   # EN AW-6060 flat 20x10; front face 10 mm behind pin A
Z_ACT = SPAN / 2
L12 = {'L_closed': 62.0, 'stroke': 10.0, 'w': 17.0, 'h': 14.5, 'body_len': 50.0}

def sc(p): return (p[0] / S, p[1] / S)
def flat(loop):
    pts = []
    for pc in loop:
        for q in pc:
            q = sc(q)
            if not pts or math.dist(pts[-1], q) > 1e-6: pts.append(q)
    if math.dist(pts[0], pts[-1]) < 1e-6: pts.pop()
    return pts
def poly(loop):
    P = Polygon(flat(loop))
    return P if P.is_valid else P.buffer(0)

import os
_K = json.load(open(base.b31.poses_file()))   # design from phase7/current_design.json (export_fusion.m), else run_011 Design 1
DEGS = list(_K['deltas'])
def joints(deg):
    i = DEGS.index(deg); q = _K['poses'][i]
    return {k: sc(q[k][0]) for k in ('A', 'B', 'O', 'C', 'P', 'D', 'T', 'E')}

LUGR = {k: max(LUG_MIN, v / S) for k, v in zip(_K['lugNames'], _K['lugR'])}
LUGR.update({'A': 5.0, 'B': 5.0, 'D': 5.0})
LINKW = {k: max(W_MIN, v / S) for k, v in zip(_K['linkNames'], _K['linkW'])}
LINKS = {'AB': [('A', 'B')], 'L3': [('O', 'B'), ('O', 'P'), ('B', 'P')],
         'L4': [('P', 'D'), ('D', 'T'), ('P', 'T'), ('P', 'E')], 'CD': [('C', 'D')]}
PINS = {'AB': ['A', 'B'], 'L3': ['O', 'B', 'P'], 'L4': ['P', 'D'], 'CD': ['C', 'D']}
TAB = {'len': 14.0}   # link-4 tab into the tail (beyond the E-T line)

def link_poly(name, J, holes=True):
    parts = []
    for a, b in LINKS[name]:
        w = LINKW[a + b] if a + b in LINKW else LINKW[b + a]
        parts.append(LineString([J[a], J[b]]).buffer(w / 2, cap_style=1))
    for k in PINS[name]:
        parts.append(Point(J[k]).buffer(LUGR[k], 48))
    if name == 'L4':   # tab into the tail: E-T edge pushed aft along the tail chord direction
        e, t = np.array(J['E']), np.array(J['T'])
        d = np.array([-(t - e)[1], (t - e)[0]]); d /= np.linalg.norm(d)
        if d[0] < 0: d = -d
        m = (e + t) / 2; u = (e - t) / np.linalg.norm(e - t)
        h = 0.5 * np.linalg.norm(e - t) * 0.55
        tab = Polygon([m + u * h, m + u * h + d * TAB['len'], m - u * h + d * TAB['len'], m - u * h])
        parts.append(tab); parts.append(LineString([J['E'], J['T']]).buffer(3.0))
    P = unary_union(parts)
    if holes:
        for k in PINS[name]:
            P = P.difference(Point(J[k]).buffer(HOLE_D / 2, 48))
        if name == 'L4':
            for f in (0.3, 0.7):   # 2 x M3 to the tail, on the tab centre line
                c = m + d * TAB['len'] * 0.55 + u * h * (2 * f - 1)
                P = P.difference(Point(tuple(c)).buffer(1.6, 32))
    return P

def l4_tab_info(J):
    e, t = np.array(J['E']), np.array(J['T'])
    d = np.array([-(t - e)[1], (t - e)[0]]); d /= np.linalg.norm(d)
    if d[0] < 0: d = -d
    m = (e + t) / 2; u = (e - t) / np.linalg.norm(e - t); h = 0.5 * np.linalg.norm(e - t) * 0.55
    return m, u, d, h

def bar_rect(J):
    xA, yA = J['A']
    x1 = xA - BAR['front_gap']; x0 = x1 - BAR['d']
    return box(x0, yA - BAR['h'] / 2, x1, yA + BAR['h'] / 2)
def luga_poly(J):   # plate from the bar end to pin A (single shear), z layer LUGA
    xA, yA = J['A']
    x0 = xA - BAR['front_gap'] - BAR['d']
    P = unary_union([box(x0, yA - 5, xA, yA + 5), Point(J['A']).buffer(5, 48)])
    P = P.difference(Point(J['A']).buffer(HOLE_D / 2, 48))
    for xx in (x0 + 5, x0 + 15):   # 2 x M3 csk into the bar end face
        P = P.difference(Point((xx, yA)).buffer(1.6, 24))
    return P

def act_geom(J):
    """L12-10 actuator: threaded rod end screwed into the bar rear face (M3), rear pin in the aluminium clevis."""
    xA, yA = J['A']
    xbar_rear = xA - BAR['front_gap'] - BAR['d']
    return xbar_rear

# fixed-wing outline from the airfoil
def airfoil():
    P, up, lo, K, M = base.full_model([0])
    U = [sc(p) for p in up]; L = [sc(p) for p in lo]
    return U, L

# ---------------------------------------------------------------- pose model + rigid link-4/tail frame
_CACHE = {}
def model():
    if 'M' not in _CACHE:
        degs = list(range(-2, 31))
        P, up, lo, K, M = base.full_model(degs)
        U = [sc(p) for p in up]; L = [sc(p) for p in lo]
        foil = Polygon(U + L[::-1][1:-1]).buffer(0)
        _CACHE.update(P=P, M=M, U=U, L=L, foil=foil, inner=foil.buffer(-T_COVER), xs=M['xs'] / S, xl=M['xl'] / S,
                      poses={pz['deg']: pz for pz in M['poses']})
    return _CACHE

def frame(J):   # origin P, x axis P->T
    p, t = np.array(J['P']), np.array(J['T'])
    u = (t - p) / np.linalg.norm(t - p); v = np.array([-u[1], u[0]])
    return p, u, v
def to_local(J, pts):
    p, u, v = frame(J); a = np.asarray(pts) - p
    return np.c_[a @ u, a @ v]
def to_global(J, pts):
    p, u, v = frame(J); a = np.asarray(pts)
    return p + np.outer(a[:, 0], u) + np.outer(a[:, 1], v)
def g2l_poly(J, P):
    return Polygon(to_local(J, list(P.exterior.coords)), [to_local(J, list(i.coords)) for i in P.interiors]).buffer(0)
def l2g_poly(J, P):
    return Polygon(to_global(J, list(P.exterior.coords)), [to_global(J, list(i.coords)) for i in P.interiors]).buffer(0)

def l4_and_tail_local():
    C = model()
    if 'L4loc' in C: return C['L4loc'], C['TAILloc'], C['TABholes']
    J0 = joints(0.0); pz0 = C['poses'][0]
    tail = g2l_poly(J0, poly(pz0['tail']))
    # region free of the belt in the link-4 frame, over all poses
    allowed = None
    for d, pz in C['poses'].items():
        J = joints(float(d))
        cav = unary_union([C['inner'].intersection(box(0, -200, C['xs'], 200)), poly(pz['inside_belt']), poly(pz['tail'])]).buffer(0)
        belt = unary_union([poly(pz['carbonU']), poly(pz['carbonL']), poly(pz['rubber'])])
        a = g2l_poly(J, cav.difference(belt.buffer(1.0)))
        allowed = a if allowed is None else allowed.intersection(a)
    Jl = {k: tuple(to_local(J0, [J0[k]])[0]) for k in J0}
    # tail front face direction: tail chord ~ local x (P->T is not the chord; use E-T normal)
    e, t = np.array(Jl['E']), np.array(Jl['T'])
    d = np.array([-(t - e)[1], (t - e)[0]]); d /= np.linalg.norm(d)
    if d @ (np.array(tail.centroid.coords[0]) - (e + t) / 2) < 0: d = -d
    m = (e + t) / 2; u = (e - t) / np.linalg.norm(e - t)
    inner_tail = tail.buffer(-2.0)
    tab = inner_tail.intersection(Polygon([m + u * 60 - d * 1, m + u * 60 + d * 16, m - u * 60 + d * 16, m - u * 60 - d * 1]))
    tab = max(tab.geoms, key=lambda g: g.area) if tab.geom_type == 'MultiPolygon' else tab
    lugs = unary_union([Point(Jl['P']).buffer(LUGR['P'], 48), Point(Jl['D']).buffer(LUGR['D'], 48),
                        LineString([Jl['P'], Jl['D']]).buffer(LINKW['PD'] / 2)])
    web = unary_union([lugs, tab]).convex_hull.intersection(allowed.buffer(-0.3))
    L4 = unary_union([web, lugs, tab]).buffer(0)
    # lightening window, keep 5 mm webs
    win = L4.buffer(-6.0).difference(Point(Jl['P']).buffer(LUGR['P'] + 4)).difference(Point(Jl['D']).buffer(LUGR['D'] + 4)).difference(tab.buffer(3))
    if not win.is_empty and win.area > 30:
        win = max(win.geoms, key=lambda g: g.area) if win.geom_type == 'MultiPolygon' else win
        L4 = L4.difference(win.buffer(-1).buffer(1))
    holes = [tuple(m + d * 8.0 + u * f) for f in (-5.0, 5.0)]
    for k in ('P', 'D'): L4 = L4.difference(Point(Jl[k]).buffer(HOLE_D / 2, 48))
    for h in holes: L4 = L4.difference(Point(h).buffer(1.6, 32))
    C.update(L4loc=L4, TAILloc=tail, TABholes=holes, TABloc=tab, Jl0=Jl)
    return L4, tail, holes

_link_poly_basic = link_poly
def link_poly(name, J, holes=True):
    if name != 'L4': return _link_poly_basic(name, J, holes)
    L4, tail, h = l4_and_tail_local()
    return l2g_poly(J, L4)
def tail_poly(J):
    L4, tail, h = l4_and_tail_local()
    C = model(); tl = tail.difference(g2l_poly(joints(0.0), Point(roller_c(0.0)).buffer(ROD_D / 2 + 0.05, 48)))
    return l2g_poly(J, tl)
def roller_c(deg):
    pz = model()['poses'][int(deg)] if float(deg).is_integer() else None
    return sc(pz['cR'])
