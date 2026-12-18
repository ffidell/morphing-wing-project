"""Fastener / hole layout shared by CAD exports, drawings and BOM (model mm)."""
import numpy as np, geo, parts
from shapely.geometry import box
G = geo; C = G.model()
inner, foil = C['inner'], C['foil']
XR0, XR1 = parts.XR0, parts.XR1
ANCHOR_Z = [15.0, 85.0, 105.0, 125.0, 190.0]       # belt-lap screws (avoid ribs and mechanism zones)
X_LAP = C['xl'] + 5.0
BULKHEAD_Z = [70.0, 140.0]                           # printed bulkheads in segments A/B (2 mm)
CLEAT_X = [385.0, 420.0]
def y_out(x, top): return parts.y_at(foil, x, top)
def y_in(x, top): return parts.y_at(inner, x, top)
def rib_side(i):   # side of each rib that carries its angles/cleats (+1 = +z face)
    return -1 if i in (2, 5) else +1
def cleats():
    out = []
    for i, (z0, z1) in enumerate(G.RIBS):
        s = rib_side(i); zf = z1 if s > 0 else z0
        for x in CLEAT_X:
            for top in (True, False):
                out.append(dict(rib=i + 1, x=x, top=top, zface=zf, side=s, zscrew=zf + s * 6.0,
                                yscrew=y_out(x, top)))
    return out
def spar_angles():
    out = []
    for i, (z0, z1) in enumerate(G.RIBS):
        s = rib_side(i); zf = z1 if s > 0 else z0
        for top in (True, False):
            y = y_in(356.0, top) + (-7.0 if top else 7.0)
            out.append(dict(rib=i + 1, y=y, zface=zf, side=s, z_spar_hole=zf + s * 7.5, x_rib_hole=356.0))
    return out
def cheek_angles():
    J0 = G.joints(-2.0); yA = J0['A'][1]
    return [dict(z_spar_hole=G.Z_ACT - 12.0 - 7.5, y=(yA - 5.0, yA + 5.0)), dict(z_spar_hole=G.Z_ACT + 12.0 + 7.5, y=(yA - 5.0, yA + 5.0))]
def spar_segB_holes():
    yu = y_in(XR0, True); yl = y_in(XR0, False); ym = 0.5 * (yu + yl)
    return [(z, ym + dy) for z in (52.0, 157.0) for dy in (-(yu - yl) / 2 + 9, (yu - yl) / 2 - 9)]
