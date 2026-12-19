"""ISO-style A3 drawing helpers (matplotlib, paper units = mm)."""
import math, numpy as np, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon as MPoly, FancyArrowPatch, Rectangle, Circle
from matplotlib.path import Path
from shapely.geometry import Polygon
W, H = 420.0, 297.0
FS = 2.835          # pt per mm
def txt(ax, x, y, s, h=2.5, ha='left', va='bottom', rot=0, w='normal', c='k', z=8):
    ax.text(x, y, s, fontsize=h * FS * 1.0, ha=ha, va=va, rotation=rot, fontweight=w, color=c, family='DejaVu Sans', zorder=z)
def sheet(title, number, sheet_no, n_sheets, scale, material='see BOM', note=''):
    fig = plt.figure(figsize=(W / 25.4, H / 25.4))
    ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, W); ax.set_ylim(0, H); ax.axis('off')
    ax.add_patch(Rectangle((20, 10), W - 30, H - 20, fill=False, lw=0.7))
    # title block 180 x 52 (ISO 7200 fields)
    x0, y0, bw, bh = W - 10 - 180, 10, 180, 52
    ax.add_patch(Rectangle((x0, y0), bw, bh, fill=False, lw=0.7))
    rows = [(y0 + 40, 12), (y0 + 28, 12), (y0 + 16, 12), (y0, 16)]
    for y, _ in rows[:-1]: ax.plot([x0, x0 + bw], [y, y], 'k', lw=0.4)
    for xx in (x0 + 60, x0 + 120): ax.plot([xx, xx], [y0, y0 + 40], 'k', lw=0.4)
    def cell(x, y, lab, val, h=2.6, w='normal'):
        txt(ax, x + 1.5, y + 8.0, lab, 1.6, c='0.35'); txt(ax, x + 1.5, y + 2.0, val, h, w=w)
    txt(ax, x0 + 1.5, y0 + 46, 'Morphing trailing-edge flap - 1:5.5 wind-tunnel model  |  INSA Lyon', 1.8, c='0.35')
    txt(ax, x0 + 1.5, y0 + 41.5, title, 3.4, w='bold')
    cell(x0, y0 + 28, 'Drawing no.', number, 2.8, 'bold'); cell(x0 + 60, y0 + 28, 'Scale', scale); cell(x0 + 120, y0 + 28, 'Sheet', '%d / %d' % (sheet_no, n_sheets))
    cell(x0, y0 + 16, 'Material', material, 2.2); cell(x0 + 60, y0 + 16, 'General tolerances', 'ISO 2768-mK (machined)'); cell(x0 + 120, y0 + 16, 'Dimensions', 'mm  (A3, model 1:5.5)')
    cell(x0, y0 + 4, 'Created by', 'L. Grossschupff / Claude', 2.2); cell(x0 + 60, y0 + 4, 'Date', '2026-12-02'); cell(x0 + 120, y0 + 4, 'Status', 'For review')
    # first-angle projection symbol (ISO 5456-2, method E)
    px, py = x0 + 160, y0 + 6
    ax.add_patch(MPoly([[px, py + 1], [px + 8, py - 0.5 + 0], [px + 8, py + 6.5], [px, py + 5]], closed=True, fill=False, lw=0.5))
    ax.add_patch(Circle((px + 13, py + 3), 3, fill=False, lw=0.5)); ax.add_patch(Circle((px + 13, py + 3), 1.4, fill=False, lw=0.5))
    if note: txt(ax, 22, 12.5, note, 1.9, c='0.25')
    return fig, ax
class View:
    def __init__(s, ax, scale, ox, oy, x0=0.0, y0=0.0):
        s.ax, s.k, s.ox, s.oy, s.x0, s.y0 = ax, scale, ox, oy, x0, y0
    def p(s, x, y): return (s.ox + (x - s.x0) * s.k, s.oy + (y - s.y0) * s.k)
    def poly(s, P, fc='none', ec='k', lw=0.5, ls='-', alpha=1.0, z=1):
        geoms = P.geoms if P.geom_type in ('MultiPolygon', 'GeometryCollection') else [P]
        for G in geoms:
            if G.geom_type != 'Polygon' or G.is_empty: continue
            verts, codes = [], []
            for ring in [G.exterior] + list(G.interiors):
                pts = [s.p(*c) for c in ring.coords]
                verts += pts; codes += [Path.MOVETO] + [Path.LINETO] * (len(pts) - 2) + [Path.CLOSEPOLY]
            from matplotlib.patches import PathPatch
            s.ax.add_patch(PathPatch(Path(verts, codes), fc=fc, ec=ec, lw=lw, ls=ls, alpha=alpha, zorder=z))
    def line(s, pts, lw=0.4, c='k', ls='-', z=2):
        a = np.array([s.p(*q) for q in pts]); s.ax.plot(a[:, 0], a[:, 1], color=c, lw=lw, ls=ls, zorder=z)
    def center(s, x, y, r):   # centre mark
        a = s.p(x, y); e = max(1.5, r * s.k + 1.5)
        s.ax.plot([a[0] - e, a[0] + e], [a[1], a[1]], color='0.3', lw=0.25, ls=(0, (6, 2, 1, 2)), zorder=3)
        s.ax.plot([a[0], a[0]], [a[1] - e, a[1] + e], color='0.3', lw=0.25, ls=(0, (6, 2, 1, 2)), zorder=3)
def arrow(ax, a, b, both=True):
    ax.add_patch(FancyArrowPatch(a, b, arrowstyle='<|-|>' if both else '-|>', mutation_scale=4.5, lw=0.35, color='k', shrinkA=0, shrinkB=0, zorder=5))
def dim(V, p1, p2, off, text=None, h=2.2, dec=1, ext=True):
    """aligned dimension between model points p1, p2; off = paper-mm offset normal to the line (left of p1->p2)."""
    a, b = np.array(V.p(*p1)), np.array(V.p(*p2))
    d = b - a; L = np.linalg.norm(d)
    if L < 1e-6: return
    u = d / L; n = np.array([-u[1], u[0]])
    a2, b2 = a + n * off, b + n * off
    ax = V.ax
    if ext:
        for q, q2 in ((a, a2), (b, b2)):
            ax.plot([q[0] + n[0] * np.sign(off) * 0.8, q2[0] + n[0] * np.sign(off) * 1.5], [q[1] + n[1] * np.sign(off) * 0.8, q2[1] + n[1] * np.sign(off) * 1.5], 'k', lw=0.25, zorder=5)
    arrow(ax, tuple(a2), tuple(b2))
    val = np.hypot(p2[0] - p1[0], p2[1] - p1[1])
    s = text if text is not None else ('%.*f' % (dec, val)).rstrip('0').rstrip('.') if dec else '%d' % round(val)
    ang = math.degrees(math.atan2(u[1], u[0]))
    if ang > 90.1 or ang < -89.9: ang += 180
    m = (a2 + b2) / 2 + n * 0.6 * (1 if off >= 0 else -1) + (n * 0 if off >= 0 else -n * 3.2)
    txt(ax, m[0], m[1], s, h, ha='center', va='bottom', rot=ang)
def hdim(V, p1, p2, y_paper_off, text=None, dec=1):   # horizontal (x) dimension
    dim(V, (p1[0], p1[1]), (p2[0], p1[1]), y_paper_off, text, dec=dec)
def leader(ax, a, b, s, h=2.2, ha='left'):
    ax.annotate('', xy=a, xytext=b, arrowprops=dict(arrowstyle='-|>', lw=0.35, mutation_scale=5, color='k'))
    txt(ax, b[0] + (0.8 if ha == 'left' else -0.8), b[1] - 0.8, s, h, ha=ha)
def balloon(ax, a, b, n):
    ax.plot([a[0], b[0]], [a[1], b[1]], 'k', lw=0.3); ax.add_patch(Circle(a, 0.5, color='k'))
    ax.add_patch(Circle(b, 3.0, fill=True, fc='w', ec='k', lw=0.4, zorder=6)); txt(ax, b[0], b[1] - 1.15, str(n), 2.3, ha='center', w='bold')
def table(ax, x, y, cols, rows, h=2.0, rh=4.2, head=True):
    """cols = [(title, width)], rows = list of tuples. (x,y) = top-left."""
    tw = sum(w for _, w in cols); n = len(rows) + (1 if head else 0)
    ax.add_patch(Rectangle((x, y - n * rh), tw, n * rh, fill=False, lw=0.5))
    yy = y
    if head:
        xx = x
        for t, w in cols: txt(ax, xx + 1, yy - rh + 1.1, t, h, w='bold'); xx += w
        yy -= rh; ax.plot([x, x + tw], [yy, yy], 'k', lw=0.5)
    for r in rows:
        xx = x
        for (t, w), v in zip(cols, r): txt(ax, xx + 1, yy - rh + 1.1, str(v), h); xx += w
        yy -= rh; ax.plot([x, x + tw], [yy, yy], 'k', lw=0.15)
    xx = x
    for _, w in cols[:-1]:
        xx += w; ax.plot([xx, xx], [y, y - n * rh], 'k', lw=0.25)
    return y - n * rh
