"""Writes the 2D air region (a disc with the wing section cut out) as a STEP file that Fluent's mesher can read.

Two flat faces that share a rectangle: the near region (around the wing and its wake, where the cells are small)
and the outer region, whose outer edge is two half circles. Wing edges: lower surface, upper surface, blunt trailing edge.
The two surfaces are exact copies of the smoothing spline, not lines between points. Units: mm.
"""
import numpy as np


class _Step:
    def __init__(self):
        self.rows = []

    def add(self, text):
        self.rows.append(text)
        return "#%d" % len(self.rows)

    def point(self, p):
        return self.add("CARTESIAN_POINT('',(%.9g,%.9g,0.))" % (p[0], p[1]))

    def direction(self, d):
        return self.add("DIRECTION('',(%.12g,%.12g,%.12g))" % tuple(d))


def _bezier(spline, ids):
    """Control points of the cubic pieces between knots ids[0]..ids[-1]."""
    t = spline.t[ids]
    f, d = spline(t), spline(t, 1)
    ctrl = [f[0]]
    for i in range(len(t) - 1):
        h = t[i + 1] - t[i]
        ctrl += [f[i] + d[i] * h / 3, f[i + 1] - d[i + 1] * h / 3, f[i + 1]]
    return np.array(ctrl), t


def write_step(path, bodies, radius_mm, centre, near):
    """bodies: list of Spline outlines (one for the morphing wing). Each runs lower TE -> nose -> upper TE.
    near: [x0, x1, y0, y1] of the near region (mm)."""
    s = _Step()
    z, xd = s.direction((0, 0, 1)), s.direction((1, 0, 0))
    vert = {}

    def vertex(p):
        key = (round(p[0], 6), round(p[1], 6))
        if key not in vert:
            vert[key] = s.add("VERTEX_POINT('',%s)" % s.point(p))
        return vert[key]

    def curve_edge(name, a, b, curve):
        return s.add("EDGE_CURVE('%s',%s,%s,%s,.T.)" % (name, vertex(a), vertex(b), curve))

    def use(e, forward=True):
        return s.add("ORIENTED_EDGE('',*,*,%s,%s)" % (e, ".T." if forward else ".F."))

    def edge(name, a, b, curve):
        return use(curve_edge(name, a, b, curve))

    def line(a, b):
        L = np.linalg.norm(b - a)
        return s.add("LINE('',%s,%s)" % (s.point(a), s.add("VECTOR('',%s,1.)" % s.direction((*((b - a) / L), 0)))))

    def loop(edges, kind):
        return s.add("%s('',%s,.T.)" % (kind, s.add("EDGE_LOOP('',(%s))" % ",".join(edges))))

    c = np.array(centre, float)
    ax = s.add("AXIS2_PLACEMENT_3D('',%s,%s,%s)" % (s.point(c), z, xd))
    circ = s.add("CIRCLE('',%s,%.9g)" % (ax, radius_mm))
    e, w = c + [radius_mm, 0], c - [radius_mm, 0]
    x0, x1, y0, y1 = near
    q = [np.array(v, float) for v in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))]
    box = [curve_edge("near", q[i], q[(i + 1) % 4], line(q[i], q[(i + 1) % 4])) for i in range(4)]
    outer = [loop([edge("farfield", e, w, circ), edge("farfield", w, e, circ)], "FACE_OUTER_BOUND"),
             loop([use(b, False) for b in reversed(box)], "FACE_BOUND")]
    bounds = [loop([use(b) for b in box], "FACE_OUTER_BOUND")]

    for sp in bodies:
        n = len(sp.t)
        nose = int(np.argmin(sp.f[:, 0]))
        edges = []
        for name, ids in (("wing_lower", np.arange(0, nose + 1)), ("wing_upper", np.arange(nose, n))):
            P, t = _bezier(sp, ids)
            m = [4] + [3] * (len(t) - 2) + [4]
            cur = s.add("B_SPLINE_CURVE_WITH_KNOTS('',3,(%s),.UNSPECIFIED.,.F.,.F.,(%s),(%s),.UNSPECIFIED.)" % (
                ",".join(s.point(p) for p in P), ",".join(map(str, m)), ",".join("%.9g" % v for v in t)))
            edges.append(edge(name, P[0], P[-1], cur))
        a, b = sp.f[-1], sp.f[0]
        edges.append(edge("wing_te", a, b, line(a, b)))
        bounds.append(loop(edges, "FACE_BOUND"))

    o = s.point((0, 0))
    plane = s.add("PLANE('',%s)" % s.add("AXIS2_PLACEMENT_3D('',%s,%s,%s)" % (o, z, xd)))
    faces = [s.add("ADVANCED_FACE('%s',(%s),%s,.T.)" % (n, ",".join(b), plane)) for n, b in (("near", bounds), ("outer", outer))]
    shell = s.add("SHELL_BASED_SURFACE_MODEL('air',(%s))" % s.add("OPEN_SHELL('air',(%s))" % ",".join(faces)))
    mm = s.add("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))")
    rad = s.add("(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))")
    sr = s.add("(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT())")
    unc = s.add("UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-4),%s,'distance_accuracy_value','')" % mm)
    ctx = s.add("(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((%s))"
                "GLOBAL_UNIT_ASSIGNED_CONTEXT((%s,%s,%s))REPRESENTATION_CONTEXT('',''))" % (unc, mm, rad, sr))
    org = s.add("AXIS2_PLACEMENT_3D('',%s,%s,%s)" % (o, z, xd))
    rep = s.add("MANIFOLD_SURFACE_SHAPE_REPRESENTATION('air',(%s,%s),%s)" % (org, shell, ctx))
    app = s.add("APPLICATION_CONTEXT('automotive design')")
    s.add("APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,%s)" % app)
    prod = s.add("PRODUCT('air','air','',(%s))" % s.add("PRODUCT_CONTEXT('',%s,'mechanical')" % app))
    s.add("PRODUCT_RELATED_PRODUCT_CATEGORY('part',$,(%s))" % prod)
    pd = s.add("PRODUCT_DEFINITION('design','',%s,%s)" % (
        s.add("PRODUCT_DEFINITION_FORMATION('','',%s)" % prod),
        s.add("PRODUCT_DEFINITION_CONTEXT('part definition',%s,'design')" % app)))
    s.add("SHAPE_DEFINITION_REPRESENTATION(%s,%s)" % (s.add("PRODUCT_DEFINITION_SHAPE('','',%s)" % pd), rep))

    with open(path, "w", newline="\n") as f:
        f.write("ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('2D air region'),'2;1');\n"
                "FILE_NAME('air.stp','',(''),(''),'','','');\n"
                "FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));\nENDSEC;\nDATA;\n")
        for i, r in enumerate(s.rows, 1):
            f.write("#%d=%s;\n" % (i, r))
        f.write("ENDSEC;\nEND-ISO-10303-21;\n")
