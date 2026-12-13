"""Phase 6: the scaled physical model as an editable SolidWorks assembly.

Called by run_model.m:   python sw_model.py <output folder>
<output folder>/model_data.json      full-size geometry from Phase 3 (mm, wing frame: x along the chord, y up)
<output folder>/model_parameters.txt the shared SolidWorks global variables (scale, hardware toggle, thicknesses)

Every sketch point is a real dimension, measured from a datum point in the same sketch, and every dimension is
driven by an equation such as   (2760) * "scale" + (-0.1191) * ( "shell_t" + "skin_t" ).
So editing model_parameters.txt and rebuilding (Ctrl+Q) changes the whole model. Nothing is fixed coordinates.
Assembly frame: x along the chord from the leading edge, y up, z along the span (0 at one end).
"""
import json
import math
import os
import re
import sys

import pythoncom
import win32com.client
from win32com.client import VARIANT

OUT = os.path.abspath(sys.argv[1])
D = json.load(open(os.path.join(OUT, "model_data.json"), encoding="utf-8"))
PF = os.path.join(OUT, "model_parameters.txt")
PRE = D["prefix"]
BELT = D.get("skin_type", "rubber_slot") == "belt"   # 13 Dec 2026: roller-belt skin (else hidden rubber / slots)
BOLTS = bool(D.get("make_bolts", True))                 # m6_settings s.make_bolts: bolt + nut parts in the assembly
BELT_DIMS = "--belt-fixed" not in sys.argv[2:]          # --belt-fixed: belt sketches without dimensions (fast build)
NONE = VARIANT(pythoncom.VT_DISPATCH, None)
mm = 0.001
X0, Y0 = 100.0, 1000.0          # datum point of every sketch, full size: (-100, -1000) mm, so all dims stay positive


# ---------------------------------------------------------------------------------------------------------------
# Global variables: evaluate model_parameters.txt in Python too, to place the geometry before the equations solve
# ---------------------------------------------------------------------------------------------------------------
def read_globals(path):
    gv = {}
    for raw in open(path, encoding="utf-8"):
        line = raw.split("'")[0].strip()
        if "=" not in line or not line.startswith('"'):
            continue
        name, expr = line.split("=", 1)
        name = name.strip().strip('"')
        py = re.sub(r'"([^"]+)"', lambda m: "gv[%r]" % m.group(1), expr)
        py = py.replace("IIF", "iif")
        gv[name] = eval(py, {"gv": gv, "iif": lambda c, a, b: a if c else b, "sqr": math.sqrt})
    return gv


GV = read_globals(PF)


def ev(expr):
    """Numeric value of an equation expression (same syntax as SolidWorks) with the current globals."""
    py = re.sub(r'"([^"]+)"', lambda m: "GV[%r]" % m.group(1), expr).replace("IIF", "iif")
    return eval(py, {"GV": GV, "iif": lambda c, a, b: a if c else b})


S = GV["scale"]
sw = win32com.client.Dispatch("SldWorks.Application")
sw.Visible = True
sw.SetUserPreferenceToggle(10, False)          # do not ask for dimension values
sw.CommandInProgress = True                    # 13 Dec 2026: faster API calls from outside SolidWorks


def errs():
    return (VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0), VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0))


def close_previous():
    for d in (sw.GetDocuments or []):
        path = d.GetPathName or ""
        if path.lower().startswith(OUT.lower()):
            sw.CloseDoc(d.GetTitle)


close_previous()


# ---------------------------------------------------------------------------------------------------------------
# Points: full-size position + an optional offset in real millimetres along a fixed unit vector
# ---------------------------------------------------------------------------------------------------------------
def lit(v):
    """A number for a SolidWorks equation. SolidWorks 2025 rejects an equation containing the literal 2000
    (tested: 1999.065, 2000.5, 1000 * 2 all work, 2000 and 2000.000000 do not), so that value is written as 1000 * 2."""
    if abs(abs(v) - 2000) < 5e-7:
        return "( %s1000 * 2 )" % ("-" if v < 0 else "")
    return "( %.6f )" % v


class Pt:
    def __init__(self, x, y, n=(0.0, 0.0), off=None):
        self.x, self.y, self.n, self.off = float(x), float(y), (float(n[0]), float(n[1])), off

    def model(self):
        o = ev(self.off) if self.off else 0.0
        return self.x * S + self.n[0] * o, self.y * S + self.n[1] * o

    def exprs(self):
        hx = '%s * "scale"' % lit(self.x + X0)
        vy = '%s * "scale"' % lit(self.y + Y0)
        if self.off:
            if abs(self.n[0]) > 1e-12:
                hx += ' + %s * ( %s )' % (lit(self.n[0]), self.off)
            if abs(self.n[1]) > 1e-12:
                vy += ' + %s * ( %s )' % (lit(self.n[1]), self.off)
        return hx, vy


def off(points, normals, expr):
    return [Pt(p[0], p[1], n, expr) for p, n in zip(points, normals)]


# ---------------------------------------------------------------------------------------------------------------
# Part with equations linked to model_parameters.txt
# ---------------------------------------------------------------------------------------------------------------
class Part:
    def __init__(self, name):
        self.name = name
        self.doc = sw.NewDocument(sw.GetUserPreferenceStringValue(8), 0, 0, 0)
        self.sm, self.fm, self.ext = self.doc.SketchManager, self.doc.FeatureManager, self.doc.Extension
        self.eq = self.doc.GetEquationMgr
        self.eq.FilePath = PF
        self.eq.LinkToFile = True
        self.eq.UpdateValuesFromExternalEquationFile
        self.pending = []            # (display dimension, expression), added after each sketch is named
        planes = []
        f = self.doc.FirstFeature
        while f is not None:
            if f.GetTypeName2 == "RefPlane":
                planes.append(f)
            f = f.GetNextFeature
        self.front, self.top, self.right = planes[0], planes[1], planes[2]
        try:                                         # 13 Dec 2026: no redraw while building (speed)
            self.doc.ActiveView.EnableGraphicsUpdate = False
        except Exception:
            pass

    def color(self, rgb):
        self.doc.MaterialPropertyValues = VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_R8,
                                                  list(rgb) + [1.0, 1.0, 0.4, 0.3, 0.0, 0.0])

    def sketch(self, name):
        return Sk(self, name)

    def add_eq(self, dim_obj, expr):
        full = dim_obj.GetDimension2(0).FullName           # e.g. D3@Prof@Part1.Part
        short = "@".join(full.split("@")[:2])
        if self.eq.Add2(-1, '"%s" = %s' % (short, expr), False) < 0:
            print("  EQUATION REJECTED in %s: %s = %s" % (self.name, short, expr), flush=True)

    def feature_dim(self, feat, value_mm, expr, tol=1e-4):
        """Attach an equation to the feature dimension whose current value is value_mm (e.g. an extrusion depth)."""
        dd = feat.GetFirstDisplayDimension
        while dd is not None:
            dm = dd.GetDimension2(0)
            own = "@%s@" % feat.Name in dm.FullName      # an extrusion also lists its sketch's dimensions: skip those
            if own and abs(dm.SystemValue * 1000 - value_mm) < tol:
                self.add_eq(dd, expr)
                return True
            dd = feat.GetNextDisplayDimension(dd)
        print("  note: no dimension of %s equals %.4f mm" % (feat.Name, value_mm), flush=True)
        return False

    def extrude(self, sketch_name, label, depth_expr, reverse=False, merge=True):
        depth = ev(depth_expr)
        self.doc.ClearSelection2(True)
        self.doc.FeatureByName(sketch_name).Select2(False, 0)
        feat = self.fm.FeatureExtrusion3(True, False, reverse, 0, 0, depth * mm, 0, False, False, False, False, 0, 0,
                                         False, False, False, False, merge, True, True, 0, 0, False)
        if feat is None:
            raise RuntimeError("%s: extrusion %s failed" % (self.name, label))
        feat.Name = label
        self.feature_dim(feat, depth, depth_expr)
        return feat

    def cut_through(self, sketch_name, label):
        self.doc.ClearSelection2(True)
        self.doc.FeatureByName(sketch_name).Select2(False, 0)
        # through all in both directions (the sketch sits on the face the body grows from)
        feat = self.fm.FeatureCut4(False, False, False, 1, 1, 0.01, 0.01, False, False, False, False, 0, 0,
                                   False, False, False, False, False, True, True, False, False, False, 0, 0, False, False)
        if feat is None:
            raise RuntimeError("%s: cut %s failed" % (self.name, label))
        feat.Name = label
        return feat

    def plane(self, label, base, dist_expr):
        d = ev(dist_expr)
        self.doc.ClearSelection2(True)
        base.Select2(False, 0)
        pl = self.fm.InsertRefPlane(8, d * mm, 0, 0, 0, 0)
        if pl is None:
            raise RuntimeError("%s: plane %s failed" % (self.name, label))
        pl.Name = label
        self.feature_dim(pl, d, dist_expr)
        return pl

    def axis(self, label, sketch_point):
        self.doc.ClearSelection2(True)
        sketch_point.Select4(True, NONE)
        self.front.Select2(True, 0)
        if not self.doc.InsertAxis2(True):
            raise RuntimeError("%s: axis %s failed" % (self.name, label))
        f = self.doc.FeatureByPositionReverse(0)
        f.Name = label

    def finish(self, show=()):
        try:
            self.doc.ActiveView.EnableGraphicsUpdate = True
        except Exception:
            pass
        self.eq.EvaluateAll
        self.doc.ForceRebuild3(False)
        f = self.doc.FirstFeature
        while f is not None:                               # hide sketches except the ones asked for
            if f.GetTypeName2 == "ProfileFeature" and f.Name not in show:
                f.Select2(False, 0)
                self.doc.BlankSketch()
            f = f.GetNextFeature
        self.doc.ClearSelection2(True)
        self.doc.ForceRebuild3(False)
        bad = []
        w = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_BOOL, False)
        f = self.doc.FirstFeature
        while f is not None:
            if f.GetErrorCode2(w):
                bad.append(f.Name)
            f = f.GetNextFeature
        self.path = os.path.join(OUT, self.name + ".SLDPRT")
        e, w2 = errs()
        if not self.ext.SaveAs(self.path, 0, 1, NONE, e, w2):
            raise RuntimeError("save failed: " + self.path)
        print("built %s%s" % (self.name, ("  (features with errors: %s)" % ", ".join(bad)) if bad else ""), flush=True)
        return self


class Sk:
    """A sketch on the Front plane. Geometry is drawn at its current model position, then every point is
    dimensioned from the datum point Z and every dimension gets its equation."""

    def __init__(self, part, name):
        self.p, self.name = part, name
        self.pts = []                  # Pt specs to dimension
        self.circles = []              # (segment, Pt centre, diameter expr)
        self.merges = []               # (x, y) model positions where two segments meet
        part.doc.ClearSelection2(True)
        part.front.Select2(False, 0)
        part.sm.InsertSketch(True)
        part.sm.AddToDB = True
        self.Z = part.sm.CreatePoint(-X0 * S * mm, -Y0 * S * mm, 0)

    def line(self, a, b):
        (x1, y1), (x2, y2) = a.model(), b.model()
        seg = self.p.sm.CreateLine(x1 * mm, y1 * mm, 0, x2 * mm, y2 * mm, 0)
        if seg is None:
            raise RuntimeError("%s: line failed" % self.name)
        self.pts += [a, b]
        return seg

    def spline(self, pts):
        flat = []
        for q in pts:
            x, y = q.model()
            flat += [x * mm, y * mm, 0.0]
        seg = self.p.sm.CreateSpline2(VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_R8, flat), True)
        if seg is None:
            raise RuntimeError("%s: spline failed" % self.name)
        self.pts += list(pts)
        return seg

    def chain(self, parts):
        """Closed contour from a list of ('line', a, b) / ('spline', [pts]); consecutive ends must meet."""
        for item in parts:
            if item[0] == "line":
                self.line(item[1], item[2])
            else:
                self.spline(item[1])
        for item in parts:                     # every junction gets merged
            q = item[2] if item[0] == "line" else item[1][-1]
            self.merges.append(q.model())

    def polygon(self, pts):
        n = len(pts)
        for i in range(n):
            self.line(pts[i], pts[(i + 1) % n])
            self.merges.append(pts[i].model())

    def circle(self, c, dia_expr):
        x, y = c.model()
        seg = self.p.sm.CreateCircleByRadius(x * mm, y * mm, 0, ev(dia_expr) / 2 * mm)
        if seg is None:
            raise RuntimeError("%s: circle failed" % self.name)
        self.circles.append((seg, c, dia_expr))
        self.pts.append(c)
        return seg

    def point(self, c):
        x, y = c.model()
        sp = self.p.sm.CreatePoint(x * mm, y * mm, 0)
        self.pts.append(c)
        return sp

    def _points(self):
        return [q for q in self.p.sm.ActiveSketch.GetSketchPoints2]

    def _near(self, allp, x, y):
        best, bd = None, 1e9
        for q in allp:
            d = (q.X - x * mm) ** 2 + (q.Y - y * mm) ** 2
            if d < bd:
                best, bd = q, d
        return best, math.sqrt(bd) / mm

    def close(self, dims=True):
        doc, sm = self.p.doc, self.p.sm
        # merge coincident ends (lines and splines drawn separately)
        for (x, y) in self.merges:
            allp = self._points()
            near = sorted(allp, key=lambda q: (q.X - x * mm) ** 2 + (q.Y - y * mm) ** 2)
            cl = [q for q in near if math.hypot(q.X - x * mm, q.Y - y * mm) < 1e-6]
            if len(cl) >= 2:
                doc.ClearSelection2(True)
                cl[0].Select4(True, NONE)
                cl[1].Select4(True, NONE)
                doc.SketchAddConstraints("sgMERGEPOINTS")
        sm.AddToDB = False
        if not dims:          # fixed geometry at the current scale (fast; does not follow later edits of "scale")
            sm.InsertSketch(True)
            doc.FeatureByPositionReverse(0).Name = self.name
            return self.name
        # dimension the datum from the origin
        dims = []

        def sel(*objs):
            doc.ClearSelection2(True)
            for o in objs:
                if o == "origin":
                    self.p.ext.SelectByID2("Point1@Origin", "EXTSKETCHPOINT", 0, 0, 0, True, 0, NONE, 0)
                else:
                    o.Select4(True, NONE)

        sel(self.Z, "origin")
        dims.append((doc.AddHorizontalDimension2(-X0 * S * mm / 2, -Y0 * S * mm * 1.05, 0), '%s * "scale"' % lit(X0)))
        sel(self.Z, "origin")
        dims.append((doc.AddVerticalDimension2(-X0 * S * mm * 1.5, -Y0 * S * mm / 2, 0), '%s * "scale"' % lit(Y0)))
        # every distinct point: horizontal and vertical distance from Z
        done = []
        allp = self._points()
        for q in self.pts:
            x, y = q.model()
            if any(math.hypot(x - a, y - b) < 1e-4 for a, b in done):
                continue
            done.append((x, y))
            sp, dist = self._near(allp, x, y)
            if sp is None or dist > 1e-3:
                print("  note: %s: no sketch point at (%.3f, %.3f)" % (self.name, x, y), flush=True)
                continue
            hx, vy = q.exprs()
            sel(self.Z, sp)
            dims.append((doc.AddHorizontalDimension2((x - 3) * mm, (-Y0 * S - 5) * mm, 0), hx))
            sel(self.Z, sp)
            dims.append((doc.AddVerticalDimension2((-X0 * S - 5) * mm, (y - 3) * mm, 0), vy))
        for seg, c, dexpr in self.circles:
            x, y = c.model()
            sel(seg)
            dims.append((doc.AddDimension2((x + ev(dexpr)) * mm, (y + ev(dexpr)) * mm, 0), dexpr))
        sm.InsertSketch(True)
        f = doc.FeatureByPositionReverse(0)
        f.Name = self.name
        nd = 0
        for dd, expr in dims:
            if dd is not None:
                self.p.add_eq(dd, expr)
                nd += 1
        if nd < len(dims):
            print("  note: %s: %d of %d dimensions could not be placed" % (self.name, len(dims) - nd, len(dims)), flush=True)
        return self.name


# ---------------------------------------------------------------------------------------------------------------
# Data helpers
# ---------------------------------------------------------------------------------------------------------------
PIN = D["pins"]
P = lambda k: Pt(PIN[k][0], PIN[k][1])


def arr(a):
    return [list(map(float, r)) for r in a]


def unit(a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    L = math.hypot(dx, dy)
    return dx / L, dy / L


def bar(sk, a, b, w_expr):
    """Rectangle of width w_expr (real mm) from full-size point a to b."""
    ux, uy = unit(a, b)
    n = (-uy, ux)
    m = (uy, -ux)
    half = "( %s ) / 2" % w_expr
    sk.polygon([Pt(a[0], a[1], n, half), Pt(b[0], b[1], n, half), Pt(b[0], b[1], m, half), Pt(a[0], a[1], m, half)])


def wmax(*pins):
    """Bar width: twice the largest lug radius of its pins."""
    if len(pins) == 1:
        return '2 * "lug_%s"' % pins[0]
    a, b = pins[0], pins[1]
    return 'IIF ( "lug_%s" > "lug_%s" , 2 * "lug_%s" , 2 * "lug_%s" )' % (a, b, a, b)


# ---------------------------------------------------------------------------------------------------------------
# Parts
# ---------------------------------------------------------------------------------------------------------------
def link_part(name, layer_t, color, bars, ends, holes, extra=None):
    """bars: [(pinA, pinB)] full stadium bars; ends: [(pin, trim point)] bars ending in the plate;
    holes: pins with a hole and an axis; extra: list of Pt polygons (plate)."""
    pt = Part(name)
    pt.color(color)
    k = 0
    for a, b in bars:
        k += 1
        w = wmax(a, b)
        sk = pt.sketch("Bar%d_%s%s_Sketch" % (k, a, b)); bar(sk, PIN[a], PIN[b], w); sk.close()
        pt.extrude("Bar%d_%s%s_Sketch" % (k, a, b), "Bar_%s%s" % (a, b), '"%s"' % layer_t)
        for q in (a, b):
            sk = pt.sketch("Lug%d_%s_Sketch" % (k, q)); sk.circle(P(q), w); sk.close()
            pt.extrude("Lug%d_%s_Sketch" % (k, q), "Lug%d_%s" % (k, q), '"%s"' % layer_t)
    for a, tp in ends:
        k += 1
        w = wmax(a)
        sk = pt.sketch("Bar%d_%s_Sketch" % (k, a)); bar(sk, PIN[a], tp, w); sk.close()
        pt.extrude("Bar%d_%s_Sketch" % (k, a), "Bar%d_%s_to_plate" % (k, a), '"%s"' % layer_t)
    if extra:
        sk = pt.sketch("Plate_Sketch"); sk.polygon(extra); sk.close()
        pt.extrude("Plate_Sketch", "Tail_plate", '"%s"' % layer_t)
    sk = pt.sketch("Holes_Sketch")
    for q in holes:
        sk.circle(P(q), '"hole_%s"' % q)
    sk.close()
    pt.cut_through("Holes_Sketch", "Pin_holes")
    sk = pt.sketch("Pivots")
    pts = {q: sk.point(P(q)) for q in holes}
    sk.close()
    for q in holes:                       # sketch points are re-found by position (the sketch was rebuilt)
        pass
    _axes(pt, "Pivots", holes)
    return pt.finish()


def _axes(pt, sketch_name, pins):
    """Reference axes Axis_<pin> through the pivot points of sketch_name, normal to the Front plane."""
    pt.doc.ForceRebuild3(False)
    skf = pt.doc.FeatureByName(sketch_name)
    sk = skf.GetSpecificFeature2
    pts = list(sk.GetSketchPoints2)
    for q in pins:
        x, y = PIN[q][0] * S, PIN[q][1] * S
        sp = min(pts, key=lambda r: (r.X - x * mm) ** 2 + (r.Y - y * mm) ** 2)
        pt.axis("Axis_" + q, sp)


def slider_part():
    pt = Part(PRE + "_Link1_Slider")
    pt.color((0.9, 0.55, 0.1))
    a = PIN["A"]
    hl, hh = '2 * "lug_A"', '"lug_A"'
    sk = pt.sketch("Block_Sketch")
    sk.polygon([Pt(a[0], a[1], (-1, -1), None)])  if False else None
    pts = [Pt(a[0], a[1], (-2, -1), '"lug_A"'), Pt(a[0], a[1], (2, -1), '"lug_A"'),
           Pt(a[0], a[1], (2, 1), '"lug_A"'), Pt(a[0], a[1], (-2, 1), '"lug_A"')]
    sk.polygon(pts)
    sk.close()
    pt.extrude("Block_Sketch", "Carriage", '"t_S"')
    sk = pt.sketch("Holes_Sketch"); sk.circle(P("A"), '"hole_A"'); sk.close()
    pt.cut_through("Holes_Sketch", "Pin_hole_A")
    sk = pt.sketch("Pivots"); sk.point(P("A")); sk.close()
    _axes(pt, "Pivots", ["A"])
    return pt.finish()


def link4_part():
    l4 = D["l4"]
    fx, fu, fl = l4["fit_x"], l4["fit_up"], l4["fit_lo"]
    ru, rl, nu, nl = arr(l4["rib_up"]), arr(l4["rib_lo"]), arr(l4["rib_nu"]), arr(l4["rib_nl"])
    fo = '"skin_t" + "fit_clear"'
    to = '"tail_t" + "fit_clear"'
    top = [Pt(x, y, (0, -1), fo) for x, y in zip(fx[:-1], fu[:-1])] + off(ru, nu, to)
    bot = [Pt(x, y, (0, 1), fo) for x, y in zip(fx[:-1], fl[:-1])] + off(rl, nl, to)
    plate = top + bot[::-1]
    trim = l4["trim"]
    return link_part(PRE + "_Link4_PD_Tail", "t_L4", (0.85, 0.2, 0.25), [("P", "D")],
                     [("D", trim["DT"]), ("P", trim["PT"]), ("P", trim["PE"])], ["P", "D"], plate)


def wing_fixed_part():
    pt = Part(PRE + "_Wing_fixed")
    pt.color((0.75, 0.75, 0.78))
    fx = D["fix"]
    ch = arr(fx["up"]) + arr(fx["lo"])[1:]
    n = arr(fx["n"])
    outer = [Pt(p[0], p[1]) for p in ch]
    inner = off(ch, n, '"shell_t"')
    sk = pt.sketch("Shell_Sketch")
    sk.chain([("spline", outer), ("line", outer[-1], inner[-1]), ("spline", inner[::-1]), ("line", inner[0], outer[0])])
    sk.close()
    pt.extrude("Shell_Sketch", "Fixed_skin", '"span"')
    for j, lab in (("up", "Upper"), ("lo", "Lower")):
        sl = D["slot"][j]
        Ps, Ns = arr(sl["P"]), arr(sl["n"])
        if BELT:      # clamp plate: the belt tongue is held between the shell and this plate (no gap)
            a = '"shell_t" + "skin_t"'
            b = '2 * "shell_t" + "skin_t"'
            nmf = "Belt_clamp_%s" % lab
        else:
            a = '"shell_t" + 2 * "slot_gap" + "skin_t"'
            b = '2 * "shell_t" + 2 * "slot_gap" + "skin_t"'
            nmf = "Slot_guide_%s" % lab
        w1, w2 = off(Ps, Ns, a), off(Ps, Ns, b)
        sk = pt.sketch(nmf + "_Sketch")
        sk.chain([("spline", w1), ("line", w1[-1], w2[-1]), ("spline", w2[::-1]), ("line", w2[0], w1[0])])
        sk.close()
        pt.extrude(nmf + "_Sketch", nmf, '"span"', merge=False)
    return pt.finish()


def tail_part():
    pt = Part(PRE + "_Tail")
    pt.color((0.7, 0.25, 0.25))
    tl = D["tail"]
    if BELT:      # under the belt: outline inset by the belt + clearance, ends one belt thickness ahead of the roller
        bt = D["btail"]
        up, lo, nu, nl = arr(bt["up"]), arr(bt["lo"]), arr(bt["nu"]), arr(bt["nl"])
        oo = '"skin_t" + "fit_clear"'
    else:
        up, lo, nu, nl = arr(tl["up"]), arr(tl["lo"]), arr(tl["nu"]), arr(tl["nl"])
        oo = None
    cut = ev(oo) if oo else 0.0
    io = ('%s + "tail_t"' % oo) if oo else '"tail_t"'
    # the shell becomes solid where the tail is thinner than 2 walls + 2 mm (fixed at build time)
    lim = 2 * GV["tail_t"] + 2 + 2 * cut
    tx, th = tl["thick_x"], tl["thick"]
    xs = next((x for x, t in zip(tx, th) if t * S < lim and x > up[0][0]), up[-1][0])
    iu = [i for i, p in enumerate(up) if p[0] < xs]
    il = [i for i, p in enumerate(lo) if p[0] < xs]
    outer_u = off(up, nu, oo) if oo else [Pt(*p) for p in up]
    outer_l = off(lo, nl, oo) if oo else [Pt(*p) for p in lo]
    inner_u = [Pt(up[i][0], up[i][1], nu[i], io) for i in iu]
    inner_l = [Pt(lo[i][0], lo[i][1], nl[i], io) for i in il]
    sk = pt.sketch("Shell_Sketch")
    sk.chain([("spline", outer_u), ("line", outer_u[-1], outer_l[0]), ("spline", outer_l),
              ("line", outer_l[-1], inner_l[-1]), ("spline", inner_l[::-1]) if False else ("spline", sorted(inner_l, key=lambda q: q.x)),
              ("line", max(inner_l, key=lambda q: q.x), max(inner_u, key=lambda q: q.x)),
              ("spline", sorted(inner_u, key=lambda q: -q.x)), ("line", inner_u[0], outer_u[0])])
    sk.close()
    pt.extrude("Shell_Sketch", "Tail_shell", '"span"')
    return pt.finish()


def set_skin_configs(doc, feat_names, configs):
    """In each configuration flap_xx only the extrusion Skin_xx is unsuppressed (Default shows none).
    Done configuration by configuration with select + suppress, which acts on the active configuration."""
    for c in ["Default"] + list(configs):
        doc.ShowConfiguration2(c)
        for fn in feat_names:
            doc.ClearSelection2(True)
            doc.Extension.SelectByID2(fn, "BODYFEATURE", 0, 0, 0, False, 0, NONE, 0)
            if c == "flap_" + fn.split("_", 1)[1]:
                doc.EditUnsuppress2
            else:
                doc.EditSuppress2
    doc.ClearSelection2(True)
    doc.ShowConfiguration2("flap_p0")


def skin_part(j, label):
    pt = Part(PRE + "_Skin_%s" % label)
    pt.color((0.15, 0.15, 0.15))
    feats = []
    a1 = '"shell_t" + "slot_gap"'
    a2 = '"shell_t" + "slot_gap" + "skin_t"'
    for c in D["skin"][j]:
        dl = c["delta"]
        tag = ("m%d" % -dl) if dl < 0 else ("p%d" % dl)
        sp, sn = arr(c["slot"]), arr(c["nslot"])
        fl, fn = arr(c["flex"]), arr(c["nflex"])
        so, si = off(sp, sn, a1), off(sp, sn, a2)          # inner end -> mouth (outer face, inner face)
        # mouth -> tail point (outer face). The first flex point (on the surface at the mouth) is skipped so the
        # skin ramps from inside the slot up to the surface over one flex step instead of a sharp jog.
        fo = [Pt(*p) for p in fl[1:]]
        fi = off(fl[1:], fn[1:], '"skin_t"')
        name = "Skin_%s_Sketch" % tag
        sk = pt.sketch(name)
        sk.chain([("spline", so), ("line", so[-1], fo[0]), ("spline", fo), ("line", fo[-1], fi[-1]),
                  ("spline", fi[::-1]), ("line", fi[0], si[-1]), ("spline", si[::-1]), ("line", si[0], so[0])])
        sk.close()
        f = pt.extrude(name, "Skin_" + tag, '"span"', merge=False)
        feats.append(("flap_" + tag, f))
    # one configuration per flap angle, each showing its own skin
    names = [n for n, _ in feats]
    for n in names:
        pt.doc.AddConfiguration3(n, "skin at this flap angle", "", 0)
    set_skin_configs(pt.doc, [f.Name for _, f in feats], names)
    pt.skin_configs = names
    return pt.finish()


def belt_part():
    """Belt skin (13 Dec 2026): one closed TPU belt per flap angle (a configuration each, like the slot skins).
    Upper tongue clamped under the fixed skin -> flexible zone -> over the tail -> round the roller -> back along
    the lower side -> lower tongue. Outer face on the airfoil / flexible-skin line, thickness "skin_t" inward."""
    pt = Part(PRE + "_Belt")
    pt.color((0.15, 0.15, 0.15))
    a1, a2 = '"shell_t"', '"shell_t" + "skin_t"'
    cu, cun = arr(D["slot"]["up"]["P"])[::-1], arr(D["slot"]["up"]["n"])[::-1]   # inner end -> mouth
    cl, cln = arr(D["slot"]["lo"]["P"]), arr(D["slot"]["lo"]["n"])               # mouth -> inner end
    so_u, si_u = off(cu, cun, a1), off(cu, cun, a2)
    so_l, si_l = off(cl, cln, a1), off(cl, cln, a2)
    feats = []
    for c in D["belt"]:
        dl = c["delta"]
        tag = ("m%d" % -dl) if dl < 0 else ("p%d" % dl)
        up, nup = arr(c["up"]), arr(c["nup"])
        ar, nar = arr(c["arc"]), arr(c["narc"])
        lo, nlo = arr(c["lo"]), arr(c["nlo"])
        # the first point at U0 and the last at L0 are skipped: the belt ramps from its tongue to the surface
        fo_u, fi_u = [Pt(*p) for p in up[1:]], off(up[1:], nup[1:], '"skin_t"')
        ao, ai = [Pt(*p) for p in ar], off(ar, nar, '"skin_t"')
        fo_l, fi_l = [Pt(*p) for p in lo[:-1]], off(lo[:-1], nlo[:-1], '"skin_t"')
        name = "Belt_%s_Sketch" % tag
        sk = pt.sketch(name)
        sk.chain([("spline", so_u), ("line", so_u[-1], fo_u[0]), ("spline", fo_u), ("spline", ao), ("spline", fo_l),
                  ("line", fo_l[-1], so_l[0]), ("spline", so_l), ("line", so_l[-1], si_l[-1]), ("spline", si_l[::-1]),
                  ("line", si_l[0], fi_l[-1]), ("spline", fi_l[::-1]), ("spline", ai[::-1]), ("spline", fi_u[::-1]),
                  ("line", fi_u[0], si_u[-1]), ("spline", si_u[::-1]), ("line", si_u[0], so_u[0])])
        sk.close(dims=BELT_DIMS)
        f = pt.extrude(name, "Belt_" + tag, '"span"', merge=False)
        feats.append(("flap_" + tag, f))
    names = [n for n, _ in feats]
    for n in names:
        pt.doc.AddConfiguration3(n, "belt at this flap angle", "", 0)
    set_skin_configs(pt.doc, [f.Name for _, f in feats], names)
    pt.skin_configs = names
    return pt.finish()


def roller_part():
    """Belt skin: the trailing-edge roller (diameter = trailing-edge thickness x scale - 2 belt thicknesses). It moves
    with the tail; its axle / end supports are left to you (like the interior structure)."""
    pt = Part(PRE + "_Roller")
    pt.color((0.55, 0.55, 0.6))
    r = D["roller"]
    cen = Pt(float(r["c"][0]), float(r["c"][1]))
    sk = pt.sketch("Roller_Sketch"); sk.circle(cen, '%s * "scale" - 2 * "skin_t"' % lit(float(r["TE"]))); sk.close()
    pt.extrude("Roller_Sketch", "Roller", '"span"')
    return pt.finish()


def bolt_part(q):
    pt = Part(PRE + "_Bolt_%s" % q)
    pt.color((0.35, 0.35, 0.38))
    c = PIN[q]
    hexv = [Pt(c[0], c[1], (math.cos(math.radians(30 + 60 * i)), math.sin(math.radians(30 + 60 * i))),
               '0.92376 * "d_%s"' % q) for i in range(6)]
    sk = pt.sketch("Head_Sketch"); sk.polygon(hexv); sk.close()
    pt.extrude("Head_Sketch", "Head", '0.7 * "d_%s"' % q, reverse=True)
    sk = pt.sketch("Shank_Sketch"); sk.circle(P(q), '"d_%s"' % q); sk.close()
    pt.extrude("Shank_Sketch", "Shank", '"len_%s"' % q)
    sk = pt.sketch("Pivots"); sk.point(P(q)); sk.close()
    _axes(pt, "Pivots", [q])
    return pt.finish()


def nut_part(q):
    pt = Part(PRE + "_Nut_%s" % q)
    pt.color((0.35, 0.35, 0.38))
    c = PIN[q]
    hexv = [Pt(c[0], c[1], (math.cos(math.radians(30 + 60 * i)), math.sin(math.radians(30 + 60 * i))),
               '0.92376 * "d_%s"' % q) for i in range(6)]
    sk = pt.sketch("Nut_Sketch"); sk.polygon(hexv); sk.circle(P(q), '"d_%s"' % q); sk.close()
    pt.extrude("Nut_Sketch", "Nut", '0.8 * "d_%s"' % q)
    sk = pt.sketch("Pivots"); sk.point(P(q)); sk.close()
    _axes(pt, "Pivots", [q])
    return pt.finish()


NM = int(D["info"]["n_mech"])


def skeleton_part():
    pt = Part(PRE + "_Skeleton")
    sk = pt.sketch("Pivots"); sk.point(P("O")); sk.point(P("C")); sk.close()
    _axes(pt, "Pivots", ["O", "C"])
    for m in range(1, NM + 1):
        zb = '"zb%d"' % m
        for lab, e in (("G", '%s - "layer_gap" - "ground_t"' % zb), ("L1", zb), ("L2", '%s + "t1" + "layer_gap"' % zb),
                       ("T2", '%s + "t1" + "layer_gap" + "t2"' % zb), ("L3", '%s + "t1" + "t2" + 2 * "layer_gap"' % zb),
                       ("T3", '%s + "H"' % zb), ("GT", '%s + "H" + "layer_gap" + "ground_t"' % zb)):
            pt.plane("M%d_%s" % (m, lab), pt.front, e)
    pt.plane("Drive_ref", pt.right, '%s * "scale" + 100' % lit(D["info"]["chord"]))
    if BELT:
        return pt.finish()
    # reference: rubber straps (strip end at 0 deg -> anchor limit) along the skin
    sk = pt.sketch("Rubber_reference")
    for j in ("up", "lo"):
        r = arr(D["rubber"][j]["P"])
        nn = arr(D["slot"][j]["n"])[0]
        pts = [Pt(x, y, nn, '"shell_t" + "slot_gap"') for x, y in r]
        for i in range(len(pts) - 1):
            seg = sk.line(pts[i], pts[i + 1])
            seg.ConstructionGeometry = True
            sk.merges.append(pts[i + 1].model())
    sk.close()
    return pt.finish(show=("Rubber_reference",))


def empty_part(name):
    pt = Part(name)
    return pt.finish()


# ---------------------------------------------------------------------------------------------------------------
# Build the parts
# ---------------------------------------------------------------------------------------------------------------
# "--resume" (third argument) keeps parts already saved in the output folder and builds only the missing ones.
RESUME = "--resume" in sys.argv[2:]


class Kept:
    def __init__(self, name, path):
        self.name, self.path = name, path


def make(name, fn, *a):
    path = os.path.join(OUT, name + ".SLDPRT")
    if RESUME and os.path.exists(path):
        print("kept %s" % name, flush=True)
        return Kept(name, path)
    return fn(*a)


parts = {}
parts["skel"] = make(PRE + "_Skeleton", skeleton_part)
parts["wing"] = make(PRE + "_Wing_fixed", wing_fixed_part)
parts["interior"] = make(PRE + "_Interior_structure", empty_part, PRE + "_Interior_structure")
parts["tail"] = make(PRE + "_Tail", tail_part)
if BELT:
    parts["belt"] = make(PRE + "_Belt", belt_part)
    parts["roller"] = make(PRE + "_Roller", roller_part)
    SKINS = ("belt",)
else:
    parts["skin_up"] = make(PRE + "_Skin_upper", skin_part, "up", "upper")
    parts["skin_lo"] = make(PRE + "_Skin_lower", skin_part, "lo", "lower")
    SKINS = ("skin_up", "skin_lo")
parts["S"] = make(PRE + "_Link1_Slider", slider_part)
parts["AB"] = make(PRE + "_Link2_AB", link_part, PRE + "_Link2_AB", "t_AB", (0.2, 0.7, 0.3), [("A", "B")], [], ["A", "B"])
parts["L3"] = make(PRE + "_Link3_BOP", link_part, PRE + "_Link3_BOP", "t_L3", (0.15, 0.45, 0.85),
                   [("O", "B"), ("O", "P"), ("B", "P")], [], ["O", "B", "P"])
parts["L4"] = make(PRE + "_Link4_PD_Tail", link4_part)
parts["CD"] = make(PRE + "_Link5_CD", link_part, PRE + "_Link5_CD", "t_CD", (0.6, 0.3, 0.8), [("C", "D")], [], ["C", "D"])
for q in ("ABOPDC" if BOLTS else ""):
    parts["bolt" + q] = make(PRE + "_Bolt_%s" % q, bolt_part, q)
    parts["nut" + q] = make(PRE + "_Nut_%s" % q, nut_part, q)

# ---------------------------------------------------------------------------------------------------------------
# Assembly
# ---------------------------------------------------------------------------------------------------------------
asm = sw.NewDocument(sw.GetUserPreferenceStringValue(9), 0, 0, 0)
asm_title = asm.GetTitle
an = asm_title.split(".")[0]
mu = sw.GetMathUtility
mu._FlagAsMethod("CreateTransform")


opened = set()


def insert(part, z_mm=0.0, config=None):
    if part.path not in opened:                      # AddComponent5 needs the part loaded (kept parts are not)
        e, w = errs()
        sw.OpenDoc6(part.path, 1, 1, "", e, w)
        opened.add(part.path)
    sw.ActivateDoc3(asm_title, False, 0, errs()[0])
    comp = asm.AddComponent5(part.path, 0, "", False, "", 0, 0, 0)
    if comp is None:
        raise RuntimeError("could not insert " + part.name)
    if config is not None:
        comp.ReferencedConfiguration = config
    comp.Transform2 = mu.CreateTransform(VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_R8,
                                                 [1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, z_mm * mm, 1, 0, 0, 0]))
    return comp


def zplane(m, lab):
    zb = GV["zb%d" % m]
    g, t1, t2, H, gt = GV["layer_gap"], GV["t1"], GV["t2"], GV["H"], GV["ground_t"]
    return {"G": zb - g - gt, "L1": zb, "L2": zb + t1 + g, "T2": zb + t1 + g + t2,
            "L3": zb + t1 + t2 + 2 * g, "T3": zb + H, "GT": zb + H + g + gt}[lab]


C = {}
for k in ("skel", "wing", "interior", "tail"):
    C[k] = insert(parts[k])
for k in SKINS:
    C[k] = insert(parts[k], 0, "flap_p0")
if BELT:
    C["roller"] = insert(parts["roller"])
layer = {"S": "L1", "AB": "L2", "L3": "L1", "L4": "L2", "CD": "L3"}
for m in range(1, NM + 1):
    for k, lab in layer.items():
        C["%s_%d" % (k, m)] = insert(parts[k], zplane(m, lab))
    for q, seat, top in (("A", "L1", "T2"), ("B", "L1", "T2"), ("P", "L1", "T2"), ("D", "L2", "T3"), ("O", "G", "GT"), ("C", "G", "GT")) if BOLTS else ():
        C["bolt%s_%d" % (q, m)] = insert(parts["bolt" + q], zplane(m, seat))
        C["nut%s_%d" % (q, m)] = insert(parts["nut" + q], zplane(m, top))
asm.ForceRebuild3(False)
for k in ("skel", "wing", "interior") + SKINS:
    asm.ClearSelection2(True)
    C[k].Select4(False, NONE, False)
    asm.FixComponent()


def ref(kind, name, comp):
    return (kind, "%s@%s@%s" % (name, C[comp].Name2, an))


def last_mate():
    f = asm.FirstFeature
    while f.GetTypeName2 != "MateGroup":
        f = f.GetNextFeature
    s, last = f.GetFirstSubFeature, None
    while s is not None:
        s, last = s.GetNextSubFeature, s
    return last


bad_mates = []


def mate(kind, picks, label, dist=0.0):
    asm.ClearSelection2(True)
    for typ, name in picks:
        if not asm.Extension.SelectByID2(name, typ, 0, 0, 0, True, 1, NONE, 0):
            bad_mates.append("%s (cannot select %s)" % (label, name))
            return None
    err = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    m = asm.AddMate5(kind, 2, False, dist * mm, 0, 0, 0, 0, 0, 0, 0, False, False, 0, err)
    if m is None:
        bad_mates.append("%s (error %s)" % (label, err.value))
        return None
    f = last_mate()
    f.Name = label
    return f


COINC, DIST, LOCK = 0, 5, 16
for m in range(1, NM + 1):
    for k, lab in layer.items():
        mate(COINC, [ref("PLANE", "Front Plane", "%s_%d" % (k, m)), ref("PLANE", "M%d_%s" % (m, lab), "skel")], "Layer_%s_%d" % (k, m))
    mate(COINC, [ref("PLANE", "Top Plane", "S_%d" % m), ref("PLANE", "Top Plane", "skel")], "Slider_on_rail_%d" % m)
    for q, a, b in (("O", "L3", "skel"), ("C", "CD", "skel"), ("A", "AB", "S"), ("B", "AB", "L3"), ("P", "L4", "L3"), ("D", "CD", "L4")):
        cb = b if b == "skel" else "%s_%d" % (b, m)
        mate(COINC, [ref("AXIS", "Axis_" + q, "%s_%d" % (a, m)), ref("AXIS", "Axis_" + q, cb)], "Pivot_%s_%d" % (q, m))
    for q, seat, top, host in (("A", "L1", "T2", "S"), ("B", "L1", "T2", "AB"), ("P", "L1", "T2", "L3"), ("D", "L2", "T3", "L4"),
                               ("O", "G", "GT", "skel"), ("C", "G", "GT", "skel")) if BOLTS else ():
        hc = host if host == "skel" else "%s_%d" % (host, m)
        for kind, pl in (("bolt", seat), ("nut", top)):
            c = "%s%s_%d" % (kind, q, m)
            mate(COINC, [ref("AXIS", "Axis_" + q, c), ref("AXIS", "Axis_" + q, hc)], "%s_%s_%d_axis" % (kind.title(), q, m))
            mate(COINC, [ref("PLANE", "Front Plane", c), ref("PLANE", "M%d_%s" % (m, pl), "skel")], "%s_%s_%d_seat" % (kind.title(), q, m))
for m in range(2, NM + 1):
    mate(COINC, [ref("PLANE", "Right Plane", "S_1"), ref("PLANE", "Right Plane", "S_%d" % m)], "Sliders_together_%d" % m)
# tail: turns and moves with link 4 of mechanism 1 in the chord plane, but stays at the wing's spanwise position
# (a lock mate would also carry it along the span when the layer planes move with "scale" or plate thickness)
mate(COINC, [ref("PLANE", "Top Plane", "tail"), ref("PLANE", "Top Plane", "L4_1")], "Tail_on_link4_top")
mate(COINC, [ref("PLANE", "Right Plane", "tail"), ref("PLANE", "Right Plane", "L4_1")], "Tail_on_link4_right")
mate(COINC, [ref("PLANE", "Front Plane", "tail"), ref("PLANE", "Front Plane", "skel")], "Tail_span_position")
if BELT:      # the roller moves with the tail in the same way
    mate(COINC, [ref("PLANE", "Top Plane", "roller"), ref("PLANE", "Top Plane", "L4_1")], "Roller_on_link4_top")
    mate(COINC, [ref("PLANE", "Right Plane", "roller"), ref("PLANE", "Right Plane", "L4_1")], "Roller_on_link4_right")
    mate(COINC, [ref("PLANE", "Front Plane", "roller"), ref("PLANE", "Front Plane", "skel")], "Roller_span_position")

# driver: distance from the slider's Right plane to Drive_ref = chord x scale + 100 - slider travel
d0 = D["info"]["chord"] * S + 100
drv = mate(DIST, [ref("PLANE", "Drive_ref", "skel"), ref("PLANE", "Right Plane", "S_1")], "Drive_slider", d0)
if drv is not None:
    # the side of Drive_ref the distance is measured on depends on how SolidWorks picked it: if the mate cannot be
    # solved at the starting value (slider would have to jump to the other side), flip it
    asm.EditRebuild3
    if drv.GetErrorCode2(VARIANT(pythoncom.VT_BYREF | pythoncom.VT_BOOL, False)):
        md = drv.GetSpecificFeature2
        md.Flipped = not md.Flipped
        asm.EditRebuild3
        print("Drive_slider flipped to the other side of Drive_ref", flush=True)
    ddim = drv.GetFirstDisplayDimension.GetDimension2(0)
    worst = 0.0
    rows = []
    for dl, tr in zip(D["check"], D["drive"]):
        ddim.SystemValue = (d0 - tr * S) * mm
        asm.EditRebuild3
        t = C["L4_1"].Transform2.ArrayData
        flap = -math.degrees(math.atan2(t[1], t[0]))
        worst = max(worst, abs(flap - dl))
        rows.append((dl, d0 - tr * S, tr * S, flap))
        print("check: Drive_slider = %.3f mm -> flap %.3f deg (Phase 3: %+g)" % (d0 - tr * S, flap, dl), flush=True)
    print("worst flap-angle difference: %.2e deg" % worst, flush=True)
    with open(os.path.join(OUT, "drive_values.csv"), "w") as f:
        f.write("flap_deg,Drive_slider_mm_at_scale_%g,slider_travel_mm_at_scale_%g,slider_travel_full_mm\n" % (S, S))
        for (dl, dv, tv, _), tf in zip(rows, D["drive"]):
            f.write("%g,%.3f,%.3f,%.3f\n" % (dl, dv, tv, tf))
    ddim.SystemValue = d0 * mm
    asm.EditRebuild3
    asm.ClearSelection2(True)
    drv.Select2(False, 0)
    asm.EditSuppress2
for b in bad_mates:
    print("  MATE PROBLEM: " + b, flush=True)
asm.EditRebuild3
asm.ShowNamedView2("*Isometric", 7)
asm.ViewZoomtofit2()
e, w = errs()
outp = os.path.join(OUT, PRE + "_Model.SLDASM")
print("assembly saved" if asm.Extension.SaveAs(outp, 0, 1, NONE, e, w) else "assembly save FAILED", os.path.basename(outp), flush=True)
sw.CommandInProgress = False
