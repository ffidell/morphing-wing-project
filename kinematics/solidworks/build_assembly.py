"""Build a draggable morphing-wing assembly: one part per link, pin holes at the pivots, mates as joints.

All member lengths come from link_lengths.txt (linked as external equations), the same file the
single-part model MorphingWing_Kinematics.SLDPRT uses. Edit the file (or a linked global variable in
any of the models), rebuild, and every part and the assembly follow.

Each part has a "Skeleton" sketch (construction lines between its pivots, dimensioned by the shared
globals); member bars are offsets of skeleton lines, pin holes sit on skeleton endpoints. Parts are
extruded on their own Z layer so the assembly needs only Front-plane coincident mates to stay planar.
"""
import math
import os

import pythoncom
import win32com.client
from win32com.client import VARIANT

HERE = os.path.dirname(os.path.abspath(__file__))
LENGTHS = os.path.join(HERE, "link_lengths.txt")
NONE = VARIANT(pythoncom.VT_DISPATCH, None)
mm = 0.001
T = 4.0        # plate thickness = layer height (mm)
PIN_D = 4.0    # pin hole diameter (mm)
XA0 = -90.0    # slider position used to place the parts before mating


def read_lengths():
    vals = {}
    for line in open(LENGTHS, encoding="utf-8"):
        if "=" in line:
            k, v = line.split("=", 1)
            vals[k.strip().strip('"')] = eval(v.replace("sqr", "math.sqrt"))
    return vals


L = read_lengths()


def pose(xA):
    """Closed-form F1/F2 solution (radians), same branch as the single-part model."""
    K1 = (L["L_AB"] ** 2 - L["L_OB"] ** 2 - xA ** 2 - L["H_A"] ** 2) / (2 * L["L_OB"])
    th = math.atan(L["H_A"] / xA) - math.asin(K1 / math.hypot(xA, L["H_A"]))
    u = L["L_OP"] * math.cos(th)
    v = L["L_OP"] * math.sin(th) + L["OC"]
    K2 = (L["L_CD"] ** 2 - u * u - v * v - L["L_PD"] ** 2) / (2 * L["L_PD"])
    ph = math.acos(K2 / math.hypot(u, v)) - math.atan2(u, v)
    return th, ph


sw = win32com.client.Dispatch("SldWorks.Application")
sw.SetUserPreferenceToggle(10, False)  # swInputDimValOnCreate


def errs():
    return (VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0), VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0))


class Part:
    def __init__(self, name, layer, color):
        self.name, self.layer = name, layer
        self.doc = sw.NewDocument(sw.GetUserPreferenceStringValue(8), 0, 0, 0)
        self.sm, self.ext = self.doc.SketchManager, self.doc.Extension
        self.doc.MaterialPropertyValues = VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_R8,
                                                  list(color) + [1.0, 1.0, 0.4, 0.3, 0.0, 0.0])
        f = self.doc.FirstFeature
        while f.GetTypeName2 != "RefPlane":
            f = f.GetNextFeature
        self.front = f
        eq = self.doc.GetEquationMgr
        eq.FilePath = LENGTHS
        eq.LinkToFile = True
        eq.UpdateValuesFromExternalEquationFile
        self.skel = {}       # key -> (layout line name, p1, p2)
        self.points = []     # pivot coordinates (mm) of the holes

    # -- sketch helpers
    def open_sketch(self):
        self.front.Select2(False, 0)
        self.sm.InsertSketch(True)

    def close_sketch(self, name):
        self.sm.InsertSketch(True)
        f = self.doc.FeatureByPositionReverse(0)
        f.Name = name
        return f

    def sel(self, *objs):
        self.doc.ClearSelection2(True)
        for o in objs:
            if o == "origin":
                self.ext.SelectByID2("Point1@Origin", "EXTSKETCHPOINT", 0, 0, 0, True, 0, NONE, 0)
            else:
                o.Select4(True, NONE)

    def rel(self, name, *objs):
        self.sel(*objs)
        self.doc.SketchAddConstraints(name)

    def dim(self, seg, name, at):
        self.sel(seg)
        d = self.doc.AddDimension2(at[0] * mm, at[1] * mm, 0).GetDimension2(0)
        d.Name = name
        return d

    def raw_line(self, p, q):
        self.sm.AddToDB = True
        s = self.sm.CreateLine(p[0] * mm, p[1] * mm, 0, q[0] * mm, q[1] * mm, 0)
        self.sm.AddToDB = False
        return s

    # -- skeleton: construction lines between pivots, driven by the shared globals
    def skeleton(self, lines, merges, dims):
        """lines: {key: (p1, p2, 'h'|'v'|None, origin_at_start)}; merges: [((k, 0|1), (k, 0|1))];
        dims: [(key, dimension name, equation right-hand side)]"""
        self.open_sketch()
        segs = {}
        for k, (p, q, orient, at_origin) in lines.items():
            s = self.raw_line(p, q)
            s.ConstructionGeometry = True
            segs[k] = s
            if orient:
                self.rel("sgHORIZONTAL2D" if orient == "h" else "sgVERTICAL2D", s)
            if at_origin:
                self.rel("sgCOINCIDENT", s.GetStartPoint2, "origin")
        end = lambda k, i: segs[k].GetEndPoint2 if i else segs[k].GetStartPoint2
        for a, b in merges:
            self.rel("sgMERGEPOINTS", end(*a), end(*b))
        for k, name, _ in dims:
            p, q = lines[k][0], lines[k][1]
            self.dim(segs[k], name, ((p[0] + q[0]) / 2 + 6, (p[1] + q[1]) / 2 + 6))
        for k, s in segs.items():
            self.skel[k] = (s.GetName, lines[k][0], lines[k][1])
        self.close_sketch("Skeleton")
        eq = self.doc.GetEquationMgr
        for _, name, rhs in dims:
            eq.Add2(-1, '"%s@Skeleton" = %s' % (name, rhs), True)
        self.doc.ForceRebuild3(False)

    def convert(self, keys):
        self.doc.ClearSelection2(True)
        for k in keys:
            self.ext.SelectByID2(self.skel[k][0] + "@Skeleton", "EXTSKETCHSEGMENT", 0, 0, 0, True, 0, NONE, 0)
        self.sm.SketchUseEdge3(False, False)
        return list(self.sm.ActiveSketch.GetSketchSegments)

    def extrude(self, sketch_name):
        f = self.doc.FeatureByName(sketch_name)
        f.Select2(False, 0)
        z0 = self.layer * T
        feat = self.doc.FeatureManager.FeatureExtrusion3(
            True, False, False, 0, 0, T * mm, 0, False, False, False, False, 0, 0,
            False, False, False, False, True, True, True, 3 if z0 else 0, z0 * mm, False)
        if feat is None:
            raise RuntimeError("%s: extrude of %s failed" % (self.name, sketch_name))
        return feat

    # -- features
    def member(self, keys, half_width, label):
        """A bar following skeleton line(s): offset both sides with round ends."""
        self.open_sketch()
        segs = self.convert(keys)
        self.sel(*segs)
        if not self.sm.SketchOffset2(half_width * mm, True, True, 1, True, True):
            raise RuntimeError("%s: offset failed" % label)
        self.close_sketch(label + "_Sketch")
        self.extrude(label + "_Sketch").Name = label

    def holes(self, pivots):
        """Through pin holes centred on skeleton endpoints. pivots: [(name, (x, y))] in mm."""
        self.open_sketch()
        segs = self.convert(list(self.skel))
        pts = []
        for s in segs:
            s.ConstructionGeometry = True
            pts += [s.GetStartPoint2, s.GetEndPoint2]
        for name, (x, y) in pivots:
            c = self.sm.CreateCircleByRadius(x * mm, y * mm, 0, PIN_D / 2 * mm)
            target = min(pts, key=lambda p: (p.X - x * mm) ** 2 + (p.Y - y * mm) ** 2)
            self.rel("sgMERGEPOINTS", c.GetCenterPoint2, target)
            self.sel(c)
            self.doc.AddDimension2((x + 5) * mm, (y + 5) * mm, 0)
            self.points.append((name, (x, y)))
        self.close_sketch("PinHoles_Sketch")
        self.doc.FeatureByName("PinHoles_Sketch").Select2(False, 0)
        cut = self.doc.FeatureManager.FeatureCut4(
            False, False, False, 1, 1, 0.01, 0.01, False, False, False, False, 0, 0,
            False, False, False, False, False, True, True, False, False, False, 0, 0, False, False)
        if cut is None:
            raise RuntimeError("%s: pin hole cut failed" % self.name)
        cut.Name = "PinHoles"

    def finish(self):
        # hide the construction sketches so the assembly view stays clean
        f = self.doc.FirstFeature
        while f is not None:
            if f.GetTypeName2 == "ProfileFeature":
                f.Select2(False, 0)
                self.doc.BlankSketch()
            f = f.GetNextFeature
        self.doc.ClearSelection2(True)
        self.doc.ForceRebuild3(False)
        self.path = os.path.join(HERE, self.name + ".SLDPRT")
        e, w = errs()
        if not self.ext.SaveAs(self.path, 0, 1, NONE, e, w):
            raise RuntimeError("save failed: " + self.path)
        print("built", self.name)
        return self


def bar(name, len_var, layer, color, pivots):
    """Straight two-pivot link along local +X from the origin."""
    p = Part(name, layer, color)
    n = L[len_var]
    p.skeleton({"AB": ((0, 0), (n, 0), "h", True)}, [], [("AB", "L", '"%s"' % len_var)])
    p.member(["AB"], 4, "Bar")
    p.holes([(pivots[0], (0, 0)), (pivots[1], (n, 0))])
    return p.finish()


def triangle(name, x_var, y_var, layer, color, pivots):
    """Rigid right-angle link: origin pivot, +X arm (x_var), +Y arm (y_var) and the closing edge."""
    p = Part(name, layer, color)
    a, b = L[x_var], L[y_var]
    p.skeleton({"X": ((0, 0), (a, 0), "h", True),
                "Y": ((0, 0), (0, b), "v", True),
                "E": ((0, b), (a, 0), None, False)},
               [(("Y", 1), ("E", 0)), (("X", 1), ("E", 1))],
               [("X", "LX", '"%s"' % x_var), ("Y", "LY", '"%s"' % y_var)])
    for k in ("X", "Y", "E"):
        p.member([k], 3, "Arm" + k)
    p.holes([(nm, xy) for nm, xy in zip(pivots, [(0, 0), (a, 0), (0, b)]) if nm])
    return p.finish()


def ground():
    p = Part("Link0_Ground", 0, (0.55, 0.55, 0.55))
    rail = L["L_AB"] + L["L_OB"] + 15
    p.skeleton({"OC": ((0, 0), (0, -L["OC"]), "v", True),
                "OS": ((0, 0), (0, L["H_A"]), "v", True),
                "SR": ((0, L["H_A"]), (-rail, L["H_A"]), "h", False)},
               [(("OS", 1), ("SR", 0))],
               [("OC", "OC", '"OC"'), ("OS", "H_A", '"H_A"'), ("SR", "Rail", '"L_AB" + "L_OB" + 15')])
    p.member(["OC", "OS"], 4, "Post")
    p.member(["SR"], 4, "Rail")
    p.holes([("O", (0, 0)), ("C", (0, -L["OC"]))])
    return p.finish()


def slider():
    """16 x 8 block centred on pivot A; its bottom face is level with the rail's bottom face."""
    p = Part("Link1_Slider", 1, (0.9, 0.55, 0.1))
    p.skeleton({"AX": ((0, 0), (8, 0), "h", True)}, [], [("AX", "W", "8")])
    p.open_sketch()
    c = [(-8, -4), (8, -4), (8, 4), (-8, 4)]
    sides = [p.raw_line(c[i], c[(i + 1) % 4]) for i in range(4)]
    for i in range(4):
        p.rel("sgMERGEPOINTS", sides[i].GetEndPoint2, sides[(i + 1) % 4].GetStartPoint2)
    for s in sides:
        p.rel("sgFIXED", s)
    p.close_sketch("Block_Sketch")
    p.extrude("Block_Sketch").Name = "Block"
    p.holes([("A", (0, 0))])
    return p.finish()


# Build the six link parts -------------------------------------------------------------------------
g = ground()
s1 = slider()
l2 = bar("Link2_AB", "L_AB", 2, (0.2, 0.7, 0.3), ("A", "B"))
l3 = triangle("Link3_BOP", "L_OP", "L_OB", 1, (0.15, 0.45, 0.85), ("O", "P", "B"))
l4 = triangle("Link4_PDT", "L_PT", "L_PD", 2, (0.85, 0.2, 0.25), ("P", None, "D"))
l5 = bar("Link5_CD", "L_CD", 3, (0.6, 0.3, 0.8), ("C", "D"))

# Starting pose (assembly frame = ground frame, origin at pivot O) ---------------------------------
th, ph = pose(XA0)
A = (XA0, L["H_A"])
B = (-L["L_OB"] * math.sin(th), L["L_OB"] * math.cos(th))
P = (L["L_OP"] * math.cos(th), L["L_OP"] * math.sin(th))
D = (P[0] - L["L_PD"] * math.sin(ph), P[1] + L["L_PD"] * math.cos(ph))
C = (0.0, -L["OC"])
placement = {  # part -> (origin, rotation about Z)
    g: ((0, 0), 0.0),
    s1: (A, 0.0),
    l2: (A, math.atan2(B[1] - A[1], B[0] - A[0])),
    l3: ((0, 0), th),
    l4: (P, ph),
    l5: (C, math.atan2(D[1] - C[1], D[0] - C[0])),
}

asm = sw.NewDocument(sw.GetUserPreferenceStringValue(9), 0, 0, 0)  # swDefaultTemplateAssembly
asm_title = asm.GetTitle
mu = sw.GetMathUtility
mu._FlagAsMethod("CreateTransform")  # dynamic dispatch otherwise misreads it as a property
comps = {}
for part, ((x, y), a) in placement.items():
    sw.ActivateDoc3(asm_title, False, 0, errs()[0])
    comp = asm.AddComponent5(part.path, 0, "", False, "", 0, 0, 0)
    c, s = math.cos(a), math.sin(a)
    comp.Transform2 = mu.CreateTransform(VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_R8,
                                                 [c, s, 0, -s, c, 0, 0, 0, 1, x * mm, y * mm, 0, 1, 0, 0, 0]))
    comps[part] = comp
asm.ForceRebuild3(False)

# Fix the ground, float everything else
asm.ClearSelection2(True)
comps[g].Select4(False, NONE, False)
asm.FixComponent()


def world(part, xy, z):
    (ox, oy), a = placement[part]
    c, s = math.cos(a), math.sin(a)
    return ((ox + c * xy[0] - s * xy[1]) * mm, (oy + s * xy[0] + c * xy[1]) * mm, z * mm)


def mate(kind, picks, label):
    asm.ClearSelection2(True)
    for typ, name, pt in picks:
        if not asm.Extension.SelectByID2(name, typ, pt[0], pt[1], pt[2], True, 1, NONE, 0):
            raise RuntimeError("%s: could not select %s %s at %s" % (label, typ, name, pt))
    err = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    m = asm.AddMate5(kind, 2, False, 0, 0, 0, 0, 0, 0, 0, 0, False, False, 0, err)
    if m is None:
        raise RuntimeError("%s: mate failed (error %s)" % (label, err.value))
    last_mate().Name = label


def last_mate():
    f = asm.FirstFeature
    while f.GetTypeName2 != "MateGroup":
        f = f.GetNextFeature
    s, last = f.GetFirstSubFeature, None
    while s is not None:
        s, last = s.GetNextSubFeature, s
    return last


def hole_face(part, pivot):
    xy = dict(part.points)[pivot]
    # a point on the hole wall, half-way through this part's layer
    return ("FACE", "", world(part, (xy[0] + PIN_D / 2 * math.cos(0.7), xy[1] + PIN_D / 2 * math.sin(0.7)),
                              part.layer * T + T / 2))


def front(part):
    return ("PLANE", "Front Plane@%s@%s" % (comps[part].Name2, asm_title.split(".")[0]), (0, 0, 0))


COINCIDENT, CONCENTRIC = 0, 1
for part in (s1, l2, l3, l4, l5):
    mate(COINCIDENT, [front(g), front(part)], "Planar_" + part.name)
for label, (pa, na), (pb, nb) in [
        ("Pivot_O", (g, "O"), (l3, "O")),
        ("Pivot_C", (g, "C"), (l5, "C")),
        ("Pivot_A", (s1, "A"), (l2, "A")),
        ("Pivot_B", (l2, "B"), (l3, "B")),
        ("Pivot_P", (l3, "P"), (l4, "P")),
        ("Pivot_D", (l4, "D"), (l5, "D"))]:
    mate(CONCENTRIC, [hole_face(pa, na), hole_face(pb, nb)], label)
# Slider joint: block bottom face level with the rail bottom face (only X translation left)
rail_mid = -(L["L_AB"] + L["L_OB"] + 15) / 2
mate(COINCIDENT, [("FACE", "", (rail_mid * mm, (L["H_A"] - 4) * mm, T / 2 * mm)),
                  ("FACE", "", (A[0] * mm, (L["H_A"] - 4) * mm, (T + T / 2) * mm))], "Slider_on_rail")

# Optional driver, suppressed so the mechanism drags freely: unsuppress "Slider_xA" to set the slider
# position from the assembly global "xA" (Tools > Equations), like the single-part model.
asm.ClearSelection2(True)
for comp in (comps[g], comps[s1]):
    asm.Extension.SelectByID2("Right Plane@%s@%s" % (comp.Name2, asm_title.split(".")[0]), "PLANE",
                              0, 0, 0, True, 1, NONE, 0)
err = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
asm.AddMate5(5, 2, False, -XA0 * mm, 0, 0, 0, 0, 0, 0, 0, False, False, 0, err)
drv = last_mate()
drv.Name = "Slider_xA"
# a plane-to-plane distance has no sign: flip it so the slider stays on the -x side (else it mirrors)
drv.GetSpecificFeature2.Flipped = True
eq = asm.GetEquationMgr
eq.Add2(-1, '"xA" = %g' % XA0, True)
eq.Add2(-1, '"D1@Slider_xA" = - "xA"', True)
asm.ClearSelection2(True)
drv.Select2(False, 0)
asm.EditSuppress2  # zero-argument call: dynamic dispatch runs it on attribute access

asm.ForceRebuild3(False)
asm.ShowNamedView2("*Front", 1)
asm.ViewZoomtofit2()
e, w = errs()
out = os.path.join(HERE, "MorphingWing_Assembly.SLDASM")
print("assembly saved" if asm.Extension.SaveAs(out, 0, 1, NONE, e, w) else "assembly save FAILED", out)
