"""Phase 5: one Phase 3 design as a draggable SolidWorks assembly.

Called by run_solidworks.m (do not run it on its own unless geometry.json is already written):
    python sw_build.py <output folder>
<output folder>/geometry.json is written by run_solidworks.m from Phase 3 (mw_pose at 0 deg flap, mw_evaluate
hardware sizes). Every part is drawn in the wing frame (origin at the leading edge, x along the chord, mm) at the
neutral pose, so all parts insert at the assembly origin. The parts, the assembly and three pose images are saved
in <output folder>.

Parts: 0 ground (rail + pivots O, C), 1 slider (carriage on the screw axis), 2 AB, 3 B-O-P,
4 P-D-T-E with the solid tail (and, for option B, the tail fitting from mw_tail_fitting), 5 CD. Pins are not modelled: the holes are mated concentric.
"""
import json
import math
import os
import sys

import pythoncom
import win32com.client
from win32com.client import VARIANT

HERE = os.path.abspath(sys.argv[1])          # output folder
GEO = json.load(open(os.path.join(HERE, "geometry.json"), encoding="utf-8"))
PRE = GEO["prefix"]                          # e.g. "R004_D1": file names stay unique across runs and designs
NONE = VARIANT(pythoncom.VT_DISPATCH, None)
mm = 0.001
T = 20.0          # layer thickness (mm); each part sits on its own layer
RAIL_H = 50.0     # rail and slider height (mm)
SLIDER_L = 90.0   # slider length (mm)

PIN = GEO["pins"]                      # name -> [x, y] at 0 deg
PIN_ORDER = ["A", "B", "O", "P", "D", "C", "T", "E"]
HOLE = dict(zip(PIN_ORDER, GEO["hole_D"]))
LUG = dict(zip(PIN_ORDER, GEO["lugR"]))
WID = dict(zip(["AB", "OB", "OP", "BP", "PD", "CD", "DT", "PT", "PE"], GEO["linkWidth"]))
yA = PIN["A"][1]
xA_min, xA_max = GEO["Ax_range"]       # pin A x at -2 and +30 deg
RAIL_X0 = xA_min - SLIDER_L / 2 - 60
RAIL_X1 = xA_max + SLIDER_L / 2 + 60

sw = win32com.client.Dispatch("SldWorks.Application")
sw.SetUserPreferenceToggle(10, False)   # swInputDimValOnCreate off


def close_previous():
    """Close documents left open by an earlier run of this script (only ones that belong to this folder)."""
    docs = sw.GetDocuments or []
    for d in docs:
        path = d.GetPathName or ""
        mine = path.lower().startswith(HERE.lower())
        if not path and d.GetType == 2:   # unsaved assembly: ours if its components come from this folder
            try:
                comps = d.GetComponents(True) or []
                mine = any((c.GetPathName or "").lower().startswith(HERE.lower()) for c in comps)
            except Exception:
                mine = False
        if mine:
            sw.CloseDoc(d.GetTitle)


close_previous()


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
        self.n = 0
        self.holes_xy = []

    def open_sketch(self):
        self.doc.ClearSelection2(True)
        self.front.Select2(False, 0)
        self.sm.InsertSketch(True)

    def close_sketch(self, name):
        self.sm.InsertSketch(True)
        f = self.doc.FeatureByPositionReverse(0)
        f.Name = name
        return name

    def line(self, p, q):
        s = self.sm.CreateLine(p[0] * mm, p[1] * mm, 0, q[0] * mm, q[1] * mm, 0)
        if s is None:
            raise RuntimeError("%s: line failed" % self.name)
        return s

    def polygon(self, pts):
        self.sm.AddToDB = True
        segs = [self.line(pts[i], pts[(i + 1) % len(pts)]) for i in range(len(pts))]
        self.sm.AddToDB = False
        for i in range(len(segs)):
            self.doc.ClearSelection2(True)
            segs[i].GetEndPoint2.Select4(True, NONE)
            segs[(i + 1) % len(segs)].GetStartPoint2.Select4(True, NONE)
            self.doc.SketchAddConstraints("sgMERGEPOINTS")

    def extrude(self, sketch, label):
        self.doc.ClearSelection2(True)
        self.doc.FeatureByName(sketch).Select2(False, 0)
        z0 = self.layer * T
        feat = self.doc.FeatureManager.FeatureExtrusion3(
            True, False, False, 0, 0, T * mm, 0, False, False, False, False, 0, 0,
            False, False, False, False, True, True, True, 3 if z0 else 0, z0 * mm, False)
        if feat is None:
            raise RuntimeError("%s: extrude %s failed" % (self.name, label))
        feat.Name = label

    def body_polygon(self, pts, label):
        self.open_sketch()
        self.sm.AddToDB = True
        self.polygon(pts)
        self.extrude(self.close_sketch(label + "_Sketch"), label)

    def boss(self, pin, radius=None):
        x, y = PIN[pin]
        r = radius or LUG[pin]
        if r <= 0:   # no pin here in this design (T and E when Phase 3 makes link 4 and the tail one rigid plate)
            return
        self.open_sketch()
        self.sm.AddToDB = True
        self.sm.CreateCircleByRadius(x * mm, y * mm, 0, r * mm)
        self.sm.AddToDB = False
        self.extrude(self.close_sketch("Lug_%s_Sketch" % pin), "Lug_" + pin)
        self.holes_xy.append(pin)

    def bar(self, p, q, width, label):
        """Straight bar of the given width between two points (ends finish inside the lugs)."""
        dx, dy = q[0] - p[0], q[1] - p[1]
        L = math.hypot(dx, dy)
        nx, ny = -dy / L * width / 2, dx / L * width / 2
        self.body_polygon([(p[0] + nx, p[1] + ny), (q[0] + nx, q[1] + ny),
                           (q[0] - nx, q[1] - ny), (p[0] - nx, p[1] - ny)], label)

    def link(self, a, b, wkey):
        self.bar(PIN[a], PIN[b], WID[wkey], "Bar_" + a + b)

    def cut_holes(self, pins):
        pins = [pn for pn in pins if HOLE[pn] > 0]   # a 0 hole size means there is no pin at that point
        self.pins = pins
        if not pins:
            return
        self.open_sketch()
        self.sm.AddToDB = True
        for pn in pins:
            x, y = PIN[pn]
            self.sm.CreateCircleByRadius(x * mm, y * mm, 0, HOLE[pn] / 2 * mm)
        self.sm.AddToDB = False
        self.close_sketch("PinHoles_Sketch")
        self.doc.ClearSelection2(True)
        self.doc.FeatureByName("PinHoles_Sketch").Select2(False, 0)
        cut = self.doc.FeatureManager.FeatureCut4(
            False, False, False, 1, 1, 0.01, 0.01, False, False, False, False, 0, 0,
            False, False, False, False, False, True, True, False, False, False, 0, 0, False, False)
        if cut is None:
            raise RuntimeError("%s: pin hole cut failed" % self.name)
        cut.Name = "PinHoles"
        self.pins = pins

    def finish(self, keep_visible=()):
        f = self.doc.FirstFeature
        while f is not None:
            if f.GetTypeName2 == "ProfileFeature" and f.Name not in keep_visible:
                f.Select2(False, 0)
                self.doc.BlankSketch()
            f = f.GetNextFeature
        self.doc.ClearSelection2(True)
        self.doc.ForceRebuild3(False)
        self.path = os.path.join(HERE, self.name + ".SLDPRT")
        e, w = errs()
        if not self.ext.SaveAs(self.path, 0, 1, NONE, e, w):
            raise RuntimeError("save failed: " + self.path)
        print("built", self.name, flush=True)
        return self


def airfoil_reference(p):
    """Undeflected profile as a reference sketch in the ground part (shows the flap moving away from it)."""
    p.open_sketch()
    for key in ("up", "lo"):
        pts = []
        for x, y in GEO[key]:
            pts += [x * mm, y * mm, 0.0]
        p.sm.AddToDB = True
        sp = p.sm.CreateSpline2(VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_R8, pts), True)
        p.sm.AddToDB = False
        if sp is None:
            print("note: airfoil spline", key, "not created")
    return p.close_sketch("Airfoil_reference")


# ---- Parts -------------------------------------------------------------------------------------
g = Part(PRE + "_Link0_Ground", 0, (0.55, 0.55, 0.55))
g.body_polygon([(RAIL_X0, yA - RAIL_H / 2), (RAIL_X1, yA - RAIL_H / 2),
                (RAIL_X1, yA + RAIL_H / 2), (RAIL_X0, yA + RAIL_H / 2)], "Rail")
g.boss("O")
g.boss("C")
g.bar(PIN["O"], PIN["C"], 30, "Post_OC")
g.bar((RAIL_X1 - 20, yA), PIN["O"], 30, "Bracket_rail_O")
g.cut_holes(["O", "C"])
air = airfoil_reference(g)
g.finish(keep_visible=(air,))

# The slider is drawn in its own frame, shifted by SLIDER_X0 along x, so that its Right Plane sits at
# world x = SLIDER_X0 + (slider travel): the distance from the ground's Right Plane then has one sign only.
SLIDER_X0 = GEO["slider_x0"]
s1 = Part(PRE + "_Link1_Slider", 1, (0.9, 0.55, 0.1))
xa = PIN["A"][0]
xl = xa - SLIDER_X0
s1.body_polygon([(xl - SLIDER_L / 2, yA - RAIL_H / 2), (xl + SLIDER_L / 2, yA - RAIL_H / 2),
                 (xl + SLIDER_L / 2, yA + RAIL_H / 2), (xl - SLIDER_L / 2, yA + RAIL_H / 2)], "Carriage")
s1.open_sketch()
s1.sm.AddToDB = True
s1.sm.CreateCircleByRadius(xl * mm, yA * mm, 0, HOLE["A"] / 2 * mm)
s1.sm.AddToDB = False
s1.close_sketch("PinHoles_Sketch")
s1.doc.ClearSelection2(True)
s1.doc.FeatureByName("PinHoles_Sketch").Select2(False, 0)
s1.doc.FeatureManager.FeatureCut4(
    False, False, False, 1, 1, 0.01, 0.01, False, False, False, False, 0, 0,
    False, False, False, False, False, True, True, False, False, False, 0, 0, False, False).Name = "PinHoles"
s1.finish()

l2 = Part(PRE + "_Link2_AB", 2, (0.2, 0.7, 0.3))
l2.boss("A"); l2.boss("B"); l2.link("A", "B", "AB")
l2.cut_holes(["A", "B"])
l2.finish()

l3 = Part(PRE + "_Link3_BOP", 1, (0.15, 0.45, 0.85))
l3.boss("B"); l3.boss("O"); l3.boss("P")
l3.link("O", "B", "OB"); l3.link("O", "P", "OP"); l3.link("B", "P", "BP")
l3.cut_holes(["B", "O", "P"])
l3.finish()

l4 = Part(PRE + "_Link4_PDT_Tail", 2, (0.85, 0.2, 0.25))
l4.boss("P"); l4.boss("D"); l4.boss("T"); l4.boss("E")
l4.link("P", "D", "PD")
if GEO.get("fitting"):
    # option B: bars D-T, P-T, P-E stop where they enter the tail fitting, which stays under the belt
    for nm, a in (("DT", "D"), ("PT", "P"), ("PE", "P")):
        l4.bar(PIN[a], GEO["trim"][nm], WID[nm], "Bar_" + nm)
    l4.body_polygon([tuple(v) for v in GEO["fitting"]], "Tail_fitting")
else:
    l4.link("D", "T", "DT"); l4.link("P", "T", "PT"); l4.link("P", "E", "PE")
l4.body_polygon([tuple(v) for v in GEO["tailUp"]] + [tuple(v) for v in reversed(GEO["tailLo"])], "Solid_tail")
l4.cut_holes(["P", "D", "T", "E"])
l4.finish()

l5 = Part(PRE + "_Link5_CD", 3, (0.6, 0.3, 0.8))
l5.boss("C"); l5.boss("D"); l5.link("C", "D", "CD")
l5.cut_holes(["C", "D"])
l5.finish()

parts = [g, s1, l2, l3, l4, l5]

# ---- Assembly ----------------------------------------------------------------------------------
asm = sw.NewDocument(sw.GetUserPreferenceStringValue(9), 0, 0, 0)
asm_title = asm.GetTitle
asm_name = asm_title.split(".")[0]
mu = sw.GetMathUtility
mu._FlagAsMethod("CreateTransform")
comps = {}
for part in parts:
    sw.ActivateDoc3(asm_title, False, 0, errs()[0])
    comp = asm.AddComponent5(part.path, 0, "", False, "", 0, 0, 0)
    # AddComponent places the part's box centre at the point: put its origin on the assembly origin
    tx = SLIDER_X0 * mm if part is s1 else 0.0
    comp.Transform2 = mu.CreateTransform(VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_R8,
                                                 [1, 0, 0, 0, 1, 0, 0, 0, 1, tx, 0, 0, 1, 0, 0, 0]))
    comps[part] = comp
asm.ForceRebuild3(False)
asm.ClearSelection2(True)
comps[g].Select4(False, NONE, False)
asm.FixComponent()


def last_mate():
    f = asm.FirstFeature
    while f.GetTypeName2 != "MateGroup":
        f = f.GetNextFeature
    s, last = f.GetFirstSubFeature, None
    while s is not None:
        s, last = s.GetNextSubFeature, s
    return last


def mate(kind, picks, label, dist=0.0, upper=0.0, lower=0.0):
    asm.ClearSelection2(True)
    for typ, name, pt in picks:
        if not asm.Extension.SelectByID2(name, typ, pt[0], pt[1], pt[2], True, 1, NONE, 0):
            raise RuntimeError("%s: could not select %s %s at %s" % (label, typ, name, pt))
    err = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    m = asm.AddMate5(kind, 2, False, dist * mm, upper * mm, lower * mm, 0, 0, 0, 0, 0, False, False, 0, err)
    if m is None:
        raise RuntimeError("%s: mate failed (error %s)" % (label, err.value))
    f = last_mate()
    f.Name = label
    return f


def front(part):
    return ("PLANE", "Front Plane@%s@%s" % (comps[part].Name2, asm_name), (0, 0, 0))


def hole_face(part, pin):
    x, y = PIN[pin]
    r = HOLE[pin] / 2
    return ("FACE", "", ((x + r * math.cos(0.7)) * mm, (y + r * math.sin(0.7)) * mm, (part.layer * T + T / 2) * mm))


COINCIDENT, CONCENTRIC, DISTANCE = 0, 1, 5
for part in parts[1:]:
    mate(COINCIDENT, [front(g), front(part)], "Planar_Link%s" % part.name.split("_Link")[1])
for label, (pa, pb, pin) in {"Pivot_O": (g, l3, "O"), "Pivot_C": (g, l5, "C"), "Pivot_A": (s1, l2, "A"),
                             "Pivot_B": (l2, l3, "B"), "Pivot_P": (l3, l4, "P"), "Pivot_D": (l4, l5, "D")}.items():
    mate(CONCENTRIC, [hole_face(pa, pin), hole_face(pb, pin)], label)
def plane(part, nm):
    return ("PLANE", "%s Plane@%s@%s" % (nm, comps[part].Name2, asm_name), (0, 0, 0))


# Slider joint: slider Top Plane on the ground Top Plane (both at the chord line y = 0)
mate(COINCIDENT, [plane(g, "Top"), plane(s1, "Top")], "Slider_on_rail")


def x_of(ax):   # distance between the Right Planes for pin A at x = ax
    return SLIDER_X0 + (ax - xa)


def transforms():
    out = {}
    for part in parts:
        m = comps[part].Transform2.ArrayData
        out[part.name] = (math.degrees(math.atan2(m[1], m[0])), m[9] / mm)
    return out


# ---- Driver mate (left suppressed) + check against Phase 3 ---------------------------------------
# Unsuppress "Drive_slider" and edit its value to put the flap at an exact angle (values in drive_values.csv).
# A limit mate on the stroke was tried but locks the drag in SolidWorks 2025, so there is none: when
# dragging, stay inside the working range by eye (the linkage itself carries on to its dead point).
drv = mate(DISTANCE, [plane(g, "Right"), plane(s1, "Right")], "Drive_slider", dist=x_of(xa))
asm.ShowNamedView2("*Front", 1)
asm.ViewZoomtofit2()
worst = 0.0
for delta, ax in GEO["check"]:
    asm.Parameter("D1@Drive_slider").SystemValue = x_of(ax) * mm
    asm.EditRebuild3
    tr = transforms()
    flap = -tr[l4.name][0]
    worst = max(worst, abs(flap - delta))
    print("check: Drive_slider = %.3f mm -> slider moved %.3f mm, flap %.3f deg (Phase 3: %.1f)"
          % (x_of(ax), tr[s1.name][1] - SLIDER_X0, flap, delta), flush=True)
    if delta in (GEO["check"][0][0], GEO["check"][-1][0]):
        e, w = errs()
        asm.Extension.SaveAs(os.path.join(HERE, PRE + "_flap%+d.png" % delta), 0, 1, NONE, e, w)
print("worst flap-angle difference: %.2e deg" % worst, flush=True)
asm.Parameter("D1@Drive_slider").SystemValue = x_of(xa) * mm
asm.EditRebuild3
e, w = errs()
asm.Extension.SaveAs(os.path.join(HERE, PRE + "_flap+0.png"), 0, 1, NONE, e, w)
asm.ClearSelection2(True)
drv.Select2(False, 0)
asm.EditSuppress2

asm.EditRebuild3
e, w = errs()
out = os.path.join(HERE, PRE + "_Assembly.SLDASM")
print("assembly saved" if asm.Extension.SaveAs(out, 0, 1, NONE, e, w) else "assembly save FAILED", out, flush=True)
sw.Visible = True   # if the script had to start SolidWorks itself, show it
