"""Add solid link bodies to the open MorphingWing_Kinematics part (run after build_morphing_wing.py).

Each body is sketched by converting lines of the "Kinematics" layout sketch and offsetting
them, so every body follows the layout when "xA" changes. Links sit on separate Z layers
(Merge off) so they stay separate bodies.
"""
import pythoncom
import win32com.client
from win32com.client import VARIANT

NONE = VARIANT(pythoncom.VT_DISPATCH, None)
mm = 0.001
T = 4.0  # plate thickness per layer (mm)

sw = win32com.client.Dispatch("SldWorks.Application")
doc = sw.ActiveDoc
ext = doc.Extension
sm = doc.SketchManager
fm = doc.FeatureManager

# Kinematics sketch segments (creation order of build_morphing_wing.py)
OC, OS, SA, AB, OB, OP, BP, PD, PT, DT, CD = (
    "Line1", "Line2", "Line3", "Line5", "Line6", "Line7", "Line8", "Line9", "Line10", "Line11", "Line12")

front = doc.FirstFeature
while front.GetTypeName2 != "RefPlane":
    front = front.GetNextFeature


def new_sketch(*layout_lines):
    """Open a Front-plane sketch holding construction copies of the given layout lines."""
    front.Select2(False, 0)
    sm.InsertSketch(True)
    doc.ClearSelection2(True)
    for n in layout_lines:
        ext.SelectByID2(n + "@Kinematics", "EXTSKETCHSEGMENT", 0, 0, 0, True, 0, NONE, 0)
    sm.SketchUseEdge3(False, False)
    return list(sm.ActiveSketch.GetSketchSegments)


def offset(segs, half_width, caps):
    doc.ClearSelection2(True)
    for s in segs:
        s.Select4(True, NONE)
    # both directions, chain, cap ends (0 none / 1 arcs), base -> construction, keep dimension
    if not sm.SketchOffset2(half_width * mm, True, True, caps, True, True):
        raise RuntimeError("offset failed")


def rel(name, *objs):
    doc.ClearSelection2(True)
    for o in objs:
        o.Select4(True, NONE)
    doc.SketchAddConstraints(name)


def extrude(name, z0, color):
    sm.InsertSketch(True)
    sk = doc.FeatureByPositionReverse(0)
    sk.Name = name + "_Sketch"
    sk.Select2(False, 0)
    f = fm.FeatureExtrusion3(True, False, False, 0, 0, T * mm, 0, False, False, False, False, 0, 0,
                             False, False, False, False, False, True, True,
                             3 if z0 else 0, z0 * mm, False)
    if f is None:
        raise RuntimeError("extrude failed: " + name)
    f.Name = name
    vals = VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_R8, list(color) + [1.0, 1.0, 0.4, 0.3, 0.0, 0.0])
    f.SetMaterialPropertyValues2(vals, 1, VARIANT(pythoncom.VT_EMPTY, None))
    doc.ClearSelection2(True)
    return f


def box(x1, y1, x2, y2):
    """Four lines with explicit relations (AddToDB avoids stray inferred relations)."""
    sm.AddToDB = True
    c = [(x1, y1), (x2, y1), (x2, y2), (x1, y2)]
    segs = [sm.CreateLine(c[i][0] * mm, c[i][1] * mm, 0, c[(i + 1) % 4][0] * mm, c[(i + 1) % 4][1] * mm, 0)
            for i in range(4)]
    sm.AddToDB = False
    for i in range(4):
        rel("sgMERGEPOINTS", segs[i].GetEndPoint2, segs[(i + 1) % 4].GetStartPoint2)
    rel("sgHORIZONTAL2D", segs[0]); rel("sgHORIZONTAL2D", segs[2])
    rel("sgVERTICAL2D", segs[1]); rel("sgVERTICAL2D", segs[3])
    return segs


# Link 0 - ground: bar C-O-S carrying pivots O and C, plus the slider rail (fixed)
segs = new_sketch(OC, OS)
offset(segs, 4, 1)
for s in box(-110, 16, -58, 24):
    rel("sgFIXED", s)
extrude("Link0_Ground", 0, (0.55, 0.55, 0.55))

# Link 3 - triangle B-O-P (frame plate)
segs = new_sketch(OB, OP, BP)
offset(segs, 3, 0)
extrude("Link3_BOP", T, (0.15, 0.45, 0.85))

# Link 1 - slider block centred on A
segs = new_sketch(SA)
segs[0].ConstructionGeometry = True
a_pt = min((segs[0].GetStartPoint2, segs[0].GetEndPoint2), key=lambda p: p.X)  # A is left of S
ax, ay = a_pt.X / mm, a_pt.Y / mm
rect = box(ax - 8, ay - 6, ax + 8, ay + 6)
sm.AddToDB = True
diag = sm.CreateLine((ax - 8) * mm, (ay - 6) * mm, 0, (ax + 8) * mm, (ay + 6) * mm, 0)
sm.AddToDB = False
diag.ConstructionGeometry = True
rel("sgMERGEPOINTS", diag.GetStartPoint2, rect[0].GetStartPoint2)
rel("sgMERGEPOINTS", diag.GetEndPoint2, rect[2].GetStartPoint2)
rel("sgATMIDDLE", a_pt, diag)
for s, at in ((rect[0], (ax, ay - 12)), (rect[1], (ax + 14, ay))):
    doc.ClearSelection2(True)
    s.Select4(False, NONE)
    doc.AddDimension2(at[0] * mm, at[1] * mm, 0)
extrude("Link1_Slider", T, (0.9, 0.55, 0.1))

# Link 2 - bar A-B
offset(new_sketch(AB), 4, 1)
extrude("Link2_AB", 2 * T, (0.2, 0.7, 0.3))

# Link 4 - triangle P-D-T (wing tip)
offset(new_sketch(PD, PT, DT), 3, 0)
extrude("Link4_PDT", 2 * T, (0.85, 0.2, 0.25))

# Link 5 - bar C-D
offset(new_sketch(CD), 4, 1)
extrude("Link5_CD", 3 * T, (0.6, 0.3, 0.8))

doc.ForceRebuild3(False)
doc.ShowNamedView2("*Isometric", 7)
doc.ViewZoomtofit2()
bodies = doc.GetBodies2(0, True)
print("solid bodies:", len(bodies) if bodies else 0)
for b in bodies or []:
    bx = b.GetBodyBox()
    print("  %-14s z %.1f..%.1f  x %.1f..%.1f" % (b.Name, bx[2] * 1000, bx[5] * 1000, bx[0] * 1000, bx[3] * 1000))
