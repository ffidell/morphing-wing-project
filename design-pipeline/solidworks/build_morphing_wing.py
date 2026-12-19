"""Build the morphing-wing kinematic model in SolidWorks as an equation-driven layout sketch.

Origin = pivot O. Ground: pivot C at (0, -OC), slider guide at height H_A.
Input: global variable "xA" (slider position of A, negative = left of O).
Link lengths are global variables; the sketch solver closes the loops
F1(theta, xA) = 0 and F2(theta, phi) = 0. The closed-form solutions of F1/F2
are also written as equations (theta_eq, phi_eq) to compare with the sketch.
"""
import math
import os
import sys

import pythoncom
import win32com.client
from win32com.client import VARIANT

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "MorphingWing_Kinematics.SLDPRT")

# Measurements from the kinematics sheet (mm)
P = dict(xA=-90.0, L_AB=80.0, L_OB=20.0, L_OP=50.0, L_PD=20.0, L_PT=50.0, H_A=20.0, OC=20.0)
L_CD = math.sqrt(4100.0)
NONE = VARIANT(pythoncom.VT_DISPATCH, None)
mm = 0.001


def pose(xA):
    """Closed-form solution of F1 and F2 (radians) for the drawn branch (theta=phi=0 at xA=-80)."""
    K1 = (P["L_AB"] ** 2 - P["L_OB"] ** 2 - xA ** 2 - P["H_A"] ** 2) / (2 * P["L_OB"])
    th = math.atan(P["H_A"] / xA) - math.asin(K1 / math.hypot(xA, P["H_A"]))
    u = P["L_OP"] * math.cos(th)
    v = P["L_OP"] * math.sin(th) + P["OC"]
    K2 = (L_CD ** 2 - u * u - v * v - P["L_PD"] ** 2) / (2 * P["L_PD"])
    ph = math.acos(K2 / math.hypot(u, v)) - math.atan2(u, v)
    return th, ph


th, ph = pose(P["xA"])
O = (0.0, 0.0)
C = (0.0, -P["OC"])
S = (0.0, P["H_A"])
A = (P["xA"], P["H_A"])
B = (-P["L_OB"] * math.sin(th), P["L_OB"] * math.cos(th))
Pp = (P["L_OP"] * math.cos(th), P["L_OP"] * math.sin(th))
D = (Pp[0] - P["L_PD"] * math.sin(ph), Pp[1] + P["L_PD"] * math.cos(ph))
T = (Pp[0] + P["L_PT"] * math.cos(ph), Pp[1] + P["L_PT"] * math.sin(ph))

sw = win32com.client.Dispatch("SldWorks.Application")
sw.SetUserPreferenceToggle(10, False)  # swInputDimValOnCreate: no dimension popup
template = sw.GetUserPreferenceStringValue(8)  # swDefaultTemplatePart
doc = sw.NewDocument(template, 0, 0, 0)
if doc is None:
    sys.exit("Could not create part from template: %r" % template)
ext = doc.Extension
sm = doc.SketchManager

# First RefPlane in the tree is the Front plane (language-independent)
feat = doc.FirstFeature
while feat is not None and feat.GetTypeName2 != "RefPlane":
    feat = feat.GetNextFeature
feat.Select2(False, 0)
sm.InsertSketch(True)
sm.AddToDB = True


def line(p, q, construction=False):
    seg = sm.CreateLine(p[0] * mm, p[1] * mm, 0, q[0] * mm, q[1] * mm, 0)
    seg.ConstructionGeometry = construction
    return seg


def sel(*objs):
    doc.ClearSelection2(True)
    for o in objs:
        if o == "origin":
            ext.SelectByID2("Point1@Origin", "EXTSKETCHPOINT", 0, 0, 0, True, 0, NONE, 0)
        else:
            o.Select4(True, NONE)


def rel(name, *objs):
    sel(*objs)
    doc.SketchAddConstraints(name)


def start(seg):
    return seg.GetStartPoint2


def end(seg):
    return seg.GetEndPoint2


# Ground (link 0) + slider guide (construction)
oc = line(O, C, True)
os_ = line(O, S, True)
sa = line(S, A, True)          # slider travel: length = -xA
x0 = line(O, (30, 0), True)     # x0 reference at O, for theta
# Links
ab = line(A, B)                 # link 2
ob = line(O, B)                 # link 3
op = line(O, Pp)                # link 3
bp = line(B, Pp)                # link 3 (rigid triangle)
pd = line(Pp, D)                # link 4
pt = line(Pp, T)                # link 4
dt = line(D, T)                 # link 4 (rigid triangle)
cd = line(C, D)                 # link 5
x0p = line(Pp, (Pp[0] + 30, Pp[1]), True)  # x0 reference at P, for phi
sm.AddToDB = False

# Topology (pivots)
for seg in (oc, os_, x0, ob, op):
    rel("sgCOINCIDENT", start(seg), "origin")
rel("sgMERGEPOINTS", end(os_), start(sa))       # S
rel("sgMERGEPOINTS", end(sa), start(ab))        # pivot A (slider 1 / link 2)
rel("sgMERGEPOINTS", end(ab), end(ob))          # pivot B
rel("sgMERGEPOINTS", end(ob), start(bp))
rel("sgMERGEPOINTS", end(op), end(bp))          # pivot P
rel("sgMERGEPOINTS", end(op), start(pd))
rel("sgMERGEPOINTS", end(op), start(pt))
rel("sgMERGEPOINTS", end(op), start(x0p))
rel("sgMERGEPOINTS", end(pd), start(dt))        # pivot D
rel("sgMERGEPOINTS", end(pt), end(dt))          # T
rel("sgMERGEPOINTS", end(oc), start(cd))        # pivot C
rel("sgMERGEPOINTS", end(pd), end(cd))
# Orientation
for seg in (oc, os_):
    rel("sgVERTICAL2D", seg)
for seg in (sa, x0, x0p):
    rel("sgHORIZONTAL2D", seg)
rel("sgPERPENDICULAR", ob, op)   # OB = 20 y3, OP = 50 x3
rel("sgPERPENDICULAR", pd, pt)   # PD = 20 y4, PT = 50 x4

dims = {}


def dim(name, at, *objs, driven=False):
    sel(*objs)
    dd = doc.AddDimension2(at[0] * mm, at[1] * mm, 0)
    if dd is None:
        raise RuntimeError("dimension failed: " + name)
    d = dd.GetDimension2(0)
    if driven:
        d.DrivenState = 1  # swDimensionDriven
    d.Name = name
    dims[name] = d


def mid(p, q, dx=0, dy=0):
    return ((p[0] + q[0]) / 2 + dx, (p[1] + q[1]) / 2 + dy)


# Outputs (driven/reference): theta, phi
dim("theta", (25 * math.cos(th / 2), 25 * math.sin(th / 2)), x0, op, driven=True)
dim("phi", (Pp[0] + 25 * math.cos(ph / 2), Pp[1] + 25 * math.sin(ph / 2)), x0p, pt, driven=True)
# Driving dimensions (linked to global variables below)
dim("OC", mid(O, C, 8), oc)
dim("H_A", mid(O, S, -8), os_)
dim("sA", mid(S, A, 0, 8), sa)
dim("L_AB", mid(A, B, 0, 8), ab)
dim("L_OB", mid(O, B, -6), ob)
dim("L_OP", mid(O, Pp, 0, -6), op)
dim("L_PD", mid(Pp, D, -6), pd)
dim("L_PT", mid(Pp, T, 0, 6), pt)
dim("L_CD", mid(C, D, 6), cd)
doc.ClearSelection2(True)
sm.InsertSketch(True)  # exit sketch

sk = doc.FeatureByPositionReverse(0)
sk.Name = "Kinematics"

eq = doc.GetEquationMgr
equations = [
    '"xA" = %g' % P["xA"],
    '"L_AB" = 80', '"L_OB" = 20', '"L_OP" = 50', '"L_PD" = 20', '"L_PT" = 50',
    '"L_CD" = sqr ( 4100 )', '"H_A" = 20', '"OC" = 20',
    # Sketch driven by the globals
    '"sA@Kinematics" = - "xA"',
    '"L_AB@Kinematics" = "L_AB"', '"L_OB@Kinematics" = "L_OB"', '"L_OP@Kinematics" = "L_OP"',
    '"L_PD@Kinematics" = "L_PD"', '"L_PT@Kinematics" = "L_PT"', '"L_CD@Kinematics" = "L_CD"',
    '"H_A@Kinematics" = "H_A"', '"OC@Kinematics" = "OC"',
    # Closed-form solution of F1 = 0 (theta) and F2 = 0 (phi), in degrees
    # (x * x, not x ^ 2: SolidWorks substitutes -90 ^ 2 as -(90 ^ 2))
    '"K1" = ( "L_AB" * "L_AB" - "L_OB" * "L_OB" - "xA" * "xA" - "H_A" * "H_A" ) / ( 2 * "L_OB" )',
    '"theta_eq" = atn ( "H_A" / "xA" ) - arcsin ( "K1" / sqr ( "xA" * "xA" + "H_A" * "H_A" ) )',
    '"u" = "L_OP" * cos ( "theta_eq" )',
    '"v" = "L_OP" * sin ( "theta_eq" ) + "OC"',
    '"K2" = ( "L_CD" * "L_CD" - "u" * "u" - "v" * "v" - "L_PD" * "L_PD" ) / ( 2 * "L_PD" )',
    '"phi_eq" = arccos ( "K2" / sqr ( "u" * "u" + "v" * "v" ) ) - iif ( "v" > 0 , atn ( "u" / "v" ) , atn ( "u" / "v" ) + 180 )',
]
for e in equations:
    idx = eq.Add2(-1, e, True)
    if idx < 0:
        print("EQUATION REJECTED:", e)
doc.ForceRebuild3(False)

print("angular eq units (0=deg,1=rad):", eq.AngularEquationUnits)
for i in range(eq.GetCount):
    print("  %-90s -> %s" % (eq.Equation(i), eq.Value(i)))
print("sketch: theta = %.3f deg, phi = %.3f deg (python: %.3f, %.3f)" % (
    math.degrees(dims["theta"].SystemValue), math.degrees(dims["phi"].SystemValue),
    math.degrees(th), math.degrees(ph)))
print("L_CD =", dims["L_CD"].SystemValue * 1000, "sA =", dims["sA"].SystemValue * 1000)

errs = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
warns = VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
ok = ext.SaveAs(OUT, 0, 1, NONE, errs, warns)
print("saved" if ok else "save failed", OUT, errs.value, warns.value)
