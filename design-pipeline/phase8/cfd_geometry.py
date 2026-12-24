"""Closed 2D outlines of the morphing wing section, one per flap angle, from the Phase 7 poses file.

Outline order: trailing edge (lower corner) -> lower surface -> nose -> upper surface -> trailing edge (upper corner).
The blunt trailing edge is the straight line that closes it. Units: mm, wing angle 0, x along the chord.

The aerofoil file has 4 decimals, which is steps of 0.38 mm on a 3.8 m chord. A curve forced through every point
would have small waves, and those show up as false pressure waves. So a smoothing spline is used: it may leave the
points by about that rounding, and no more (check_outline reports the largest distance).
"""
import hashlib
import json
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
CHORD = 3800.0      # mm
X_FLEX = 0.70       # the fixed front ends here (fraction of chord), as p.layout.x_flex_start in Phase 3


def load_airfoil(path):
    """Upper and lower surface of the aerofoil file, each from nose to trailing edge, in mm."""
    rows = []
    with open(path) as f:
        for line in f.readlines()[1:]:
            v = line.split()
            if len(v) == 2:
                rows.append([float(v[0]), float(v[1])])
    a = np.array(rows)
    i = int(np.argmin(a[:, 0]))
    return a[:i + 1][::-1] * CHORD, a[i:] * CHORD


def load_pose(poses_file, flap_deg, joints=False):
    with open(poses_file) as f:
        J = json.load(f)
    d = np.array(J["deltas"], float)
    i = int(np.argmin(abs(d - flap_deg)))
    if abs(d[i] - flap_deg) > 1e-6:
        raise ValueError("Flap angle %g is not in %s" % (flap_deg, poses_file))
    q = J["poses"][i]
    out = {k: np.array(q[k], float) for k in ("flexUp", "flexLo", "tailUp", "tailLo")}
    for k in ("tailUp", "tailLo"):                       # front to back (tailLo is stored back to front)
        if out[k][0, 0] > out[k][-1, 0]:
            out[k] = out[k][::-1]
    if joints:                                           # tail front ends: E on top, T at the bottom
        out.update({k: np.array(q[k][0], float) for k in ("E", "T")})
    return out


def raw_points(airfoil_file, poses_file, flap_deg):
    """All source points in outline order, with the rounding size of each (mm)."""
    up, lo = load_airfoil(airfoil_file)
    q = load_pose(poses_file, flap_deg)
    xs = X_FLEX * CHORD

    def side(front, flex, tail):
        front = front[front[:, 0] < xs - 1e-6]
        gap = np.linalg.norm(flex[-1] - tail[0])
        if gap > 0.05:
            raise ValueError("Skin and tail do not meet: gap %.2f mm at flap %g" % (gap, flap_deg))
        # sizes: aerofoil file 0.11 mm (0.38 / sqrt(12)), much tighter at the nose where it really bends,
        # skin curve 0.02 mm
        s_front = np.interp(front[:, 0], [0.03 * CHORD, 0.12 * CHORD], [0.008, 0.11])
        return (np.vstack([front, flex, tail[1:]]),
                np.concatenate([s_front, np.full(len(flex), 0.02), np.full(len(tail) - 1, 0.11)]))

    U, su = side(up, q["flexUp"], q["tailUp"])
    L, sl = side(lo, q["flexLo"], q["tailLo"])
    pts = np.vstack([L[::-1], U[1:]])
    sig = np.concatenate([sl[::-1], su[1:]])
    return pts, sig


class Spline:
    """Natural cubic smoothing spline (Reinsch). lam = 0 goes through every point."""

    def __init__(self, t, y, sig, lam):
        n = len(t)
        h = np.diff(t)
        Q = np.zeros((n, n - 2))
        R = np.zeros((n - 2, n - 2))
        for j in range(n - 2):
            Q[j, j] = 1 / h[j]
            Q[j + 1, j] = -1 / h[j] - 1 / h[j + 1]
            Q[j + 2, j] = 1 / h[j + 1]
            R[j, j] = (h[j] + h[j + 1]) / 3
            if j < n - 3:
                R[j, j + 1] = R[j + 1, j] = h[j + 1] / 6
        W = (sig ** 2)[:, None]
        g = np.linalg.solve(R + lam * Q.T @ (W * Q), Q.T @ y)
        self.t, self.f = t, y - lam * W * (Q @ g)
        self.m = np.vstack([np.zeros((1, y.shape[1])), g, np.zeros((1, y.shape[1]))])

    def __call__(self, x, d=0):
        t, f, m = self.t, self.f, self.m
        i = np.clip(np.searchsorted(t, x, side="right") - 1, 0, len(t) - 2)
        h = (t[i + 1] - t[i])[:, None]
        a = ((t[i + 1] - x)[:, None]) / h
        b = 1 - a
        if d == 0:
            return a * f[i] + b * f[i + 1] + ((a ** 3 - a) * m[i] + (b ** 3 - b) * m[i + 1]) * h ** 2 / 6
        if d == 1:
            return (f[i + 1] - f[i]) / h + (-(3 * a ** 2 - 1) * m[i] + (3 * b ** 2 - 1) * m[i + 1]) * h / 6
        return a * m[i] + b * m[i + 1]


def build(airfoil_file, poses_file, flap_deg, lam=2.0e6):
    """The smooth outline of one flap angle: dict with the spline and the source points."""
    pts, sig = raw_points(airfoil_file, poses_file, flap_deg)
    t = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))])
    return {"flap": flap_deg, "raw": pts, "spline": Spline(t, pts, sig, lam), "t_raw": t}


def shape_id(o):
    """Short code of the outline: the same shape always gives the same code."""
    return hashlib.sha1(np.round(o["spline"].f, 3).tobytes()).hexdigest()[:10]


def sample(o, n=1201):
    """n points along the outline, closer together where it bends (nose) and near the trailing edge."""
    S, L = o["spline"], o["t_raw"][-1]
    x = np.linspace(0, L, 8001)
    d1, d2 = S(x, 1), S(x, 2)
    k = abs(d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0]) / np.linalg.norm(d1, axis=1) ** 3
    size = 1 / np.sqrt((k * 8) ** 2 + (1 / 700.0) ** 2 + (1 / (60.0 + 0.6 * np.minimum(x, L - x))) ** 2)
    c = np.concatenate([[0], np.cumsum(0.5 * (1 / size[1:] + 1 / size[:-1]) * np.diff(x))])
    return S(np.interp(np.linspace(0, c[-1], n), c, x))


def curvature(o, x):
    d1, d2 = o["spline"](x, 1), o["spline"](x, 2)
    return (d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0]) / np.linalg.norm(d1, axis=1) ** 3


def join_ids(raw):
    """Rows of the four points where a skin meets the fixed front or the tail."""
    d = np.linalg.norm(np.diff(raw, axis=0), axis=1)
    n = len(raw)
    front = [i for i in range(1, n - 1) if abs(raw[i, 0] - X_FLEX * CHORD) < 0.02]
    if len(front) != 2:
        raise ValueError("Could not find the two skin joins at %.0f %% chord" % (100 * X_FLEX))
    lower, upper = min(front), max(front)
    return [lower, lower - 21, upper, upper + 21]          # each skin has 22 points


def kink(raw, i):
    """Angle between the source curve just before and just after point i (deg), from a parabola on each side."""
    a = []
    for ids in (range(i - 3, i + 1), range(i, i + 4)):
        p = raw[list(ids)] - raw[i]
        u = raw[i + 1] - raw[i - 1]
        u = u / np.linalg.norm(u)
        x, y = p @ u, p @ np.array([-u[1], u[0]])
        a.append(np.degrees(np.arctan(np.linalg.lstsq(np.c_[x, x ** 2], y, rcond=None)[0][0])))
    return abs(a[1] - a[0])


def check_outline(o):
    """Checks one outline. Returns a dict of measured values and a pass flag."""
    from shapely.geometry import Polygon, LineString, Point
    P = sample(o)
    dense = o["spline"](np.linspace(0, o["t_raw"][-1], 20001))
    line = LineString(dense)
    dev = np.array([line.distance(Point(p)) for p in o["raw"]])
    v = np.diff(P, axis=0)
    ang = np.unwrap(np.arctan2(v[:, 1], v[:, 0]))
    seg = np.linalg.norm(v, axis=1)
    rear = P[1:-1, 0] > 0.10 * CHORD
    turn = abs(np.degrees(np.diff(ang)))
    joins = [kink(o["raw"], i) for i in join_ids(o["raw"])]
    poly = Polygon(P)
    r = {"flap": o["flap"], "valid": bool(poly.is_valid), "area_m2": poly.area / 1e6,
         "te_gap_mm": float(np.linalg.norm(P[0] - P[-1])), "max_dev_mm": float(dev.max()),
         "max_dev_x": float(o["raw"][dev.argmax(), 0]), "max_turn_deg": float(turn[rear].max()),
         "kink_deg": float(max(joins)), "min_seg_mm": float(seg.min()), "max_seg_mm": float(seg.max())}
    r["ok"] = r["valid"] and r["max_dev_mm"] < 0.40 and r["max_turn_deg"] < 1.0 and r["kink_deg"] < 1.0
    return r
