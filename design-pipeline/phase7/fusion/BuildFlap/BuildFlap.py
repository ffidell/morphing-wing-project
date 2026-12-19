"""BuildFlap - full-size roller belt flap (Phase 7): one Phase 3 design (run_011 Design 1 by default) + one central actuator, as a Fusion assembly.
(Builds its own fixed wing; the linkage and flap are rebuilt from the MATLAB poses.)

How to iterate:
  1. in MATLAB, export_fusion.m (Phase 7) writes the poses of the chosen design and points
     ../../current_design.json at them; edit ../../params/cad_params.json for angles, thicknesses, joint sizes
  2. in Fusion: Shift+S > Scripts and Add-Ins > + (add this folder once) > BuildFlap > Run
  3. a NEW, unsaved design is built (fixed wing, anchor laps, one flap pose per angle); nothing existing is
     overwritten (only `visible_deg` is shown; switch poses with the eye icons in the browser)
  4. nothing is saved or exported automatically: save the design yourself (File > Export > .f3d) if you want
     to keep it, e.g. in ../../results/from_<run>/design_<n>/

Model rules (Attempt 3):
  - friction neglected: pure roller (roller and carbon-on-surface friction not modelled)
  - anchor joint at 70 % chord = bonded and bolted lap, joggled so the belt sits flush (minimum thickness)
  - tip joint = perforated overmould: carbon end thinned, rubber cap over it, rubber plugs through holes (flush)
  - linkage geometry and hardware sizes from the Phase 3 design named in ../../current_design.json
Axes: x along the chord from the leading edge, y up, z along the span. Units in this file: mm.
"""
import os, json, math, bisect

HERE = os.path.dirname(os.path.abspath(__file__))
CAD_DIR = os.path.dirname(os.path.dirname(HERE))

# --- settings added for the fixed copy -----------------------------------------------------------
# INCLUDE_FASTENERS = False leaves out pins, bolts, nuts and the anchor-lap bolts (their holes stay). Good for ANSYS.
INCLUDE_FASTENERS = False
FASTENER_NAMES = ('Pin ', 'Pin,', 'Platform-to-rib bolts', 'Bolt and nut')   # phase7 (holds params/, data/ and current_design.json)


# ============================================================ geometry (pure Python, no Fusion)

def poses_file(cad_dir=None):
    """Poses to build: the file named in phase7/current_design.json (written by export_fusion.m in MATLAB),
    else data/poses_run_011_design_1.json (run_011 Design 1, Lucas's original)."""
    cad_dir = cad_dir or CAD_DIR
    ptr = os.path.join(cad_dir, 'current_design.json')
    if os.path.isfile(ptr):
        f = os.path.join(cad_dir, json.load(open(ptr))['poses_file'])
        if os.path.isfile(f):
            return f
    return os.path.join(cad_dir, 'data', 'poses_run_011_design_1.json')


def _store_from_files(cad_dir):
    """Fill the in-memory store from the CAD folder: params/cad_params.json, data/sc20414.dat, data/poses_run_011_design_1.json."""
    import sys, types
    S = types.ModuleType('a31store')
    S.P = json.load(open(os.path.join(cad_dir, 'params', 'cad_params.json')))
    S.AF = open(os.path.join(cad_dir, 'data', 'sc20414.dat')).read()
    S.K = json.load(open(poses_file(cad_dir)))
    S.M = None
    sys.modules['a31store'] = S

def load_inputs(cad_dir=None):
    import sys
    S = sys.modules.get('a31store')
    if S is None:
        _store_from_files(cad_dir or CAD_DIR)
        S = sys.modules['a31store']
    P, af, K = S.P, S.AF, S.K
    c = P['wing']['chord']
    rows = []
    for line in af.splitlines()[1:]:
        v = line.split()
        if len(v) >= 2:
            rows.append((float(v[0]) * c, float(v[1]) * c))
    iLE = min(range(len(rows)), key=lambda i: rows[i][0])
    up = list(reversed(rows[:iLE + 1]))
    lo = rows[iLE:]
    return P, up, lo, K


def dist(a, b):
    return math.hypot(b[0] - a[0], b[1] - a[1])


def dense(pts, step=1.0):
    """Centripetal Catmull-Rom through pts, sampled about every `step` mm."""
    P = [tuple(p) for p in pts]
    Q = [P[0]]
    for p in P[1:]:
        if dist(p, Q[-1]) > 1e-9:
            Q.append(p)
    P = Q
    if len(P) < 3:
        n = max(2, int(math.ceil(dist(P[0], P[-1]) / step)) + 1)
        return [(P[0][0] + (P[-1][0] - P[0][0]) * k / (n - 1), P[0][1] + (P[-1][1] - P[0][1]) * k / (n - 1)) for k in range(n)]
    E = [(2 * P[0][0] - P[1][0], 2 * P[0][1] - P[1][1])] + P + [(2 * P[-1][0] - P[-2][0], 2 * P[-1][1] - P[-2][1])]
    out = []
    for i in range(1, len(E) - 2):
        p0, p1, p2, p3 = E[i - 1], E[i], E[i + 1], E[i + 2]
        t0 = 0.0
        t1 = t0 + max(dist(p0, p1), 1e-9) ** 0.5
        t2 = t1 + max(dist(p1, p2), 1e-9) ** 0.5
        t3 = t2 + max(dist(p2, p3), 1e-9) ** 0.5
        m = max(2, int(math.ceil(dist(p1, p2) / step)))
        last = (i == len(E) - 3)
        for k in range(m + (1 if last else 0)):
            t = t1 + (t2 - t1) * k / m
            def lerp(a, b, ta, tb):
                w = (t - ta) / (tb - ta)
                return (a[0] + (b[0] - a[0]) * w, a[1] + (b[1] - a[1]) * w)
            A1 = lerp(p0, p1, t0, t1); A2 = lerp(p1, p2, t1, t2); A3 = lerp(p2, p3, t2, t3)
            B1 = lerp(A1, A2, t0, t2); B2 = lerp(A2, A3, t1, t3)
            out.append(lerp(B1, B2, t1, t2))
    return out


def plen(P):
    return sum(dist(P[i], P[i + 1]) for i in range(len(P) - 1))


class Path:
    """Polyline with arc length; normal(s) = (ty, -tx) = inward for a clockwise loop."""
    def __init__(self, pieces):
        pts, self.junctions = [], []
        for pc in pieces:
            for p in pc:
                if not pts or dist(p, pts[-1]) > 1e-6:
                    pts.append(tuple(p))
            self.junctions.append(len(pts) - 1)
        self.p = pts
        self.s = [0.0]
        for i in range(1, len(pts)):
            self.s.append(self.s[-1] + dist(pts[i - 1], pts[i]))
        self.L = self.s[-1]
        n = len(pts)
        self.t = []
        for i in range(n):
            a, b = pts[max(i - 1, 0)], pts[min(i + 1, n - 1)]
            d = dist(a, b)
            self.t.append(((b[0] - a[0]) / d, (b[1] - a[1]) / d))
        self.jun_s = [self.s[j] for j in self.junctions[:-1]]

    def at(self, s):
        s = min(max(s, 0.0), self.L)
        i = min(max(bisect.bisect_right(self.s, s) - 1, 0), len(self.s) - 2)
        w = (s - self.s[i]) / max(self.s[i + 1] - self.s[i], 1e-12)
        p = (self.p[i][0] + (self.p[i + 1][0] - self.p[i][0]) * w, self.p[i][1] + (self.p[i + 1][1] - self.p[i][1]) * w)
        tx = self.t[i][0] + (self.t[i + 1][0] - self.t[i][0]) * w
        ty = self.t[i][1] + (self.t[i + 1][1] - self.t[i][1]) * w
        m = math.hypot(tx, ty)
        return p, (tx / m, ty / m), (ty / m, -tx / m)

    def off(self, s, d):
        p, t, n = self.at(s)
        return (p[0] + n[0] * d, p[1] + n[1] * d)

    def kinks(self, deg=3.0):
        out = []
        for j in self.junctions[:-1]:
            if 1 <= j < len(self.p) - 1:
                a = (self.p[j][0] - self.p[j - 1][0], self.p[j][1] - self.p[j - 1][1])
                b = (self.p[j + 1][0] - self.p[j][0], self.p[j + 1][1] - self.p[j][1])
                ang = math.degrees(abs(math.atan2(a[0] * b[1] - a[1] * b[0], a[0] * b[0] + a[1] * b[1])))
                if ang > deg:
                    out.append(self.s[j])
        return out

    def sample(self, sa, sb, dsmax=15.0, dsmin=0.8, turn=4.0):
        """Adaptive stations between sa and sb (both included, either direction)."""
        rev = sb < sa
        a, b = (sb, sa) if rev else (sa, sb)
        i0 = bisect.bisect_right(self.s, a)
        i1 = bisect.bisect_left(self.s, b)
        out = [a]
        _, tl, _ = self.at(a)
        for i in range(i0, i1):
            s = self.s[i]
            if s - out[-1] < dsmin or b - s < dsmin:
                continue
            _, t, _ = self.at(s)
            ang = math.degrees(math.acos(max(-1.0, min(1.0, t[0] * tl[0] + t[1] * tl[1]))))
            if s - out[-1] >= dsmax or ang >= turn:
                out.append(s); tl = t
        out.append(b)
        return list(reversed(out)) if rev else out


def _split(sa, sb, cuts):
    lo, hi = min(sa, sb), max(sa, sb)
    inner = sorted(c for c in cuts if lo + 0.5 < c < hi - 0.5)
    pts = [sa] + (inner if sb > sa else list(reversed(inner))) + [sb]
    return [(pts[i], pts[i + 1]) for i in range(len(pts) - 1)]


def band(path, out_segs, in_segs, cuts=(), dsmax=15.0):
    """Closed loop of pieces (point lists). out_segs/in_segs: [(s_a, s_b, depth)], contiguous, increasing s.
    Pieces share end points; 2-point pieces are lines, longer ones splines."""
    pieces = []
    def add(pts):
        if pieces and dist(pieces[-1][-1], pts[0]) > 1e-6:
            pieces.append([pieces[-1][-1], pts[0]])
        pieces.append(pts)
    for sa, sb, d in out_segs:
        for a, b in _split(sa, sb, cuts):
            add([path.off(s, d) for s in path.sample(a, b, dsmax)])
    for sa, sb, d in reversed(in_segs):
        for a, b in _split(sb, sa, cuts):
            add([path.off(s, d) for s in path.sample(a, b, dsmax)])
    if dist(pieces[-1][-1], pieces[0][0]) > 1e-6:
        pieces.append([pieces[-1][-1], pieces[0][0]])
    return pieces


def x_cut(D, xmax, from_le=True):
    """Part of a LE->TE dense side with x <= xmax, ending exactly at xmax."""
    out = []
    for i, p in enumerate(D):
        if p[0] <= xmax:
            out.append(p)
        else:
            q = D[i - 1]
            w = (xmax - q[0]) / (p[0] - q[0])
            out.append((xmax, q[1] + (p[1] - q[1]) * w))
            break
    return out


def x_range(D, x0, x1):
    """Part of a LE->TE dense side between x0 and x1 (x0 < x1), exact end points."""
    def y(x):
        for i in range(1, len(D)):
            if D[i][0] >= x:
                q, p = D[i - 1], D[i]
                return q[1] + (p[1] - q[1]) * (x - q[0]) / (p[0] - q[0])
        return D[-1][1]
    pts = [(x0, y(x0))] + [p for p in D if x0 < p[0] < x1] + [(x1, y(x1))]
    return pts


def compute_model(P, up, lo, K):
    c = P['wing']['chord']
    W = c * P['wing']['span_ratio']
    nm = P['wing']['n_mech']
    zM = [W * (k + 0.5) / nm for k in range(nm)]
    xs = P['wing']['x_flex_start_frac'] * c
    lap = P['anchor_lap']['lap_len']
    xl = xs - lap
    tc, tr = P['belt']['t_carbon'], P['belt']['t_rubber']
    ts = P['fixed_wing']['t_skin']
    upD, loD = dense(up, 0.5), dense(lo, 0.5)
    M = {'chord': c, 'span': W, 'zM': zM, 'xs': xs, 'xl': xl}

    # fixed shell (0 .. xl), clockwise: lower from xl forward to LE, then upper aft to xl
    shell = Path([list(reversed(x_cut(loD, xl))), x_cut(upD, xl)])
    M['shell'] = band(shell, [(0, shell.L, 0.0)], [(0, shell.L, ts)], shell.kinks(), dsmax=25.0)
    # joggled lap skins (xl - 8 .. xs): depth 0 -> t_carbon over the ramp, so the belt sits flush
    ramp = P['anchor_lap']['joggle_ramp']
    def lap_loop(path, forward):
        loop_o, loop_i = [], []
        n = int(round(path.L))
        for k in range(n + 1):
            s = path.L * k / n
            x = path.at(s)[0][0]
            u = (x - (xl - ramp)) if forward else (x - (xl - ramp))
            d = 0.0 if u <= 0 else min(tc, tc * u / ramp)
            loop_o.append(path.off(s, d)); loop_i.append(path.off(s, d + ts))
        pts = loop_o + list(reversed(loop_i))
        return [[pts[i], pts[(i + 1) % len(pts)]] for i in range(len(pts))]
    lapUp = Path([x_range(upD, xl - 2 * ramp, xs)])
    lapLo = Path([list(reversed(x_range(loD, xl - 2 * ramp, xs)))])
    M['lapU'] = lap_loop(lapUp, True)
    M['lapL'] = lap_loop(lapLo, False)

    def y_at(D, x):
        r = x_range(D, x - 1, x + 1)
        return r[1][1] if len(r) > 2 else (r[0][1] + r[-1][1]) / 2
    M['spars'] = []
    for f in P['fixed_wing']['spar_x_frac']:
        x = f * c
        M['spars'].append({'x': x, 'yl': y_at(loD, x) + ts - 0.3, 'yu': y_at(upD, x) - ts + 0.3})

    # bracket outline (support rib) inside the fixed skin
    S = P['support']
    xb0, xb1 = S['bracket_x_start'], S['bracket_x_lap_clear']
    top = [(x, y - ts - 0.5) for x, y in x_range(upD, xb0, xb1)]
    bot = [(x, y + ts + 0.5) for x, y in x_range(loD, xb0, xb1)]
    yt, yb = top[-1][1] - S['bracket_drop_at_lap'], bot[-1][1] + S['bracket_drop_at_lap']
    M['bracket'] = top + [(xb1, yt), (xs, yt), (xs, yb), (xb1, yb)] + list(reversed(bot))
    M['lo_outer'] = lambda x: y_at(loD, x)

    # carbon lengths from the 70 % anchors: shortest flexible skin over all poses + tail surface - margin
    pose0 = K['poses'][K['deltas'].index(0.0)]
    TuL = plen(dense(pose0['tailUp'], 1.0)); TlL = plen(dense(pose0['tailLo'], 1.0))
    if 'FuFl' in K:
        Fu, Fl = K['FuFl']
    else:
        Fu = min(plen(dense(q['flexUp'], 1.0)) for q in K['poses'])
        Fl = min(plen(dense(q['flexLo'], 1.0)) for q in K['poses'])
    mg = P['belt']['margin_to_TE']
    Cu, Cl = Fu + TuL - mg, Fl + TlL - mg
    M['Cu'], M['Cl'] = Cu, Cl

    # anchor bolts (fixed): stations on the outer lap surface, with inward normal
    bolts = []
    nb = max(1, int(round(W / P['anchor_lap']['bolt_pitch'])))
    lapUpPath = Path([x_range(upD, xl, xs)])
    lapLoPath = Path([list(reversed(x_range(loD, xl, xs)))])
    for fr in P['anchor_lap']['bolt_rows_frac']:
        for path, s in ((lapUpPath, fr * lap), (lapLoPath, (1 - fr) * lap)):
            p, t, n = path.at(s)
            for k in range(nb):
                bolts.append({'p': p, 't': t, 'n': n, 'z': W * (k + 0.5) / nb})
    M['bolts'] = bolts

    J = K['lugNames']
    lugR = dict(zip(J, K['lugR']))
    eD, wall = P['linkage']['e_over_D'], P['linkage']['bush_wall']
    M['lugR'] = lugR
    M['holeR'] = {k: lugR[k] / eD / 2 for k in J}
    M['pinR'] = {k: max(lugR[k] / eD / 2 - wall, 3.0) for k in J}
    M['linkW'] = dict(zip(K['linkNames'], K['linkW']))
    M['A_of'] = {d: tuple(q['A'][0]) for d, q in zip(K['deltas'], K['poses'])}
    M['A_min'] = min(a[0] for a in M['A_of'].values())
    M['A_max'] = max(a[0] for a in M['A_of'].values())

    # poses
    M['poses'] = []
    ov, cap = P['tip_joint']['overlap'], P['tip_joint']['rubber_cap']
    nh = max(1, int(round(W / P['tip_joint']['hole_pitch'])))
    for deg in P['flap_deg']:
        q = K['poses'][K['deltas'].index(float(deg))]
        fu, fl = dense(q['flexUp'], 1.0), dense(q['flexLo'], 1.0)
        tu, tl = dense(q['tailUp'], 1.0), dense(q['tailLo'], 1.0)      # tailUp E->TE, tailLo TE->T
        TEu, TEl = tu[-1], tl[0]
        cR = ((TEu[0] + TEl[0]) / 2, (TEu[1] + TEl[1]) / 2)
        Rt = dist(TEu, TEl) / 2
        a0 = math.atan2(TEu[1] - cR[1], TEu[0] - cR[0])
        a1 = math.atan2(TEl[1] - cR[1], TEl[0] - cR[0])
        sw = ((a1 - a0) % (2 * math.pi)) - 2 * math.pi              # clockwise, through the aft side
        na = max(8, int(abs(sw) * Rt / 0.5))
        arc = [(cR[0] + Rt * math.cos(a0 + sw * k / na), cR[1] + Rt * math.sin(a0 + sw * k / na)) for k in range(na + 1)]
        lapU = x_range(upD, xl, xs)
        lapL = list(reversed(x_range(loD, xl, xs)))
        path = Path([lapU, fu, tu, arc, tl, list(reversed(fl)), lapL])
        js = [path.s[j] for j in path.junctions]       # ends of: lapU fu tu arc tl fl lapL
        sE, sTEu, sTEl, sT = js[1], js[2], js[3], js[4]
        St = path.L
        sJu, sJl = lap + Cu, St - (lap + Cl)
        cuts = path.kinks()
        pose = {'deg': deg, 'St': St, 'sJu': sJu, 'sJl': sJl, 'cR': cR, 'Rt': Rt, 'roller_r': Rt - tr,
                'gapU_TE': sTEu - sJu, 'gapL_TE': sJl - sTEl}
        pose['carbonU'] = band(path, [(0, sJu - ov, 0.0), (sJu - ov, sJu, cap)], [(0, sJu, tc)], cuts)
        pose['carbonL'] = band(path, [(sJl, sJl + ov, cap), (sJl + ov, St, 0.0)], [(sJl, St, tc)], cuts)
        pose['rubber'] = band(path, [(sJu - ov, sJl + ov, 0.0)],
                              [(sJu - ov, sJu, cap), (sJu, sJl, tr), (sJl, sJl + ov, cap)], cuts, dsmax=6.0)
        tb = max(tc, tr)
        A = [path.off(s, tb) for s in path.sample(sE, sTEu)]
        B = [path.off(s, tb) for s in path.sample(sTEl, sT)]
        pose['tail'] = [A, [A[-1], B[0]], B, [B[-1], A[0]]]
        # E and T are rigid (link 4 + tail = one part): link 4 material must stay inside the belt track
        Lk = P['linkage']
        di = tb + Lk['belt_clearance']
        inside = []
        for a, b in _split(lap, St - lap, cuts):
            pc = [path.off(s, di) for s in path.sample(a, b)]
            if inside and dist(inside[-1][-1], pc[0]) > 1e-6:
                inside.append([inside[-1][-1], pc[0]])
            inside.append(pc)
        inside.append([inside[-1][-1], inside[0][0]])
        pose['inside_belt'] = inside
        Lf = Lk['tail_fitting_len']
        FA = [path.off(s, di) for s in path.sample(sE, sE + Lf)]
        FB = [path.off(s, di) for s in path.sample(sT - Lf, sT)]
        pose['tail_fitting'] = [FA, [FA[-1], FB[0]], FB, [FB[-1], FA[0]]]
        # gusset in the E-T corner: gives back the bar section that the belt-track clip removes
        Jq = {k: tuple(q[k][0]) for k in ('P', 'D', 'T', 'E')}
        gl = Lk['gusset_len']
        def along(a, b, d):
            L = dist(Jq[a], Jq[b])
            return (Jq[a][0] + (Jq[b][0] - Jq[a][0]) * d / L, Jq[a][1] + (Jq[b][1] - Jq[a][1]) * d / L)
        g = [Jq['E'], along('E', 'P', gl), along('T', 'P', gl), along('T', 'D', gl), Jq['T']]
        pose['gusset'] = [[g[i], g[(i + 1) % len(g)]] for i in range(len(g))]
        holes = []
        for s in (sJu - ov / 2, sJl + ov / 2):
            p, t, n = path.at(s)
            for k in range(nh):
                holes.append({'p': p, 'n': n, 'z': W * (k + 0.5) / nh})
        pose['holes'] = holes
        pose['joints'] = {k: tuple(q[k][0]) for k in J}
        M['poses'].append(pose)
    return M


# ============================================================ Fusion build
def _fusion():
    import adsk.core, adsk.fusion
    return adsk.core, adsk.fusion


def model_name(P):
    return '%s %s' % (P['model_name'], P['version'])


def P3(x, y, z=0.0):
    core, _ = _fusion()
    return core.Point3D.create(x / 10.0, y / 10.0, z / 10.0)


def V3(x, y, z=0.0):
    core, _ = _fusion()
    return core.Vector3D.create(x, y, z)


class Builder:
    def __init__(self, P, M, design):
        self.core, self.fus = _fusion()
        self.P, self.M, self.design = P, M, design
        self.tbm = self.fus.TemporaryBRepManager.get()
        self.root = design.rootComponent
        self.app = self.core.Application.get()

    # ---- temporary solids (mm in, cm inside)
    def cyl(self, p1, p2, r1, r2=None):
        return self.tbm.createCylinderOrCone(P3(*p1), r1 / 10.0, P3(*p2), (r1 if r2 is None else r2) / 10.0)

    def box(self, c, ldir, wdir, L, Wd, H):
        obb = self.core.OrientedBoundingBox3D.create(P3(*c), V3(*ldir), V3(*wdir), L / 10.0, Wd / 10.0, H / 10.0)
        return self.tbm.createBox(obb)

    def union(self, a, b):
        self.tbm.booleanOperation(a, b, self.fus.BooleanTypes.UnionBooleanType)
        return a

    def diff(self, a, b):
        self.tbm.booleanOperation(a, b, self.fus.BooleanTypes.DifferenceBooleanType)
        return a

    def union_all(self, items):
        acc = None
        for b in items:
            acc = b if acc is None else self.union(acc, b)
        return acc

    def moved(self, body, dz):
        m = self.core.Matrix3D.create()
        m.translation = V3(0, 0, dz / 10.0)
        self.tbm.transform(body, m)
        return body

    # ---- sketch a loop of pieces and extrude it into a temporary body
    def loop_body(self, comp, loops, height, z0=0.0):
        sk = comp.sketches.add(comp.xYConstructionPlane)
        sk.isComputeDeferred = True
        lines = sk.sketchCurves.sketchLines
        splines = sk.sketchCurves.sketchFittedSplines
        for pieces in loops:
            first = prev = None
            for i, pc in enumerate(pieces):
                last = (i == len(pieces) - 1)
                a = prev if prev is not None else P3(*pc[0])
                b = first if (last and first is not None) else P3(*pc[-1])
                if len(pc) == 2:
                    cv = lines.addByTwoPoints(a, b)
                else:
                    oc = self.core.ObjectCollection.create()
                    oc.add(a)
                    for p in pc[1:-1]:
                        oc.add(P3(*p))
                    oc.add(b)
                    cv = splines.add(oc)
                if first is None:
                    first = cv.startSketchPoint
                prev = cv.endSketchPoint
        sk.isComputeDeferred = False
        prof = self.core.ObjectCollection.create()
        for p in sk.profiles:
            prof.add(p)
        ext = comp.features.extrudeFeatures
        inp = ext.createInput(prof, self.fus.FeatureOperations.NewBodyFeatureOperation)
        inp.setDistanceExtent(False, self.core.ValueInput.createByReal(height / 10.0))
        f = ext.add(inp)
        tb = self.union_all([self.tbm.copy(b) for b in f.bodies])
        for b in list(f.bodies):
            b.deleteMe()
        sk.deleteMe()
        if z0:
            self.moved(tb, z0)
        return tb

    def add(self, comp, tb, name, look=None, mat=None):
        b = comp.bRepBodies.add(tb)
        b.name = name
        if mat is not None:
            b.material = mat
        if look is not None:
            b.appearance = look
        return b

    def new_comp(self, parent, name, dz=0.0):
        m = self.core.Matrix3D.create()
        if dz:
            m.translation = V3(0, 0, dz / 10.0)
        occ = parent.occurrences.addNewComponent(m)
        occ.component.name = name
        return occ

    def copy_occ(self, parent_occ, comp, m):
        """Add an occurrence of comp under parent_occ (None = root) and force its transform m (parent space).
        Fusion composes the transform of a new copy with the first occurrence, so it is set again on the
        root-context proxy afterwards."""
        if isinstance(m, (int, float)):
            dz = m
            m = self.core.Matrix3D.create()
            m.translation = V3(0, 0, dz / 10.0)
        if parent_occ is None:
            o = self.root.occurrences.addExistingComponent(comp, m)
            o.transform2 = m
            return o
        o = parent_occ.component.occurrences.addExistingComponent(comp, m)
        px = o.createForAssemblyContext(parent_occ)
        full = m.copy()
        full.transformBy(parent_occ.transform2)
        px.transform2 = full
        return px

    # ---- appearances and materials
    def look(self, key, rgb, words):
        des = self.design
        name = 'A3 ' + key
        a = des.appearances.itemByName(name)
        if a:
            return a
        src = None
        for i in range(self.app.materialLibraries.count):
            lib = self.app.materialLibraries.item(i)
            if 'ppearance' not in lib.name:
                continue
            for w in words:
                for j in range(lib.appearances.count):
                    cand = lib.appearances.item(j)
                    if w.lower() in cand.name.lower():
                        src = cand
                        break
                if src:
                    break
            if src:
                break
        if src is None:
            return None
        a = des.appearances.addByCopy(src, name)
        for k in range(a.appearanceProperties.count):
            pr = a.appearanceProperties.item(k)
            if pr.objectType == self.core.ColorProperty.classType() and pr.id in ('opaque_albedo', 'generic_diffuse', 'metal_f0', 'layered_diffuse'):
                pr.value = self.core.Color.create(rgb[0], rgb[1], rgb[2], 255)
        return a

    def material(self, words):
        for i in range(self.app.materialLibraries.count):
            lib = self.app.materialLibraries.item(i)
            if 'aterial' not in lib.name or 'ppearance' in lib.name:
                continue
            for w in words:
                for j in range(lib.materials.count):
                    m = lib.materials.item(j)
                    if m.name.lower() == w.lower():
                        return m
            for w in words:
                for j in range(lib.materials.count):
                    m = lib.materials.item(j)
                    if w.lower() in m.name.lower():
                        return m
        return None

    def styles(self):
        if hasattr(self, 'S'):
            return self.S
        L, Mt = self.look, self.material
        self.S = {
            'alu':    (L('aluminium', (205, 207, 212), ['Aluminum - Satin', 'Aluminum']), Mt(['Aluminum 7075', 'Aluminum'])),
            'spar':   (L('spar', (150, 155, 165), ['Aluminum - Satin', 'Aluminum']), Mt(['Aluminum 7075', 'Aluminum'])),
            'rib':    (L('support', (80, 120, 180), ['Paint - Enamel Glossy', 'Plastic - Matte', 'Aluminum']), Mt(['Aluminum 6061', 'Aluminum'])),
            'carbon': (L('carbon', (30, 30, 34), ['Carbon Fiber', 'Paint - Enamel Glossy', 'Plastic - Matte']), Mt(['Carbon Fiber', 'Carbon'])),
            'rubber': (L('rubber', (235, 120, 30), ['Rubber', 'Plastic - Matte', 'Paint - Enamel Glossy']), Mt(['Rubber, Natural', 'Rubber'])),
            'tail':   (L('tail', (190, 195, 200), ['Aluminum - Satin', 'Aluminum']), Mt(['Aluminum 7075', 'Aluminum'])),
            'steel':  (L('steel', (120, 122, 128), ['Steel - Satin', 'Steel']), Mt(['Steel, Alloy', 'Steel'])),
            'L3':     (L('link 3', (200, 60, 55), ['Paint - Enamel Glossy', 'Plastic - Matte', 'Aluminum']), Mt(['Aluminum 6061', 'Aluminum'])),
            'L4':     (L('link 4', (60, 160, 85), ['Paint - Enamel Glossy', 'Plastic - Matte', 'Aluminum']), Mt(['Aluminum 6061', 'Aluminum'])),
            'AB':     (L('link AB', (230, 185, 40), ['Paint - Enamel Glossy', 'Plastic - Matte', 'Aluminum']), Mt(['Aluminum 6061', 'Aluminum'])),
            'CD':     (L('link CD', (150, 85, 200), ['Paint - Enamel Glossy', 'Plastic - Matte', 'Aluminum']), Mt(['Aluminum 6061', 'Aluminum'])),
            'dark':   (L('actuator', (60, 62, 68), ['Paint - Enamel Glossy', 'Plastic - Matte', 'Steel']), Mt(['Steel, Alloy', 'Steel'])),
        }
        return self.S

    def put_rgb(self, comp, tb, name, key, rgb):
        look = self.look(key, rgb, ['Paint - Enamel Glossy', 'Plastic - Glossy', 'Plastic - Matte'])
        return self.add(comp, tb, name, look, None)

    def actuator_frame(self):
        P, M = self.P, self.M
        Ac = P['actuator']
        S = P['support']
        zA = P['linkage']['layer_z']['AB']
        yA = M['A_of'][0.0][1]
        rib_face = S['bracket_z'][0] + S['bracket_t'] / 2
        z_lo = rib_face + Ac['plate_t']                       # plate top = start of the actuator bodies
        z_hi = 2 * zA - z_lo                                   # symmetric about the screw axis
        cb = Ac['clevis_back']
        bush1 = M['A_min'] - cb - 5
        bush0 = bush1 - Ac['bushing_len']
        return Ac, zA, yA, rib_face, z_lo, z_hi, bush0, bush1

    def actuator_bolts(self, cut=False):
        Ac, zA, yA, rib_face, z_lo, z_hi, b0, b1 = self.actuator_frame()
        t = self.P['support']['bracket_t']
        r = Ac['mount_bolt_d'] / 2 + (0.2 if cut else 0)
        out = []
        for x, y in Ac['mount_bolts']:
            if cut:
                out.append(self.cyl((x, y, rib_face - t - 2), (x, y, z_lo + 2), r))
            else:
                b = self.cyl((x, y, rib_face - t - 6.5), (x, y, rib_face - t), 8.5)                 # head
                self.union(b, self.cyl((x, y, rib_face - t), (x, y, z_lo + 8 + 2), r))            # shank
                self.union(b, self.cyl((x, y, z_lo), (x, y, z_lo + 8), 8.5))                       # nut
                out.append(b)
        return self.union_all(out)

    def platform(self):
        """Shelf on the lower skin: foot, 3 webs with lightening holes, deck, motor saddle; plus fastener solids and cutters."""
        P, M = self.P, self.M
        Pl, Ac = P['platform'], P['actuator']
        Ac_, zA, yA, rib_face, z_lo, z_hi, bush0, bush1 = self.actuator_frame()
        S = P['support']
        ts = P['fixed_wing']['t_skin']
        x0, x1 = Ac['gearbox_x'][0], bush1
        zf0 = S['bracket_z'][0] + S['bracket_t'] / 2
        zf1 = S['bracket_z'][1] - S['bracket_t'] / 2
        lo = M['lo_outer']
        n = 24
        xs = [x0 + (x1 - x0) * k / n for k in range(n + 1)]
        g, ft = Pl['foot_gap'], Pl['foot_t']
        yd1 = Pl['deck_y_top']; yd0 = yd1 - Pl['deck_t']
        foot_b = [(x, lo(x) + ts + g) for x in xs]
        foot_t = [(x, lo(x) + ts + g + ft) for x in xs]
        def loop(pts):
            return [[pts[i], pts[(i + 1) % len(pts)]] for i in range(len(pts))]
        out = {}
        out['foot'] = (loop(foot_b + list(reversed(foot_t))), zf0, zf1 - zf0)
        web = foot_t + [(x1, yd0), (x0, yd0)]
        out['webs'] = [(loop(web), zc - Pl['web_t'] / 2, Pl['web_t']) for zc in Pl['web_z']]
        out['deck'] = self.box(((x0 + x1) / 2, (yd0 + yd1) / 2, (zf0 + zf1) / 2), (1, 0, 0), (0, 1, 0), x1 - x0, Pl['deck_t'], zf1 - zf0)
        m0, m1 = Ac['motor_x']
        sw = Pl['saddle_w']
        sad = self.box(((m0 + m1) / 2, (yd1 + Ac['motor_y']) / 2, zA), (1, 0, 0), (0, 1, 0), m1 - m0 - 20, Ac['motor_y'] - yd1, sw)
        self.diff(sad, self.cyl((m0 - 1, Ac['motor_y'], zA), (m1 + 1, Ac['motor_y'], zA), Ac['motor_d'] / 2 + 0.2))
        out['saddle'] = sad
        out['holes'] = self.union_all([self.cyl((x, y, zf0 - 20), (x, y, zf1 + 20), r) for x, y, r in Pl['light_holes']])
        rb = Pl['web_bolt_d'] / 2
        t = S['bracket_t']
        bolts, bcut = [], []
        for x, y in Pl['web_bolts']:
            for side in (-1, 1):
                face = zf0 if side < 0 else zf1                     # rib face the web sits against
                wt = Pl['web_t']
                outer = face - side * t                            # far face of the rib
                inner = face + side * wt                           # inner face of the web
                b = self.cyl((x, y, outer - side * 5), (x, y, outer), 7)            # head
                self.union(b, self.cyl((x, y, outer), (x, y, inner + side * 6), rb))  # shank
                self.union(b, self.cyl((x, y, inner), (x, y, inner + side * 6), 7))   # nut
                bolts.append(b)
                bcut.append(self.cyl((x, y, outer - side * 1), (x, y, inner + side * 1), rb + 0.2))
        out['bolts'] = self.union_all(bolts)
        out['bolt_cut'] = self.union_all(bcut)
        rr = Pl['rivet_d'] / 2
        rv, rc = [], []
        for x in Pl['rivet_x']:
            for z in Pl['rivet_z']:
                yo = lo(x)
                r = self.cyl((x, yo - 1.0, z), (x, yo, z), rr * 1.6)                        # flush-ish head under the skin
                self.union(r, self.cyl((x, yo, z), (x, yo + ts + g + ft + 1.5, z), rr))     # shank + formed end
                rv.append(r)
                rc.append(self.cyl((x, yo - 2, z), (x, yo + ts + g + ft + 2, z), rr + 0.1))
        out['rivets'] = self.union_all(rv)
        out['rivet_cut'] = rc
        return out

    def put(self, comp, tb, name, style):
        if not INCLUDE_FASTENERS and name.startswith(FASTENER_NAMES):
            return None
        look, mat = self.styles()[style]
        return self.add(comp, tb, name, look, mat)

    # ---- parts
    def csk_solid(self, depth_total, cut=False):
        """Countersunk bolt along local -y from the outer surface (y=0). cut=True gives the hole cutter."""
        A = self.P['anchor_lap']
        rh, rs = A['csk_head_d'] / 2, A['bolt_d'] / 2 + (0.05 if cut else 0)
        hcone = (rh - rs) / math.tan(math.radians(A['csk_angle_deg'] / 2))
        top = 0.5 if cut else 0.0
        s = self.cyl((0, top, 0), (0, -hcone, 0), rh + (0.05 if cut else 0), rs)
        if cut:
            self.union(s, self.cyl((0, top, 0), (0, 0, 0), rh + 0.05))
        self.union(s, self.cyl((0, -hcone + 0.01, 0), (0, -(depth_total + (0.5 if cut else A['nut_h'] + 1.5)), 0), rs))
        if not cut:
            self.union(s, self.cyl((0, -depth_total, 0), (0, -(depth_total + A['nut_h']), 0), A['nut_d'] / 2))
        return s

    def frame(self, p, t, n, z):
        """Matrix: local x = tangent, local y = outward (-n), local z = span; origin on the outer surface."""
        m = self.core.Matrix3D.create()
        m.setWithCoordinateSystem(P3(p[0], p[1], z), V3(t[0], t[1], 0), V3(-n[0], -n[1], 0), V3(0, 0, 1))
        return m

    def placed(self, solid, p, t, n, z):
        s = self.tbm.copy(solid)
        self.tbm.transform(s, self.frame(p, t, n, z))
        return s

    def link_truss(self, J, nodes, bars, zc, T):
        M = self.M
        parts = [self.cyl((J[k][0], J[k][1], zc - T / 2), (J[k][0], J[k][1], zc + T / 2), M['lugR'][k]) for k in nodes]
        for a, b, w in bars:
            pa, pb = J[a], J[b]
            L = dist(pa, pb)
            u = ((pb[0] - pa[0]) / L, (pb[1] - pa[1]) / L)
            parts.append(self.box(((pa[0] + pb[0]) / 2, (pa[1] + pb[1]) / 2, zc), (u[0], u[1], 0), (-u[1], u[0], 0), L, w, w))
        body = self.union_all(parts)
        for k in nodes:
            self.diff(body, self.cyl((J[k][0], J[k][1], zc - T), (J[k][0], J[k][1], zc + T), M['holeR'][k]))
        return body

    def link_rod(self, J, a, b, d, zc):
        M = self.M
        pa, pb = J[a], J[b]
        body = self.cyl((pa[0], pa[1], zc), (pb[0], pb[1], zc), d / 2)
        for k in (a, b):
            self.union(body, self.cyl((J[k][0], J[k][1], zc - d / 2), (J[k][0], J[k][1], zc + d / 2), M['lugR'][k]))
        for k in (a, b):
            self.diff(body, self.cyl((J[k][0], J[k][1], zc - d), (J[k][0], J[k][1], zc + d), M['holeR'][k]))
        return body

    def pin(self, J, k):
        z0, z1 = self.P['linkage']['pin_z'][k]
        x, y = J[k]
        return self.cyl((x, y, z0), (x, y, z1), self.M['pinR'][k])



# ============================================================ Attempt 3.1 stages (central actuator + cross bar)
# Same builder as Attempt 3. Changes: Kin V2 new Design 1 poses; per-mechanism support ribs (inner rib slotted
# for the cross bar); one central actuator at mid-span on a platform between the inner ribs; a cross bar joining
# both screw pins A through a clevis at each end. Friction neglected (pure roller).

def pose_name(deg):
    return 'Flap %+03d deg' % deg


def a31_geom(P, M):
    """Positions of the cross bar and the central actuator for every angle (mm)."""
    X = P['actuator31']
    zA = P['linkage']['layer_z']['AB']
    zs = [z + zA for z in M['zM']]
    zc = (zs[0] + zs[1]) / 2.0
    Lw = M['linkW']
    zin = Lw['AB'] / 2 + 1
    ct = X['cheek_t']
    G = {'zs': zs, 'zc': zc, 'zin': zin, 'ct': ct,
         'z0': zs[0] - zin - ct, 'z1': zs[1] + zin + ct,          # bar ends = outer face of the outer cheeks
         'yA': M['A_of'][0.0][1]}
    G['pin'] = {d: a[0] - X['clevis_back'] - X['bar_depth'] - X['lug_len'] for d, a in M['A_of'].items()}
    G['pin_min'] = min(G['pin'].values()); G['pin_max'] = max(G['pin'].values()); G['pin0'] = G['pin'][0.0]
    G['g0'] = G['pin0'] - X['gearbox_ahead']                       # gearbox front face
    G['g1'] = G['g0'] + X['gearbox_len']
    G['bush1'] = G['pin_min'] - X['out_clevis_back'] - 5
    G['bush0'] = G['bush1'] - X['bushing_len']
    G['slot'] = (M['A_min'] - X['clevis_back'] - X['bar_depth'] - X['slot_clear'],
                 M['A_max'] - X['clevis_back'] + X['slot_clear'],
                 G['yA'] - X['bar_h'] / 2 - X['slot_clear'], G['yA'] + X['bar_h'] / 2 + X['slot_clear'])
    return G


def stage_support31(P, M, des):
    """Per-mechanism support ribs (inner rib slotted for the cross bar), pins O and C, and the central actuator."""
    B = Builder(P, M, des)
    root = des.rootComponent
    for o in list(root.occurrences):
        if o.component.name.startswith('Mechanism support') or o.component.name.startswith('Central actuator'):
            o.deleteMe()
    S = P['support']
    X = P['actuator31']
    G = a31_geom(P, M)
    J0 = M['poses'][0]['joints']
    t = S['bracket_t']
    loop = [[M['bracket'][i], M['bracket'][(i + 1) % len(M['bracket'])]] for i in range(len(M['bracket']))]
    sx0, sx1, sy0, sy1 = G['slot']
    for im, zm in enumerate(M['zM']):
        ms = B.new_comp(root, 'Mechanism support %d' % (im + 1), zm)
        mc = ms.component
        for zc in S['bracket_z']:
            rib = B.loop_body(mc, [loop], t, zc - t / 2)
            for k in ('O', 'C'):
                x, y = J0[k]
                B.union(rib, B.cyl((x, y, zc - t / 2), (x, y, zc + t / 2), M['lugR'][k]))
            for k in ('O', 'C'):
                x, y = J0[k]
                B.diff(rib, B.cyl((x, y, zc - t), (x, y, zc + t), M['holeR'][k]))
            inner = (im == 0 and zc > 0) or (im == 1 and zc < 0)
            if inner:
                B.diff(rib, B.box(((sx0 + sx1) / 2, (sy0 + sy1) / 2, zc), (1, 0, 0), (0, 1, 0), sx1 - sx0, sy1 - sy0, t + 4))
            B.put(mc, rib, 'Support rib z%+d%s' % (zc, ' (slot = cross-bar guide)' if inner else ''), 'rib')
            if inner:   # bronze-type guide liners top and bottom of the slot
                for yy in (sy0, sy1):
                    li = B.box(((sx0 + sx1) / 2, yy + (1 if yy == sy0 else -1) * X['liner_t'] / 2, zc), (1, 0, 0), (0, 1, 0), sx1 - sx0, X['liner_t'], t)
                    B.put(mc, li, 'Slot guide liner', 'steel')
        for k in ('O', 'C'):
            B.put(mc, B.pin(J0, k), 'Pin ' + k, 'steel')
    # ---- central actuator, fixed half (mid-span, z = zc)
    ca = B.new_comp(root, 'Central actuator (fixed half)')
    cc = ca.component
    zc, yA = G['zc'], G['yA']
    ts = P['fixed_wing']['t_skin']
    lo = M['lo_outer']
    zr0 = M['zM'][0] + S['bracket_z'][1] + t / 2          # inner face of rib 1 (+110 of mechanism 1)
    zr1 = M['zM'][1] + S['bracket_z'][0] - t / 2          # inner face of rib 2 (-95 of mechanism 2)
    yd1 = yA - X['deck_below_axis']; yd0 = yd1 - X['deck_t']
    x0, x1 = G['g0'], G['bush1']
    deck = B.box(((x0 + x1) / 2, (yd0 + yd1) / 2, (zr0 + zr1) / 2), (1, 0, 0), (0, 1, 0), x1 - x0, X['deck_t'], zr1 - zr0)
    n = 20
    xs = [x0 + (x1 - x0) * k / n for k in range(n + 1)]
    foot = [(x, lo(x) + ts + 0.5) for x in xs]
    web = foot + [(x1, yd0), (x0, yd0)]
    wl = [[web[i], web[(i + 1) % len(web)]] for i in range(len(web))]
    for zw in (zr0 + X['web_t'] / 2, zc, zr1 - X['web_t'] / 2):
        B.union(deck, B.loop_body(cc, [wl], X['web_t'], zw - X['web_t'] / 2))
    for (hx, hr) in X['web_holes']:
        y_mid = (lo(hx) + yd0) / 2
        B.diff(deck, B.cyl((hx, y_mid, zr0 - 1), (hx, y_mid, zr1 + 1), hr))
    B.put(cc, deck, 'Actuator platform (deck + 3 webs, outer webs bolted to the inner ribs)', 'rib')
    gb = B.box(((G['g0'] + G['g1']) / 2, yA + (X['gearbox_top'] - X['deck_below_axis']) / 2, zc), (1, 0, 0), (0, 1, 0),
               X['gearbox_len'], X['gearbox_top'] + X['deck_below_axis'], X['gearbox_w'])
    B.put(cc, gb, 'Gearbox (about 100:1)', 'dark')
    ym = yA - X['motor_below_axis']
    B.put(cc, B.cyl((G['g1'], ym, zc), (G['g1'] + X['motor_len'], ym, zc), X['motor_d'] / 2), 'BLDC motor with brake (envelope)', 'dark')
    off, Ln, rs = X['nut_offset'], X['nut_len'], X['screw_d'] / 2
    x_se = G['pin_max'] - off + Ln / 2 + 5
    B.put(cc, B.cyl((G['g1'], yA, zc), (x_se, yA, zc), rs), 'Ball screw d%d x %d' % (X['screw_d'], X['screw_lead']), 'steel')
    bh = X['bushing_h']
    yb0, yb1 = yd1, yA + bh / 2
    bu = B.box(((G['bush0'] + G['bush1']) / 2, (yb0 + yb1) / 2, zc), (1, 0, 0), (0, 1, 0), G['bush1'] - G['bush0'], yb1 - yb0, X['bushing_w'])
    B.diff(bu, B.cyl((G['bush0'] - 1, yA, zc), (G['bush1'] + 1, yA, zc), X['rod_od'] / 2 + 0.5))
    B.put(cc, bu, 'Guide bushing pedestal (side load)', 'rib')
    for deg in P['flap_deg']:
        xr = G['pin'][float(deg)] - off - Ln / 2
        ring = B.cyl((xr - X['ring_w'], yA, zc), (xr, yA, zc), rs + X['ring_h'])
        B.diff(ring, B.cyl((xr - X['ring_w'] - 1, yA, zc), (xr + 1, yA, zc), rs - 0.01))
        B.put_rgb(cc, ring, 'Ring %+d deg (nut rear face here)' % deg, 'ring %+d' % deg, P['actuator']['ring_rgb'][str(deg)])
    # platform-to-rib bolts (6 per side), shown as solids
    bolts = []
    for (bx, by) in X['rib_bolts']:
        for zf, sgn in ((zr0, 1), (zr1, -1)):
            b = B.cyl((bx, by, zf - sgn * (t + 5)), (bx, by, zf + sgn * (X['web_t'] + 6)), 4)
            B.union(b, B.cyl((bx, by, zf - sgn * (t + 5)), (bx, by, zf - sgn * t), 7))
            bolts.append(b)
    B.put(cc, B.union_all(bolts), 'Platform-to-rib bolts M8', 'steel')
    print('support: 2 x 2 ribs (inner ribs slotted %.0f..%.0f x %.0f..%.0f), central actuator at z = %.1f, gearbox %.0f..%.0f'
          % (sx0, sx1, sy0, sy1, zc, G['g0'], G['g1']))


def stage_pose31(P, M, des, deg):
    B = Builder(P, M, des)
    root = des.rootComponent
    pose = [q for q in M['poses'] if q['deg'] == deg][0]
    for o in list(root.occurrences):
        if o.component.name == pose_name(deg):
            o.deleteMe()
    W = M['span']
    X = P['actuator31']
    G = a31_geom(P, M)
    po = B.new_comp(root, pose_name(deg))
    pc = po.component
    tag = '%+03d' % deg
    # belt (unchanged from Attempt 3)
    be = B.new_comp(pc, 'Belt ' + tag).component
    tc, cap = P['belt']['t_carbon'], P['tip_joint']['rubber_cap']
    rH = P['tip_joint']['hole_d'] / 2
    cU = B.loop_body(be, [pose['carbonU']], W)
    cL = B.loop_body(be, [pose['carbonL']], W)
    rb = B.loop_body(be, [pose['rubber']], W)
    tot = tc + P['fixed_wing']['t_skin']
    bolt_cut = B.union_all([B.placed(B.csk_solid(tot, cut=True), b['p'], b['t'], b['n'], b['z']) for b in M['bolts']])
    B.diff(cU, bolt_cut)
    B.diff(cL, bolt_cut)
    cuts, plugs = [], []
    for h in pose['holes']:
        p, nn, z = h['p'], h['n'], h['z']
        cuts.append(B.cyl((p[0] - nn[0] * 0.3, p[1] - nn[1] * 0.3, z), (p[0] + nn[0] * (tc + 0.3), p[1] + nn[1] * (tc + 0.3), z), rH))
        plugs.append(B.cyl((p[0] + nn[0] * (cap - 0.05), p[1] + nn[1] * (cap - 0.05), z), (p[0] + nn[0] * tc, p[1] + nn[1] * tc, z), rH))
    hc = B.union_all(cuts)
    B.diff(cU, B.tbm.copy(hc))
    B.diff(cL, hc)
    B.union(rb, B.union_all(plugs))
    B.put(be, cU, 'Carbon belt upper IM7-8552 14 ply', 'carbon')
    B.put(be, cL, 'Carbon belt lower IM7-8552 14 ply', 'carbon')
    B.put(be, rb, 'Rubber tip NR 50 ShA 2 mm', 'rubber')
    # tail and roller
    ta = B.new_comp(pc, 'Tail ' + tag).component
    tail = B.loop_body(ta, [pose['tail']], W)
    cR, rr = pose['cR'], pose['roller_r']
    B.diff(tail, B.cyl((cR[0], cR[1], -1), (cR[0], cR[1], W + 1), rr + 0.3))
    T4f = max(M['linkW']['PD'], M['linkW']['DT'], M['linkW']['PT'], M['linkW']['PE'])
    zL4 = P['linkage']['layer_z']['L4']
    for zm in M['zM']:
        B.diff(tail, B.loop_body(ta, [pose['tail_fitting']], T4f, zm + zL4 - T4f / 2))
    B.put(ta, tail, 'Solid tail 85-100 % (pockets for the link 4 fittings)', 'tail')
    B.put(ta, B.cyl((cR[0], cR[1], 0), (cR[0], cR[1], W), rr), 'TE roller r%.1f' % rr, 'steel')
    # mechanism (moving parts), one component, one occurrence per station
    J = pose['joints']
    Lz, Lw = P['linkage']['layer_z'], M['linkW']
    mo = B.new_comp(pc, 'Mechanism ' + tag, M['zM'][0])
    mc = mo.component
    T3 = max(Lw['OB'], Lw['OP'], Lw['BP'])
    T4 = max(Lw['PD'], Lw['DT'], Lw['PT'], Lw['PE'])
    B.put(mc, B.link_truss(J, 'OBP', [('O', 'B', Lw['OB']), ('O', 'P', Lw['OP']), ('B', 'P', Lw['BP'])], Lz['L3'], T3), 'Link 3 (O-B-P)', 'L3')
    L4 = B.link_truss(J, 'PD', [('P', 'D', Lw['PD']), ('D', 'T', Lw['DT']), ('P', 'T', Lw['PT']), ('P', 'E', Lw['PE'])], Lz['L4'], T4)
    B.union(L4, B.loop_body(mc, [pose['gusset']], T4, Lz['L4'] - T4 / 2))
    keep = B.loop_body(mc, [pose['inside_belt']], T4 + 2, Lz['L4'] - T4 / 2 - 1)
    B.tbm.booleanOperation(L4, keep, B.fus.BooleanTypes.IntersectionBooleanType)
    B.union(L4, B.loop_body(mc, [pose['tail_fitting']], T4, Lz['L4'] - T4 / 2))
    for k in 'PD':
        B.diff(L4, B.cyl((J[k][0], J[k][1], Lz['L4'] - T4), (J[k][0], J[k][1], Lz['L4'] + T4), M['holeR'][k]))
    B.put(mc, L4, 'Link 4 (P-D + tail fitting, rigid with tail; E and T not pins)', 'L4')
    B.put(mc, B.link_rod(J, 'A', 'B', Lw['AB'], Lz['AB']), 'Link AB', 'AB')
    B.put(mc, B.link_rod(J, 'C', 'D', Lw['CD'], Lz['CD']), 'Link CD', 'CD')
    # clevis at A (welded to the cross bar), straddling the AB lug
    xA, yA, zA = J['A'][0], J['A'][1], Lz['AB']
    cb, tb_, ct, chh = X['clevis_back'], X['clevis_base_t'], X['cheek_t'], X['cheek_h']
    zin = G['zin']
    cl = B.box((xA - cb + tb_ / 2, yA, zA), (1, 0, 0), (0, 1, 0), tb_, chh, 2 * (zin + ct))
    for side in (-1, 1):
        zz = zA + side * (zin + ct / 2)
        B.union(cl, B.box(((xA - cb + xA) / 2, yA, zz), (1, 0, 0), (0, 1, 0), cb, chh, ct))
        B.union(cl, B.cyl((xA, yA, zz - ct / 2), (xA, yA, zz + ct / 2), chh / 2))
    B.diff(cl, B.cyl((xA, yA, zA - 40), (xA, yA, zA + 40), M['holeR']['A']))
    B.put(mc, cl, 'Clevis at A (welded to the cross bar)', 'steel')
    for k in 'ABPD':
        B.put(mc, B.pin(J, k), 'Pin ' + k, 'steel')
    for z in M['zM'][1:]:
        B.copy_occ(po, mc, z)
    # cross bar (spans both mechanisms) + central lug + actuator output, in the pose component (absolute z)
    cx = B.new_comp(pc, 'Cross bar and actuator output ' + tag).component
    xb1 = xA - cb; xb0 = xb1 - X['bar_depth']
    h, wt = X['bar_h'], X['bar_wall']
    bar = B.box(((xb0 + xb1) / 2, yA, (G['z0'] + G['z1']) / 2), (1, 0, 0), (0, 1, 0), xb1 - xb0, h, G['z1'] - G['z0'])
    B.diff(bar, B.box(((xb0 + xb1) / 2, yA, (G['z0'] + G['z1']) / 2), (1, 0, 0), (0, 1, 0), xb1 - xb0 - 2 * wt, h - 2 * wt, G['z1'] - G['z0'] + 2))
    zc = G['zc']
    xp = G['pin'][float(deg)]
    lug = B.box(((xp + xb0) / 2, yA, zc), (1, 0, 0), (0, 1, 0), xb0 - xp, X['lug_h'], X['lug_t'])
    B.union(lug, B.cyl((xp, yA, zc - X['lug_t'] / 2), (xp, yA, zc + X['lug_t'] / 2), X['lug_h'] / 2))
    B.union(bar, lug)
    B.diff(bar, B.cyl((xp, yA, zc - 40), (xp, yA, zc + 40), X['lug_pin_d'] / 2 + 0.2))
    B.put(cx, bar, 'Cross bar steel box %dx%dx%d + centre lug' % (X['bar_depth'], h, wt), 'steel')
    off, Ln = X['nut_offset'], X['nut_len']
    xn = xp - off
    cb2, ct2, chh2 = X['out_clevis_back'], X['cheek_t'], X['cheek_h']
    zin2 = X['lug_t'] / 2 + 1
    out = B.cyl((xn - Ln / 2, yA, zc), (xn + Ln / 2, yA, zc), X['nut_d'] / 2)
    B.union(out, B.cyl((xn + Ln / 2 - 1, yA, zc), (xp - cb2 + 1, yA, zc), X['rod_od'] / 2))
    B.union(out, B.box((xp - cb2 + tb_ / 2, yA, zc), (1, 0, 0), (0, 1, 0), tb_, chh2, 2 * (zin2 + ct2)))
    for side in (-1, 1):
        zz = zc + side * (zin2 + ct2 / 2)
        B.union(out, B.box(((xp - cb2 + xp) / 2, yA, zz), (1, 0, 0), (0, 1, 0), cb2, chh2, ct2))
        B.union(out, B.cyl((xp, yA, zz - ct2 / 2), (xp, yA, zz + ct2 / 2), chh2 / 2))
    B.diff(out, B.cyl((xn - Ln / 2 - 1, yA, zc), (xp - cb2, yA, zc), X['screw_d'] / 2 + 0.3))
    B.diff(out, B.cyl((xn + Ln / 2, yA, zc), (xp - cb2, yA, zc), X['rod_id'] / 2))
    B.diff(out, B.cyl((xp, yA, zc - 40), (xp, yA, zc + 40), X['lug_pin_d'] / 2 + 0.2))
    B.put(cx, out, 'Actuator output: ball nut + push tube + clevis on the bar lug', 'dark')
    B.put(cx, B.cyl((xp, yA, zc - zin2 - ct2 - 3), (xp, yA, zc + zin2 + ct2 + 3), X['lug_pin_d'] / 2), 'Pin, actuator to cross bar', 'steel')
    po.isLightBulbOn = (deg == P['visible_deg'])
    print('%s: A at x %.1f, bar %.0f..%.0f, actuator pin %.1f, carbon joints %.0f / %.0f mm before TE'
          % (pose_name(deg), xA, xb0, xb1, xp, pose['gapU_TE'], pose['gapL_TE']))


def stage_fixed31(P, M, des):
    """Fixed wing (skin with joggled anchor laps + bolt holes, front and rear spar webs) and, if INCLUDE_FASTENERS, the anchor bolts.
    Same geometry as Attempt 3's stage_fixed, so no copy of the Attempt 3 design is needed. Left out on purpose: the Attempt 3
    mechanism support and the rivet holes of the old Attempt 3 actuator platform (Attempt 3.1 has its own support and actuator)."""
    B = Builder(P, M, des)
    root = des.rootComponent
    for o in list(root.occurrences):
        if o.component.name in ('Fixed wing', 'Anchor fasteners'):
            o.deleteMe()
    W = M['span']
    fw = B.new_comp(root, 'Fixed wing').component
    shell = B.loop_body(fw, [M['shell']], W)
    B.union(shell, B.loop_body(fw, [M['lapU']], W))
    B.union(shell, B.loop_body(fw, [M['lapL']], W))
    tot = P['belt']['t_carbon'] + P['fixed_wing']['t_skin']
    cutter = B.csk_solid(tot, cut=True)
    B.diff(shell, B.union_all([B.placed(cutter, b['p'], b['t'], b['n'], b['z']) for b in M['bolts']]))
    B.put(fw, shell, 'Fixed skin 2 mm (joggled lap)', 'alu')
    for i, s_ in enumerate(M['spars']):
        t = P['fixed_wing']['t_spar']
        sp = B.box((s_['x'], (s_['yu'] + s_['yl']) / 2, W / 2), (0, 1, 0), (1, 0, 0), s_['yu'] - s_['yl'], t, W)
        B.put(fw, sp, ('Front' if i == 0 else 'Rear') + ' spar web', 'spar')
    if INCLUDE_FASTENERS:
        fo = B.new_comp(root, 'Anchor fasteners')
        bc = B.new_comp(fo.component, 'CSK bolt 3-16 with nut').component
        B.put(bc, B.csk_solid(tot), 'Bolt and nut', 'steel')
        for b in M['bolts'][1:]:
            B.copy_occ(fo, bc, B.frame(b['p'], b['t'], b['n'], b['z']))
        b0 = M['bolts'][0]
        for i in range(fo.childOccurrences.count):
            px = fo.childOccurrences.item(i)
            if px.transform2.translation.length < 1e-9:
                px.transform2 = B.frame(b0['p'], b0['t'], b0['n'], b0['z'])
    print('fixed wing built, %d anchor bolt holes, fasteners %s' % (len(M['bolts']), 'on' if INCLUDE_FASTENERS else 'off'))


def stage31(name, deg=None):
    import sys
    S = sys.modules['a31store']
    P, up, lo, K = load_inputs()
    if not hasattr(S, 'M') or S.M is None:
        S.M = compute_model(P, up, lo, K)
    M = S.M
    core, fus = _fusion()
    des = fus.Design.cast(core.Application.get().activeProduct)
    if name == 'prepare':
        root = des.rootComponent
        for o in list(root.occurrences):
            n = o.component.name
            if n.startswith('Mechanism support') or n.startswith('Flap ') or n.startswith('Central actuator'):
                o.deleteMe()
        a = des.attributes.itemByName('A3CAD', 'model')
        if a:
            a.value = '%s %s' % (P['model_name'], P['version'])
        else:
            des.attributes.add('A3CAD', 'model', '%s %s' % (P['model_name'], P['version']))
        print('kept:', [o.component.name for o in root.occurrences])
    elif name == 'new':
        app = core.Application.get()
        app.documents.add(core.DocumentTypes.FusionDesignDocumentType)
        des = fus.Design.cast(app.activeProduct)
        des.designType = fus.DesignTypes.DirectDesignType
        des.fusionUnitsManager.distanceDisplayUnits = fus.DistanceUnits.MillimeterDistanceUnits
        des.attributes.add('A3CAD', 'model', '%s %s' % (P['model_name'], P['version']))
    elif name == 'fixed':
        stage_fixed31(P, M, des)
    elif name == 'support':
        stage_support31(P, M, des)
    elif name == 'pose':
        stage_pose31(P, M, des, deg)



def run(context):
    """Builds the whole Attempt 3.1 model (run_011 Design 1) in a NEW design: fixed wing, supports + central actuator, one flap per angle.
    (Lucas's original ran on a copy of the Attempt 3 'Morphingwing'; the fixed wing is now built here, so that copy is not needed.)"""
    import sys
    sys.modules.pop('a31store', None)
    _store_from_files(CAD_DIR)
    P = sys.modules['a31store'].P
    stage31('new')
    stage31('prepare')
    stage31('fixed')
    stage31('support')
    for d in P['flap_deg']:
        stage31('pose', d)
