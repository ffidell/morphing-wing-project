"""Phase 1 aero loads: SC(2)-0414 with a two-hinge camber-morphing trailing edge, XFOIL pressures
integrated per segment. Provisional mapping: O at xO, P at xP on the camber line, T at the trailing edge."""
import numpy as np, subprocess, os, math, json, sys

d = np.loadtxt('sc20414.dat', skiprows=1)
iLE = np.argmin(d[:, 0]); UP = d[:iLE + 1][::-1].copy(); LO = d[iLE:].copy()   # both LE -> TE

def camber(x):
    return 0.5 * (np.interp(x, UP[:, 0], UP[:, 1]) + np.interp(x, LO[:, 0], LO[:, 1]))

def rot(p, H, deg):  # clockwise (TE down) positive
    a = math.radians(deg); dx = p[:, 0] - H[0]; dy = p[:, 1] - H[1]
    return np.c_[H[0] + dx * math.cos(a) + dy * math.sin(a), H[1] - dx * math.sin(a) + dy * math.cos(a)]

def seg_inter(p1, p2, p3, p4):
    r = p2 - p1; s = p4 - p3; den = r[0] * s[1] - r[1] * s[0]
    if abs(den) < 1e-14: return None
    t = ((p3[0] - p1[0]) * s[1] - (p3[1] - p1[1]) * s[0]) / den
    u = ((p3[0] - p1[0]) * r[1] - (p3[1] - p1[1]) * r[0]) / den
    if 0 <= t <= 1 and 0 <= u <= 1: return p1 + t * r
    return None

def hinge(surf, H, xsplit_mask, deg, upper):
    """surf: polyline LE->TE; mask True = points that rotate. Returns joined polyline."""
    fixed = surf[~xsplit_mask]; moved = rot(surf[xsplit_mask], H, deg)
    if deg == 0: return np.vstack([fixed, moved])
    opening = (deg > 0) == upper       # surface that stretches: just bridge the gap
    if opening: return np.vstack([fixed, moved])
    # closing side: extend both curves through the hinge zone and cut at their intersection
    allrot = rot(surf, H, deg)
    for i in range(len(surf) - 1):
        for j in range(len(allrot) - 1):
            q = seg_inter(surf[i], surf[i + 1], allrot[j], allrot[j + 1])
            if q is not None and abs(q[0] - H[0]) < 0.08:
                return np.vstack([surf[:i + 1], q, allrot[j + 1:]])
    return np.vstack([fixed, moved])

def morph(xO, xP, theta, phi):
    """theta = rotation of mid segment (O->P), phi = rotation of tip segment (P->T), deg, down positive."""
    O = np.array([xO, camber(xO)]); P0 = np.array([xP, camber(xP)])
    out = []
    for surf, upper in ((UP, True), (LO, False)):
        s1 = hinge(surf, P0, surf[:, 0] > xP, phi - theta, upper)       # tip relative rotation about P first
        s2 = hinge(s1, O, s1[:, 0] > xO, theta, upper) if theta != 0 else s1
        # points ahead of xO must not rotate: mask by x works because tip step leaves x<xO untouched
        out.append(s2)
    P = rot(P0[None, :], O, theta)[0]
    T0 = np.array([1.0, camber(1.0)])
    T = rot(rot(T0[None, :], P0, phi - theta), O, theta)[0]
    return out[0], out[1], O, P, T

def write_dat(up, lo, fn):
    pts = np.vstack([up[::-1], lo[1:]])
    with open(fn, 'w') as f:
        f.write('morph\n')
        for x, y in pts: f.write('%.6f %.6f\n' % (x, y))

def xfoil(fn, alfa=None, cl=None, mach=0.0, re=None, tag='c'):
    for e in (tag + '.cp', tag + '.xy'):
        if os.path.exists(e): os.remove(e)
    cmd = ['LOAD ' + fn, 'PANE', 'PSAV ' + tag + '.xy', 'OPER', 'MACH %g' % mach]
    if re: cmd += ['VISC %g' % re, 'ITER 300']
    cmd += ['ALFA %g' % alfa if cl is None else 'CL %g' % cl]
    if re and alfa is not None:   # walk up to help convergence
        cmd = cmd[:-1] + ['ALFA %g' % (alfa - 2), 'ALFA %g' % (alfa - 1), 'ALFA %g' % alfa]
    cmd += ['CPWR ' + tag + '.cp', '', 'QUIT']
    try:
        r = subprocess.run(['xvfb-run', '-a', 'xfoil'], input='\n'.join(cmd) + '\n', capture_output=True, text=True, timeout=120)
        log = r.stdout
    except subprocess.TimeoutExpired:
        return None
    if not os.path.exists(tag + '.cp') or not os.path.exists(tag + '.xy'): return None
    xy = np.loadtxt(tag + '.xy'); cp = np.loadtxt(tag + '.cp', skiprows=1)
    # last reported coefficients
    a = cl_x = cm = cdv = None
    for line in log.splitlines():
        if ' a =' in line and 'CL =' in line:
            t = line.replace('=', ' ').split(); a = float(t[1]); cl_x = float(t[3])
        if 'Cm =' in line and 'CD =' in line:
            t = line.replace('=', ' ').split(); cm = float(t[1]); cdv = float(t[3])
    conv = True
    if re:
        chunks = log.split('.OPERv')
        # the operating-point solve is the chunk just before the CPWR prompt
        solve = chunks[-3] if len(chunks) > 3 else log
        conv = 'Convergence failed' not in solve
    return dict(xy=xy, cp=cp, alfa=a, cl=cl_x, cm=cm, cd=cdv, conv=conv, log=log)

def integrate(res, O, P, theta, phi):
    xy = res['xy']; cpd = res['cp']
    cp = cpd[:, -1]
    assert len(cp) == len(xy), (len(cp), len(xy))
    mid = 0.5 * (xy[1:] + xy[:-1]); dxy = xy[1:] - xy[:-1]; cpm = 0.5 * (cp[1:] + cp[:-1])
    dF = np.c_[-cpm * dxy[:, 1], cpm * dxy[:, 0]]           # outward normal for CCW ordering
    e1 = np.array([math.cos(math.radians(theta)), -math.sin(math.radians(theta))])
    e2 = np.array([math.cos(math.radians(phi)), -math.sin(math.radians(phi))])
    tip = (mid - P) @ e2 > 0
    midseg = ((mid - O) @ e1 > 0) & ~tip
    out = {}
    for name, m, H, e in (('mid', midseg, O, e1), ('tip', tip, P, e2)):
        F = dF[m].sum(0); r = mid[m] - H
        M = (r[:, 0] * dF[m][:, 1] - r[:, 1] * dF[m][:, 0]).sum()
        n = np.array([-e[1], e[0]])                          # normal to segment chord, "up"
        out[name] = dict(Fx=F[0], Fy=F[1], Fn=float(F @ n), Fa=float(F @ e), M=float(M))
    Ft = dF.sum(0); out['total'] = dict(Fx=Ft[0], Fy=Ft[1])
    return out

def theta_of_phi(phi_deg, a=40, h=40, dd=50, r=20, c=20):
    """User's F2(theta, phi) = 0, user's sign (phi positive = TE up). Input: flap-down positive delta."""
    from scipy.optimize import brentq
    L = math.sqrt(dd**2 + (r + c)**2); ph = -math.radians(phi_deg)
    F2 = lambda th: (dd * math.cos(th) - r * math.sin(ph))**2 + (dd * math.sin(th) + r * math.cos(ph) + c)**2 - L**2
    return -math.degrees(brentq(F2, -0.6, 0.3))

if __name__ == '__main__':
    xO, xP = 0.70, 0.85
    print('theta(phi):', [(p, round(theta_of_phi(p), 2)) for p in (-2, 0, 10, 20, 30)])
    up, lo, O, P, T = morph(xO, xP, theta_of_phi(30), 30)
    write_dat(up, lo, 'm30.dat'); print('O', O, 'P', P, 'T', T)
    res = xfoil('m30.dat', alfa=5, mach=0.2)
    print(res['alfa'], res['cl'], res['cm'], len(res['xy']), res['cp'][:2])
    print(integrate(res, O, P, theta_of_phi(30), 30))
