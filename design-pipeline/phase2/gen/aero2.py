"""Air-load tables for the fixed / free flexible skin / solid tail layout.
Reference outer shape: tail moves as a rigid body (rotation theta about O at the flexible start,
then delta-theta about a mid hinge), theta(delta) from the baseline linkage proportions.
Flexible skins are cubic curves tangent to the fixed skin and to the tail skin."""
import numpy as np, math, os, sys, csv, itertools, subprocess
from multiprocessing import Pool
from aero import UP, LO, camber, rot, theta_of_phi

def tangent(surf, x):
    h = 1e-3
    y1 = np.interp(x - h, surf[:, 0], surf[:, 1]); y2 = np.interp(x + h, surf[:, 0], surf[:, 1])
    v = np.array([2 * h, y2 - y1]); return v / np.linalg.norm(v)

def rotv(v, deg):
    a = math.radians(deg); return np.array([v[0] * math.cos(a) + v[1] * math.sin(a), -v[0] * math.sin(a) + v[1] * math.cos(a)])

def build(xs, xe, delta, n=14):
    th = theta_of_phi(delta, a=20, h=20) if delta != 0 else 0.0
    O = np.array([xs, camber(xs)]); xm = 0.5 * (xs + xe); P0 = np.array([xm, camber(xm)])
    Tf = lambda p: rot(rot(np.atleast_2d(p), P0, delta - th), O, th)
    out = []; ends = {}
    for name, surf in (('up', UP), ('lo', LO)):
        p0 = np.array([xs, np.interp(xs, surf[:, 0], surf[:, 1])])
        pe = np.array([xe, np.interp(xe, surf[:, 0], surf[:, 1])])
        fixed = np.vstack([surf[surf[:, 0] < xs - 1e-9], p0])
        tail = Tf(np.vstack([pe, surf[surf[:, 0] > xe + 1e-9]]))
        p1 = tail[0]; L = np.linalg.norm(p1 - p0)
        m0 = tangent(surf, xs) * L; m1 = rotv(tangent(surf, xe), delta) * L
        t = np.linspace(0, 1, n + 2)[1:-1][:, None]
        H = (2 * t**3 - 3 * t**2 + 1) * p0 + (t**3 - 2 * t**2 + t) * m0 + (-2 * t**3 + 3 * t**2) * p1 + (t**3 - t**2) * m1
        out.append(np.vstack([fixed, H, tail])); ends[name] = (p0, p1)
    return out[0], out[1], ends

def run(job):
    xs, xe, regime, mode, delta = job
    tag = 'j_%02d_%02d_%s_%s_%+03d' % (round(xs * 100), round(xe * 100), regime[0], mode[0], delta)
    up, lo, ends = build(xs, xe, delta)
    pts = np.vstack([up[::-1], lo[1:]])
    with open(tag + '.dat', 'w') as f:
        f.write('m\n'); [f.write('%.6f %.6f\n' % (x, y)) for x, y in pts]
    mach = 0.2 if regime == 'landing' else 0.707
    cmd = ['LOAD ' + tag + '.dat', 'PANE', 'PSAV ' + tag + '.xy', 'OPER', 'MACH %g' % mach]
    if mode == 'viscous': cmd += ['VISC %g' % (18e6 if regime == 'landing' else 22e6), 'ITER 300']
    if regime == 'landing':
        cmd += (['ALFA 3', 'ALFA 4', 'ALFA 5'] if mode == 'viscous' else ['ALFA 5'])
    else:
        cmd += ['CL 0.68']
    cmd += ['CPWR ' + tag + '.cp', '', 'QUIT']
    row = dict(xs=xs, xe=xe, regime=0 if regime == 'landing' else 1, mode=0 if mode == 'attached' else 1, delta=delta, ok=0)
    try:
        r = subprocess.run(['xvfb-run', '-a', 'xfoil'], input='\n'.join(cmd) + '\n', capture_output=True, text=True, timeout=150)
        xy = np.loadtxt(tag + '.xy'); cp = np.loadtxt(tag + '.cp', skiprows=1)[:, -1]
    except Exception as e:
        for e_ in ('.dat', '.xy', '.cp'):
            if os.path.exists(tag + e_): os.remove(tag + e_)
        return row
    log = r.stdout; conv = 1; alfa = float('nan'); clx = float('nan')
    for line in log.splitlines():
        if ' a =' in line and 'CL =' in line:
            t = line.replace('=', ' ').split(); alfa = float(t[1]); clx = float(t[3])
    if mode == 'viscous':
        ch = log.split('.OPERv'); conv = 0 if (len(ch) > 3 and 'Convergence failed' in ch[-3]) else 1
    for e_ in ('.dat', '.xy', '.cp'): os.remove(tag + e_)
    if len(cp) != len(xy): return row
    mid = 0.5 * (xy[1:] + xy[:-1]); dxy = np.diff(xy, axis=0); cpm = 0.5 * (cp[1:] + cp[:-1])
    dF = np.c_[-cpm * dxy[:, 1], cpm * dxy[:, 0]]
    iLE = int(np.argmin(xy[:, 0])); k = np.arange(len(mid)); upper = k < iLE
    e = np.array([math.cos(math.radians(delta)), -math.sin(math.radians(delta))]); nrm = np.array([-e[1], e[0]])
    U0, E1 = ends['up']; L0, T1 = ends['lo']
    tail = (mid - T1) @ e > 1e-9
    flex = (~tail) & (mid[:, 0] > xs)
    R = 0.5 * (T1 + E1)
    F = dF[tail].sum(0); rr = mid[tail] - R
    row.update(ok=1, conv=conv, tail_Fn=F @ nrm, tail_Fa=F @ e, tail_M=float((rr[:, 0] * dF[tail][:, 1] - rr[:, 1] * dF[tail][:, 0]).sum()))
    for name, m, p0, p1 in (('up', flex & upper, U0, E1), ('lo', flex & ~upper, L0, T1)):
        Fs = dF[m].sum(0); r0 = mid[m] - p0
        M = float((r0[:, 0] * dF[m][:, 1] - r0[:, 1] * dF[m][:, 0]).sum())
        Lv = p1 - p0; Ln = np.linalg.norm(Lv); Lh = Lv / Ln; Ph = np.array([-Lh[1], Lh[0]])
        Rt = (M / Ln) * Ph + 0.5 * (Fs @ Lh) * Lh
        row.update({name + '_Fx': Fs[0], name + '_Fy': Fs[1], name + '_Rx': Rt[0], name + '_Ry': Rt[1]})
    Ft = dF.sum(0); a = 0 if alfa != alfa else math.radians(alfa)
    if regime == 'landing' and mode == 'attached': a = math.radians(5)
    row.update(cl=Ft[1] * math.cos(a) - Ft[0] * math.sin(a), cl_xfoil=clx, alfa=alfa)
    return row

COLS = ['xs', 'xe', 'regime', 'mode', 'delta', 'ok', 'conv', 'cl', 'tail_Fn', 'tail_Fa', 'tail_M', 'up_Rx', 'up_Ry', 'lo_Rx', 'lo_Ry', 'up_Fx', 'up_Fy', 'lo_Fx', 'lo_Fy']
if __name__ == '__main__':
    XS = [0.60, 0.65, 0.70, 0.75]; XE = [0.80, 0.85, 0.90]
    jobs = []
    for xs, xe in itertools.product(XS, XE):
        for mode in ('attached', 'viscous'):
            jobs += [(xs, xe, 'landing', mode, d) for d in (-2, 0, 5, 10, 15, 20, 25, 30)]
            jobs += [(xs, xe, 'cruise', mode, d) for d in (-2, 0)]
    if len(sys.argv) > 1: jobs = [j for j in jobs if j[0] == 0.70 and j[1] == 0.85 and j[4] in (0, 30)]
    with Pool(2) as p: rows = p.map(run, jobs, chunksize=1)
    with open('aero_tables_raw.csv' if len(sys.argv) == 1 else 'test.csv', 'w', newline='') as f:
        w = csv.writer(f); w.writerow(COLS)
        for r in rows: w.writerow([('%.6g' % r.get(c, float('nan'))) for c in COLS])
    print('done', len(rows), 'ok', sum(r['ok'] for r in rows))
