"""Air-load tables over angle of attack (24 Nov 2026), for the load-factor model in Phase 3.
Same geometry (aero2.build) and same pressure integration as aero2.py, but each case is run at a list of
angles of attack instead of a fixed alpha (landing) or fixed CL (cruise). Viscous runs ramp up to the
target angle from 0 deg in steps for convergence; a point counts as converged only if it is in the polar file.
XFOIL graphics are switched off (PLOP G). Use an XFOIL build without floating-point traps."""
import numpy as np, math, os, sys, csv, itertools, subprocess
from multiprocessing import Pool
from aero2 import build

ALPHA = {'landing': [-12, -8, -4, 0, 4, 8, 12], 'cruise': [-6, -4, -2, 0, 2, 4]}
MACH = {'landing': 0.2, 'cruise': 0.707}
RE = {'landing': 18e6, 'cruise': 22e6}

def numeric(fn, ncol):
    rows = []
    if not os.path.exists(fn): return np.zeros((0, ncol))
    for line in open(fn):
        try:
            v = [float(t) for t in line.split()]
        except ValueError:
            continue
        if len(v) >= ncol: rows.append(v[:ncol])
    return np.array(rows) if rows else np.zeros((0, ncol))

def run(job):
    xs, xe, regime, mode, delta, alpha = job
    tag = 'k_%02d_%02d_%s_%s_%+03d_%+03d' % (round(xs * 100), round(xe * 100), regime[0], mode[0], delta, alpha)
    row = dict(xs=xs, xe=xe, regime=0 if regime == 'landing' else 1, mode=0 if mode == 'attached' else 1,
               delta=delta, alpha=alpha, ok=0, conv=0)
    up, lo, ends = build(xs, xe, delta)
    pts = np.vstack([up[::-1], lo[1:]])
    with open(tag + '.dat', 'w') as f:
        f.write('m\n'); [f.write('%.6f %.6f\n' % (x, y)) for x, y in pts]
    cmd = ['PLOP', 'G', '', 'LOAD ' + tag + '.dat', 'PANE', 'PSAV ' + tag + '.xy', 'OPER', 'MACH %g' % MACH[regime]]
    if mode == 'viscous': cmd += ['VISC %g' % RE[regime], 'ITER 300']
    cmd += ['PACC', tag + '.pol', '']
    if mode == 'viscous':
        step = 3 if alpha >= 0 else -3
        seq = list(range(0, alpha, step)) + [alpha] if alpha != 0 else [0]
    else:
        seq = [alpha]
    cmd += ['ALFA %g' % a for a in seq]
    cmd += ['CPWR ' + tag + '.cp', '', 'QUIT']
    files = [tag + e for e in ('.dat', '.xy', '.cp', '.pol')]
    try:
        subprocess.run(['xfoil'], input='\n'.join(cmd) + '\n', capture_output=True, text=True, timeout=120)
        xy = numeric(tag + '.xy', 2); cp = numeric(tag + '.cp', 2)[:, -1]; pol = numeric(tag + '.pol', 3)
    except Exception:
        for fn in files:
            if os.path.exists(fn): os.remove(fn)
        return row
    for fn in files:
        if os.path.exists(fn): os.remove(fn)
    if len(cp) != len(xy) or len(xy) < 10: return row
    conv = 1 if (mode == 'attached' or (len(pol) and abs(pol[-1, 0] - alpha) < 1e-3)) else 0
    mid = 0.5 * (xy[1:] + xy[:-1]); dxy = np.diff(xy, axis=0); cpm = 0.5 * (cp[1:] + cp[:-1])
    dF = np.c_[-cpm * dxy[:, 1], cpm * dxy[:, 0]]
    iLE = int(np.argmin(xy[:, 0])); k = np.arange(len(mid)); upper = k < iLE
    e = np.array([math.cos(math.radians(delta)), -math.sin(math.radians(delta))]); nrm = np.array([-e[1], e[0]])
    U0, E1 = ends['up']; L0, T1 = ends['lo']
    tail = (mid - T1) @ e > 1e-9
    flex = (~tail) & (mid[:, 0] > xs)
    R = 0.5 * (T1 + E1)
    F = dF[tail].sum(0); rr = mid[tail] - R
    row.update(ok=1, conv=conv, tail_Fn=F @ nrm, tail_Fa=F @ e,
               tail_M=float((rr[:, 0] * dF[tail][:, 1] - rr[:, 1] * dF[tail][:, 0]).sum()))
    for name, m, p0, p1 in (('up', flex & upper, U0, E1), ('lo', flex & ~upper, L0, T1)):
        Fs = dF[m].sum(0); r0 = mid[m] - p0
        M = float((r0[:, 0] * dF[m][:, 1] - r0[:, 1] * dF[m][:, 0]).sum())
        Lv = p1 - p0; Ln = np.linalg.norm(Lv); Lh = Lv / Ln; Ph = np.array([-Lh[1], Lh[0]])
        Rt = (M / Ln) * Ph + 0.5 * (Fs @ Lh) * Lh
        row.update({name + '_Rx': Rt[0], name + '_Ry': Rt[1]})
    Ft = dF.sum(0); a = math.radians(alpha)
    row.update(cl=Ft[1] * math.cos(a) - Ft[0] * math.sin(a))
    return row

COLS = ['xs', 'xe', 'regime', 'mode', 'delta', 'alpha', 'ok', 'conv', 'tail_Fn', 'tail_Fa', 'tail_M',
        'up_Rx', 'up_Ry', 'lo_Rx', 'lo_Ry', 'cl']
if __name__ == '__main__':
    XS = [0.60, 0.65, 0.70, 0.75]; XE = [0.80, 0.85, 0.90]
    test = len(sys.argv) > 1
    jobs = []
    for xs, xe in itertools.product(XS, XE):
        for mode in ('attached', 'viscous'):
            for d in (-2, 0, 5, 10, 15, 20, 25, 30):
                for a in ALPHA['landing']: jobs.append((xs, xe, 'landing', mode, d, a))
            for d in (-2, 0):
                for a in ALPHA['cruise']: jobs.append((xs, xe, 'cruise', mode, d, a))
    if test:   # validation against the old tables: alpha 5 landing, CL 0.68 cruise is near alpha 0.7
        jobs = [(0.70, 0.85, 'landing', m, d, 5) for m in ('attached', 'viscous') for d in (0, 10, 30)]
        jobs += [(0.70, 0.85, 'cruise', m, 0, a) for m in ('attached', 'viscous') for a in (0, 2)]
    with Pool(2) as p: rows = p.map(run, jobs, chunksize=1)
    out = 'test_alpha.csv' if test else 'aero_alpha_raw.csv'
    with open(out, 'w', newline='') as f:
        w = csv.writer(f); w.writerow(COLS)
        for r in rows: w.writerow([('%.6g' % r.get(c, float('nan'))) for c in COLS])
    print('done', len(rows), 'ok', sum(r['ok'] for r in rows), 'conv', sum(r.get('conv', 0) for r in rows))
