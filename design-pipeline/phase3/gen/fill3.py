"""Fills XFOIL points that failed or did not converge, and writes data/aero_tables_alpha.csv for MATLAB.
filled = 0 XFOIL result; 1 interpolated along angle of attack between converged points (same layout, flap
angle, model); 2 held at the nearest converged angle (beyond the last converged point: stall plateau);
3 copied from the attached-flow result (no converged viscous point at this flap angle)."""
import pandas as pd, numpy as np
d = pd.read_csv('aero_alpha_raw.csv')
coef = ['tail_Fn', 'tail_Fa', 'tail_M', 'up_Rx', 'up_Ry', 'lo_Rx', 'lo_Ry', 'cl']
d['good'] = (d.ok == 1) & (d.conv == 1) & d[coef].notna().all(axis=1)
d['filled'] = np.where(d.good, 0, -1)
for key, g in d.groupby(['xs', 'xe', 'regime', 'mode', 'delta']):
    gg = g[g.good].sort_values('alpha')
    for i in g.index[~g.good]:
        a = d.at[i, 'alpha']
        if len(gg) >= 2 and gg.alpha.min() < a < gg.alpha.max():
            for c in coef: d.at[i, c] = np.interp(a, gg.alpha, gg[c])
            d.at[i, 'filled'] = 1
        elif len(gg) >= 1:
            j = (gg.alpha - a).abs().idxmin()
            for c in coef: d.at[i, c] = d.at[j, c]
            d.at[i, 'filled'] = 2
for i in d.index[d.filled < 0]:
    r = d.loc[i]
    m = d[(d.xs == r.xs) & (d.xe == r.xe) & (d.regime == r.regime) & (d['mode'] == 0) & (d.delta == r.delta) & (d.alpha == r.alpha) & d.good]
    if len(m):
        for c in coef: d.at[i, c] = m.iloc[0][c]
        d.at[i, 'filled'] = 3
out = d.rename(columns={'xs': 'x_start', 'xe': 'x_end', 'mode': 'model', 'delta': 'delta_deg', 'alpha': 'alpha_deg'})
out = out[['x_start', 'x_end', 'regime', 'model', 'delta_deg', 'alpha_deg'] + coef + ['filled']]
out = out.sort_values(['x_start', 'x_end', 'regime', 'model', 'delta_deg', 'alpha_deg'])
assert out[coef].notna().all().all(), 'unfilled rows remain'
out.to_csv('aero_tables_alpha.csv', index=False, float_format='%.6g')
print('rows', len(out), 'filled:', out.filled.value_counts().sort_index().to_dict())
for (reg, mdl), g in out.groupby(['regime', 'model']):
    print('regime', reg, 'model', mdl, 'filled', (g.filled > 0).sum(), 'of', len(g))
