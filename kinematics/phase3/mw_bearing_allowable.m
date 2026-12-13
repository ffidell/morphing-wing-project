function Fb = mw_bearing_allowable(p)
% MW_BEARING_ALLOWABLE  Lug bearing yield [MPa] at the lug edge distance p.lug.e_over_D.
% p.mat.Fbry_MPa is the value at e/D = 2.0; p.mat.Fbry_eD15_MPa (if given) the value at e/D = 1.5.
% In between, linear interpolation; above 2.0 the 2.0 value; below 1.5 the 1.5 value (not recommended:
% the lug then fails by shear-out or net tension, which mw_hardware checks).
Fb = p.mat.Fbry_MPa;
if isfield(p, 'lug') && isfield(p.mat, 'Fbry_eD15_MPa')
    eD = min(max(p.lug.e_over_D, 1.5), 2.0);
    Fb = p.mat.Fbry_eD15_MPa + (eD - 1.5) / 0.5 * (p.mat.Fbry_MPa - p.mat.Fbry_eD15_MPa);
end
end
