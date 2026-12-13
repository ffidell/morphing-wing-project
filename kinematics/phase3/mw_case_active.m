function tf = mw_case_active(p, lc)
% MW_CASE_ACTIVE  Whether a load case is evaluated. Cases with a negative load factor only make sense with
% the load-factor model (p.aero.loads = 'load_factor'); with the fixed model they would repeat a +g case.
tf = lc.active;
if tf && lc.n_g < 0 && ~(isfield(p.aero, 'loads') && strcmp(p.aero.loads, 'load_factor')), tf = false; end
end
