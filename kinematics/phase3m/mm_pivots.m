function P = mm_pivots(p, x)
% MM_PIVOTS  Pivot positions of design x at neutral (flap 0 deg), wing frame [mm]: A B O P D C E T.
% NaN if the design cannot be assembled.
nm = {'A','B','O','P','D','C','E','T'};
for k = 1:numel(nm), P.(nm{k}) = [NaN NaN]; end
try
    G = mw_setup(mw_apply_design(p, x));  S = mw_pose(G, 0);
    if S.ok, for k = 1:numel(nm), P.(nm{k}) = S.(nm{k}); end, end
catch
end
end
