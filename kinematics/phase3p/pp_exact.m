function p = pp_exact(p)
% PP_EXACT  The same parameters without the reuse: each design's own belt table and freshly interpolated air loads.
% Used for the final check of the top designs (and KIN_v01), so the reported numbers are the full calculation.
p.skin.belt_cache = [];  p.aero.cache = false;
end
