function [f, M, x] = pp_objective(z, lb, ub, p, o, s, Tg, gap_margin)
% PP_OBJECTIVE  Value the search minimises: score + 100 x broken rules (+ spare fitting room asked for in the polish).
z = min(max(z, 0), 1);  x = lb + z .* (ub - lb);
M = pp_eval(x, p, o, s, Tg, 'fast');
v = M.viol;  if ~isnan(M.minGap), v = v + max(0, gap_margin - M.minGap); end
if isnan(M.mscore), f = 100 + 100*v; else, f = M.mscore + 100*v; end
end
