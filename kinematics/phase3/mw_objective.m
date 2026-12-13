function [f, M, x] = mw_objective(z, p, o, gap_margin)
% MW_OBJECTIVE  Value minimised by the search (ga) and the polish: score, plus a penalty for broken rules.
% z = design variables scaled to 0..1 between their bounds (values outside are clipped).
% gap_margin: spare gap asked for (default o.refine_gap_margin = 1.05, so the full model, with more
% poses, still passes after polishing). The ga search uses 1, the rules themselves.
% Also returns the evaluation M and the design x, so the search can save every design it tries.
if nargin < 4 || isempty(gap_margin), gap_margin = o.refine_gap_margin; end
z = min(max(z, 0), 1);
x = o.lb + z .* (o.ub - o.lb);
M = mw_evaluate(mw_apply_design(p, x), o, 'fast');
v = M.viol;
if ~isnan(M.minGap), v = v + max(0, gap_margin - M.minGap); end   % keep a little spare gap
if isnan(M.score), f = 100 + 100*v;
else, f = M.score + 100*v; end
end
