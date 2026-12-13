function [f, M, x] = mm_objective(z, p, o, F, s, gap_margin, mode)
% MM_OBJECTIVE  Value minimised by the Phase 3m search and polish: model score + 100 x broken rules.
% z = design scaled 0..1 between o.lb and o.ub. Phase 3's rules (mw_evaluate) plus the model's screw-force rule.
%   model score = w_stroke x ref_stroke / stroke + w_force x screw force / ref_force + w_follow x distance
% distance = root mean square of (x - followed design) / follow half-width (0 = the followed design itself).
if nargin < 6 || isempty(gap_margin), gap_margin = o.refine_gap_margin; end
if nargin < 7, mode = 'fast'; end
z = min(max(z, 0), 1);
x = o.lb + z .* (o.ub - o.lb);
M = mm_eval(p, o, F, s, x, mode);
v = M.viol + M.v_force + M.v_stroke;   % v_stroke: 13 Dec 2026
if ~isnan(M.minGap), v = v + max(0, gap_margin - M.minGap); end
if isnan(M.mscore), f = 100 + 100*v; else, f = M.mscore + 100*v; end
end
