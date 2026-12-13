function M = mm_score(M, x, F, s)
% MM_SCORE  Adds the model's goal and its extra rule to a Phase 3 evaluation M (mw_evaluate):
%   M.v_force   screw force over s.max_screw_force_N (0 = within the limit)
%   M.dist      distance from the followed design: rms of (x - F.x) ./ F.hw (follow mode; 0 in free mode)
%   M.mscore    w_stroke x ref_stroke / stroke + w_force x screw force / ref_force + w_follow x dist
%   M.mfeasible every Phase 3 rule and the screw-force rule pass
M.v_force = 0;  M.v_stroke = 0;  M.dist = 0;  M.mscore = NaN;
if isfield(s, 'max_stroke_mm') && ~isnan(M.stroke), M.v_stroke = max(0, M.stroke / s.max_stroke_mm - 1); end   % 13 Dec 2026
if ~isnan(M.peakFact), M.v_force = max(0, M.peakFact / s.max_screw_force_N - 1); end
if strcmp(F.mode, 'follow'), M.dist = sqrt(mean(((x - F.x) ./ max(F.hw, eps)).^2)); end
ref = s.ref_stroke_mm;  if ischar(ref), ref = F.ref_stroke; end
if ~isnan(M.stroke) && M.stroke > 0 && ~isnan(M.peakFact)
    wf = 0;  if strcmp(F.mode, 'follow'), wf = s.w_follow; end
    M.mscore = s.w_stroke * ref / M.stroke + s.w_force * M.peakFact / s.ref_force_N + wf * M.dist;
end
M.mfeasible = M.feasible && M.v_force == 0 && M.v_stroke == 0;
end
