function M = mm_eval(p, o, F, s, x, mode)
% MM_EVAL  Phase 3's evaluation (mw_evaluate) of design x at model size, plus the model's goal and screw rule
% (mm_score). A design that makes Phase 3's code fail is returned as failing every rule, so a search never stops.
try
    M = mm_score(mw_evaluate(mw_apply_design(p, x), o, mode), x, F, s);
catch err
    M = struct('feasible', false, 'mfeasible', false, 'viol', 10, 'v_force', 0, 'v_stroke', 0, 'stroke', NaN, 'peakFact', NaN, ...
        'peakPin', NaN, 'minGap', NaN, 'dist', NaN, 'mscore', NaN, 'reason', ['evaluation error: ' err.message], ...
        'rubNeedRatio', NaN, 'rubDk', NaN, 'railAng', NaN, 'transMin', NaN, 'front', NaN, 'back', NaN, 'hw', []);
end
end
