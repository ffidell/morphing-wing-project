function s = mw_solver(s, step)
% MW_SOLVER  Checks that the chosen solver can run here, otherwise falls back to the original method.
% step = 'search' (ga or random) or 'polish' (patternsearch or fminsearch).
% ga and patternsearch need the Global Optimization Toolbox (which needs the Optimization Toolbox).
if any(strcmp(s, {'ga', 'patternsearch'}))
    ok = false;
    try
        ok = license('test', 'GADS_Toolbox') && exist(s, 'file') > 0;
    catch
    end
    if ~ok
        if strcmp(step, 'search'), fb = 'random'; else, fb = 'fminsearch'; end
        warning('mw:solver', '%s needs the Global Optimization Toolbox, which is not available here. Using %s instead.', s, fb);
        s = fb;
    end
elseif ~any(strcmp(s, {'random', 'fminsearch'}))
    error('Unknown solver ''%s''. Use ''ga'' or ''random'' for the search, ''patternsearch'' or ''fminsearch'' for the polish.', s);
end
end
