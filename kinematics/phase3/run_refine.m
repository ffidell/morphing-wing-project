function run_refine(o)
% RUN_REFINE  Polishes the best designs from the broad search, then re-checks them with the full model.
% The polish method is o.polish_solver in mw_opt_settings.m: 'patternsearch' (Global Optimization
% Toolbox, added 24 Nov 2026) or 'fminsearch' (the original method, needed to reproduce run_002).
% Results: top_designs.csv (best first) in a results/run_### folder. Uses the newest search results.
% Load a design with p.design.use = k in mw_params.m.
% run_refine        uses mw_opt_settings.m
% run_refine(o)     uses the settings struct o (run_spar_sweep uses this to try several rear spar positions)
if nargin < 1 || isempty(o), o = mw_opt_settings(); end
p = mw_params();
[T, names, srcDir] = mw_search_table();
[~, srcName] = fileparts(srcDir);
fprintf('Using the search results in results\\%s\n', srcName);
nv = numel(o.lb);
col = @(nm) find(strcmp(names, nm));
feas = T(:, col('feasible')) == 1;
fprintf('Search: %d designs tried, %d pass every rule (%.2f%%)\n', size(T,1), sum(feas), 100*mean(feas));
% rear spar rule, applied here (the search records positions but does not apply it)
sparV = zeros(size(T,1), 1);
if isfield(o, 'use_spar_rule') && o.use_spar_rule
    xfix = T(:, col('front_chord'));
    if any(strcmp(names, 'xC'))   % pivot C (older searches only recorded the slider position)
        xfix = min(xfix, p.layout.x_flex_start + T(:, col('xC')) / (1000*p.station.chord_m));
    end
    sparV = max(0, o.spar_frac - xfix) * 10;
    if any(strcmp(names, 'back_chord')), sparV = sparV + max(0, T(:, col('back_chord')) - p.layout.x_flex_start) * 10; end
    sparV(isnan(sparV)) = 0;
    feas = feas & sparV == 0;
    fprintf('Rear spar at %.0f%% chord: %d designs pass every rule including the spar rule\n', 100*o.spar_frac, sum(feas));
end
if sum(feas) >= o.n_refine
    Tf = T(feas, :);  [~, is] = sort(Tf(:, col('score')));  Tf = Tf(is, :);
else
    fprintf('Too few passing designs: starting the polish from the designs that break the rules least.\n');
    ok = T(:, col('v_asm')) == 0;  Tf = T(ok, :);  [~, is] = sort(Tf(:, col('viol')) + sparV(ok));  Tf = Tf(is, :);
end
% take the best, skipping near-duplicates so the polish starts from different regions
starts = [];
for i = 1:size(Tf, 1)
    z = (Tf(i, 2:nv+1) - o.lb) ./ (o.ub - o.lb);
    if isempty(starts) || min(sqrt(sum((starts - repmat(z, size(starts,1), 1)).^2, 2))) > 0.35
        starts = [starts; z]; %#ok<AGROW>
    end
    if size(starts, 1) >= o.n_refine, break; end
end
solver = mw_solver(o.polish_solver, 'polish');
fprintf('Polishing %d designs with %s (up to %d evaluations each)\n', size(starts, 1), solver, o.refine_evals);
R = [];
for i = 1:size(starts, 1)
    f0 = mw_objective(starts(i,:), p, o);
    z = mw_polish(starts(i,:), p, o, solver);
    z = min(max(z, 0), 1);  x = o.lb + z .* (o.ub - o.lb);
    M = mw_evaluate(mw_apply_design(p, x), o, 'full');
    if M.feasible, sts = 'passes every rule'; else, sts = ['FAILS: ' M.reason]; end
    fprintf('Start %d: score %.3f -> %.3f | full model: actuator %.1f kN, pin %.1f kN, gap ratio %.2f, %s\n', i, f0, ...
        mw_objective(z, p, o), M.peakFact/1000, M.peakPin/1000, M.minGap, sts);
    if M.feasible
        R = [R; x, M.peakFact, M.peakPin, M.peakFactTyp, M.uneven, M.stroke, M.minGap, M.front, M.shapeDev, M.railAng, M.transMin, M.peakRailN, M.peakLock, M.mass, M.defl, M.freeplay, M.score]; %#ok<AGROW>
    end
end
if isempty(R), error('No polished design passes every rule with the full model. Widen the bounds or relax a rule in mw_opt_settings.'); end
[~, is] = sort(R(:, end));  R = R(is, :);  R = R(1:min(o.n_top, size(R,1)), :);
if isfield(o, 'use_spar_rule') && o.use_spar_rule, sp = sprintf(', rear spar at %.0f%% chord', 100*o.spar_frac); else, sp = ', no rear spar rule'; end
rd = mw_run_folder(sprintf('run_refine %s (search results from %s%s)', solver, srcName, sp), {'top_designs.csv', 'phase3_comparison.csv'});
fid = fopen(fullfile(rd, 'top_designs.csv'), 'w');
fprintf(fid, '%s,peakFact_N,peakPin_N,peakFactTyp_N,uneven,stroke_mm,minGapRatio,front_chord,shapeDev_mm,railAngle_deg,transAngleMin_deg,peakRailNormal_N,peakLock_N,mass_kg,defl_deg,freeplay_deg,score\n', strjoin(o.names, ','));
fprintf(fid, [repmat('%.6g,', 1, size(R,2)-1) '%.6g\n'], R');
fclose(fid);
fid = fopen(fullfile(rd, 'search_source.txt'), 'w');  fprintf(fid, '%s', srcName);  fclose(fid);   % for run_report
fprintf('Saved %d designs to %s\n', size(R, 1), fullfile(rd, 'top_designs.csv'));
end
