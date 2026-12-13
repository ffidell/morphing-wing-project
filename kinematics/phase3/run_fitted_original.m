function run_fitted_original()
% RUN_FITTED_ORIGINAL  "Fitted original" comparison run (run_012, 9 Dec 2026).
% Keeps the ORIGINAL linkage layout and lets only the lengths change, so it can be compared fairly with
% run_011 Design 1 (the final design). The original itself does not fit (pin C and links CD/PD cross the
% lower skin, worst angle at D 36 deg), so part of Design 1's gain is only that it fits. This run shows how
% much of the gain comes from the new layout found by the optimisation.
%
% Locked (the original's layout):  ang_BOP_deg = 90 (OB at right angles to OP), ang_PD_deg = 90,
%   xC = 0 (C directly below O, so B, O, C are in one vertical line at 0 deg), H_A = L_OB (A level with B,
%   so AB is horizontal at 0 deg). No tilt (p.mech.tilt_deg as in mw_params, 0).
% Free:  L_OB, L_OP, L_PD, OC, L_AB, yO_frac (same bounds as mw_opt_settings).
% Everything else (rules, score, loads, skin = belt, no lock, span per mechanism) is read from the live
% mw_params.m / mw_opt_settings.m, which equal run_011's settings snapshots. Neither file is changed.
%
% Results: results\run_012_fitted_original\ (this name is skipped by mw_run_list, so the normal pipeline
% and main_morphing_wing keep using run_011). top_designs.csv there holds:
%   row 1 = fitted original (best), row 2 = run_011 Design 1, so run_scorecard('run_012_fitted_original')
%   compares Original | Design 1 = fitted original | Design 2 = run_011 Design 1, all with table loads.
here = fileparts(mfilename('fullpath'));  cd(here);
p = mw_params();  o = mw_opt_settings();
rd = fullfile(here, 'results', 'run_012_fitted_original');
if ~exist(rd, 'dir'), mkdir(rd); end
copyfile(fullfile(here, 'mw_params.m'),       fullfile(rd, 'settings_mw_params.txt'));
copyfile(fullfile(here, 'mw_opt_settings.m'), fullfile(rd, 'settings_mw_opt_settings.txt'));
copyfile([mfilename('fullpath') '.m'],        fullfile(rd, 'settings_run_fitted_original.txt'));
logf = fullfile(rd, 'run_log.txt');
say(logf, sprintf('%s  run_fitted_original started (locked: BOP 90, PD 90, xC 0, H_A = L_OB)', stamp()));

free = [1 4 5 8 9 10];                       % L_OB L_OP L_PD OC L_AB yO_frac
lb = o.lb(free);  ub = o.ub(free);  nv = numel(free);
toX = @(z) build(z, o, free, lb, ub);
t0 = tic;

%% ---- 1. genetic algorithm over the 6 free lengths (rules themselves, gap margin 1) --------------
seen = containers.Map('KeyType', 'char', 'ValueType', 'double');
fid = fopen(fullfile(rd, 'search_fitted.csv'), 'w');
fprintf(fid, '%s,feasible,viol,minGapRatio,transAngleMin_deg,railAngle_deg,peakFact_N,peakPin_N,score,objective\n', strjoin(o.names, ','));
cnt = 0;  nf = 0;
z0 = (o.x0(free) - lb) ./ (ub - lb);         % the original is in the first generation
rng(1, 'twister');
gopt = optimoptions('ga', 'PopulationSize', 60, 'MaxGenerations', 80, 'MaxStallGenerations', 15, ...
    'EliteCount', 3, 'CrossoverFraction', 0.8, 'InitialPopulationMatrix', z0, 'Display', 'off', 'OutputFcn', @progress);
[zb, fb] = ga(@fitness, nv, [], [], [], [], zeros(1, nv), ones(1, nv), [], gopt);
fclose(fid);
say(logf, sprintf('%s  ga done: %d designs, %d pass every rule, best objective %.3f, %.0f s', stamp(), cnt, nf, fb, toc(t0)));

%% ---- 2. polish the best distinct designs (5 % spare gap, as run_refine) ------------------------
T = readmatrix(fullfile(rd, 'search_fitted.csv'));
nc = numel(o.names);
obj = T(:, end);  [~, is] = sort(obj);  T = T(is, :);
starts = [];
for i = 1:size(T, 1)
    z = (T(i, free) - lb) ./ (ub - lb);
    if isempty(starts) || min(sqrt(sum((starts - z).^2, 2))) > 0.25, starts = [starts; z]; end %#ok<AGROW>
    if size(starts, 1) >= 4, break; end
end
popt = optimoptions('patternsearch', 'MaxFunctionEvaluations', 400, 'InitialMeshSize', 0.1, ...
    'MeshTolerance', 1e-3, 'FunctionTolerance', 1e-4, 'Display', 'off');
R = [];  Rbad = [];
for i = 1:size(starts, 1)
    z = patternsearch(@(zz) objective(zz, 1.05), starts(i,:), [], [], [], [], zeros(1, nv), ones(1, nv), [], popt);
    x = toX(min(max(z, 0), 1));
    M = mw_evaluate(mw_apply_design(p, x), o, 'full');
    row = [x, M.peakFact, M.peakPin, M.peakFactTyp, M.uneven, M.stroke, M.minGap, M.front, M.shapeDev, M.railAng, ...
           M.transMin, M.peakRailN, M.peakLock, M.mass, M.defl, M.freeplay, M.score];
    if M.feasible, R = [R; row]; s = 'passes every rule'; %#ok<AGROW>
    else, Rbad = [Rbad; row, M.viol]; s = ['FAILS: ' M.reason]; end %#ok<AGROW>
    say(logf, sprintf('%s  polish %d: screw %.1f kN, pin %.1f kN, gap %.3f, worst angle %.1f deg, %s', stamp(), i, ...
        M.peakFact/1e3, M.peakPin/1e3, M.minGap, M.transMin, s));
end
hdr = [strjoin(o.names, ',') ',peakFact_N,peakPin_N,peakFactTyp_N,uneven,stroke_mm,minGapRatio,front_chord,shapeDev_mm,' ...
       'railAngle_deg,transAngleMin_deg,peakRailNormal_N,peakLock_N,mass_kg,defl_deg,freeplay_deg,score'];
if isempty(R)
    say(logf, sprintf('%s  RESULT: no fitted original passes every rule (best tries in fitted_failed.csv)', stamp()));
    if ~isempty(Rbad)
        [~, is] = sort(Rbad(:, end));  Rbad = Rbad(is, :);
        writelines([hdr ',viol'], fullfile(rd, 'fitted_failed.csv'));
        writematrix(Rbad, fullfile(rd, 'fitted_failed.csv'), 'WriteMode', 'append');
    end
    return
end
[~, is] = sort(R(:, end));  R = R(is, :);
writelines(hdr, fullfile(rd, 'fitted_designs.csv'));
writematrix(R, fullfile(rd, 'fitted_designs.csv'), 'WriteMode', 'append');
% top_designs.csv for run_scorecard: fitted original, then run_011 Design 1
[D1, n1] = mw_readcsv(fullfile(here, 'results', 'run_011_belt_nolock', 'top_designs.csv'));
r2 = zeros(1, size(R, 2));
for k = 1:numel(r2)
    nm = strsplit(hdr, ',');  r2(k) = D1(1, strcmp(n1, nm{k}));
end
writelines(hdr, fullfile(rd, 'top_designs.csv'));
writematrix([R(1,:); r2], fullfile(rd, 'top_designs.csv'), 'WriteMode', 'append');
say(logf, sprintf('%s  RESULT: best fitted original screw %.1f kN, pin %.1f kN (run_011 Design 1: %.1f / %.1f kN), %.0f s total', ...
    stamp(), R(1, nc+1)/1e3, R(1, nc+2)/1e3, r2(nc+1)/1e3, r2(nc+2)/1e3, toc(t0)));

%% ---- 3. geometry figures -------------------------------------------------------------------------
nmF = {'original', o.x0; 'fitted_original', R(1, 1:nc)};
for k = 1:2
    G = mw_setup(mw_apply_design(p, nmF{k, 2}));
    f = mw_draw_geometry(G, p, [-2 0 15 30], strrep(nmF{k, 1}, '_', ' '));
    set(f, 'Position', [50 50 1400 900], 'Visible', 'off');
    exportgraphics(f, fullfile(rd, ['fig_geometry_' nmF{k, 1} '.png']), 'Resolution', 150);  close(f);
end
say(logf, sprintf('%s  figures saved', stamp()));

    function f = fitness(z)
        key = sprintf('%.10g,', min(max(z, 0), 1));
        if isKey(seen, key), f = seen(key); return; end
        [f, M, x] = objective(z, 1);
        seen(key) = f;  cnt = cnt + 1;  nf = nf + M.feasible;
        fprintf(fid, [repmat('%.6g,', 1, numel(x)) '%d,' repmat('%.6g,', 1, 7) '%.6g\n'], x, M.feasible, M.viol, ...
            M.minGap, M.transMin, M.railAng, M.peakFact, M.peakPin, M.score, f);
    end

    function [f, M, x] = objective(z, gap_margin)
        % same as mw_objective, on the 6 free lengths
        z = min(max(z, 0), 1);  x = toX(z);
        M = mw_evaluate(mw_apply_design(p, x), o, 'fast');
        v = M.viol;
        if ~isnan(M.minGap), v = v + max(0, gap_margin - M.minGap); end
        if isnan(M.score), f = 100 + 100*v; else, f = M.score + 100*v; end
    end

    function [state, options, changed] = progress(options, state, flag)
        changed = false;
        if strcmp(flag, 'iter') && mod(state.Generation, 5) == 0
            say(logf, sprintf('%s  generation %d: best %.3f, %d designs, %d pass, %.0f s', stamp(), ...
                state.Generation, min(state.Score), cnt, nf, toc(t0)));
        end
    end
end

function x = build(z, o, free, lb, ub)
x = o.x0;
x(free) = lb + z .* (ub - lb);
x(strcmp(o.names, 'ang_BOP_deg')) = 90;
x(strcmp(o.names, 'ang_PD_deg'))  = 90;
x(strcmp(o.names, 'xC'))          = 0;
x(strcmp(o.names, 'H_A'))         = x(strcmp(o.names, 'L_OB'));
end

function say(logf, s)
fid = fopen(logf, 'a');  fprintf(fid, '%s\r\n', s);  fclose(fid);  fprintf('%s\n', s);
end

function s = stamp()
s = char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss'));
end
