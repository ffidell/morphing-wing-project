function rd = run_model_search(test, varargin)
% RUN_MODEL_SEARCH  Phase 3m: design search for the physical model, at model size (settings: mm_settings.m).
%   run_model_search          full search -> results\mrun_###_<mode>_<skin> (a new folder every time; <mode> = s.mode,
%                             follow or free; <skin> = s.skin_type), e.g. mrun_003_free_belt
%   run_model_search('test')  a 2-minute check of the whole chain -> results\mrun_test_<mode>_<skin> (overwritten)
%   run_model_search('', 'follow_run', 'run_012', 'follow_design', 3, 'mode', 'follow')
%                             any mm_settings value overridden for this call only (used by run_pipeline);
%                             the overrides are saved in the run folder as settings_overrides.txt
% Steps:
%   1. builds Phase 3's inputs at model size (mm_build): TPU skin, no air load, aluminium links, real bolts
%   2. checks the starting design (follow mode: the chosen Phase 3 design x scale) with every rule
%   3. genetic algorithm over the follow box (or the whole space in free mode); the starting design is in the
%      first population
%   4. polishes the best different designs with patternsearch (5 % spare gap), checks them over the full sweep
%   5. writes top_designs.csv (model mm), its full-size equivalent, follow_comparison.csv (how far every pivot
%      moved), summary.txt and fig_model_vs_start (PNG and PDF)
% Then: Phase 4  run_kinematics([1 2], 'mrun_001')   Phase 6  run_model(1, 'mrun_001')
here = fileparts(mfilename('fullpath'));
isTest = nargin >= 1 && strcmpi(test, 'test');
s = mm_settings();
for i = 1:2:numel(varargin)
    if ~isfield(s, varargin{i}), error('mm_settings has no setting ''%s''.', varargin{i}); end
    s.(varargin{i}) = varargin{i+1};
end
[p, o, F] = mm_build(s);
if isTest
    o.ga_pop = 12;  o.ga_generations = 3;  o.ga_stall = 3;  o.ga_elite = 2;  o.n_refine = 2;  o.refine_evals = 40;
end
rd = local_folder(here, isTest, [s.mode '_' s.skin_type '_' mw_lock_tag(p)]);   % e.g. mrun_003_free_belt_nolock
[~, runName] = fileparts(rd);
t0 = tic;
fprintf('Phase 3m (%s): %s mode, skin %s, scale %.4g (chord %.0f mm), start = %s -> results\\%s\n', ...
    datestr(now, 'yyyy-mm-dd HH:MM'), s.mode, s.skin_type, s.scale, p.station.chord_m*1000, F.source, runName); %#ok<TNOW1,DATST>

%% ---- starting design ----------------------------------------------------------------------------
F.ref_stroke = NaN;
F.ref_stroke = 10;
M0 = mm_eval(p, o, F, s, F.x, 'full');
F.ref_stroke = M0.stroke;
if ~ischar(s.ref_stroke_mm), F.ref_stroke = s.ref_stroke_mm; end
if isnan(F.ref_stroke) || F.ref_stroke <= 0, F.ref_stroke = 10; end
M0 = mm_eval(p, o, F, s, F.x, 'full');
fprintf('Starting design: stroke %.2f mm, screw %.0f N, gap ratio %.2f, %s\n', M0.stroke, M0.peakFact, M0.minGap, local_pass(M0));
save(fullfile(rd, 'model_setup.mat'), 'p', 'o', 's', 'F');      % Phase 4 and Phase 6 read the model inputs from here
if ~isempty(varargin)
    fid = fopen(fullfile(rd, 'settings_overrides.txt'), 'w');
    for i = 1:2:numel(varargin), fprintf(fid, 's.%s = %s\n', varargin{i}, mat2str(varargin{i+1})); end
    fclose(fid);
end

%% ---- genetic algorithm --------------------------------------------------------------------------
solver = mw_solver('ga', 'search');
nv = numel(o.names);  rng(o.seed, 'twister');
H = zeros(0, nv + 8);  seen = containers.Map('KeyType', 'char', 'ValueType', 'double');
z0 = (F.x - o.lb) ./ max(o.ub - o.lb, eps);
if strcmp(solver, 'ga')
    gopt = optimoptions('ga', 'PopulationSize', o.ga_pop, 'MaxGenerations', o.ga_generations, ...
        'MaxStallGenerations', o.ga_stall, 'EliteCount', o.ga_elite, 'CrossoverFraction', o.ga_crossover, ...
        'InitialPopulationMatrix', z0, 'Display', 'off', 'OutputFcn', @progress);
    fprintf('Genetic algorithm: population %d, up to %d generations\n', o.ga_pop, o.ga_generations);
    ga(@fitness, nv, [], [], [], [], zeros(1, nv), ones(1, nv), [], gopt);
else
    nR = o.ga_pop * o.ga_generations;  fprintf('Random search: %d designs\n', nR);
    fitness(z0);
    for i = 1:nR, fitness(rand(1, nv)); end
end
fprintf('Search done: %d designs tried, %d pass every rule, %.0f s\n', size(H, 1), sum(H(:, nv+2)), toc(t0));
local_write(fullfile(rd, 'search_all.csv'), [(1:size(H,1))', H], ['idx', o.names, ...
    {'objective','feasible','viol','v_force','stroke_mm','screw_N','minGapRatio','dist_from_start'}]);

%% ---- polish the best different designs ----------------------------------------------------------
[~, ord] = sort(H(:, nv+1));
Z = (H(:, 1:nv) - o.lb) ./ max(o.ub - o.lb, eps);
pick = [];
for i = ord'
    if numel(pick) >= o.n_refine, break; end
    if isempty(pick) || min(sqrt(sum((Z(pick,:) - Z(i,:)).^2, 2) / nv)) > 0.03, pick(end+1) = i; end %#ok<AGROW>
end
popt = optimoptions('patternsearch', 'MaxFunctionEvaluations', o.refine_evals, 'InitialMeshSize', 0.05, ...
    'MeshTolerance', 1e-3, 'FunctionTolerance', 1e-4, 'Display', 'off');
Xc = zeros(numel(pick), nv);
for k = 1:numel(pick)
    zp = patternsearch(@(zz) mm_objective(zz, p, o, F, s), Z(pick(k),:), [], [], [], [], zeros(1,nv), ones(1,nv), [], popt);
    zp = min(max(zp, 0), 1);
    Xc(k,:) = o.lb + zp .* (o.ub - o.lb);
    fprintf('  polished %d of %d, %.0f s\n', k, numel(pick), toc(t0));
end

%% ---- full check over the whole sweep, rank ---------------------------------------------------------
Ms = cell(1, size(Xc, 1));  key = zeros(size(Xc, 1), 2);
for k = 1:size(Xc, 1)
    Ms{k} = mm_eval(p, o, F, s, Xc(k,:), 'full');
    sc_ = Ms{k}.mscore;  if isnan(sc_), sc_ = 1e3; end
    key(k,:) = [~Ms{k}.mfeasible + (Ms{k}.minGap < 1), sc_];
end
[~, r] = sortrows(key);  r = r(1:min(o.n_top, numel(r)));
Xt = Xc(r, :);  Mt = Ms(r);

%% ---- outputs -------------------------------------------------------------------------------------
cols = [o.names, {'stroke_mm','peakScrew_N','peakPin_N','minGapRatio','feasible','score','dist_from_start', ...
    'maxPivotMove_mm','rubberNeedRatio','skinDk_per_m','skinStrainMax','railAngle_deg','transAngleMin_deg', ...
    'front_chord','back_chord','bolt_max_M'}];
P0 = mm_pivots(p, F.x);
rowOf = @(x, M) [x, M.stroke, M.peakFact, M.peakPin, M.minGap, M.mfeasible, M.mscore, M.dist, ...
    local_move(mm_pivots(p, x), P0), M.rubNeedRatio, M.rubDk, M.rubDk/1000*s.skin_t_mm/2, M.railAng, M.transMin, ...
    M.front, M.back, local_bolt(M)];
T = zeros(numel(Mt), numel(cols));
for k = 1:numel(Mt), T(k,:) = rowOf(Xt(k,:), Mt{k}); end
local_write(fullfile(rd, 'top_designs.csv'), T, cols);
local_write(fullfile(rd, 'starting_design.csv'), rowOf(F.x, M0), cols);
isLen = ~ismember(o.names, {'ang_BOP_deg', 'ang_PD_deg', 'yO_frac'});
Tf = [F.x; Xt];  Tf(:, isLen) = Tf(:, isLen) / s.scale;
local_write(fullfile(rd, 'top_designs_full_size_equivalent.csv'), [(0:numel(Mt))', Tf, [M0.stroke; T(:, nv+1)] / s.scale], ...
    [{'design (0 = start)'}, o.names, {'stroke_mm'}]);
local_compare(fullfile(rd, 'follow_comparison.csv'), p, F, Xt, s.scale);
local_summary(fullfile(rd, 'summary.txt'), s, F, o, M0, Xt, Mt, runName, toc(t0));
if ~isempty(Xt), mm_plot_compare(p, F.x, Xt(1,:), fullfile(rd, 'fig_model_vs_start'), F.source); end
fprintf('\nTop designs (model size):\n');
for k = 1:numel(Mt)
    fprintf('  %d: stroke %6.2f mm (start %.2f), screw %5.0f N, gap ratio %.2f, pivots moved up to %.1f mm, %s\n', ...
        k, Mt{k}.stroke, M0.stroke, Mt{k}.peakFact, Mt{k}.minGap, T(k, nv+8), local_pass(Mt{k}));
end
fprintf('Saved in %s (%.0f min)\n', rd, toc(t0)/60);
fprintf('Next:  cd ..\\phase4;  run_kinematics([1 2], ''%s'')\n       cd ..\\phase6;  run_model(1, ''%s'')\n', runName, runName);

    function f = fitness(z)
        kz = sprintf('%.10g,', min(max(z, 0), 1));
        if isKey(seen, kz), f = seen(kz); return; end
        [f, M, x] = mm_objective(z, p, o, F, s, 1);
        seen(kz) = f;
        H(end+1, :) = [x, f, M.mfeasible, M.viol, M.v_force, M.stroke, M.peakFact, M.minGap, M.dist];
    end

    function [state, options, changed] = progress(options, state, flag)
        changed = false;
        if strcmp(flag, 'iter') && mod(state.Generation, 5) == 0
            fprintf('  generation %3d: best %.3f, %d designs tried, %d pass, %.0f s\n', state.Generation, ...
                min(state.Score), size(H, 1), sum(H(:, nv+2)), toc(t0));
        end
    end
end

%% ---------------------------------------------------------------------------------------------------
function rd = local_folder(here, isTest, tag)
base = fullfile(here, 'results');  if ~exist(base, 'dir'), mkdir(base); end
if isTest
    rd = fullfile(base, ['mrun_test_' tag]);
else
    d = dir(fullfile(base, 'mrun_*'));  n = 0;
    for k = 1:numel(d)
        v = sscanf(d(k).name, 'mrun_%d');  if ~isempty(v), n = max(n, v); end
    end
    rd = fullfile(base, sprintf('mrun_%03d_%s', n + 1, tag));
end
if ~exist(rd, 'dir'), mkdir(rd); end
copyfile(fullfile(here, 'mm_settings.m'), fullfile(rd, 'settings_mm_settings.txt'));
s = mm_settings();  p3 = char(java.io.File(s.phase3_dir).getCanonicalPath());
copyfile(fullfile(p3, 'mw_params.m'), fullfile(rd, 'settings_phase3_mw_params.txt'));
copyfile(fullfile(p3, 'mw_opt_settings.m'), fullfile(rd, 'settings_phase3_mw_opt_settings.txt'));
end

function t = local_pass(M)
if M.mfeasible && M.minGap >= 1, t = 'passes every rule';
elseif M.feasible && M.v_stroke > 0, t = sprintf('fails: stroke over the limit (%.2f mm)', M.stroke);   % 13 Dec 2026
elseif M.feasible, t = sprintf('fails: screw force over the limit (%.0f N)', M.peakFact);
else, t = ['fails: ' M.reason]; end
end

function b = local_bolt(M)
b = NaN;  if isfield(M, 'hw') && ~isempty(M.hw), b = max(M.hw.pin_d); end
end

function d = local_move(P, P0)
nm = fieldnames(P0);  d = 0;
for k = 1:numel(nm), d = max(d, norm(P.(nm{k}) - P0.(nm{k}))); end
end

function local_write(file, M, names)
fid = fopen(file, 'w');
fprintf(fid, '%s\n', strjoin(names, ','));
fprintf(fid, [repmat('%.6g,', 1, size(M, 2) - 1) '%.6g\n'], M');
fclose(fid);
end

function local_compare(file, p, F, Xt, sc)
P0 = mm_pivots(p, F.x);  nm = fieldnames(P0);
fid = fopen(file, 'w');
fprintf(fid, 'design,pivot,x_start_mm,y_start_mm,x_new_mm,y_new_mm,move_mm,move_full_size_equivalent_mm\n');
for k = 1:size(Xt, 1)
    P = mm_pivots(p, Xt(k,:));
    for j = 1:numel(nm)
        a = P0.(nm{j});  b = P.(nm{j});
        fprintf(fid, '%d,%s,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f\n', k, nm{j}, a, b, norm(b - a), norm(b - a) / sc);
    end
end
fclose(fid);
end

function local_summary(file, s, F, o, M0, Xt, Mt, runName, tsec)
fid = fopen(file, 'w');
w = @(varargin) fprintf(fid, [varargin{1} '\r\n'], varargin{2:end});
w('Phase 3m %s  (%s)', runName, datestr(now, 'yyyy-mm-dd HH:MM')); %#ok<TNOW1,DATST>
w('Mode %s, scale %.4g, start = %s, follow_tol %.3g of chord, %.0f min', s.mode, s.scale, F.source, s.follow_tol, tsec/60);
w('Skin type: %s (TPU strips, E %.3g MPa, t %.3g mm), no air load, tail %.3g kg/mechanism', ...
    s.skin_type, s.skin_E_MPa, s.skin_t_mm, s.tail_mass_kg);
switch s.skin_type
    case 'rubber_slot', w('Hidden rubber: slot friction %.2f, straps %gx%g mm, strap strain %.2f-%.2f', s.mu_slot, ...
            s.strap_t_mm, s.strap_width_mm, s.strap_prestretch, s.strap_strain_max);
    case 'belt', w('Roller belt: rubber %g mm, E %.3g MPa, prestretch %.2f, belt rules %d', s.belt_rubber_t_mm, ...
            s.belt_rubber_E_MPa, s.belt_prestretch, s.use_belt_rules);
    case 'roller_slot', w('Roller slot: upper strip stretch limit %.3g, rollers %g mm, pocket %g mm', s.roller_len_tol, ...
            s.roller_d_mm, s.roller_pocket_h_mm);
end
w('Links: aluminium plate %g mm, bolts M%g minimum, hole +%g mm, rim %g mm', s.plate_t, s.bolt_min, s.pin_clear, s.rim);
w('');
w('Starting design: stroke %.2f mm, screw %.0f N, gap ratio %.2f, %s', M0.stroke, M0.peakFact, M0.minGap, local_pass(M0));
for k = 1:numel(Mt)
    w('Design %d: stroke %.2f mm (x%.2f), screw %.0f N, gap ratio %.2f, distance %.2f, %s', k, Mt{k}.stroke, ...
        Mt{k}.stroke / M0.stroke, Mt{k}.peakFact, Mt{k}.minGap, Mt{k}.dist, local_pass(Mt{k}));
    w('   %s', strjoin(arrayfun(@(j) sprintf('%s %.4g', o.names{j}, Xt(k,j)), 1:numel(o.names), 'UniformOutput', false), ', '));
end
fclose(fid);
end
