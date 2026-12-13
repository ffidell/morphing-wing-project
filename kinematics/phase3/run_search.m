function run_search(i1, i2)
% RUN_SEARCH  Broad search. Saves every design it tries, for run_refine and run_report.
% The method is set by o.search_solver in mw_opt_settings.m:
%   'ga'      genetic algorithm (Global Optimization Toolbox, added 24 Nov 2026): a population of
%             o.ga_pop designs that improves over up to o.ga_generations generations. About 14 min.
%   'random'  the original method: o.N random designs (about 6 min). Needed to reproduce run_002.
% Run with no arguments to do the whole search:  run_search
% random only: run_search(i1, i2) tries designs i1..i2 of the o.N random designs, so a long search can be
% split. A full search always starts a new run folder if the newest one already has search results; a part
% search adds its part to the newest run folder unless that same part is already there.
% Results: search_part_<i1>.csv in a results/run_### folder.
o = mw_opt_settings();  p = mw_params();
if ~(isfield(o, 'spar_in_search') && o.spar_in_search)
    o.use_spar_rule = false;   % the search records where the fixed points are; run_refine applies the rear spar rule
end                            % (o.spar_in_search = true, 2 Dec 2026: the search applies it too)
solver = mw_solver(o.search_solver, 'search');
nv = numel(o.lb);
if exist('rng', 'file') || exist('rng', 'builtin'), rng(o.seed, 'twister'); else, rand('twister', o.seed); end %#ok<RAND>
header = ['idx,' strjoin(o.names, ',') ',feasible,viol,v_asm,v_fwd,v_aft,v_fit,v_shape,v_trans,shapeDev_mm,railAngle_deg,' ...
    'transAngleMin_deg,peakFact_N,peakPin_N,peakFactTyp_N,uneven,stroke_mm,minGapRatio,front_chord,back_chord,mass_kg,' ...
    'defl_deg,freeplay_deg,peakRailNormal_N,peakLock_N,score\n'];
t0 = tic;

if strcmp(solver, 'random')
    %% ---- Random search (original method) ----
    if nargin < 1, i1 = 1;  i2 = o.N; end
    i2 = min(i2, o.N);
    X = repmat(o.lb, o.N, 1) + rand(o.N, nv) .* repmat(o.ub - o.lb, o.N, 1);
    if nargin < 1, marker = 'search_part_*.csv'; else, marker = sprintf('search_part_%06d.csv', i1); end
    marker = {marker, 'top_designs.csv', 'phase3_comparison.csv'};   % never add a search under older refine/report results
    rd = mw_run_folder(sprintf('run_search random, designs %d-%d', i1, i2), marker);
    fid = fopen(fullfile(rd, sprintf('search_part_%06d.csv', i1)), 'w');
    fprintf(fid, header);
    nf = 0;
    for i = i1:i2
        M = mw_evaluate(mw_apply_design(p, X(i,:)), o, 'fast');
        nf = nf + M.feasible;
        write_row(fid, i, X(i,:), M);
    end
    fclose(fid);
    fprintf('Designs %d-%d: %d pass every rule (%.1f%%), %.0f s\n', i1, i2, nf, 100*nf/(i2-i1+1), toc(t0));
    return
end

%% ---- Genetic algorithm ----
if nargin > 0, warning('mw:args', 'run_search(i1, i2) only splits the random search; the ga search always runs whole.'); end
rd = mw_run_folder(sprintf('run_search ga, population %d, up to %d generations', o.ga_pop, o.ga_generations), ...
    {'search_part_*.csv', 'top_designs.csv', 'phase3_comparison.csv'});
fid = fopen(fullfile(rd, 'search_part_000001.csv'), 'w');
fprintf(fid, header);
cnt = 0;  nf = 0;  seen = containers.Map('KeyType', 'char', 'ValueType', 'double');
z0 = (o.x0 - o.lb) ./ (o.ub - o.lb);                % the baseline is one of the starting designs
if isfield(o, 'ga_seed_file') && ~isempty(o.ga_seed_file)   % + known good designs (2 Dec 2026)
    sf = fullfile(fileparts(mfilename('fullpath')), o.ga_seed_file);
    fs = fopen(sf, 'r');  hd = strsplit(fgetl(fs), ',');  C = textscan(fs, [repmat('%f', 1, nv) '%*[^\n]'], 'Delimiter', ',');  fclose(fs);
    assert(isequal(hd(1:nv), o.names), 'The columns of %s do not match mw_opt_settings.', o.ga_seed_file);
    Xs = cell2mat(C);  Zs = min(max((Xs - o.lb) ./ (o.ub - o.lb), 0), 1);
    z0 = [z0; Zs(1:min(size(Zs,1), o.ga_pop - 1), :)];
    fprintf('Starting from the baseline and %d designs in %s\n', size(z0,1) - 1, o.ga_seed_file);
end
gopt = optimoptions('ga', 'PopulationSize', o.ga_pop, 'MaxGenerations', o.ga_generations, ...
    'MaxStallGenerations', o.ga_stall, 'EliteCount', o.ga_elite, 'CrossoverFraction', o.ga_crossover, ...
    'InitialPopulationMatrix', z0, 'Display', 'off', 'OutputFcn', @progress);
fprintf('Genetic algorithm: population %d, up to %d generations (stops early after %d without improvement)\n', ...
    o.ga_pop, o.ga_generations, o.ga_stall);
[zb, fb, flag] = ga(@fitness, nv, [], [], [], [], zeros(1, nv), ones(1, nv), [], gopt);
fclose(fid);
[~, Mb, xb] = mw_objective(zb, p, o, 1);
fprintf('Done in %.0f s: %d designs tried, %d pass every rule (%.1f%%), stop reason %d\n', toc(t0), cnt, nf, 100*nf/max(cnt,1), flag);
fprintf('Best design: objective %.3f, screw %.1f kN, pin %.1f kN, gap ratio %.2f, %s\n', fb, Mb.peakFact/1e3, ...
    Mb.peakPin/1e3, Mb.minGap, passtxt(Mb));
fprintf('  %s\n', strjoin(arrayfun(@(k) sprintf('%s %.4g', o.names{k}, xb(k)), 1:nv, 'UniformOutput', false), ', '));

    function f = fitness(z)
        % same value as the polish (mw_objective), with the rules themselves (no spare gap) as the target
        key = sprintf('%.10g,', min(max(z, 0), 1));
        if isKey(seen, key), f = seen(key); return; end    % elites and repeated children: no re-evaluation
        [f, M, x] = mw_objective(z, p, o, 1);
        seen(key) = f;  cnt = cnt + 1;  nf = nf + M.feasible;
        write_row(fid, cnt, x, M);
    end

    function [state, options, changed] = progress(options, state, flag)
        changed = false;
        if strcmp(flag, 'iter') && mod(state.Generation, 10) == 0
            fprintf('  generation %3d: best %.3f, %d designs tried, %d pass, %.0f s\n', state.Generation, ...
                min(state.Score), cnt, nf, toc(t0));
        end
    end
end

function write_row(fid, i, x, M)
fprintf(fid, ['%d,' repmat('%.5g,', 1, numel(x)) '%d,' repmat('%.5g,', 1, 23) '%.5g\n'], i, x, M.feasible, ...
    M.viol, M.v_asm, M.v_fwd, M.v_aft, M.v_fit, M.v_shape, M.v_trans, M.shapeDev, M.railAng, M.transMin, M.peakFact, M.peakPin, M.peakFactTyp, M.uneven, ...
    M.stroke, M.minGap, M.front, M.back, M.mass, M.defl, M.freeplay, M.peakRailN, M.peakLock, M.score);
end

function s = passtxt(M)
if M.feasible, s = 'passes every rule'; else, s = ['fails: ' M.reason]; end
end
