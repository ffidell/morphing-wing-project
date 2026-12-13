function rd = run_tail_search(test)
% RUN_TAIL_SEARCH  Phase 3p: a new internal mechanism that reproduces the required tail motion (KIN_v01's), with no
% cruise lock. Settings: pp_settings.m. Results: results\prun_###_<skin>_<lock>\ (test: results\prun_test_...).
%   run_tail_search          full search (genetic algorithm, then polish of the best different designs)
%   run_tail_search('test')  a 1-2 minute check of the whole chain
% Phase 3's own layout (same links, same connections, same variables as every Phase 3 run): O, yO_frac and L_OP stay
% KIN_v01's; the search changes D on link 4 (L_PD, ang_PD_deg), the crank (L_OB, ang_BOP_deg), the rail height H_A
% and L_AB; C = centre of the circle through D's required path (-> xC, OC), L_CD closes the loop at 0 deg.
% Steps: KIN_v01 checked with every rule (no lock) -> genetic algorithm -> patternsearch polish -> full check -> outputs.
% top_designs.csv starts with Phase 3's 10 columns, so Phases 4, 5 and 6 can read it like any Phase 3 run.
here = fileparts(mfilename('fullpath'));
isTest = nargin >= 1 && strcmpi(test, 'test');
s = pp_settings();
[p, o, Tg, ref] = pp_build(s);
if isTest, s.ga_pop = 20;  s.ga_generations = 3;  s.ga_stall = 3;  s.n_refine = 1;  s.refine_evals = 30; end
names = s.vars;  lb = ref.lb;  ub = ref.ub;  nv = numel(names);
rd = local_folder(here, isTest, [s.skin_type '_' mw_lock_tag(p)]);
[~, runName] = fileparts(rd);
t0 = tic;
fprintf('Phase 3p %s: required tail motion of %s, +-%g mm, no lock -> results\\%s\n', datestr(now, 'yyyy-mm-dd HH:MM'), ...
    Tg.source, s.tol_mm, runName); %#ok<TNOW1,DATST>
Mref = pp_eval(ref.x, pp_exact(p), o, s, Tg, 'full');            % full calculation, no reuse
fprintf('KIN_v01 without lock: stroke %.1f mm, screw %.1f kN (flaps down %.1f kN), %s\n', Mref.stroke, Mref.peakFact/1e3, ...
    Mref.flapsDown/1e3, local_pass(Mref));
save(fullfile(rd, 'tail_setup.mat'), 'p', 'o', 's', 'Tg', 'ref');

%% ---- genetic algorithm --------------------------------------------------------------------------
rng(s.seed, 'twister');
H = zeros(0, nv + 6);  seen = containers.Map('KeyType', 'char', 'ValueType', 'double');
z0 = min(max((ref.x - lb) ./ (ub - lb), 0), 1);
gopt = optimoptions('ga', 'PopulationSize', s.ga_pop, 'MaxGenerations', s.ga_generations, 'MaxStallGenerations', s.ga_stall, ...
    'EliteCount', max(2, round(0.05*s.ga_pop)), 'InitialPopulationMatrix', z0, 'Display', 'off', 'OutputFcn', @progress);
fprintf('Genetic algorithm: population %d, up to %d generations\n', s.ga_pop, s.ga_generations);
ga(@fitness, nv, [], [], [], [], zeros(1, nv), ones(1, nv), [], gopt);
fprintf('Search done: %d designs, %d pass every rule, %.0f min\n', size(H,1), sum(H(:,nv+2)), toc(t0)/60);
local_write(fullfile(rd, 'search_all.csv'), [(1:size(H,1))', H], ['idx', names, {'objective','feasible','tail_err_mm','stroke_mm','screw_N','gap_ratio'}]);

%% ---- polish the best different designs, full check ------------------------------------------------
[~, ord] = sort(H(:, nv+1));  Z = (H(:,1:nv) - lb) ./ (ub - lb);  pick = [];
for i = ord'
    if numel(pick) >= s.n_refine, break; end
    if isempty(pick) || min(sqrt(sum((Z(pick,:) - Z(i,:)).^2, 2) / nv)) > 0.03, pick(end+1) = i; end %#ok<AGROW>
end
popt = optimoptions('patternsearch', 'MaxFunctionEvaluations', s.refine_evals, 'InitialMeshSize', 0.05, 'MeshTolerance', 1e-4, 'Display', 'off');
X = zeros(numel(pick), nv);
for k = 1:numel(pick)
    zp = patternsearch(@(zz) pp_objective(zz, lb, ub, p, o, s, Tg, s.gap_margin), Z(pick(k),:), [], [], [], [], zeros(1,nv), ones(1,nv), [], popt);
    X(k,:) = lb + min(max(zp, 0), 1) .* (ub - lb);
    fprintf('  polished %d of %d, %.0f min\n', k, numel(pick), toc(t0)/60);
end
Ms = cell(1, size(X,1));  key = zeros(size(X,1), 2);  dReuse = zeros(size(X,1), 1);
for k = 1:size(X,1)
    Mr = pp_eval(X(k,:), p, o, s, Tg, 'full');                     % with reuse (as in the search)
    Ms{k} = pp_eval(X(k,:), pp_exact(p), o, s, Tg, 'full');        % full calculation: these are the reported numbers
    dReuse(k) = abs(Ms{k}.peakFact - Mr.peakFact) / max(Ms{k}.peakFact, eps);
    sc = Ms{k}.mscore;  if isnan(sc), sc = 1e3; end
    key(k,:) = [~Ms{k}.mfeasible, sc];
end
fprintf('Reuse check: largest screw-force difference between the search values and the full calculation %.3g %%\n', 100*max(dReuse));
[~, r] = sortrows(key);  r = r(1:min(s.n_top, numel(r)));  X = X(r,:);  Ms = Ms(r);

%% ---- outputs -------------------------------------------------------------------------------------
cols = [o.names, {'O_x','O_y','C_x','C_y','L_CD','tail_err_mm','stroke_mm','screw_peak_N','screw_flaps_down_N', ...
    'actuator_force_N','pin_peak_N','gap_ratio','trans_min_deg','AB_lean_deg','bend_force_30_N','act_mount_x','slider_aft_x', ...
    'mass_kg','feasible','score'}];
rowOf = @(x, M) [M.D.x10, M.D.O, M.D.C, M.D.L_CD, M.tailErr, M.stroke, M.peakFact, M.flapsDown, s.n_mech*M.peakFact, ...
    M.peakPin, M.minGap, M.transMin, M.railAng, M.bend30, local_f(M, 'mount'), local_f(M, 'A_aft'), M.mass, M.mfeasible, M.mscore];
Tt = zeros(numel(Ms), numel(cols));  for k = 1:numel(Ms), Tt(k,:) = rowOf(X(k,:), Ms{k}); end
local_write(fullfile(rd, 'top_designs.csv'), Tt, cols);
local_write(fullfile(rd, 'reference_KIN_v01.csv'), rowOf(ref.x, Mref), cols);
P = cell(1, numel(Ms));  X10 = zeros(numel(Ms), numel(o.names));
for k = 1:numel(Ms), [P{k}, Dk] = pp_design(pp_exact(p), X(k,:), Tg, s);  X10(k,:) = Dk.x10; end
names10 = o.names;
save(fullfile(rd, 'designs.mat'), 'P', 'X', 'names', 'X10', 'names10');   % Phase 3 parameters of each top design
B = [];  try, G = mw_setup(P{1});  B = G.belt; catch, end
local_summary(fullfile(rd, 'summary.txt'), s, Tg, Mref, X, Ms, names, B, runName, toc(t0));
if ~isempty(Ms), pp_plot(pp_exact(p), Tg, ref.x, X(1,:), fullfile(rd, 'fig_new_vs_KIN_v01'), s); end
fprintf('\nTop designs (full scale, per mechanism, no lock):\n');
for k = 1:numel(Ms)
    m = Ms{k};
    fprintf('  %d: tail error %.2f mm, stroke %.1f mm, screw %.1f kN (flaps down %.1f), actuator %.1f kN, gap %.2f, %s\n', k, ...
        m.tailErr, m.stroke, m.peakFact/1e3, m.flapsDown/1e3, s.n_mech*m.peakFact/1e3, m.minGap, local_pass(m));
end
fprintf('Saved in %s (%.0f min)\n', rd, toc(t0)/60);

    function f = fitness(z)
        kz = sprintf('%.10g,', min(max(z, 0), 1));
        if isKey(seen, kz), f = seen(kz); return; end
        [f, M, x] = pp_objective(z, lb, ub, p, o, s, Tg, 1);
        seen(kz) = f;
        H(end+1,:) = [x, f, M.mfeasible, M.tailErr, M.stroke, M.peakFact, M.minGap];
    end

    function [state, options, changed] = progress(options, state, flag)
        changed = false;
        if strcmp(flag, 'iter') && mod(state.Generation, 5) == 0
            fprintf('  generation %3d: best %.3f, %d designs, %d pass, %.0f min\n', state.Generation, min(state.Score), ...
                size(H,1), sum(H(:,nv+2)), toc(t0)/60);
        end
    end
end

function v = local_f(M, f)
v = NaN;  if isstruct(M.act) && isfield(M.act, f), v = M.act.(f)(1); end
end

function t = local_pass(M)
if M.mfeasible, t = 'passes every rule'; else, t = ['fails: ' M.reason]; end
end

function rd = local_folder(here, isTest, tag)
base = fullfile(here, 'results');  if ~exist(base, 'dir'), mkdir(base); end
if isTest, rd = fullfile(base, ['prun_test_' tag]);
else
    d = dir(fullfile(base, 'prun_*'));  n = 0;
    for k = 1:numel(d), v = sscanf(d(k).name, 'prun_%d'); if ~isempty(v), n = max(n, v); end, end
    rd = fullfile(base, sprintf('prun_%03d_%s', n + 1, tag));
end
if ~exist(rd, 'dir'), mkdir(rd); end
copyfile(fullfile(here, 'pp_settings.m'), fullfile(rd, 'settings_pp_settings.txt'));
s = pp_settings();  p3 = char(java.io.File(s.phase3_dir).getCanonicalPath());
copyfile(fullfile(p3, 'mw_params.m'), fullfile(rd, 'settings_phase3_mw_params.txt'));
end

function local_write(file, M, names)
fid = fopen(file, 'w');  fprintf(fid, '%s\n', strjoin(names, ','));
fprintf(fid, [repmat('%.6g,', 1, size(M,2)-1) '%.6g\n'], M');  fclose(fid);
end

function local_summary(file, s, Tg, Mref, X, Ms, names, B, runName, tsec)
fid = fopen(file, 'w');  w = @(varargin) fprintf(fid, [varargin{1} '\r\n'], varargin{2:end});
w('Phase 3p %s  (%s, %.0f min)', runName, datestr(now, 'yyyy-mm-dd HH:MM'), tsec/60); %#ok<TNOW1,DATST>
w('Required tail motion: %s, E and T within %g mm every %g deg from -2 to +30. No cruise lock.', Tg.source, s.tol_mm, s.check_step_deg);
w('Span %g mm, %d mechanisms (%.1f mm each); actuator force = %d x screw force (one central actuator, cross bar).', ...
    s.span_mm, s.n_mech, s.span_mm/s.n_mech, s.n_mech);
if ~isempty(B)
    in = 2:numel(B.d)-1;  b = s.span_mm / s.n_mech / 1000;
    w('Belt (same for every design, set by the tail motion): carbon %.0f / %.0f mm, rubber %.0f mm, rubber peak %.1f %%,', ...
        B.Cu, B.Cl, B.L0_rubber, 100*B.peak_strain);
    w('  carbon peak strain %.3f %%, tension %.0f-%.0f N/m (room temperature).', 100*B.carbon_strain_peak, min(B.T_RT(in))/b, max(B.T_RT(in))/b);
end
w('');
w('KIN_v01 without lock: stroke %.1f mm, screw %.1f kN (flaps down %.1f), %s', Mref.stroke, Mref.peakFact/1e3, Mref.flapsDown/1e3, local_pass(Mref));
for k = 1:numel(Ms)
    m = Ms{k};
    w('Design %d: tail error %.2f mm, stroke %.1f mm, screw %.1f kN (flaps down %.1f, actuator %.1f), pin %.1f kN, gap %.2f, bend force at 30 %.0f N, %s', ...
        k, m.tailErr, m.stroke, m.peakFact/1e3, m.flapsDown/1e3, s.n_mech*m.peakFact/1e3, m.peakPin/1e3, m.minGap, m.bend30, local_pass(m));
    w('   O (%.1f, %.1f), C (%.1f, %.1f), L_CD %.1f; Phase 3 variables: %s', m.D.O, m.D.C, m.D.L_CD, strjoin(arrayfun(@(j) ...
        sprintf('%s %.4g', Tg.names10{j}, m.D.x10(j)), 1:numel(Tg.names10), 'UniformOutput', false), ', '));
end
w('Cruise lock: not used (every case, cruise included, is carried by the screw).');
fclose(fid);
end
