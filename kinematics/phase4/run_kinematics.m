function run_kinematics(designs, sourceRun)
% RUN_KINEMATICS  Phase 4: kinematics of the top Phase 3 designs, by the hand-sheet method.
% For the original linkage and each top design:
%   1. writes the two loop-closure equations F1, F2 with the design's numbers
%   2. solves them by Newton's method over the flap range (independently of Phase 3's closed-form mw_pose)
%   3. differentiates them: first and second derivatives of every link angle with respect to the screw
%      position (accelerations stay a function of screw speed and acceleration)
%   4. finds the first dead point beyond the working range
%   5. checks itself: loop residuals, agreement with Phase 3, rates against finite differences, and an energy
%      balance with Phase 3's force solution (screw force x screw travel = work of the air load)
% Settings: kin_settings.m. Results: phase4\results\from_<Phase 3 run>\ (see README.md).
% run_kinematics                      the first k.n_designs top designs of the newest Phase 3 run (k.source_run)
% run_kinematics(designs)             only these rows of top_designs.csv, e.g. [1 3 4] (they keep their numbers)
% run_kinematics(designs, 'run_005')  ... from that Phase 3 run (used by Phase 3's run_all)
% run_kinematics(designs, 'mrun_001') ... from a Phase 3m run (physical model, 1 Dec 2026): reads phase3m\results\mrun_001,
%                                     works at MODEL size, and the first sheet is that run's starting design
% run_kinematics(designs, 'prun_002') ... from a Phase 3p run (tail-path search, 2 Dec 2026): reads phase3p\results,
%                                     full size, that run's settings (belt, no lock), first sheet = KIN_v01
k = kin_settings();
here = fileparts(mfilename('fullpath'));
p3 = char(java.io.File(k.phase3_dir).getCanonicalPath());
addpath(p3);
if nargin >= 2 && ~isempty(sourceRun), k.source_run = sourceRun; end
isModel = strncmpi(k.source_run, 'mrun_', 5);  isPath = strncmpi(k.source_run, 'prun_', 5);
if isPath                                    % Phase 3p: that run's inputs, reuse switched off, KIN_v01 as reference
    rd = mw_run_path(fullfile(char(java.io.File(k.phase3p_dir).getCanonicalPath()), 'results'), k.source_run);
    L = load(fullfile(rd, 'tail_setup.mat'));  p = L.p;  o = L.o;
    p.skin.belt_cache = [];  p.aero.cache = false;  o.x0 = L.Tg.x10;
elseif isModel                                   % Phase 3m: the model inputs saved with that run
    rd = mw_run_path(fullfile(char(java.io.File(k.phase3m_dir).getCanonicalPath()), 'results'), k.source_run);
    if ~isfile(fullfile(rd, 'model_setup.mat')), error('No Phase 3m run %s (looked in %s).', k.source_run, rd); end
    L = load(fullfile(rd, 'model_setup.mat'));  p = L.p;  o = L.o;
else
    p = mw_params();  o = mw_opt_settings();
    if isempty(k.source_run), rd = mw_find_result('top_designs.csv');
    else, rd = mw_run_path(fullfile(p3, 'results'), k.source_run); end   % 'run_009' finds run_009_rubber_slot
end
[~, runName] = fileparts(rd);
[T, tn] = mw_readcsv(fullfile(rd, 'top_designs.csv'));
nv = numel(o.names);
if nargin < 1 || isempty(designs), designs = 1:min(k.n_designs, size(T, 1)); end
designs = designs(:)';  designs = designs(designs >= 1 & designs <= size(T, 1));
X = T(designs, 1:nv);
assert(isequal(tn(1:nv), o.names), 'top_designs.csv columns do not match mw_opt_settings.');
labels = arrayfun(@(i) sprintf('Design %d', i), designs, 'UniformOutput', false);
if k.include_original
    X = [o.x0; X];
    if isModel, labels = [{'Starting design'}, labels];
    elseif isPath, labels = [{'KIN_v01'}, labels];
    else, labels = [{'Original linkage'}, labels]; end
end
if isempty(k.delta_range_deg), dr = [p.sweep.delta_min_deg, p.sweep.delta_max_deg]; else, dr = k.delta_range_deg; end
deltas = unique([dr(1):k.delta_step_deg:dr(2), dr(2), 0, k.sheet_delta_deg, k.table_deltas_deg]);
deltas = deltas(deltas >= dr(1) & deltas <= dr(2));
od = fullfile(here, 'results', ['from_' runName]);
if ~exist(od, 'dir'), mkdir(od); end
fprintf('Phase 4 kinematics: %d designs from %s, flap %+g to %+g deg -> %s\n', size(X,1), runName, dr(1), dr(2), od);

lc = p.cases(p.primary_case);
Ks = cell(1, size(X,1));  Sm = {};
for i = 1:size(X, 1)
    pk = mw_apply_design(p, X(i,:));  G = mw_setup(pk);
    K = kin_solve(G, deltas, k);
    if ~all(K.ok), warning('%s: no pose beyond %+g deg.', labels{i}, max(K.delta(K.ok))); end
    DP = kin_deadpoint(G, K, k);

    % ---- checks ----
    ok = K.ok;  c.res = max(max(abs(K.res(ok,:)))) / G.ell^2;
    dth = 0;  dxa = 0;  ew = 0;
    for j = find(ok)
        S = mw_pose(G, K.delta(j));
        if ~S.ok, dth = Inf; continue; end
        dth = max(dth, abs(angle(exp(1i*(S.theta - K.theta(j))))) * 180/pi);
        dxa = max(dxa, abs(S.xA - K.xA(j)));
        W = mw_aero(G, pk, lc, S);  Rst = mw_statics(G, S, W.F4, W.M4);
        P1 = (G.Rt * kin_rates(G, K.theta(j), K.xA(j), K.phi(j)).P1')';
        vw = Rst.Fact + dot(W.F4, P1) + W.M4 * K.ph1(j);
        ew = max(ew, abs(vw) / max(abs(Rst.Fact), eps));
    end
    c.dth = dth;  c.dxa = dxa;  c.energy = ew;
    in = find(ok);  in = in(2:end-1);
    gx = gradient(K.xA(ok));  g1 = gradient(K.theta(ok)) ./ gx;  g2 = gradient(K.th1(ok)) ./ gx;
    kk = 2:numel(gx)-1;  t1 = K.th1(ok);  t2 = K.th2(ok);
    c.fd1 = max(abs(g1(kk) - t1(kk))) / max(abs(t1));
    c.fd2 = max(abs(g2(kk) - t2(kk))) / max(abs(t2));
    if isempty(in), c.fd1 = NaN; c.fd2 = NaN; end

    % ---- outputs ----
    base = fullfile(od, sprintf('kinematics_%s', lower(strrep(labels{i}, ' ', '_'))));
    local_csv([base '.csv'], K);
    Q = kin_equations(G);
    local_tex([base '.tex'], labels{i}, Q, K, DP, k.table_deltas_deg, G, k.dead_max_deg);
    Ss = mw_pose(G, k.sheet_delta_deg);  Kp = mw_skin(G, Ss);
    ol = (G.Rt' * (Kp.poly - G.O)')';  keep = ol(:,1) > min(K.A(:,1)) - 150 * G.c / 3800;  ol(~keep,:) = NaN;
    info.label = labels{i};
    if i == 1 && k.include_original && isModel, src = sprintf('%s starting design (%s), model size', runName, L.F.source);
    elseif i == 1 && k.include_original && isPath, src = 'KIN_v01 (Phase 3 run_004 design 1), no lock';
    elseif i == 1 && k.include_original, src = 'the Phase 3 baseline (hand sheet x 5.7)';
    elseif isPath, src = sprintf('%s (Phase 3p, same tail motion as KIN_v01), top design %d', runName, designs(i - k.include_original));
    elseif isModel, src = sprintf('%s (Phase 3m, model size), top design %d', runName, designs(i - k.include_original));
    else, src = sprintf('%s, top design %d', runName, designs(i - k.include_original)); end
    info.subtitle = sprintf(['Source: %s  |  L_OB %.1f, angle BOP %.1f deg, H_A %.1f, L_OP %.1f, L_PD %.1f, angle PD %.1f deg, ' ...
        'xC %.1f, OC %.1f, L_AB %.1f, L_CD %.1f mm  |  mechanism frame: origin O, x0 along the slider rail'], src, X(i,1:9), G.LCD);
    info.sheet_delta = k.sheet_delta_deg;  info.outline = ol;  info.eq = Q;  info.table_deltas = k.table_deltas_deg;
    if isnan(DP.delta), dpTxt = sprintf('none up to %+g deg (the search limit)', k.dead_max_deg);
    else, dpTxt = sprintf('%s at %+.2f deg (margin %.2f deg)', DP.type, DP.delta, DP.margin); end
    info.footer = sprintf(['Checks: loop residual %.1e (relative)  |  agreement with Phase 3 mw_pose: theta %.1e deg, x_A %.1e mm  |  ' ...
        'rates vs finite differences %.1e  |  energy balance with the Phase 3 force solve (case %d): %.1e\n' ...
        'First dead point beyond %+g deg: %s.  Stroke %+.2f to %+.2f mm, flap rate %.3f to %.3f deg/mm.'], ...
        c.res, c.dth, c.dxa, max(c.fd1, c.fd2), p.primary_case, c.energy, dr(2), dpTxt, ...
        min(K.stroke), max(K.stroke), min(K.ddelta), max(K.ddelta));
    if i == 1 && k.include_original, Kref = []; else, Kref = Ks{1}; end
    kin_sheet(G, K, Kref, info, base);
    Ks{i} = K;
    Sm(end+1,:) = {labels{i}, max(K.stroke) - min(K.stroke), (max(K.theta) - min(K.theta))*180/pi, ...
        (max(K.beta) - min(K.beta))*180/pi, (max(K.gamma) - min(K.gamma))*180/pi, min(K.ddelta), max(K.ddelta), ...
        min(min(K.muB, 180 - K.muB)), min(min(K.muD, 180 - K.muD)), max(K.lean), DP.delta, DP.type, DP.margin, c.res, c.dth, c.dxa, c.fd1, c.energy}; %#ok<AGROW>
    fprintf('  %-17s stroke %6.2f mm, theta %6.2f deg, flap rate %.3f-%.3f deg/mm, dead point %+7.2f deg (%s) | checks: res %.0e, vs Phase 3 %.0e deg / %.0e mm, energy %.0e\n', ...
        labels{i}, Sm{end,2}, Sm{end,3}, Sm{end,6}, Sm{end,7}, DP.delta, DP.type, c.res, c.dth, c.dxa, c.energy);
end
local_summary(fullfile(od, 'kinematics_summary'), Sm, dr);
kin_compare(Ks, labels, fullfile(od, 'kinematics_comparison'), k.include_original);
fprintf('Saved sheets (PDF, PNG), CSV, LaTeX and the comparison in %s\n', od);
end

%% ---------------------------------------------------------------------------------------------
function local_csv(file, K)
r = 180/pi;
H = {'delta_deg','theta_deg','phi_deg','beta_deg','gamma_deg','xA_mm','stroke_mm','ddelta_dxA_deg_per_mm', ...
     'dtheta_dxA_deg_per_mm','dphi_dxA_deg_per_mm','dbeta_dxA_deg_per_mm','dgamma_dxA_deg_per_mm', ...
     'd2theta_dxA2_deg_per_mm2','d2phi_dxA2_deg_per_mm2','d2beta_dxA2_deg_per_mm2','d2gamma_dxA2_deg_per_mm2', ...
     'muB_deg','muD_deg','AB_lean_deg','TE_x_mm','TE_y_mm','TE_travel_per_mm', ...
     'A_x','A_y','B_x','B_y','P_x','P_y','D_x','D_y','F1_residual','F2_residual'};
M = [K.delta; K.theta*r; K.phi*r; K.beta*r; K.gamma*r; K.xA; K.stroke; K.ddelta; K.th1*r; K.ph1*r; K.be1*r; K.ga1*r; ...
     K.th2*r; K.ph2*r; K.be2*r; K.ga2*r; K.muB; K.muD; K.lean; K.TE'; K.TEspeed; K.A'; K.B'; K.P'; K.D'; K.res']';
M = M(K.ok, :);
fid = fopen(file, 'w');  fprintf(fid, '%s\n', strjoin(H, ','));
fprintf(fid, [repmat('%.8g,', 1, numel(H)-1) '%.8g\n'], M');  fclose(fid);
end

function local_tex(file, label, Q, K, DP, td, G, dmax)
r = 180/pi;
fid = fopen(file, 'w');
fprintf(fid, '%% %s: kinematics (Phase 4). Needs \\usepackage{amsmath,booktabs}.\n', label);
fprintf(fid, '\\subsection*{%s}\n', label);
fprintf(fid, 'Mechanism frame: origin $O$, $\\vec{x}_0$ along the slider rail. Lengths in mm, $\\delta = -\\varphi$ (flap down positive), $L_{CD} = %.2f$~mm.\n', G.LCD);
fprintf(fid, '%s\n', Q.tex{:});
fprintf(fid, '\\begin{table}[h]\\centering\\small\n\\begin{tabular}{rrrrrrrrr}\\toprule\n');
fprintf(fid, '$\\delta$ ($^\\circ$) & $\\theta$ ($^\\circ$) & $\\beta$ ($^\\circ$) & $\\gamma$ ($^\\circ$) & $x_A-x_{A0}$ (mm) & $d\\delta/dx_A$ ($^\\circ$/mm) & $\\theta''$ ($^\\circ$/mm) & $\\mu_B$ ($^\\circ$) & $\\mu_D$ ($^\\circ$) \\\\\\midrule\n');
for d = td
    [e, j] = min(abs(K.delta - d));
    if e > 1e-9 || ~K.ok(j), continue; end
    v = [K.delta(j), K.theta(j)*r, K.beta(j)*r, K.gamma(j)*r, K.stroke(j), K.ddelta(j), K.th1(j)*r, K.muB(j), K.muD(j)];
    v(abs(v) < 5e-10) = 0;
    fprintf(fid, '%+.0f & %.2f & %.2f & %.2f & %.2f & %.4f & %.4f & %.1f & %.1f \\\\\n', v);
end
fprintf(fid, '\\bottomrule\\end{tabular}\n\\caption{%s: kinematics at selected flap angles.}\n\\end{table}\n', label);
if isnan(DP.delta), fprintf(fid, 'No dead point beyond the working range up to $\\delta = %g^\\circ$.\n', dmax);
else, fprintf(fid, 'First dead point beyond the working range: %s at $\\delta = %.2f^\\circ$.\n', DP.type, DP.delta); end
fclose(fid);
end

function local_summary(base, Sm, dr)
H = {'design','stroke_range_mm','theta_range_deg','beta_range_deg','gamma_range_deg','flap_rate_min_deg_per_mm', ...
     'flap_rate_max_deg_per_mm','muB_worst_deg','muD_worst_deg','AB_lean_max_deg','dead_point_deg','dead_point_type', ...
     'dead_point_margin_deg','loop_residual','theta_vs_phase3_deg','xA_vs_phase3_mm','rates_vs_finite_diff','energy_balance_error'};
fid = fopen([base '.csv'], 'w');  fprintf(fid, '%s\n', strjoin(H, ','));
for i = 1:size(Sm, 1)
    fprintf(fid, '%s,%.3f,%.3f,%.3f,%.3f,%.4f,%.4f,%.2f,%.2f,%.2f,%.2f,%s,%.2f,%.1e,%.1e,%.1e,%.1e,%.1e\n', Sm{i,:});
end
fclose(fid);
fid = fopen([base '.tex'], 'w');
fprintf(fid, '%% Phase 4 summary. Needs \\usepackage{booktabs}.\n\\begin{table}[h]\\centering\\small\n\\begin{tabular}{lrrrrrrr}\\toprule\n');
fprintf(fid, 'Design & Stroke (mm) & $\\Delta\\theta$ ($^\\circ$) & $d\\delta/dx_A$ ($^\\circ$/mm) & worst $\\mu_B$ & worst $\\mu_D$ & max AB lean & Dead point ($^\\circ$) \\\\\\midrule\n');
for i = 1:size(Sm, 1)
    fprintf(fid, '%s & %.2f & %.2f & %.3f--%.3f & %.1f & %.1f & %.1f & %.1f \\\\\n', Sm{i,1}, Sm{i,2}, Sm{i,3}, Sm{i,6}, Sm{i,7}, ...
        Sm{i,8}, Sm{i,9}, Sm{i,10}, Sm{i,11});
end
fprintf(fid, '\\bottomrule\\end{tabular}\n\\caption{Kinematics of the original linkage and the top designs, flap %+g to %+g$^\\circ$.}\n\\end{table}\n', dr);
fclose(fid);
end
