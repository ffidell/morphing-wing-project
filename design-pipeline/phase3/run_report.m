% RUN_REPORT  Compares the baseline with the top designs using the full model.
% Results: phase3_comparison.csv, force_curves.csv and figures (fig_*.png) in a results/run_### folder.
% Uses the newest top_designs.csv and the newest search results.
o = mw_opt_settings();  p = mw_params();
topDir = mw_find_result('top_designs.csv');  [~, topName] = fileparts(topDir);
rd = mw_run_folder(sprintf('run_report (top designs from %s)', topName), 'phase3_comparison.csv');
fprintf('Using the top designs in results\\%s\n', topName);
[R, rn] = mw_readcsv(fullfile(topDir, 'top_designs.csv'));
nv = numel(o.lb);  nt = size(R, 1);
X = [o.x0; R(:, 1:nv)];
labels = [{'Baseline'}, arrayfun(@(k) sprintf('Design %d', k), 1:nt, 'UniformOutput', false)];
col = [0.35 0.35 0.35; 0.165 0.471 0.839; 0.922 0.408 0.204; 0.106 0.686 0.478; 0.929 0.631 0.000; 0.384 0.314 0.839];

fid = fopen(fullfile(rd, 'phase3_comparison.csv'), 'w');
fprintf(fid, 'design,%s,passes_rules,peakFact_kN,peakFact_case,peakPin_kN,peakPin_name,peakFactTypical_kN,uneven,stroke_mm,minGapRatio,front_chord,shapeDev_mm,railAngle_deg,transAngleMin_deg,peakRailNormal_kN,peakLock_kN,mass_kg,defl_deg,freeplay_deg,peakFact_kN_loadsx%.2f,peakPin_kN_loadsx%.2f\n', strjoin(o.names, ','), o.load_factor_check, o.load_factor_check);
fprintf('Lock: %s. Act. = screw force with guide friction (mu %.2f). AB lean limit %.0f deg.\n', p.lock.type, p.screw.mu_guide, o.max_rail_angle_deg);
fprintf('%-10s %6s %8s %8s %8s %8s %7s %6s %7s %8s %8s %8s %8s %8s %8s %9s\n', 'Design', 'Rules', 'Act. kN', 'Pin kN', 'Typ. kN', 'Rail kN', 'Stroke', 'Gap', 'Front', 'Path mm', 'Rail deg', 'Trans deg', 'Lock kN', 'Mass kg', 'Defl deg', sprintf('Act x%.1f', o.load_factor_check));
Ms = cell(1, nt+1);
for i = 1:nt+1
    pi_ = mw_apply_design(p, X(i,:));
    M = mw_evaluate(pi_, o, 'full');
    p13 = pi_;
    for k = 1:numel(p13.cases), p13.cases(k).q_Pa = p13.cases(k).q_Pa * o.load_factor_check; end
    M13 = mw_evaluate(p13, o, 'full');
    Ms{i} = M;
    if M.feasible, st = 'pass'; else, st = 'FAIL'; end
    fprintf('%-10s %6s %8.1f %8.1f %8.1f %8.1f %7.1f %6.2f %6.1f%% %8.1f %8.1f %8.1f %8.1f %8.1f %8.2f %9.1f\n', labels{i}, st, M.peakFact/1000, M.peakPin/1000, ...
        M.peakFactTyp/1000, M.peakRailN/1000, M.stroke, M.minGap, 100*M.front, M.shapeDev, M.railAng, M.transMin, M.peakLock/1000, M.mass, M.defl, M13.peakFact/1000);
    fprintf(fid, ['%s,' repmat('%.5g,', 1, nv) '%d,%.4g,%d,%.4g,%s,%.4g,%.4g,%.4g,%.4g,%.4g,%.4g,%.4g,%.4g,%.4g,%.4g,%.4g,%.4g,%.4g,%.4g,%.4g\n'], labels{i}, X(i,:), ...
        M.feasible, M.peakFact/1000, M.peakFactCase, M.peakPin/1000, M.peakPinName, M.peakFactTyp/1000, M.uneven, M.stroke, M.minGap, M.front, ...
        M.shapeDev, M.railAng, M.transMin, M.peakRailN/1000, M.peakLock/1000, M.mass, M.defl, M.freeplay, M13.peakFact/1000, M13.peakPin/1000);
end
fclose(fid);
if ~Ms{1}.feasible, fprintf('Baseline fails because: %s\n', Ms{1}.reason); end
fprintf('Path mm = largest distance of the tail front face from the reference path (limit %.0f mm).\n', o.shape_tol_frac * 1000 * p.station.chord_m * (p.layout.x_flex_end - p.layout.x_flex_start));

% best design: values, sizing and self-check
M = Ms{2};  pb = mw_apply_design(p, X(2,:));  Gb = mw_setup(pb);
fprintf('\nDesign 1 values:\n');
for k = 1:nv, fprintf('  %-12s %9.2f   (baseline %g)\n', o.names{k}, X(2,k), o.x0(k)); end
fprintf('  %-12s %9.2f   (set automatically)\n', 'L_CD', Gb.LCD);
fprintf('\nDesign 1 minimum sections at limit load (%s, safety factor %.2f):\n', p.mat.name, p.mat.safety_factor);
mn = {'AB (link 2)','CD (link 5)','OB arm','OP arm','PD arm','PT arm','PE arm'};
fprintf('  %-12s %8s %10s %10s %10s\n', 'Member', 'L (mm)', 'A req mm2', 'Z req mm3', 'I req mm4');
for k = 1:7, fprintf('  %-12s %8.0f %10.0f %10.0f %10.0f\n', mn{k}, M.L(k), M.A_req(k), M.Z_req(k), M.I_req(k)); end
fprintf('  Link mass estimate %.1f kg per mechanism. Elastic tail rotation %.2f deg. Free play %.2f deg per %.2f mm pin clearance. Largest skin strain %.0f%%.\n', ...
    M.mass, M.defl, M.freeplay, p.pin.clearance_mm, 100*M.skinStrainMax);
for i = 2:nt+1
    fprintf('\n%s', labels{i});
    mw_selfcheck(mw_setup(mw_apply_design(p, X(i,:))), mw_apply_design(p, X(i,:)), linspace(p.sweep.delta_min_deg, p.sweep.delta_max_deg, 9));
end

% force curves file
fid = fopen(fullfile(rd, 'force_curves.csv'), 'w');
fprintf(fid, 'design,case,delta_deg,screw_N,lock_N,pinA_N,pinB_N,pinO_N,pinP_N,pinD_N,pinC_N\n');
for i = 1:nt+1
    for k = 1:numel(Ms{i}.curves)
        c = Ms{i}.curves{k};
        if isempty(c), continue; end
        for j = 1:numel(c.delta)
            fprintf(fid, '%s,%s,%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\n', labels{i}, strrep(c.name, ',', ''), c.delta(j), c.Fact(j), c.lock(j), c.pin(j,:));
        end
    end
end
fclose(fid);

%% Figure: trade-off from the broad search
srcFile = fullfile(topDir, 'search_source.txt');   % the search these top designs came from
if exist(srcFile, 'file'), sd = fullfile(fileparts(topDir), strtrim(fileread(srcFile))); else, sd = ''; end
[T, tn] = mw_search_table(sd);
cF = strcmp(tn, 'peakFact_N');  cP = strcmp(tn, 'peakPin_N');  cG = strcmp(tn, 'minGapRatio');  feas = T(:, strcmp(tn, 'feasible')) == 1;
f1 = figure('Name', 'Trade-off', 'Color', 'w');  try, theme(f1, 'light'); catch, end
hold on
plot(T(feas, cF)/1000, T(feas, cP)/1000, '.', 'Color', [0.70 0.72 0.75], 'MarkerSize', 8);
for i = 2:nt+1
    plot(Ms{i}.peakFact/1000, Ms{i}.peakPin/1000, 'o', 'MarkerSize', 9, 'MarkerFaceColor', col(i,:), 'MarkerEdgeColor', 'w');
end
plot(Ms{1}.peakFact/1000, Ms{1}.peakPin/1000, 'x', 'MarkerSize', 11, 'LineWidth', 2, 'Color', col(1,:));
xl = [0, 1.15*max([Ms{1}.peakFact/1000, 300])];  xlim([0 300]);  ylim([0 450]);
grid on;  box off;  set(gca, 'Color', 'w', 'XColor', 'k', 'YColor', 'k');
xlabel('Peak screw force, limit cases (kN)');  ylabel('Peak pin force, limit cases (kN)');
title(sprintf('Designs that pass every rule (%d of %d tried)', sum(feas), size(T,1)), 'Color', 'k');
lg = legend([{'Search designs that pass'}, labels(2:end), {'Baseline (does not fit)'}], 'Location', 'northwest');  set(lg, 'TextColor', 'k', 'Color', 'w');
print(f1, fullfile(rd, 'fig_tradeoff.png'), '-dpng', '-r130');

%% Figure: actuator force against flap angle
f2 = figure('Name', 'Actuator force', 'Color', 'w');  try, theme(f2, 'light'); catch, end
hold on;  lg = {};
for i = 1:min(nt+1, 4)
    c = Ms{i}.curves{1};
    plot(c.delta, c.Fact/1000, '-', 'Color', col(i,:), 'LineWidth', 2);  lg{end+1} = [labels{i} ', flaps-down limit']; %#ok<SAGROW>
end
for i = 1:min(nt+1, 4)
    c = Ms{i}.curves{2};
    plot(c.delta, c.Fact/1000, 's', 'Color', col(i,:), 'MarkerFaceColor', col(i,:), 'MarkerSize', 8);  lg{end+1} = [labels{i} ', cruise limit (0 if the lock holds it)']; %#ok<SAGROW>
end
grid on;  box off;  set(gca, 'Color', 'w', 'XColor', 'k', 'YColor', 'k');
xlabel('Flap deflection (deg)');  ylabel('Screw force incl. guide friction (kN)');
title(sprintf('Actuator force per mechanism (%.2g m of span)', p.station.span_per_mech_m), 'Color', 'k');
h = legend(lg, 'Location', 'eastoutside');  set(h, 'TextColor', 'k', 'Color', 'w');
print(f2, fullfile(rd, 'fig_actuator_force.png'), '-dpng', '-r130');

%% Figures: geometry of the baseline and of the best design
f3 = mw_draw_geometry(mw_setup(mw_apply_design(p, X(1,:))), p, p.out.plot_deltas, 'Baseline');
print(f3, fullfile(rd, 'fig_geometry_baseline.png'), '-dpng', '-r130');
for i = 2:nt+1   % one geometry figure per top design
    pi_ = mw_apply_design(p, X(i,:));
    f4 = mw_draw_geometry(mw_setup(pi_), pi_, p.out.plot_deltas, labels{i});
    print(f4, fullfile(rd, sprintf('fig_geometry_design%d.png', i-1)), '-dpng', '-r130');
end
%% Figures: real hardware size (sized fit), each design at its tightest flap angle, and the best design moving
if isfield(p.fit, 'mode') && strcmp(p.fit.mode, 'sized')
    f5 = figure('Color', 'w', 'Position', [50 50 1700 1100]);  try, theme(f5, 'light'); catch, end
    nc = min(3, nt + 1);  nr = ceil((nt + 1) / nc);
    tl = tiledlayout(f5, nr, nc, 'TileSpacing', 'compact', 'Padding', 'compact');  tl.OuterPosition = [0 0 1 0.93];
    for i = 1:nt+1, nexttile(tl);  mw_draw_fit(p, o, X(i,:), labels{i}); end
    annotation(f5, 'textbox', [0 0.95 1 0.045], 'String', {'Real hardware size at each design''s tightest flap angle', 'Filled = lug or bar, dotted = lug + skin + clearance (must stay inside the profile), red = too close, number = gap ratio (1 or more passes)'}, ...
        'EdgeColor', 'none', 'HorizontalAlignment', 'center', 'FontSize', 10, 'Interpreter', 'none');
    print(f5, fullfile(rd, 'fig_hardware_fit.png'), '-dpng', '-r130');
    if nt >= 1
        f6 = figure('Color', 'w', 'Position', [50 50 1700 1100]);  try, theme(f6, 'light'); catch, end
        tl = tiledlayout(f6, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');  tl.OuterPosition = [0 0 1 0.94];  dl = [-2 10 20 30];
        for k = 1:4, nexttile(tl);  mw_draw_fit(p, o, X(2,:), labels{2}, dl(k)); end
        annotation(f6, 'textbox', [0 0.955 1 0.04], 'String', [labels{2} ' with its real hardware size through its movement'], ...
            'EdgeColor', 'none', 'HorizontalAlignment', 'center', 'FontSize', 11, 'Interpreter', 'none');
        print(f6, fullfile(rd, 'fig_hardware_design1_motion.png'), '-dpng', '-r130');
    end
end
fprintf('\nSaved phase3_comparison.csv, force_curves.csv and fig_*.png in %s\n', rd);
