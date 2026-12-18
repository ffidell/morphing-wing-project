% MAKE_XFOIL_REPORT_FIGURES  XFOIL figures for report section 2.4 (run_011 Design 1).
%   Fig A  fig_xfoil_flap_shapes.png   outer shape XFOIL is run on, at -2, 0, +15, +30 deg
%   Fig B  fig_xfoil_cp.png            Cp along the chord + pressure vectors on the +30 deg landing shape
%   Fig C  fig_xfoil_own_vs_table.png  tail loads: tables (reference shape) vs XFOIL on Design 1's own shape
% Uses the phase3 code (mw_params, mw_load_design, mw_setup, mw_pose, mw_skin, mw_xfoil_coeffs) and
% phase3\results\run_011_belt_nolock\xfoil_coefficients.csv. Needs xfoil.exe in phase3\data.
% Saves the PNGs and xfoil_cp_cases.csv next to this script. About 10 s.
here = fileparts(mfilename('fullpath'));
ph3  = fullfile(here, '..', '..', 'phase3');
addpath(ph3);
runName = 'run_011_belt_nolock';  designNo = 1;

p = mw_params();
p = mw_load_design(p, designNo);          % newest run with top_designs.csv = run_011 (run_012 is skipped)
G = mw_setup(p);  c = G.c;
xs = G.xs / c;                              % start of the flexible section (x/c)
S0 = mw_pose(G, 0);  xt = S0.T(1) / c;      % front of the solid tail at 0 deg (x/c)
cFix = [0.45 0.45 0.45];  %#ok<NASGU>
set(groot, 'defaultFigureColor', 'w');  cFlex = [0.85 0.33 0.10];  cTail = [0.00 0.45 0.74];

%% ---- Fig A: shapes ---------------------------------------------------------------
dl = [-2 0 15 30];  col = lines(numel(dl));
fA = local_fig('Position', [100 100 1000 620]);
ax1 = subplot('Position', [0.07 0.60 0.90 0.33]);  hold on;  box on
K = mw_skin(G, S0);
fill(K.poly(:,1)/c, K.poly(:,2)/c, [0.93 0.93 0.93], 'EdgeColor', 'k');
plot(K.flexUp(:,1)/c, K.flexUp(:,2)/c, '-', 'Color', cFlex, 'LineWidth', 2.5);
plot(K.flexLo(:,1)/c, K.flexLo(:,2)/c, '-', 'Color', cFlex, 'LineWidth', 2.5);
plot(K.tail(:,1)/c, K.tail(:,2)/c, '-', 'Color', cTail, 'LineWidth', 2.5);
axis equal;  xlim([-0.02 1.03]);
xline(xs, ':k');  text(xs, 0.085, sprintf(' flexible section from %.0f %% c', 100*xs), 'FontSize', 9);
title('(a) SC(2)-0414, chord 3.8 m: fixed wing (grey), flexible skin (orange), solid tail (blue)');
xlabel('x/c');  ylabel('y/c');
ax2 = subplot('Position', [0.07 0.08 0.90 0.42]);  hold on;  box on
h = gobjects(1, numel(dl));
for i = 1:numel(dl)
    S = mw_pose(G, dl(i));  K = mw_skin(G, S);
    h(i) = plot(K.poly(:,1)/c, K.poly(:,2)/c, '-', 'Color', col(i,:), 'LineWidth', 1.6);
end
axis equal;  xlim([0.6 1.02]);  ylim([-0.17 0.08]);
xline(xs, ':k');
legend(h, arrayfun(@(d) sprintf('\\delta = %+g deg', d), dl, 'UniformOutput', false), 'Location', 'southwest');
title('(b) Rear of the aerofoil: Design 1 shapes used for the XFOIL runs');
xlabel('x/c');  ylabel('y/c');
exportgraphics(fA, fullfile(here, 'fig_xfoil_flap_shapes.png'), 'Resolution', 200);

%% ---- Fig B: Cp ------------------------------------------------------------------
cases = {'landing', 0, 'Landing, \delta = 0 deg (M 0.2, \alpha = 5 deg)';
         'landing', 30, 'Landing, \delta = +30 deg (M 0.2, \alpha = 5 deg)';
         'cruise', 0, 'Cruise, \delta = 0 deg (M 0.707, C_L = 0.68)'};
wd = fullfile(tempdir, 'mw_xfoil');
R = cell(size(cases, 1), 1);  clv = nan(size(cases, 1), 1);
for i = 1:size(cases, 1)
    S = mw_pose(G, cases{i, 2});
    [C, info] = mw_xfoil_coeffs(G, p, S, cases{i, 1}, 'attached');   % attached flow = the sizing model
    if ~info.ok, error('XFOIL failed for case %d: %s', i, info.msg); end
    xy = local_read(fullfile(wd, 'w.xy'), 2);  cp = local_read(fullfile(wd, 'w.cp'), 2);
    R{i} = [xy(:, 1:2), cp(:, end)];  clv(i) = C(8);
    fprintf('%-45s cl = %.3f, tail Fn coeff = %.4f\n', strrep(cases{i, 3}, '\', ''), C(8), C(1));
end
T = table();  for i = 1:size(cases, 1)
    n = size(R{i}, 1);
    T = [T; table(repmat(cases(i,1), n, 1), repmat(cases{i,2}, n, 1), R{i}(:,1), R{i}(:,2), R{i}(:,3), ...
        'VariableNames', {'regime', 'delta_deg', 'x_c', 'y_c', 'Cp'})]; %#ok<AGROW>
end
writetable(T, fullfile(here, 'xfoil_cp_cases.csv'));

fB = local_fig('Position', [100 100 1000 900]);
subplot(2, 1, 1);  hold on;  box on
cpAll = cell2mat(cellfun(@(r) r(:,3), R, 'UniformOutput', false));
yl = [max(min(cpAll), -8) - 0.2, 1.3];
patch([xs xt xt xs], [yl(1) yl(1) yl(2) yl(2)], cFlex, 'FaceAlpha', 0.10, 'EdgeColor', 'none');
patch([xt 1.03 1.03 xt], [yl(1) yl(1) yl(2) yl(2)], cTail, 'FaceAlpha', 0.10, 'EdgeColor', 'none');
cc = [0 0 0; cFlex; cTail*0.8];  ls = {'-', '-', '--'};  hc = gobjects(1, 3);
for i = 1:3
    hc(i) = plot(R{i}(:,1), R{i}(:,3), ls{i}, 'Color', cc(i,:), 'LineWidth', 1.4);
end
set(gca, 'YDir', 'reverse');  xlim([-0.02 1.03]);  ylim(yl);
text(0.5*(xs+xt), yl(1)+0.3, 'flexible skin', 'HorizontalAlignment', 'center', 'FontSize', 9);
text(0.5*(xt+1.0), yl(1)+0.3, 'tail', 'HorizontalAlignment', 'center', 'FontSize', 9);
legend(hc, arrayfun(@(i) sprintf('%s, c_l = %.2f', cases{i,3}, clv(i)), 1:3, 'UniformOutput', false), 'Location', 'southoutside');
xlabel('x/c');  ylabel('C_p  (suction up)');
title('(a) Pressure coefficient along the chord (XFOIL, attached flow)');

subplot(2, 1, 2);  hold on;  box on
P = R{2};  x = P(:,1);  y = P(:,2);  cpv = P(:,3);
mid = 0.5*(P(1:end-1,1:2) + P(2:end,1:2));  cpm = 0.5*(cpv(1:end-1) + cpv(2:end));
t = diff(P(:,1:2));  t = t ./ vecnorm(t, 2, 2);  nrm = [t(:,2), -t(:,1)];   % outward (XFOIL order: TE-upper-LE-lower)
sc = 0.02;  V = -cpm .* nrm * sc;         % suction (Cp<0) points away from the surface, pressure into it
k = 1:2:size(mid, 1);
suc = cpm(k) < 0;
fill(x, y, [0.93 0.93 0.93], 'EdgeColor', 'k');
quiver(mid(k(suc),1), mid(k(suc),2), V(k(suc),1), V(k(suc),2), 0, 'Color', [0.80 0.15 0.15], 'MaxHeadSize', 0.02);
% pressure arrows drawn ending on the surface
quiver(mid(k(~suc),1)-V(k(~suc),1), mid(k(~suc),2)-V(k(~suc),2), V(k(~suc),1), V(k(~suc),2), 0, 'Color', [0.10 0.35 0.75], 'MaxHeadSize', 0.02);
xline(xs, ':k');
axis equal;  xlim([-0.12 1.05]);  ylim([-0.22 0.26]);
xlabel('x/c');  ylabel('y/c');
title('(b) Pressure vectors, landing at \delta = +30 deg: red = suction (pulls), blue = pressure (pushes)');
exportgraphics(fB, fullfile(here, 'fig_xfoil_cp.png'), 'Resolution', 200);

%% ---- Fig C: tables vs own shape ---------------------------------------------------
X = readtable(fullfile(ph3, 'results', runName, 'xfoil_coefficients.csv'), 'TextType', 'string');
X = X(X.design == sprintf("Design %d", designNo) & X.converged == 1, :);
fC = local_fig('Position', [100 100 1000 420]);
al = [0 4 8 12];  ca = lines(numel(al));
qs = {'tail_Fn', 'tail Fn / (q c)', '(a) Tail normal force';  'tail_M', 'tail M / (q c^2)', '(b) Tail moment'};
for s = 1:2
    subplot(1, 2, s);  hold on;  box on;  hl = gobjects(1, numel(al));
    for i = 1:numel(al)
        r = X(X.regime == "landing" & abs(X.alpha_requested_deg - al(i)) < 1e-6, :);
        r = sortrows(r, 'delta_deg');
        hl(i) = plot(r.delta_deg, r.(['table_' qs{s,1}]), '-', 'Color', ca(i,:), 'LineWidth', 1.3);
        plot(r.delta_deg, r.(['xfoil_' qs{s,1}]), 'o', 'Color', ca(i,:), 'MarkerFaceColor', 'w');
    end
    xlabel('flap angle \delta [deg]');  ylabel(qs{s,2});  title(qs{s,3});  xlim([-3 31]);
    if s == 1
        legend(hl, arrayfun(@(a) sprintf('\\alpha = %g deg', a), al, 'UniformOutput', false), 'Location', 'northwest');
        text(0.98, 0.04, 'lines: tables (reference shape)   circles: XFOIL on Design 1', 'Units', 'normalized', ...
            'HorizontalAlignment', 'right', 'FontSize', 8);
    end
end
exportgraphics(fC, fullfile(here, 'fig_xfoil_own_vs_table.png'), 'Resolution', 200);
L = X(X.regime == "landing", :);
d = 100*abs(L.xfoil_tail_Fn - L.table_tail_Fn) ./ max(abs(L.table_tail_Fn), 1e-9);
fprintf('Landing: largest tail Fn change %.1f %% (median %.1f %%) over %d converged points\n', max(d), median(d), height(L));
fprintf('Saved in %s\n', here);

function f = local_fig(varargin)
% white figure with black axes, also when MATLAB uses its dark theme
f = figure('Color', 'w', varargin{:});
try, theme(f, 'light'); catch, end
end

function A = local_read(fn, ncol)
% numeric lines with at least ncol numbers (skips titles and headers), as in mw_xfoil_coeffs
A = [];  if ~exist(fn, 'file'), return; end
Ls = strsplit(fileread(fn), char(10));  rows = {};
for i = 1:numel(Ls)
    v = sscanf(Ls{i}, '%f')';
    if numel(v) >= ncol && isempty(regexp(Ls{i}, '[A-DF-Za-df-z#]', 'once')), rows{end+1} = v; end %#ok<AGROW>
end
if isempty(rows), return; end
n = min(cellfun(@numel, rows));  A = cell2mat(cellfun(@(v) v(1:n), rows', 'UniformOutput', false));
end
