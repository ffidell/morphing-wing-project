function kin_sheet(G, K, Kref, info, base)
% KIN_SHEET  Three-page kinematics sheet for one design, laid out like the hand sheet:
%   page 1: the linkage with its points, link numbers and angles; the frames; the graph of links
%   page 2: the vector loops, F1 and F2 (general form and with this design's numbers), the rate formulas,
%           a table at selected flap angles, the dead point and the checks
%   page 3: angles, screw stroke, rates and second-order coefficients against flap angle (original dashed),
%           transmission angles
% Saves <base>_sheet.pdf (3 pages) and <base>_page1.png ... _page3.png.
% Kref = kinematics of the original linkage ([] for the original itself); info = labels, equations, checks.
ink = [0.10 0.10 0.10];  blu = [0.12 0.29 0.62];  red = [0.80 0.18 0.12];  gry = [0.65 0.65 0.65];  sub = [0.35 0.35 0.35];
lc = [0.55 0.55 0.55; 0.20 0.45 0.80; 0.85 0.45 0.10; 0.15 0.60 0.35; 0.55 0.30 0.70; 0.75 0.20 0.45];   % links 0..5

%% ================= PAGE 1: linkage, frames, graph =================
f = local_page(['Morphing wing - kinematics: ' info.label], info.subtitle);
js = local_idx(K, info.sheet_delta);  j0 = local_idx(K, 0);
ax = axes(f, 'Position', [0.02 0.04 0.62 0.82]);  hold(ax, 'on');  axis(ax, 'equal');  axis(ax, 'off');
% drawing window: the linkage over the whole sweep, not the far trailing edge
xs = [K.A(:,1); K.E(:,1); K.T(:,1); K.C(1)];  xl = [min(xs) - 70, max(xs) + 90];
ol = info.outline;  in = ol(:,1) >= xl(1) & ol(:,1) <= xl(2);
yl = [min(ol(in,2)) - 60, max(ol(in,2)) + 45];
span = xl(2) - xl(1);
plot(ax, ol(:,1), ol(:,2), '-', 'Color', [0.80 0.80 0.80], 'LineWidth', 1);
local_links(ax, K, j0, gry, 0.9, ':');
local_links(ax, K, js, lc, 2.4, '-');
plot(ax, [xl(1) + 10, max(K.A(:,1)) + 60], [G.h G.h], '-', 'Color', [0.45 0.45 0.45], 'LineWidth', 0.8);   % rail
local_ground(ax, K.O, 0.018*span);  local_ground(ax, K.C, 0.018*span);
% points, labelled away from the middle of the linkage
P = struct('A', K.A(js,:), 'B', K.B(js,:), 'O', K.O, 'C', K.C, 'P', K.P(js,:), 'D', K.D(js,:), 'T', K.T(js,:), 'E', K.E(js,:));
nm = fieldnames(P);  cen = mean([P.A; P.B; P.O; P.C; P.P; P.D], 1);
for i = 1:numel(nm)
    q = P.(nm{i});  u = q - cen;  if norm(u) < 1, u = [0 1]; end;  u = u / norm(u);
    plot(ax, q(1), q(2), 'o', 'MarkerSize', 6, 'MarkerFaceColor', ink, 'MarkerEdgeColor', 'w');
    text(ax, q(1) + 0.035*span*u(1), q(2) + 0.035*span*u(2), nm{i}, 'FontSize', 15, 'FontWeight', 'bold', ...
        'Color', ink, 'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle');
end
plot(ax, K.A(js,1), K.A(js,2), 's', 'MarkerSize', 14, 'Color', lc(2,:), 'LineWidth', 1.8);
% link numbers (red) and lengths (grey), on opposite sides of each link
L = {K.A(js,:), K.B(js,:), '2', G.ell;  K.O, K.B(js,:), '', G.a;  K.O, K.P(js,:), '', G.d;
     K.P(js,:), K.D(js,:), '', G.r;    K.C, K.D(js,:), '5', G.LCD};
for i = 1:size(L, 1)
    a = L{i,1};  b = L{i,2};  m = (a + b)/2;  t = (b - a)/norm(b - a);  n = [-t(2) t(1)];
    if dot(n, m - cen) < 0, n = -n; end
    if ~isempty(L{i,3})
        text(ax, m(1) + 0.03*span*n(1), m(2) + 0.03*span*n(2), L{i,3}, 'FontSize', 14, 'Color', red, ...
            'FontWeight', 'bold', 'HorizontalAlignment', 'center');
    end
    text(ax, m(1) - 0.018*span*n(1), m(2) - 0.018*span*n(2), sprintf('%.0f', L{i,4}), 'FontSize', 8, 'Color', sub, ...
        'HorizontalAlignment', 'center');
end
text(ax, K.A(js,1), K.A(js,2) - 0.045*span, '1', 'FontSize', 14, 'Color', red, 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
c3 = (K.B(js,:) + K.O + K.P(js,:)) / 3;  c3 = c3 + 0.5*(K.B(js,:) - c3);  c4 = (K.P(js,:) + K.D(js,:) + K.T(js,:) + K.E(js,:)) / 4;   % triangle links: inside
text(ax, c3(1), c3(2), '3', 'FontSize', 14, 'Color', red, 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
text(ax, c4(1), c4(2), '4', 'FontSize', 14, 'Color', red, 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
% angles from the x0 direction (dashed red), as on the hand sheet
rA = 0.055*span;
local_angle(ax, K.O, K.theta(js), rA, '\theta', blu);
local_angle(ax, K.A(js,:), K.beta(js), 1.5*rA, '\beta', blu);
local_angle(ax, K.C, K.gamma(js), 1.2*rA, '\gamma', blu);
local_angle(ax, K.P(js,:), K.phi(js), 1.8*rA, '\varphi', blu);
% frame 0 and notes
q0 = [xl(1) + 0.02*span, yl(1) + 0.03*span];  s0 = 0.07*span;
quiver(ax, q0(1), q0(2), s0, 0, 0, 'Color', ink, 'MaxHeadSize', 0.6, 'LineWidth', 1);
quiver(ax, q0(1), q0(2), 0, s0, 0, 'Color', ink, 'MaxHeadSize', 0.6, 'LineWidth', 1);
text(ax, q0(1) + 1.1*s0, q0(2), '$\vec{x}_0$', 'Interpreter', 'latex', 'FontSize', 13);
text(ax, q0(1) - 0.01*span, q0(2) + 1.2*s0, '$\vec{y}_0$', 'Interpreter', 'latex', 'FontSize', 13);
text(ax, q0(1) + 0.15*span, q0(2), sprintf(['Solid: flap %+g' char(176) '.  Dotted: neutral (0' char(176) ').  Lengths in mm.  ' ...
    'Trailing edge %.0f mm aft of O (off the drawing).'], K.delta(js), K.TE(js,1)), 'FontSize', 9, 'Color', sub);
xlim(ax, xl);  ylim(ax, yl);

% frames 2 to 5 at the drawn pose
annotation(f, 'textbox', [0.66 0.84 0.33 0.04], 'String', 'Frames and angles (drawn pose)', 'EdgeColor', 'none', ...
    'FontSize', 12, 'FontWeight', 'bold', 'Color', ink);
fr = {'2', '\beta', K.beta(js), 'link AB';  '3', '\theta', K.theta(js), 'link 3 (B-O-P)';
      '4', '\varphi', K.phi(js), 'link 4 (tail)';  '5', '\gamma', K.gamma(js), 'link CD'};
pos = [0.665 0.62; 0.83 0.62; 0.665 0.42; 0.83 0.42];
for i = 1:4
    axf = axes(f, 'Position', [pos(i,:) 0.15 0.21]);  hold(axf, 'on');  axis(axf, 'equal');  axis(axf, 'off');
    a = fr{i,3};  Rr = [cos(a) -sin(a); sin(a) cos(a)];  ex = Rr*[1;0];  ey = Rr*[0;1];
    quiver(axf, 0, 0, 1, 0, 0, 'Color', ink, 'MaxHeadSize', 0.35);  quiver(axf, 0, 0, 0, 1, 0, 'Color', ink, 'MaxHeadSize', 0.35);
    quiver(axf, 0, 0, ex(1), ex(2), 0, 'Color', blu, 'LineWidth', 1.4, 'MaxHeadSize', 0.35);
    quiver(axf, 0, 0, ey(1), ey(2), 0, 'Color', blu, 'LineWidth', 1.4, 'MaxHeadSize', 0.35);
    text(axf, 1.05, -0.12, '$\vec{x}_0$', 'Interpreter', 'latex', 'FontSize', 10);
    text(axf, 0.05, 1.12, '$\vec{y}_0$', 'Interpreter', 'latex', 'FontSize', 10);
    text(axf, 1.2*ex(1) + 0.08, 1.2*ex(2) + 0.08*sign(a + eps), ['$\vec{x}_' fr{i,1} '$'], 'Interpreter', 'latex', 'FontSize', 10, 'Color', blu);
    text(axf, 1.15*ey(1) - 0.28, 1.15*ey(2), ['$\vec{y}_' fr{i,1} '$'], 'Interpreter', 'latex', 'FontSize', 10, 'Color', blu);
    tt = linspace(0, a, 30);  plot(axf, 0.5*cos(tt), 0.5*sin(tt), '-', 'Color', red, 'LineWidth', 1);
    xlim(axf, [-0.6 1.5]);  ylim(axf, [-0.95 1.35]);
    text(axf, 0.45, -0.62, sprintf('$%s = %.2f^{\\circ}$', fr{i,2}, a*180/pi), 'Interpreter', 'latex', ...
        'FontSize', 12, 'HorizontalAlignment', 'center', 'Color', red);
    text(axf, 0.45, -0.88, fr{i,4}, 'FontSize', 8, 'HorizontalAlignment', 'center', 'Color', sub);
end

% graph of links
annotation(f, 'textbox', [0.66 0.37 0.33 0.04], 'String', 'Graph of links', 'EdgeColor', 'none', ...
    'FontSize', 12, 'FontWeight', 'bold', 'Color', ink);
axg = axes(f, 'Position', [0.665 0.04 0.32 0.32]);  hold(axg, 'on');  axis(axg, 'equal');  axis(axg, 'off');
ang = [180 235 295 345 35 110] * pi/180;  gp = [cos(ang') sin(ang')];
ed = {1 2 'slide x_0';  2 3 'pivot A';  3 4 'pivot B';  4 5 'pivot P';  5 6 'pivot D';  6 1 'pivot C';  1 4 'pivot O'};
for i = 1:size(ed, 1)
    a = gp(ed{i,1},:);  b = gp(ed{i,2},:);  m = (a + b)/2;
    plot(axg, [a(1) b(1)], [a(2) b(2)], '-', 'Color', ink, 'LineWidth', 1);
    if i == 7, o = [0 0.13]; else, o = 0.28 * m / norm(m); end
    text(axg, m(1) + o(1), m(2) + o(2), ed{i,3}, 'FontSize', 9, 'HorizontalAlignment', 'center', 'Color', [0.25 0.25 0.25]);
end
for i = 1:6
    plot(axg, gp(i,1), gp(i,2), 'o', 'MarkerSize', 20, 'MarkerFaceColor', 'w', 'MarkerEdgeColor', lc(i,:), 'LineWidth', 1.8);
    text(axg, gp(i,1), gp(i,2), num2str(i-1), 'FontSize', 11, 'HorizontalAlignment', 'center', 'FontWeight', 'bold');
end
text(axg, 0, -1.6, {'6 bodies (0 = ground), 7 joints', '2 independent loops (F_1, F_2)', '1 degree of freedom: the screw position x_A'}, 'FontSize', 8.5, 'Color', [0.25 0.25 0.25], 'HorizontalAlignment', 'center');
xlim(axg, [-1.5 1.5]);  ylim(axg, [-2.0 1.45]);
local_export(f, base, 1);

%% ================= PAGE 2: equations, table, checks =================
f = local_page([info.label ' - loop-closure equations'], ['Mechanism frame: origin O, x_0 along the slider rail, y_0 up. ' ...
    'Angles anticlockwise from x_0; theta = phi = 0 at neutral. Lengths in mm.']);
axe = axes(f, 'Position', [0.025 0.36 0.95 0.53]);  axis(axe, 'off');  xlim(axe, [0 1]);  ylim(axe, [0 1]);
Q = info.eq.sheet;  y = 0.99;
for i = 1:numel(Q)
    if startsWith(Q{i}, '\textbf') && i > 1, y = y - 0.025; end
    fs = 11;  if contains(Q{i}, '\frac'), fs = 11.5; end
    text(axe, 0.0, y, Q{i}, 'Interpreter', 'latex', 'FontSize', fs, 'Color', ink, 'VerticalAlignment', 'top');
    if contains(Q{i}, '\frac{F_{1,\theta\theta}'), y = y - 0.115; else, y = y - 0.068; end
end
% table at selected flap angles
r2d = 180/pi;
H = {'\delta (deg)', '\theta (deg)', '\phi (deg)', '\beta (deg)', '\gamma (deg)', 'stroke (mm)', ...
     'd\delta/dx_A (deg/mm)', '\theta'' (deg/mm)', '\theta'''' (deg/mm^2)', '\mu_B (deg)', '\mu_D (deg)'};
rows = [];
for d = info.table_deltas
    [e, j] = min(abs(K.delta - d));
    if e < 1e-9 && K.ok(j)
        rows = [rows; K.delta(j), K.theta(j)*r2d, K.phi(j)*r2d, K.beta(j)*r2d, K.gamma(j)*r2d, K.stroke(j), ...
            K.ddelta(j), K.th1(j)*r2d, K.th2(j)*r2d, K.muB(j), K.muD(j)]; %#ok<AGROW>
    end
end
rows(abs(rows) < 5e-10) = 0;
axt = axes(f, 'Position', [0.025 0.12 0.95 0.22]);  axis(axt, 'off');  hold(axt, 'on');
xlim(axt, [0 numel(H)]);  ylim(axt, [0 size(rows,1) + 1.3]);
fm = {'%+.0f', '%.2f', '%.2f', '%.2f', '%.2f', '%.2f', '%.4f', '%.4f', '%.5f', '%.1f', '%.1f'};
for c = 1:numel(H)
    text(axt, c - 0.5, size(rows,1) + 0.75, H{c}, 'FontSize', 9, 'FontWeight', 'bold', 'HorizontalAlignment', 'center', 'Color', ink);
    for rr = 1:size(rows, 1)
        text(axt, c - 0.5, size(rows,1) - rr + 0.5, sprintf(fm{c}, rows(rr,c)), 'FontSize', 9.5, 'HorizontalAlignment', 'center', 'Color', ink);
    end
end
plot(axt, [0 numel(H)], (size(rows,1) + 0.25)*[1 1], '-', 'Color', ink);
plot(axt, [0 numel(H)], [0 0], '-', 'Color', ink);
annotation(f, 'textbox', [0.025 0.01 0.95 0.095], 'String', info.footer, 'EdgeColor', [0.8 0.8 0.8], ...
    'FontSize', 9, 'Color', ink, 'Interpreter', 'none', 'BackgroundColor', [0.97 0.97 0.97]);
local_export(f, base, 2);

%% ================= PAGE 3: against flap angle =================
if isempty(Kref), refTxt = ''; else, refTxt = ' Dashed: the original linkage (hand sheet x 5.7).'; end
f = local_page([info.label ' - kinematics against flap angle'], ['Solid: this design.' refTxt ...
    ' Rates are per mm of screw travel: for screw speed v [mm/s] and acceleration a [mm/s^2], angular speed = rate x v, ' ...
    'angular acceleration = rate x a + 2nd-order coefficient x v^2.']);
tl = tiledlayout(f, 2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');  tl.OuterPosition = [0 0 1 0.88];
d = K.delta;  cl = lines(4);
pl = {'Link angles (deg)',                            {'\theta','\phi','\beta','\gamma'}, 'ang';
      'Screw stroke x_A - x_{A0} (mm)',               {'stroke'}, 'stroke';
      'Flap rate d\delta/dx_A (deg per mm of screw)', {'d\delta/dx_A'}, 'ddelta';
      'First-order rates (deg per mm)',               {'\theta''','\phi''','\beta''','\gamma'''}, 'r1';
      'Second-order coefficients (deg per mm^2)',     {'\theta''''','\phi''''','\beta''''','\gamma'''''}, 'r2';
      'Transmission angles (deg)',                    {'\mu_B (AB on OB)','\mu_D (CD on PD)','AB lean from rail'}, 'mu'};
for i = 1:size(pl, 1)
    axp = nexttile(tl);  hold(axp, 'on');  grid(axp, 'on');  box(axp, 'off');
    set(axp, 'Color', 'w', 'XColor', ink, 'YColor', ink, 'FontSize', 9);
    h = gobjects(0);
    for q = 1:numel(pl{i,2})
        h(end+1) = plot(axp, d, local_field(K, pl{i,3}, q), '-', 'Color', cl(q,:), 'LineWidth', 1.7); %#ok<AGROW>
        if ~isempty(Kref), plot(axp, Kref.delta, local_field(Kref, pl{i,3}, q), '--', 'Color', cl(q,:), 'LineWidth', 1.0); end
    end
    if strcmp(pl{i,3}, 'mu')
        yline(axp, [40 140], ':', 'Color', red);  yline(axp, 15, ':', 'Color', [0.5 0.5 0.5]);  ylim(axp, [0 180]);
    end
    if numel(h) > 1, lg = legend(axp, h, pl{i,2}, 'Location', 'bestoutside', 'FontSize', 8);  set(lg, 'TextColor', ink, 'Color', 'w'); end
    title(axp, pl{i,1}, 'FontWeight', 'normal', 'Color', ink, 'FontSize', 10);
    xlabel(axp, ['Flap angle \delta (' char(176) ', down +)']);  xlim(axp, [d(1) d(end)]);
end
local_export(f, base, 3);
end

%% ---------------------------------------------------------------------------------------------
function f = local_page(ttl, sub)
f = figure('Color', 'w', 'Units', 'centimeters', 'Position', [1 1 29.7 21], 'Visible', 'off');
try, theme(f, 'light'); catch, end
annotation(f, 'textbox', [0.02 0.94 0.96 0.05], 'String', ttl, 'EdgeColor', 'none', 'FontSize', 17, ...
    'FontWeight', 'bold', 'Color', [0.1 0.1 0.1], 'Interpreter', 'none');
annotation(f, 'textbox', [0.02 0.895 0.96 0.045], 'String', sub, 'EdgeColor', 'none', 'FontSize', 9, ...
    'Color', [0.35 0.35 0.35], 'Interpreter', 'none');
end

function j = local_idx(K, d)
[~, j] = min(abs(K.delta - d));
end

function Y = local_field(K, key, q)
r2d = 180/pi;
switch key
    case 'ang',    F = {K.theta*r2d, K.phi*r2d, K.beta*r2d, K.gamma*r2d};
    case 'stroke', F = {K.stroke};
    case 'ddelta', F = {K.ddelta};
    case 'r1',     F = {K.th1*r2d, K.ph1*r2d, K.be1*r2d, K.ga1*r2d};
    case 'r2',     F = {K.th2*r2d, K.ph2*r2d, K.be2*r2d, K.ga2*r2d};
    case 'mu',     F = {K.muB, K.muD, K.lean};
end
Y = F{q};
end

function local_links(ax, K, j, lc, lw, ls)
A = K.A(j,:);  B = K.B(j,:);  O = K.O;  P = K.P(j,:);  D = K.D(j,:);  C = K.C;  T = K.T(j,:);  E = K.E(j,:);  TE = K.TE(j,:);
if size(lc, 1) == 1, lc = repmat(lc, 6, 1); end
if strcmp(ls, '-')
    fill(ax, [B(1) O(1) P(1)], [B(2) O(2) P(2)], lc(4,:), 'FaceAlpha', 0.14, 'EdgeColor', 'none');
    fill(ax, [P(1) D(1) T(1)], [P(2) D(2) T(2)], lc(5,:), 'FaceAlpha', 0.12, 'EdgeColor', 'none');
    fill(ax, [P(1) T(1) E(1)], [P(2) T(2) E(2)], lc(5,:), 'FaceAlpha', 0.12, 'EdgeColor', 'none');
    fill(ax, [E(1) TE(1) T(1)], [E(2) TE(2) T(2)], lc(5,:), 'FaceAlpha', 0.05, 'EdgeColor', lc(5,:), 'LineStyle', ':');
end
seg = {A, B, 3;  B, O, 4;  O, P, 4;  B, P, 4;  P, D, 5;  D, T, 5;  P, T, 5;  P, E, 5;  T, E, 5;  C, D, 6};
for i = 1:size(seg, 1)
    a = seg{i,1};  b = seg{i,2};
    plot(ax, [a(1) b(1)], [a(2) b(2)], ls, 'Color', lc(seg{i,3},:), 'LineWidth', lw);
end
end

function local_ground(ax, q, s)
plot(ax, q(1) + [-s s], q(2) - [0.9 0.9]*s, '-', 'Color', [0.3 0.3 0.3], 'LineWidth', 1.2);
for x = linspace(-s, s, 5), plot(ax, q(1) + [x x - 0.5*s], q(2) - [0.9 1.5]*s, '-', 'Color', [0.3 0.3 0.3]); end
end

function local_angle(ax, q, a1, r, sym, col)
plot(ax, q(1) + [0 1.6*r], q(2) + [0 0], '--', 'Color', [0.80 0.18 0.12], 'LineWidth', 0.9);
t = linspace(0, a1, 30);
plot(ax, q(1) + r*cos(t), q(2) + r*sin(t), '-', 'Color', col, 'LineWidth', 1.2);
tm = a1/2;  if abs(a1) < 0.3, tm = sign(a1 + eps) * 0.3; end
text(ax, q(1) + 1.3*r*cos(tm), q(2) + 1.3*r*sin(tm), ['$' sym '$'], 'Interpreter', 'latex', 'FontSize', 15, ...
    'Color', col, 'HorizontalAlignment', 'center');
end

function local_export(f, base, page)
exportgraphics(f, sprintf('%s_page%d.png', base, page), 'Resolution', 150);
if page == 1
    exportgraphics(f, [base '_sheet.pdf'], 'ContentType', 'vector');
else
    exportgraphics(f, [base '_sheet.pdf'], 'ContentType', 'vector', 'Append', true);
end
close(f);
end
