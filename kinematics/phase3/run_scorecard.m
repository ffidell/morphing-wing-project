function run_scorecard(runName)
% RUN_SCORECARD  Side-by-side comparison of the top designs, to help pick one.
% run_scorecard              the newest run with a top_designs.csv
% run_scorecard('run_006')   that run
% run_scorecard('prun_002')  a Phase 3p run (phase3p\results): its own settings (belt, no lock, per mechanism) and
%                            KIN_v01 as the reference instead of the original linkage (2 Dec 2026)
% Writes into the run folder of the top designs:
%   design_scorecard.html   interactive page (open in any browser): weight sliders, ranking, colour-coded table
%   design_scorecard.pdf    the same with the default weights (scorecard_settings.m), 2 pages (no PNG copies)
%   design_scorecard.csv    every measure for every design, the category scores and the total
% Measures (best = green, worst = red): loads (with each design's own XFOIL loads when run_xfoil_check has been
% run for these designs), robustness, kinematics (Phase 4 functions), size, precision, skin, build tolerance.
% The original linkage, and any top design that failed the XFOIL check, are shown for reference but not ranked.
here = fileparts(mfilename('fullpath'));
p4 = char(java.io.File(fullfile(here, '..', 'phase4')).getCanonicalPath());
addpath(p4);
c = scorecard_settings();  p = mw_params();  o = mw_opt_settings();  k = kin_settings();
isP = nargin >= 1 && strncmpi(runName, 'prun_', 5);
refName = 'Original';
if isP                                   % Phase 3p: that run's own inputs, reuse switched off
    rd = mw_run_path(char(java.io.File(fullfile(here, '..', 'phase3p', 'results')).getCanonicalPath()), runName);
    L = load(fullfile(rd, 'tail_setup.mat'));  p = L.p;  o = L.o;
    p.skin.belt_cache = [];  p.aero.cache = false;
    o.x0 = L.Tg.x10;  refName = 'KIN_v01';
elseif nargin < 1 || isempty(runName), rd = mw_find_result('top_designs.csv');
else, rd = mw_run_path(fullfile(here, 'results'), runName); end
[~, runName] = fileparts(rd);
[T, tn] = mw_readcsv(fullfile(rd, 'top_designs.csv'));
nv = numel(o.names);  nd = size(T, 1);
X = [o.x0; T(:, 1:nv)];
names = [{refName}, arrayfun(@(i) sprintf('Design %d', i), 1:nd, 'UniformOutput', false)];
ranked = [false, true(1, nd)];
fprintf('Scorecard for %s: %d designs (+ the original for reference)\n', runName, nd);

% own XFOIL loads, if an XFOIL check of these top designs exists; designs that failed it are shown, not ranked
[xf, xRun, xpass] = local_xfoil(here, runName);
failX = find(~isnan(xpass) & xpass == 0);
ranked(failX + 1) = false;
for q = failX(:)', names{q+1} = sprintf('Design %d (fails XFOIL)', q); end
if ~any(ranked), ranked(2:end) = true;  warning('run_scorecard:allFail', 'Every top design failed the XFOIL check; ranking them all anyway.'); end

%% ---- measures ----------------------------------------------------------------------------
n = nd + 1;  V = struct();
f = {'screw','pin','lock','rail','gap','trans','stroke','even','dead','mass','lug','pind','play','defl','path', ...
     'skinLo','skinUp','tol'};
for j = 1:numel(f), V.(f{j}) = nan(1, n); end
lim = cell(1, n);
deltas = -2:0.5:30;
belt = strcmp(p.skin.type, 'belt');  rslot = strcmp(p.skin.type, 'roller_slot');  rub = strcmp(p.skin.type, 'rubber_slot');
for i = 1:n
    pk = mw_apply_design(p, X(i,:));  G = mw_setup(pk);  M = mw_evaluate(pk, o, 'full');
    V.screw(i) = M.peakFact/1e3;  V.pin(i) = M.peakPin/1e3;  V.lock(i) = M.peakLock/1e3;  V.rail(i) = M.peakRailN/1e3;
    if i > 1 && ~isempty(xf) && i-1 <= size(xf, 1)
        V.screw(i) = xf(i-1, 1);  V.pin(i) = xf(i-1, 2);  V.lock(i) = xf(i-1, 3);
    end
    V.gap(i) = M.minGap;  V.trans(i) = M.transMin;  V.mass(i) = M.mass;
    V.play(i) = M.freeplay;  V.defl(i) = M.defl;  V.path(i) = M.shapeDev;
    if isfield(M, 'hw') && ~isempty(M.hw)
        V.lug(i) = max(M.hw.fitPin);  V.pind(i) = max(M.hw.pin_d(1:6));
    end
    % kinematics (Phase 4)
    K = kin_solve(G, deltas, k);  DP = kin_deadpoint(G, K, k);
    V.stroke(i) = max(K.stroke) - min(K.stroke);
    V.even(i) = 100 * (max(K.ddelta) - min(K.ddelta)) / mean(K.ddelta);
    if isnan(DP.delta), V.dead(i) = k.dead_max_deg - deltas(end); else, V.dead(i) = DP.margin; end
    if belt   % roller belt: rubber peak strain and carbon curvature change (mw_belt, via mw_evaluate)
        V.skinLo(i) = 100 * M.beltPeak;  V.skinUp(i) = M.beltDk;
    elseif rslot   % roller slot: upper skin length change and carbon curvature change (mw_roller)
        V.skinLo(i) = 100 * M.rollLenUp;  V.skinUp(i) = M.rollDk;
    elseif rub     % hidden rubber: rubber space used and carbon curvature change (mw_rubber)
        V.skinLo(i) = 100 * M.rubNeedRatio;  V.skinUp(i) = M.rubDk;
    else      % stretch skin: total strain with the pre-stretch
        e = nan(numel(deltas), 2);
        for j = 1:numel(deltas)
            S = mw_pose(G, deltas(j));  Kp = mw_skin(G, S);
            e(j,:) = [local_len(Kp.flexUp) / G.skinL0(1), local_len(Kp.flexLo) / G.skinL0(2)] * (1 + p.skin.prestretch) - 1;
        end
        V.skinUp(i) = 100 * max(e(:,1));  V.skinLo(i) = 100 * min(e(:,2));
    end
    % build tolerance: flap-angle error at the screw positions for 0 and +30 deg
    V.tol(i) = local_tolerance(G, K, c.tol_mm, k);
    % variables at their limits
    z = (X(i,:) - o.lb) ./ (o.ub - o.lb);  s = {};
    for q = find(z < 0.01 | z > 0.99)
        if z(q) > 0.5, w = 'upper'; else, w = 'lower'; end
        s{end+1} = sprintf('%s at its %s limit (%g)', o.names{q}, w, X(i,q)); %#ok<AGROW>
    end
    lim{i} = s;
    fprintf('  %-9s done\n', names{i});
end

%% ---- the table of measures: name, category, unit, direction (+1 higher better), decimals, ref, cap, on, note
if isempty(xf), lt = 'table loads'; else, lt = sprintf('own XFOIL loads (%s)', xRun); end
if isfield(c, 'longer_stroke_better') && c.longer_stroke_better
    sdir = +1;  stxt = 'Screw travel from -2 to +30 deg (longer = lower forces for the same work)';
else
    sdir = -1;  stxt = 'Screw travel from -2 to +30 deg (shorter = more compact screw)';
end
if belt
    skin = {'Rubber peak strain', 'Skin', '%', -1, 1, [], [], true, ...
                sprintf('Belt rubber, membrane + bending round the roller (limit %g %%)', 100*p.skin.belt.peak_strain_max)
            'Carbon curvature change', 'Skin', '1/m', -1, 2, [], [], true, ...
                sprintf('Largest change of the carbon strips from their moulded shape (limit %g 1/m)', p.skin.belt.dk_max_per_m)};
elseif rslot
    skin = {'Upper skin length change', 'Skin', '%', -1, 3, 100*o.roller_len_tol, [], true, ...
                sprintf('Largest change of the upper skin length from cruise (rule %g %%; every 0.1 %% adds tension)', 100*o.roller_len_tol)
            'Carbon curvature change', 'Skin', '1/m', -1, 2, [], [], true, ...
                sprintf('Largest change of the carbon strips from their moulded shape, lower strip tracked through the slot (limit %g 1/m)', p.skin.roller.dk_max_per_m)};
elseif rub
    skin = {'Rubber space used', 'Skin', '%', -1, 0, 100, [], true, ...
                sprintf('Slot + stretched rubber + anchor against the room ahead of the 70 %% slots, worse strip (must stay <= 100 %%; anchors aft of %g %% chord)', 100*p.skin.rubber.anchor_frac)
            'Carbon curvature change', 'Skin', '1/m', -1, 2, [], [], true, ...
                sprintf('Largest change of the carbon strips from their moulded shape, both strips tracked through their slots (limit %g 1/m)', p.skin.rubber.dk_max_per_m)};
else
    skin = {'Bottom-skin slack margin', 'Skin', '%', +1, 1, 5, [], true, 'Smallest bottom-skin strain with the pre-stretch (0 = goes slack)'
            'Top-skin stretch',         'Skin', '%', -1, 1, [], [], true, 'Largest top-skin strain with the pre-stretch'};
end
D = {
 'Peak screw force',            'Loads',      'kN',  -1, 1, [], [], true,  ['Largest screw force over the limit cases, ' lt]
 'Peak pin force',              'Loads',      'kN',  -1, 1, [], [], true,  ['Largest pin force, ' lt]
 'Lock force',                  'Loads',      'kN',  -1, 1, [], [], true,  ['Force on the cruise lock, ' lt]
 'Side load on screw guide',    'Loads',      'kN',  -1, 1, [], [], true,  'Largest force across the slider rail (the guide carries it), table loads'
 'Spare fitting room',          'Robustness', '',    +1, 3, [], [], true,  'Smallest gap ratio (1 = parts just fit)'
 'Worst transmission angle',    'Robustness', 'deg', +1, 1, [], [], true,  'Closest approach to 0 or 180 deg at B or D (40 deg allowed)'
 'Screw stroke',                'Kinematics', 'mm',  sdir, 1, [], [], true,  stxt
 'Flap-rate unevenness',        'Kinematics', '%',   -1, 1, 100, [], true, 'Spread of flap degrees per mm of screw over the range (0 = a steady screw gives a steady flap)'
 'Dead-point margin',           'Kinematics', 'deg', +1, 0, [], 30, true, 'Degrees beyond +30 before the linkage jams (150 = none found up to 180 deg; all margins above 30 deg count as equal)'
 'Link mass',                   'Size',       'kg',  -1, 2, [], [], true,  'Estimated mass of the links per mechanism'
 'Largest lug radius',          'Size',       'mm',  -1, 1, [], [], true,  'Outer radius of the biggest pin lug'
 'Largest pin diameter',        'Size',       'mm',  -1, 1, [], [], true,  'Diameter of the biggest pin'
 'Free play at the tail',       'Precision',  'deg', -1, 3, [], [], true,  'Tail rotation from pin clearances'
 'Deflection under load',       'Precision',  'deg', -1, 3, [], [], true,  'Tail rotation from link stretch under the limit load'
 'Tail-path difference',        'Precision',  'mm',  -1, 1, [], [], true,  'Largest distance of the tail front from the reference path (10 % of the flexible length allowed)'
 skin{1,:}
 skin{2,:}
 sprintf('Flap error, %s%g mm build', char(177), c.tol_mm), 'Tolerance', 'deg', -1, 3, [], [], true, ...
     sprintf('Flap-angle error (root sum square) if every length and pivot position is %g mm off', c.tol_mm)};
key = {'screw','pin','lock','rail','gap','trans','stroke','even','dead','mass','lug','pind','play','defl','path','skinLo','skinUp','tol'};
nm = size(D, 1);
for j = 1:nm
    mt(j) = struct('name', D{j,1}, 'cat', D{j,2}, 'unit', D{j,3}, 'dir', D{j,4}, 'dec', D{j,5}, ...
        'ref', D{j,6}, 'cap', D{j,7}, 'on', D{j,8}, 'note', D{j,9}, 'values', V.(key{j})); %#ok<AGROW>
end
cats = fieldnames(c.weights)';
w = cellfun(@(s) c.weights.(s), cats);

%% ---- scores with the default weights (same rules as the page) ------------------------------
[S, catS, total] = local_scores(mt, cats, w, ranked, c.scale);
dom = local_dominance(mt, ranked, names);
notes = local_notes(mt, S, ranked, names);

%% ---- outputs ----------------------------------------------------------------------------------
base = fullfile(rd, 'design_scorecard');
local_csv([base '.csv'], mt, names, catS, cats, total, dom);
data = struct('run', runName, 'date', datestr(now, 'yyyy-mm-dd HH:MM'), 'loads', lt, 'scale', c.scale, ...
    'designs', {names}, 'ranked', ranked, 'categories', {cats}, 'weights', w, 'metrics', mt, ...
    'limits', {lim}, 'varNames', {o.names}, 'vars', X, 'lb', o.lb, 'ub', o.ub);
tpl = fileread(fullfile(here, 'scorecard_template.html'));
html = strrep(tpl, '/*DATA*/null', jsonencode(data));
fid = fopen([base '.html'], 'w', 'n', 'UTF-8');  fwrite(fid, unicode2native(html, 'UTF-8'));  fclose(fid);
local_pdf(base, mt, names, ranked, S, catS, cats, w, total, dom, notes, lim, runName, lt, c);
[~, ord] = sort(total, 'descend', 'MissingPlacement', 'last');
fprintf('Ranking with the default weights: %s\n', strjoin(cellfun(@(s, v) sprintf('%s (%.0f)', s, v), ...
    names(ord(1:nd)), num2cell(100*total(ord(1:nd))), 'UniformOutput', false), ', '));
for i = find(~cellfun(@isempty, dom)), fprintf('  %s is beaten on every measure by %s\n', names{i}, dom{i}); end
fprintf('Saved design_scorecard.html (open it in a browser), .pdf, .csv in %s\n', rd);
end

%% =============================================================================================
function [xf, xRun, pass] = local_xfoil(here, topRun)
% own-load screw, pin and lock forces (and pass/fail) from the newest XFOIL check of these top designs
xf = [];  xRun = '';  pass = [];
[~, ~, runs] = mw_run_list(fullfile(here, 'results'));
for r = numel(runs):-1:1
    f = fullfile(runs{r}, 'xfoil_summary.csv');  lg = fullfile(runs{r}, 'run_log.txt');
    if ~exist(f, 'file'), continue; end
    [~, nmr] = fileparts(runs{r});
    shortTop = mw_run_short(topRun);   % logs before 1 Dec 2026 use run_###
    if ~strcmp(nmr, topRun) && ~(exist(lg, 'file') && contains(fileread(lg), ['top designs from ' shortTop])), continue; end
    L = strsplit(strtrim(fileread(f)), {'\r\n', '\n'});  H = strsplit(L{1}, ',');
    cs = find(strcmp(H, 'screw_kN_xfoil'));  cp = find(strcmp(H, 'pin_kN_xfoil'));  cl = find(strcmp(H, 'lock_kN_xfoil'));  cq = find(strcmp(H, 'passes_xfoil'));
    for i = 2:numel(L)
        v = strsplit(L{i}, ',');  q = sscanf(v{1}, 'Design %d');
        if ~isempty(q), xf(q, :) = [str2double(v{cs}), str2double(v{cp}), str2double(v{cl})];  pass(q) = str2double(v{cq}); end %#ok<AGROW>
    end
    xRun = nmr;  return
end
end

function L = local_len(c)
L = sum(sqrt(sum(diff(c).^2, 2)));
end

function e = local_tolerance(G, K, tol, k)
% flap-angle error at fixed screw positions (neutral and +30 deg) when one length or pivot coordinate is
% off by +-tol; worst sign per item, then root sum square over the items
j0 = find(abs(K.delta) < 1e-9, 1);  j1 = find(K.ok, 1, 'last');
it = {'a', 'h', 'd', 'r', 'ell', 'LCD', 'Cx', 'Cy'};
err = zeros(numel(it), 2);
for q = 1:numel(it)
    for sg = [-1 1]
        G2 = G;
        switch it{q}
            case 'Cx', G2.Cm(1) = G.Cm(1) + sg*tol;
            case 'Cy', G2.Cm(2) = G.Cm(2) + sg*tol;
            otherwise, G2.(it{q}) = G.(it{q}) + sg*tol;
        end
        for m = 1:2
            if m == 1, j = j0; else, j = j1; end
            ph = local_phi(G2, K.xA(j), K.theta(j), K.phi(j), k);
            err(q, m) = max(err(q, m), abs(ph - K.phi(j)) * 180/pi);
        end
    end
end
e = max(sqrt(sum(err.^2, 1)));
end

function ph = local_phi(G, xA, th, ph, k)
% Newton on F1(theta, xA) = 0, F2(theta, phi) = 0 for theta and phi, with the screw position xA held
for it = 1:k.newton_maxit
    e1 = [cos(th + G.b3), sin(th + G.b3)];  u = G.a*e1 - [xA, G.h];
    D = G.d*[cos(th), sin(th)] + G.r*[cos(ph + G.b4), sin(ph + G.b4)];  v = D - G.Cm;
    r = [u*u' - G.ell^2;  v*v' - G.LCD^2];
    J = [2*u*(G.a*[-e1(2); e1(1)]), 0;  2*v*(G.d*[-sin(th); cos(th)]), 2*v*(G.r*[-sin(ph + G.b4); cos(ph + G.b4)])];
    dz = -J \ r;  th = th + dz(1);  ph = ph + dz(2);
    if max(abs(dz)) < k.newton_tol, break; end
end
end

function [S, catS, total] = local_scores(mt, cats, w, ranked, scale)
% measure score 0..1 against the best ranked design: d = |value - best| / reference, score = 1 - d / scale
nm = numel(mt);  n = numel(ranked);  S = nan(nm, n);
for j = 1:nm
    v = mt(j).values;  if ~isempty(mt(j).cap), v = min(v, mt(j).cap); end
    vr = v(ranked);  if all(isnan(vr)), continue; end
    if mt(j).dir > 0, b = max(vr); else, b = min(vr); end
    if isempty(mt(j).ref), rf = max(abs(b), eps); else, rf = mt(j).ref; end
    S(j,:) = max(0, min(1, 1 - max(0, mt(j).dir * (b - v)) / rf / scale));   % values better than the best (the original) score 1
end
catS = nan(numel(cats), n);
for q = 1:numel(cats)
    rows = strcmp({mt.cat}, cats{q}) & [mt.on];
    if any(rows), catS(q,:) = mean(S(rows,:), 1, 'omitnan'); end
end
ww = w(:) .* ~all(isnan(catS), 2);
total = sum(catS .* ww, 1, 'omitnan') / max(sum(ww), eps);
total(~ranked) = NaN;
end

function dom = local_dominance(mt, ranked, names)
% design i is dominated if another ranked design is at least as good on every measure and better on one
n = numel(ranked);  dom = repmat({''}, 1, n);  on = find([mt.on]);
for i = find(ranked)
    for j = find(ranked)
        if i == j, continue; end
        ge = true;  gt = false;
        for q = on
            a = mt(q).values(i) * mt(q).dir;  b = mt(q).values(j) * mt(q).dir;
            if isnan(a) || isnan(b), continue; end
            tolq = 1e-9 * max(1, abs(a));
            if b < a - tolq, ge = false; break; end
            if b > a + tolq, gt = true; end
        end
        if ge && gt, dom{i} = names{j}; break; end
    end
end
end

function notes = local_notes(mt, S, ranked, names)
notes = repmat({''}, 1, numel(names));
for i = find(ranked)
    on = find([mt.on]);
    Si = S(on, i);  Sr = S(on, ranked);  same = all(abs(Sr - Si) < 1e-9, 2);
    best = on(Si >= 0.999 & ~same);
    worst = on(Si <= min(Sr, [], 2) + 1e-9 & Si < 0.95 & ~same);   % only if clearly behind the best
    s = '';
    if ~isempty(best), s = ['best at: ' strjoin(lower({mt(best).name}), ', ')]; end
    if ~isempty(worst), if ~isempty(s), s = [s '.  ']; end;  s = [s 'weakest at: ' strjoin(lower({mt(worst).name}), ', ')]; end
    notes{i} = s;
end
end

function local_csv(file, mt, names, catS, cats, total, dom)
fid = fopen(file, 'w');
fprintf(fid, 'measure,category,unit,better,%s\n', strjoin(names, ','));
for j = 1:numel(mt)
    if mt(j).dir > 0, b = 'higher'; else, b = 'lower'; end
    fprintf(fid, '"%s",%s,%s,%s,%s\n', mt(j).name, mt(j).cat, mt(j).unit, b, strjoin(arrayfun(@(v) sprintf('%.6g', v), mt(j).values, 'UniformOutput', false), ','));
end
for q = 1:numel(cats)
    fprintf(fid, '"score: %s",score,0-100,higher,%s\n', cats{q}, strjoin(arrayfun(@(v) sprintf('%.1f', 100*v), catS(q,:), 'UniformOutput', false), ','));
end
fprintf(fid, '"total score (default weights)",score,0-100,higher,%s\n', strjoin(arrayfun(@(v) sprintf('%.1f', 100*v), total, 'UniformOutput', false), ','));
fprintf(fid, '"beaten on every measure by",info,,,%s\n', strjoin(dom, ','));
fclose(fid);
end

function rgb = local_col(s)
% red (0) -> amber (0.5) -> green (1), light tones
if isnan(s), rgb = [0.93 0.93 0.93]; return; end
h = 120 * s / 360;  l = 0.83;  sat = 0.55;
q = l + sat - l*sat;  pp = 2*l - q;  t = h + [1/3 0 -1/3];  t = mod(t, 1);  rgb = zeros(1, 3);
for i = 1:3
    if t(i) < 1/6, rgb(i) = pp + (q - pp)*6*t(i);
    elseif t(i) < 1/2, rgb(i) = q;
    elseif t(i) < 2/3, rgb(i) = pp + (q - pp)*(2/3 - t(i))*6;
    else, rgb(i) = pp; end
end
end

function local_pdf(base, mt, names, ranked, S, catS, cats, w, total, dom, notes, lim, runName, lt, c)
ink = [0.1 0.1 0.1];  sub = [0.35 0.35 0.35];  n = numel(names);  nm = numel(mt);
%% page 1: colour-coded table
f = figure('Color', 'w', 'Units', 'centimeters', 'Position', [1 1 29.7 21], 'Visible', 'off');
try, theme(f, 'light'); catch, end
annotation(f, 'textbox', [0.02 0.94 0.96 0.05], 'String', ['Design scorecard - ' runName], 'EdgeColor', 'none', ...
    'FontSize', 17, 'FontWeight', 'bold', 'Color', ink, 'Interpreter', 'none');
annotation(f, 'textbox', [0.02 0.905 0.96 0.04], 'String', sprintf(['Green = best of the top designs on that measure, red = %.0f %% or more ' ...
    'worse (fixed references for unevenness: 100 %%, skin slack: 5 %%). Forces: %s. Original: for reference, not ranked. %s = best.'], ...
    100*c.scale, lt, char(9733)), 'EdgeColor', 'none', 'FontSize', 9, 'Color', sub, 'Interpreter', 'none');
ax = axes(f, 'Position', [0.02 0.02 0.96 0.87]);  axis(ax, 'off');  hold(ax, 'on');
cats1 = unique({mt.cat}, 'stable');  nr = nm + numel(cats1) + 1;
x0 = 0;  wN = 3.2;  wU = 0.6;  wc = (10 - wN - wU) / n;
xlim(ax, [0 10]);  ylim(ax, [0 nr]);  set(ax, 'YDir', 'reverse');
y = 0.5;
text(ax, x0 + 0.05, y, 'Measure', 'FontWeight', 'bold', 'FontSize', 9);
text(ax, x0 + wN + 0.05, y, 'Unit', 'FontWeight', 'bold', 'FontSize', 9);
for i = 1:n
    text(ax, wN + wU + (i - 0.5)*wc, y, names{i}, 'FontWeight', 'bold', 'FontSize', 9, 'HorizontalAlignment', 'center', ...
        'Color', ink*ranked(i) + sub*~ranked(i));
end
y = y + 1;
for q = 1:numel(cats1)
    patch(ax, [0 10 10 0], y + [-0.5 -0.5 0.5 0.5], [0.88 0.90 0.95], 'EdgeColor', 'none');
    text(ax, 0.05, y, cats1{q}, 'FontWeight', 'bold', 'FontSize', 9);  y = y + 1;
    for j = find(strcmp({mt.cat}, cats1{q}))
        text(ax, 0.05, y, mt(j).name, 'FontSize', 8.5);  text(ax, wN + 0.05, y, mt(j).unit, 'FontSize', 8.5, 'Color', sub);
        vr = mt(j).values(ranked);  if mt(j).dir > 0, bv = max(vr); else, bv = min(vr); end
        for i = 1:n
            xl = wN + wU + (i-1)*wc;  col = local_col(S(j,i));  if ~ranked(i), col = 0.5*col + 0.5*[1 1 1]; end
            patch(ax, xl + [0.03 wc-0.03 wc-0.03 0.03], y + [-0.45 -0.45 0.45 0.45], col, 'EdgeColor', 'none');
            s = sprintf(['%.' num2str(mt(j).dec) 'f'], mt(j).values(i));
            if ranked(i) && abs(mt(j).values(i) - bv) < 1e-9*max(1, abs(bv)), s = [s ' ' char(9733)]; end
            text(ax, xl + wc/2, y, s, 'FontSize', 8.5, 'HorizontalAlignment', 'center', 'Color', ink);
        end
        y = y + 1;
    end
end
exportgraphics(f, [base '.pdf'], 'ContentType', 'vector');  close(f);

%% page 2: ranking and notes
f = figure('Color', 'w', 'Units', 'centimeters', 'Position', [1 1 29.7 21], 'Visible', 'off');
try, theme(f, 'light'); catch, end
annotation(f, 'textbox', [0.02 0.94 0.96 0.05], 'String', ['Ranking with the default weights - ' runName], 'EdgeColor', 'none', ...
    'FontSize', 17, 'FontWeight', 'bold', 'Color', ink, 'Interpreter', 'none');
ws = strjoin(arrayfun(@(q) sprintf('%s %g', cats{q}, w(q)), 1:numel(cats), 'UniformOutput', false), ', ');
annotation(f, 'textbox', [0.02 0.905 0.96 0.04], 'String', ['Weights (scorecard_settings.m): ' ws ...
    '.  Bars: each category''s share of the total score (0-100). Move the weights in design_scorecard.html.'], ...
    'EdgeColor', 'none', 'FontSize', 9, 'Color', sub, 'Interpreter', 'none');
rk = find(ranked);  [~, o2] = sort(total(rk), 'descend');  rk = rk(o2);
ax = axes(f, 'Position', [0.10 0.40 0.62 0.48]);  hold(ax, 'on');
contrib = (catS(:, rk) .* w(:) / sum(w))' * 100;  contrib(isnan(contrib)) = 0;
hb = barh(ax, contrib, 'stacked');
cl = [47 111 176; 224 123 40; 58 154 91; 192 65 59; 128 99 184; 140 96 70; 212 106 166; 122 127 134] / 255;   % same as the page
for q = 1:numel(hb), hb(q).FaceColor = cl(mod(q-1, 8)+1,:);  hb(q).EdgeColor = 'w'; end
set(ax, 'YTick', 1:numel(rk), 'YTickLabel', names(rk), 'YDir', 'reverse', 'Color', 'w', 'XColor', ink, 'YColor', ink, 'FontSize', 10);
xlim(ax, [0 100]);  xlabel(ax, 'Total score (0-100)');  grid(ax, 'on');  box(ax, 'off');
for i = 1:numel(rk), text(ax, 100*total(rk(i)) + 1, i, sprintf('%.0f', 100*total(rk(i))), 'FontWeight', 'bold', 'FontSize', 10); end
lg = legend(ax, cats, 'Location', 'eastoutside');  set(lg, 'TextColor', ink, 'Color', 'w');
L = {};
for i = rk
    s = sprintf('%s (%.0f): %s', names{i}, 100*total(i), notes{i});
    if ~isempty(dom{i}), s = [s sprintf('.  Beaten on every measure by %s.', dom{i})]; end
    if ~isempty(lim{i}), s = [s '.  At limits: ' strjoin(lim{i}, '; ')]; end
    L{end+1} = s; %#ok<AGROW>
end
annotation(f, 'textbox', [0.03 0.03 0.94 0.29], 'String', L, 'EdgeColor', [0.85 0.85 0.85], 'FontSize', 10, ...
    'Color', ink, 'Interpreter', 'none', 'BackgroundColor', [0.98 0.98 0.98], 'FitBoxToText', 'off');
exportgraphics(f, [base '.pdf'], 'ContentType', 'vector', 'Append', true);
close(f);
end
