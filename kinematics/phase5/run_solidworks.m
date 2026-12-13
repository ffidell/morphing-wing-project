function run_solidworks(k, source_run)
% RUN_SOLIDWORKS  Phase 5: build one Phase 3 design as a draggable SolidWorks assembly.
%   run_solidworks(k)              top design k of the newest Phase 3 run that has a top_designs.csv
%   run_solidworks(k, 'run_004')   top design k of that run
%   run_solidworks(0)              the original linkage (Phase 3 baseline)
% Run it after run_report. SolidWorks should be open (if it is not, the script starts it). About a minute.
% Output: phase5\results\from_<run>\design_<k>\ (parts, assembly, pose images, drive_values.csv).
% Settings: sw_settings.m. See README.md.
if nargin < 1
    error('Say which design: run_solidworks(1) ... run_solidworks(5), or run_solidworks(0) for the original linkage.');
end
s = sw_settings();
if nargin < 2 || isempty(source_run), source_run = s.source_run; end
here = fileparts(mfilename('fullpath'));
p3 = char(java.io.File(s.phase3_dir).getCanonicalPath());
addpath(p3);
p = mw_params();  o = mw_opt_settings();
if isempty(source_run), rd = mw_find_result('top_designs.csv');
else, rd = mw_run_path(fullfile(p3, 'results'), source_run); end   % 'run_009' finds run_009_rubber_slot
[~, runName] = fileparts(rd);

%% ---- The design ----------------------------------------------------------------------------
if k == 0
    x = o.x0;  label = 'Original linkage';  tag = 'original';  prefix = 'Original';
else
    [T, tn] = mw_readcsv(fullfile(rd, 'top_designs.csv'));
    if k > size(T, 1), error('%s\\top_designs.csv has only %d designs.', runName, size(T, 1)); end
    x = zeros(1, numel(o.names));
    for i = 1:numel(o.names), x(i) = T(k, strcmp(tn, o.names{i})); end
    label = sprintf('Design %d', k);  tag = sprintf('design_%d', k);
    prefix = sprintf('R%s_D%d', strrep(mw_run_short(runName), 'run_', ''), k);
end
p = mw_apply_design(p, x);
G = mw_setup(p);
Mh = mw_evaluate(p, o, 'full');
if isempty(Mh.hw), error('%s: the hardware could not be sized (%s), so there are no pin and lug sizes to draw.', label, Mh.reason); end
Hw = Mh.hw;

%% ---- Poses: neutral, and the check angles ----------------------------------------------------------
S = mw_pose(G, 0);
dr = [p.sweep.delta_min_deg, p.sweep.delta_max_deg];
ck = unique([dr(1), s.check_deltas_deg(s.check_deltas_deg > dr(1) & s.check_deltas_deg < dr(2)), dr(2)]);
c = zeros(numel(ck), 2);
for i = 1:numel(ck)
    Si = mw_pose(G, ck(i));
    if ~Si.ok, error('%s cannot reach %+g deg.', label, ck(i)); end
    c(i,:) = [ck(i), Si.A(1)];
end

%% ---- Tail fitting (option B: link 4 and the tail are one plate, p.fit.rigid_tail) -------------------------
% Bars D-T, P-T and P-E stop where they enter the plate; the plate outline comes from mw_tail_fitting (the
% shape that stays under the belt at every angle of the sweep).
fit = [];  trim = struct();
if isfield(p.fit, 'rigid_tail') && p.fit.rigid_tail
    Sop = arrayfun(@(d) mw_pose(G, d), linspace(dr(1), dr(2), p.sweep.n_points), 'UniformOutput', false);
    TF = mw_tail_fitting(G, p, Sop, Hw);
    fit = TF.poly;
    bars = {'DT', 'D', 'T'; 'PT', 'P', 'T'; 'PE', 'P', 'E'};
    for i = 1:3
        a = S.(bars{i,2});  b = S.(bars{i,3});  u = (b - a) / norm(b - a);
        trim.(bars{i,1}) = b - (p.fit.tail_trim_mm - 3) * u;   % 3 mm into the plate so the two join
    end
    fprintf('Tail fitting: fit ratio %.2f (>= 1 passes), outer edges pulled in by %.1f / %.1f / %.1f mm (D-T, P-T, P-E)\n', ...
        TF.ratio, TF.pullIn);
end

%% ---- geometry.json for sw_build.py ------------------------------------------------------------------------
od = fullfile(here, 'results', ['from_' runName], tag);
if ~exist(od, 'dir'), mkdir(od); end
g = struct();
g.label = label;  g.run = runName;  g.prefix = prefix;  g.slider_x0 = s.slider_x0_mm;
g.pins = struct('A', S.A, 'B', S.B, 'O', S.O, 'C', S.C, 'P', S.P, 'D', S.D, 'T', S.T, 'E', S.E);
g.hole_D = Hw.hole_D;  g.lugR = Hw.lugR;  g.linkWidth = Hw.linkWidth;
g.Ax_range = [c(1,2), c(end,2)];
g.check = c;
g.fitting = fit;  g.trim = trim;
g.tailUp = G.tailUp;  g.tailLo = G.tailLo;  g.up = G.up;  g.lo = G.lo;
fid = fopen(fullfile(od, 'geometry.json'), 'w');  fprintf(fid, '%s', jsonencode(g));  fclose(fid);

% Drive_slider values for exact poses (every 2 deg plus the check angles)
dd = unique([dr(1):2:dr(2), ck]);
fid = fopen(fullfile(od, 'drive_values.csv'), 'w');
fprintf(fid, 'flap_deg,Drive_slider_mm,slider_travel_from_0deg_mm\n');
for d = dd
    Si = mw_pose(G, d);
    if Si.ok, fprintf(fid, '%g,%.3f,%.3f\n', d, s.slider_x0_mm + Si.A(1) - S.A(1), Si.A(1) - S.A(1)); end
end
fclose(fid);

%% ---- Build in SolidWorks --------------------------------------------------------------------------------
[pyErr, ~] = system(sprintf('"%s" -c "import win32com.client"', s.python_exe));
if pyErr, error('Python with pywin32 not found (tried %s; set s.python_exe in sw_settings.m).', s.python_exe); end
fprintf('Phase 5: %s of %s -> SolidWorks (about a minute)\n', label, runName);
cmd = sprintf('"%s" "%s" "%s"', s.python_exe, fullfile(here, 'sw_build.py'), od);
[st, out] = system(cmd);
fprintf('%s', out);
if st ~= 0, error('The SolidWorks build failed (see the messages above).'); end
fprintf('Saved in %s\nOpen %s_Assembly.SLDASM. Drive_slider values: drive_values.csv\n', od, prefix);
end
