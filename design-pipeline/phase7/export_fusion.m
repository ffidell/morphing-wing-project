function out = export_fusion(k, source_run)
% EXPORT_FUSION  Phase 7: write the poses file that the Fusion scripts build from, for one Phase 3 design.
%   export_fusion(k)              top design k of the newest Phase 3 run that has a top_designs.csv
%   export_fusion(k, 'run_011')   top design k of that run
% Output: phase7\results\from_<run>\design_<k>\poses.json (same format as data/poses_run_011_design_1.json)
%         and phase7\current_design.json, which tells both Fusion scripts which poses file to use.
% Then, if s.run_small_model: regenerates the 1:5.5 model data in phase7m (fus_data.json) and runs its clash check.
% Last step, in Fusion: Shift+S > Scripts > BuildFlap (full size, phase7) or BuildModel (1:5.5, phase7m) > Run.
% Settings: fusion_settings.m. See README.md.
if nargin < 1
    error('Say which design: export_fusion(1) ... export_fusion(5).');
end
s = fusion_settings();
if nargin < 2 || isempty(source_run), source_run = s.source_run; end
here = fileparts(mfilename('fullpath'));
p3 = char(java.io.File(s.phase3_dir).getCanonicalPath());
addpath(p3);
p = mw_params();  o = mw_opt_settings();
if isempty(source_run), rd = mw_find_result('top_designs.csv');
else, rd = mw_run_path(fullfile(p3, 'results'), source_run); end
[~, runName] = fileparts(rd);

%% ---- The design ----------------------------------------------------------------------------
[T, tn] = mw_readcsv(fullfile(rd, 'top_designs.csv'));
if k < 1 || k > size(T, 1), error('%s\\top_designs.csv has %d designs; k must be 1..%d.', runName, size(T, 1), size(T, 1)); end
x = zeros(1, numel(o.names));
for i = 1:numel(o.names), x(i) = T(k, strcmp(tn, o.names{i})); end
p = mw_apply_design(p, x);
G = mw_setup(p);
Mh = mw_evaluate(p, o, 'full');
if isempty(Mh.hw), error('Design %d: the hardware could not be sized (%s).', k, Mh.reason); end
Hw = Mh.hw;

%% ---- Poses ---------------------------------------------------------------------------------
r = @(v) round(v, s.n_digits);
pt = @(v) {r(v)};                                   % one point -> [[x, y]] in JSON, as the Fusion scripts expect
dl = s.deltas_deg;
poses = cell(1, numel(dl));
for i = 1:numel(dl)
    S = mw_pose(G, dl(i));
    if ~S.ok, error('Design %d cannot reach %+g deg.', k, dl(i)); end
    K = mw_skin(G, S);
    q = struct();
    for nm = {'A','B','O','C','P','D','T','E'}, q.(nm{1}) = pt(S.(nm{1})); end
    q.flexUp = r(K.flexUp);
    q.flexLo = r(K.flexLo);
    nt = size(K.tail, 1) / 2;
    q.tailUp = r(K.tail(1:nt, :));
    q.tailLo = r(K.tail(nt+1:end, :));
    poses{i} = q;
end

J = struct();
J.source = sprintf('%s, top design %d, exported by phase7/export_fusion.m on %s; design vector [%s]; lugR/linkW from mw_hardware', ...
    runName, k, datestr(now, 'yyyy-mm-dd HH:MM'), strjoin(arrayfun(@(v) sprintf('%.6g', v), x, 'UniformOutput', false), ' '));
J.units = 'mm';
J.deltas = dl;
J.lugR = r(Hw.lugR(:)');
J.lugNames = {'A','B','O','P','D','C','T','E'};
J.linkW = r(Hw.linkWidth(:)');
J.linkNames = {'AB','OB','OP','BP','PD','CD','DT','PT','PE'};
J.poses = poses;

od = fullfile(here, 'results', ['from_' runName], sprintf('design_%d', k));
if ~isfolder(od), mkdir(od); end
pf = fullfile(od, 'poses.json');
fid = fopen(pf, 'w');  fprintf(fid, '%s', jsonencode(J));  fclose(fid);

% Pointer read by both Fusion scripts (path relative to this folder, forward slashes)
rel = strrep(pf(numel(here)+2:end), '\', '/');
C = struct('poses_file', rel, 'run', runName, 'design', k, 'exported', datestr(now, 'yyyy-mm-dd HH:MM'));
fid = fopen(fullfile(here, 'current_design.json'), 'w');  fprintf(fid, '%s', jsonencode(C));  fclose(fid);
fprintf('Phase 7: %s design %d -> %s\n', runName, k, rel);

%% ---- Small 1:5.5 model -----------------------------------------------------------------------
out.poses_file = pf;  out.small_ok = [];
if s.run_small_model
    gd = fullfile(here, '..', 'phase7m', 'geometry scripts');
    % The 1:5.5 geometry scripts need numpy and shapely. If they are missing, install them once (s.auto_install).
    if system(sprintf('"%s" -c "import numpy, shapely"', s.python_exe)) ~= 0 && s.auto_install
        fprintf('Installing numpy and shapely for %s (one time only, about a minute)...\n', s.python_exe);
        system(sprintf('"%s" -m pip install --user numpy shapely', s.python_exe));
    end
    [st, msg] = system(sprintf('cd /d "%s" && "%s" export_fus_all.py', gd, s.python_exe));
    if st, warning('export_fus_all.py failed:\n%s', msg); out.small_ok = false;
    else
        [st, msg] = system(sprintf('cd /d "%s" && "%s" clash.py', gd, s.python_exe));
        fprintf('%s\n', strtrim(msg));
        out.small_ok = (st == 0);
        if st, warning('clash.py reported a problem (see above).'); end
    end
end
fprintf('Next, in Fusion: Shift+S > Scripts > BuildFlap (full size, phase7) or BuildModel (1:5.5, phase7m) > Run.\n');
end
