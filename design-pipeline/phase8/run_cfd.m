function run_cfd(k, source_run, sets)
% RUN_CFD  Phase 8: airflow around one Phase 3 design with Ansys Fluent.
%   run_cfd(1, 'run_011', 'shapes')       only draws and checks the wing shapes (seconds, Fluent is not opened)
%   run_cfd(1, 'run_011', 'check_tools')  makes one mesh and applies the settings in Fluent, without solving
%   run_cfd(1, 'run_011', 'mesh_check')   runs one set of cases from cfd_settings.m
%   run_cfd(1, 'run_011')                 runs s.default_sets
% Needs the poses file of that design: run export_fusion(k, run) in phase7 first (run_pipeline does).
% Fluent opens by itself. Close any other Fluent window first: the Student licence opened only one at a time here.
% A finished case is skipped, so the same command carries on after a stop. Settings: cfd_settings.m. See README.md.
if nargin < 2, error('Say which design and run: run_cfd(1, ''run_011'').'); end
s = cfd_settings();
if nargin < 3 || isempty(sets), sets = s.default_sets; end
if ischar(sets) || isstring(sets), sets = cellstr(sets); end
shapes_only = isequal(sets, {'shapes'});
flag = '';
if isequal(sets, {'check_tools'}), sets = {'mesh_check'}; flag = ' --setup-only'; end

here = fileparts(mfilename('fullpath'));
p7 = fullfile(here, '..', 'phase7');
d = dir(fullfile(p7, 'results', ['from_' source_run '*'], sprintf('design_%d', k), 'poses.json'));
if isempty(d), error('No poses file for %s design %d. In phase7, run export_fusion(%d, ''%s'') first.', source_run, k, k, source_run); end
if numel(d) > 1, error('%s matches %d runs in phase7\\results. Give the full run name.', source_run, numel(d)); end
[~, from] = fileparts(fileparts(d.folder));

job = rmfield(s, {'python_exe', 'sets', 'default_sets', 'landing', 'cruise'});
job.poses_file   = fullfile(d.folder, d.name);
job.airfoil_file = fullfile(p7, 'data', 'sc20414.dat');
job.out_dir      = fullfile(here, 'results', from, sprintf('design_%d', k));
job.cases = {};
if ~shapes_only
    for i = 1:numel(sets)
        if ~isfield(s.sets, sets{i})
            error('Unknown case set ''%s''. Choose from: shapes, check_tools, %s.', sets{i}, strjoin(fieldnames(s.sets)', ', '));
        end
        q = s.sets.(sets{i});  f = s.(q.flow);
        for m = q.meshes
            for fl = q.flaps
                for a = q.alphas
                    job.cases{end+1} = struct('flow', q.flow, 'flap', fl, 'alpha', a, 'mesh', m{1}, ...
                        'mach', f.mach, 're', f.re, 'T_K', f.T_K, 'turbulence', s.turbulence);
                end
            end
        end
    end
end
if ~isfolder(job.out_dir), mkdir(job.out_dir); end
jf = fullfile(job.out_dir, 'job.json');
fid = fopen(jf, 'w');  fprintf(fid, '%s', jsonencode(job));  fclose(fid);
fprintf('Phase 8: %s design %d, %d case(s)\n', from(6:end), k, numel(job.cases));
st = system(sprintf('"%s" -u "%s" "%s"%s', s.python_exe, fullfile(here, 'cfd_run.py'), jf, flag));
if st ~= 0, error('Phase 8 stopped with a problem (see the messages above). Finished cases are kept.'); end
end
