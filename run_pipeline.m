function run_pipeline(varargin)
% RUN_PIPELINE  The whole workflow for one design, phase by phase:
%   Phase 3 search (optional) -> Phase 4 kinematics -> Phase 5 SolidWorks (optional) -> Phase 7 Fusion export
%   (full size + 1:5.5 model data) -> Phase 8 CFD in Ansys Fluent (optional) -> Phase 3m + Phase 6 re-optimised physical model (optional).
%   run_pipeline                              run_011 Design 1, no search, no SolidWorks
%   run_pipeline('design', 2)                 Design 2 of run_011
%   run_pipeline('search', true)              run the Phase 3 search first (run_all, 30-60 min), then use its newest run
%   run_pipeline('run', 'run_012')            another existing Phase 3 run
%   run_pipeline('solidworks', true)          also build the Phase 5 SolidWorks assembly (SolidWorks + pywin32)
%   run_pipeline('model', true)               also re-optimise the design for the 1:5.5 physical model (Phase 3m,
%                                             follow mode) and build that in SolidWorks (Phase 6, about an hour)
%   run_pipeline('cfd', true)                 also run the airflow around the design in Ansys Fluent (Phase 8): the case
%                                             sets in s.default_sets of phase8/cfd_settings.m. Or name one: 'cfd', 'landing'
% Options combine, e.g. run_pipeline('search', true, 'solidworks', true, 'model', true).
% The last step, building in Fusion, is done in Fusion itself (it prints how).
o = struct('search', false, 'run', 'run_011', 'design', 1, 'solidworks', false, 'model', false, 'model_mode', 'follow', 'cfd', false);
for i = 1:2:numel(varargin)
    if ~isfield(o, lower(varargin{i})), error('Unknown option ''%s''.', varargin{i}); end
    o.(lower(varargin{i})) = varargin{i+1};
end
root = fileparts(mfilename('fullpath'));
K = fullfile(root, 'design-pipeline');
here0 = pwd;  c = onCleanup(@() cd(here0));

if o.search
    fprintf('\n=== Phase 3: design search (run_all) ===\n');
    cd(fullfile(K, 'phase3'));  run_all;
    [~, o.run] = fileparts(mw_find_result('top_designs.csv'));   % the run just made
end
fprintf('\nUsing %s, design %d\n', o.run, o.design);

fprintf('\n=== Phase 4: kinematics of design %d ===\n', o.design);
cd(fullfile(K, 'phase4'));  run_kinematics(o.design, o.run);

if o.solidworks
    fprintf('\n=== Phase 5: SolidWorks assembly ===\n');
    cd(fullfile(K, 'phase5'));  run_solidworks(o.design, o.run);
end

fprintf('\n=== Phase 7: Fusion export (full size + 1:5.5 model data) ===\n');
cd(fullfile(K, 'phase7'));  export_fusion(o.design, o.run);

if ischar(o.cfd) || isstring(o.cfd) || iscell(o.cfd) || o.cfd
    fprintf('\n=== Phase 8: airflow around design %d (Ansys Fluent) ===\n', o.design);
    cd(fullfile(K, 'phase8'));
    if islogical(o.cfd) || isnumeric(o.cfd), run_cfd(o.design, o.run); else, run_cfd(o.design, o.run, o.cfd); end
end

if o.model
    fprintf('\n=== Phase 3m: re-optimise design %d for the 1:5.5 physical model (%s mode) ===\n', o.design, o.model_mode);
    cd(fullfile(K, 'phase3m'));
    rd = run_model_search('', 'follow_run', o.run, 'follow_design', o.design, 'mode', o.model_mode);
    [~, mrun] = fileparts(rd);
    fprintf('\n=== Phase 6: SolidWorks physical model of %s design 1 ===\n', mrun);
    cd(fullfile(K, 'phase6'));  run_model(1, mrun);
end

fprintf('\nDone. Last step in Fusion: Shift+S > Scripts and Add-Ins > BuildFlap (full size, phase7) or BuildModel (1:5.5, phase7m) > Run.\n');
end
