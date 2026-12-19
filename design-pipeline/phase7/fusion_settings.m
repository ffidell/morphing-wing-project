function s = fusion_settings()
% FUSION_SETTINGS  Every setting of Phase 7 (Fusion build of one design). Edit here, then run export_fusion.

%% ---- Where the designs come from --------------------------------------------------------
s.phase3_dir = fullfile(fileparts(mfilename('fullpath')), '..', 'phase3');   % Phase 3 code and results
s.source_run = '';         % '' = newest Phase 3 run with a top_designs.csv, or a name such as 'run_011'
                           % (export_fusion(k, 'run_011') overrides this for one call)

%% ---- Poses written for Fusion -------------------------------------------------------------
s.deltas_deg = -2:0.5:30;  % flap angles in the poses file (the Fusion scripts build 0, 10, 20, 30, -2 from it)
s.n_digits   = 2;          % rounding of every coordinate [mm]

%% ---- Small 1:5.5 model in phase7m (optional) ---------------------------------------------------------
% After the export, run the small-model Python scripts: export_fus_all.py (writes fus_data.json for
% BuildModel in phase7m) and clash.py (clash check -2..30 deg). Needs Python 3 with numpy and shapely.
s.run_small_model = true;
s.auto_install = true;      % install numpy and shapely with pip the first time if they are missing
s.python_exe = fullfile(getenv('LOCALAPPDATA'), 'Programs', 'Python', 'Python313', 'python.exe');
if ~isfile(s.python_exe), s.python_exe = 'python'; end
end
