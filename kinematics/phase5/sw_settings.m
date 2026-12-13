function s = sw_settings()
% SW_SETTINGS  Every setting of Phase 5 (SolidWorks assembly of one design). Edit here, then run run_solidworks.

%% ---- Where the designs come from --------------------------------------------------------
s.phase3_dir = fullfile(fileparts(mfilename('fullpath')), '..', 'phase3');   % Phase 3 code and results
s.source_run = '';         % '' = newest Phase 3 run with a top_designs.csv, or a name such as 'run_004'
                           % (run_solidworks(k, 'run_004') overrides this for one call)

%% ---- Python that drives SolidWorks -------------------------------------------------------
% Must have pywin32 (import win32com). Uses the standard Windows install of Python 3.13 (x64, which has pywin32)
% if it is there, otherwise "python" on the PATH. Put a full path here to use another Python.
s.python_exe = fullfile(getenv('LOCALAPPDATA'), 'Programs', 'Python', 'Python313', 'python.exe');
if ~isfile(s.python_exe), s.python_exe = 'python'; end

%% ---- Poses checked and drawn -------------------------------------------------------------
% The script drives the slider to these flap angles, reads the tail angle back from SolidWorks and compares
% it with Phase 3. The ends of the Phase 3 working range (p.sweep) are always added, and images are saved
% at the two ends and at 0 deg.
s.check_deltas_deg = [0 10 20];

%% ---- Model ---------------------------------------------------------------------------------
s.slider_x0_mm = 1000;     % the slider part is drawn this far off its true position, so the Drive_slider
                           % distance never changes sign (Drive_slider = this + slider travel from 0 deg)
end
