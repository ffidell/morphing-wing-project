function s = m6_settings()
% M6_SETTINGS  Settings of Phase 6 (the scaled physical model in SolidWorks). Edit here, then run run_model.
% Everything you may want to change AFTER the model is built (scale, hardware toggle, thicknesses, clearances)
% is in the model's own model_parameters.txt instead: edit it, then Ctrl+Q in SolidWorks.

%% ---- Where the design comes from ----------------------------------------------------------
s.phase3_dir = fullfile(fileparts(mfilename('fullpath')), '..', 'phase3');   % Phase 3 code and results
s.source_run = 'mrun_006'; % run to read top_designs.csv from ('' = newest Phase 3 run that has one). 18 Dec 2026: was run_006
                           % (not published); mrun_006 = the recommended 1:5.5 model design, belt skin, on GitHub.
                           % A name starting 'mrun_' reads a Phase 3m physical-model run: it is already model size,
                           % so s.scale (and bolt_min, pin_clear, rim, skin_t, fit_clear, n_mech) come from that run
s.phase3m_dir = fullfile(fileparts(mfilename('fullpath')), '..', 'phase3m');   % Phase 3m results (mrun_ names)

%% ---- Python that drives SolidWorks -------------------------------------------------------
% Needs pywin32. Uses the standard Windows install of Python 3.13 if it is there, otherwise "python" on the PATH.
s.python_exe = fullfile(getenv('LOCALAPPDATA'), 'Programs', 'Python', 'Python313', 'python.exe');
if ~isfile(s.python_exe), s.python_exe = 'python'; end

%% ---- Starting values written into model_parameters.txt -----------------------------------
s.scale       = 1/5;       % model size / full size (ignored for mrun_ designs: they are already model size)
s.fix_hw      = 0;         % 1 = every bolt is bolt_fixed; 0 = scaled Phase 3 pin, snapped to the nearest M size
s.bolt_fixed  = 5;         % bolt size used when fix_hw = 1 [M]
s.bolt_min    = 3;         % smallest bolt when snapping [M] (was 5 until 13 Dec 2026)
s.pin_clear   = 0.2;       % hole = bolt diameter + this [mm]
s.rim         = 2;         % material left round each hole [mm] (small lugs, no bushings)
s.skin_t      = 1.5;       % TPU skin thickness [mm]
s.slot_gap    = 0.5;       % clearance each side of the skin in its slot [mm]
s.shell_t     = 2;         % wall of the fixed front section and of the slot guides [mm]
s.tail_t      = 2;         % wall of the tail shell [mm]
s.fit_clear   = 1;         % clearance between the link-4 / tail plate and the skins [mm]
s.layer_gap   = 1;         % gap between link layers (washer) [mm]
s.ground_t    = 3;         % thickness assumed for your ground plates either side of each mechanism [mm]
s.n_mech      = 2;         % mechanisms along the span (each carries 1 m of span at full size)
s.make_bolts  = false;     % true = also build a bolt + nut part per pin and put them in the assembly (slow);
                           % false = holes and axes only (13 Dec 2026, Fidel)

%% ---- Geometry detail ------------------------------------------------------------------------
s.config_deltas = [-2 0 10 20 30];  % skin configurations (flap angles, deg)
s.rib_frac      = 0.40;    % link-4 tail rib runs this fraction of the tail chord aft of the tail face
s.n_fix         = 30;      % points per surface on the fixed front section
s.n_flex        = 9;       % points on each flexible skin curve
s.n_slot        = 8;       % points along each slot path
s.belt_clamp_mm = 15;      % belt skin (13 Dec 2026): length of belt clamped inside the fixed skin at 70 % chord,
                           % model mm (the belt tongue sits under the shell, a clamp plate under it)
end
