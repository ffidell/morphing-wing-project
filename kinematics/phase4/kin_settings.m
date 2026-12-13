function k = kin_settings()
% KIN_SETTINGS  Every setting of Phase 4 (kinematics of the top designs). Edit here, then run run_kinematics.

%% ---- Where the designs come from --------------------------------------------------------
k.phase3_dir = fullfile(fileparts(mfilename('fullpath')), '..', 'phase3');   % Phase 3 code and results
k.source_run = '';         % '' = newest Phase 3 run with a top_designs.csv, or a name such as 'run_004'.
                           % A name starting 'mrun_' (e.g. 'mrun_001') reads a Phase 3m physical-model run instead
k.phase3m_dir = fullfile(fileparts(mfilename('fullpath')), '..', 'phase3m');  % Phase 3m results (mrun_ names)
k.phase3p_dir = fullfile(fileparts(mfilename('fullpath')), '..', 'phase3p');  % Phase 3p results (prun_ names, 2 Dec 2026)
k.n_designs  = 5;          % how many top designs (rows of top_designs.csv)
k.include_original = true; % also analyse the original linkage (Phase 3 baseline = the hand sheet x 5.7)

%% ---- Flap angles ---------------------------------------------------------------------------
k.delta_range_deg = [];    % [] = the Phase 3 working range (p.sweep: -2 to +30 deg), or e.g. [-2 30]
k.delta_step_deg  = 0.5;   % step of the sweep
k.sheet_delta_deg = 30;    % pose drawn on the kinematics sheet (angles are zero at neutral, so not 0)
k.table_deltas_deg = [-2 0 10 20 30];   % angles listed in the LaTeX results table

%% ---- Dead-point search beyond the working range -----------------------------------------
k.dead_max_deg  = 180;     % search up to this flap angle (far past any real flap travel: it only measures the margin)
k.dead_step_deg = 0.25;    % search step (the dead point is then found to 0.01 deg by bisection)

%% ---- Solver ----------------------------------------------------------------------------------
k.newton_tol   = 1e-12;    % relative step size at which Newton stops
k.newton_maxit = 50;
end
