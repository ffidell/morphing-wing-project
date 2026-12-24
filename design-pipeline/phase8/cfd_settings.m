function s = cfd_settings()
% CFD_SETTINGS  Every setting of Phase 8 (Ansys Fluent). Edit here, then run run_cfd.

%% ---- Licence ------------------------------------------------------------------------------
s.licence = 'student';      % 'student' or 'full'.
                            % student: Ansys Student 2026 R1, up to s.cores_student cores and s.max_cells_student cells
                            % full:    UNTESTED. Only uses more cores for now. The hybrid turbulence run at +30 deg
                            %          (3D slice) that needs a full licence is not written yet.
s.fluent_version    = '26.1';
s.cores_student     = 4;
s.cores_full        = 8;
s.max_cells_student = 1e6;  % from memory, not checked against Ansys: the run stops before solving a bigger mesh

%% ---- What run_cfd solves when no set is named -------------------------------------------------
s.default_sets = {'mesh_check'};   % any of the names in s.sets below, e.g. {'landing', 'cruise'}

%% ---- Flow conditions ----------------------------------------------------------------------------
% The pressure follows from Mach, Reynolds number and temperature (Reynolds numbers as p.xfoil.Re in Phase 3).
s.landing = struct('mach', 0.2,   're', 18e6, 'T_K', 288.15);   % sea level
s.cruise  = struct('mach', 0.707, 're', 22e6, 'T_K', 218.8);    % Mach normal to the 25 deg sweep
s.turbulence = 'sst';              % 'sst' (k-omega SST) or 'sa' (Spalart-Allmaras, the second model for the checks)

%% ---- Case sets ------------------------------------------------------------------------------------
% flow, flap angles [deg], wing angles [deg], mesh levels. Every combination is one run; finished runs are skipped.
s.sets.coarse_only   = struct('flow', 'landing', 'flaps', 30, 'alphas', 4, 'meshes', {{'coarse'}});
s.sets.mesh_check    = struct('flow', 'landing', 'flaps', 30, 'alphas', 4, 'meshes', {{'coarse', 'medium', 'fine'}});
s.sets.landing       = struct('flow', 'landing', 'flaps', [-2 0 5 10 15 20 25 30], 'alphas', 0:4:12, 'meshes', {{'medium'}});
s.sets.landing_stall = struct('flow', 'landing', 'flaps', [0 10 20 30], 'alphas', 16, 'meshes', {{'medium'}});
s.sets.cruise        = struct('flow', 'cruise', 'flaps', [-2 0], 'alphas', -4:2:4, 'meshes', {{'medium'}});
s.sets.cruise_low    = struct('flow', 'cruise', 'flaps', [-2 0], 'alphas', -6, 'meshes', {{'medium'}});    % unsteady: may not settle
s.sets.cruise_peak   = struct('flow', 'cruise', 'flaps', 0, 'alphas', 3, 'meshes', {{'medium'}});          % near the highest screw force
s.sets.cruise_test   = struct('flow', 'cruise', 'flaps', 0, 'alphas', 2, 'meshes', {{'coarse'}});
s.sets.cruise_mesh   = struct('flow', 'cruise', 'flaps', 0, 'alphas', 2, 'meshes', {{'coarse', 'medium', 'fine'}});

%% ---- Shapes ---------------------------------------------------------------------------------------
s.shape_flaps = [-2 0 5 10 15 20 25 30];   % drawn and checked every time

%% ---- Mesh [mm] ------------------------------------------------------------------------------------
m.chord_mm = 3800;
m.farfield_chords = 30;                    % radius of the air region
m.near_region_chords = [-0.3 3.0 -0.6 1.0];% x0 x1 y0 y1 of the small-cell region around the wing and its wake
m.facet_deviation_mm = 0.01;  m.facet_angle_deg = 1.0;    % how closely Fluent follows the smooth outline
m.max_size_mm = 8000;  m.growth_rate = 1.15;  m.curvature_angle_deg = 3.0;
m.first_layer_mm = 0.006;                  % first cell on the skin, y+ about 1
s.mesh = m;
%                          cell length on the skin, at the blunt trailing edge, in the near region; layers and their growth
s.levels.coarse = struct('wing_size_mm', 16, 'te_size_mm', 2.8, 'near_size_mm', 70, 'n_layers', 32, 'layer_growth', 1.25);
s.levels.medium = struct('wing_size_mm', 11, 'te_size_mm', 2.0, 'near_size_mm', 50, 'n_layers', 38, 'layer_growth', 1.20);
s.levels.fine   = struct('wing_size_mm',  8, 'te_size_mm', 1.4, 'near_size_mm', 35, 'n_layers', 50, 'layer_growth', 1.14);

%% ---- Solver ---------------------------------------------------------------------------------------
s.turbulence_intensity = 0.001;  s.viscosity_ratio = 10;   % air far from the wing
s.residual = 1e-6;
s.first_order_iterations = 200;
s.max_iterations = 4000;
s.check_every    = 50;                     % lift, drag and moment are read every so many iterations
s.settle_checks  = 8;                      % settled = the last 8 readings stay within the limits below
s.tol_cl = 0.002;  s.tol_cd = 0.0001;  s.tol_cm = 0.0005;

%% ---- Python ---------------------------------------------------------------------------------------
s.python_exe = fullfile(getenv('LOCALAPPDATA'), 'Programs', 'Python', 'Python313', 'python.exe');
if ~isfile(s.python_exe), s.python_exe = 'python'; end
end
