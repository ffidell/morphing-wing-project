function [p, o, Tg, ref] = pp_build(s)
% PP_BUILD  Phase 3 inputs for the tail-path search, the required tail motion Tg, and the reference design ref
% (KIN_v01 = s.target_run design s.target_design, in this phase's variables). Phase 3's own layout is used
% (mw_apply_design): O on the 70 % chord line, O-P and the rail horizontal at 0 deg.
if nargin < 1, s = pp_settings(); end
p3 = char(java.io.File(s.phase3_dir).getCanonicalPath());  addpath(p3);
p = mw_params();  o = mw_opt_settings();
p.skin.type = s.skin_type;
p.lock.type = s.lock;
p.station.span_per_mech_m = s.span_mm / s.n_mech / 1000;
p.fit.mode = 'sized';  p.fit.clearance_mm = s.clearance_mm;  p.fit.skin_t_mm = 'auto';
p.out.make_plots = false;  p.out.save_csv = false;  p.design.use = 0;
o.shape_tol_frac = Inf;              % replaced by the much tighter E/T rule (pp_eval)
o.use_spar_rule  = false;            % replaced by pp_eval's spar and actuator rules
o.use_belt_rules = false;
o.trans_angle_min_deg = s.trans_min_deg;  o.max_rail_angle_deg = s.rail_max_deg;  o.reach_deg = s.reach_deg;

%% ---- required tail motion: the target design's own tail (mw_pose) -------------------------------
rd = mw_run_path(fullfile(p3, 'results'), s.target_run);
[T, tn] = mw_readcsv(fullfile(rd, 'top_designs.csv'));
x = zeros(1, numel(o.names));  for i = 1:numel(o.names), x(i) = T(s.target_design, strcmp(tn, o.names{i})); end
pt = mw_apply_design(p, x);  Gt = mw_setup(pt);
Tg.d = -2 : s.check_step_deg : 30;  Tg.d = unique([Tg.d, 0, 30]);
n = numel(Tg.d);  Tg.P = zeros(n, 2);  Tg.R = zeros(2, 2, n);  Tg.E = zeros(n, 2);  Tg.T = zeros(n, 2);
for i = 1:n
    S = mw_pose(Gt, Tg.d(i));
    if ~S.ok, error('The target design does not reach %g deg.', Tg.d(i)); end
    Tg.P(i,:) = S.P;  Tg.R(:,:,i) = S.Rphi;  Tg.E(i,:) = S.E;  Tg.T(i,:) = S.T;
end
Tg.P0 = Gt.P0;  Tg.i0 = find(Tg.d == 0);  Tg.source = sprintf('%s design %d', s.target_run, s.target_design);
Tg.path = @(X0) local_path(Tg, X0);          % where a tail point (given at 0 deg) is at every check angle
% Phase 3 layout: O on the 70 % line and O-P horizontal at 0 deg -> O and P are KIN_v01's
Tg.O = Gt.O;  Tg.yO_frac = x(strcmp(o.names, 'yO_frac'));  Tg.L_OP = x(strcmp(o.names, 'L_OP'));
Tg.x10 = x;  Tg.names10 = o.names;

%% ---- reuse what only depends on the tail motion (same for every design) -------------------------
% The belt table and the air-load coefficients depend only on where the tail is, which every design reproduces to
% +-s.tol_mm. They are computed once (the belt from the target design) and reused in the search; the final top
% designs are re-checked without reuse (pp_exact) and both results are reported.
p.skin.belt_cache = Gt.belt;  p.aero.cache = true;

%% ---- the target design in this phase's variables, and the bounds (Phase 3's own) --------------------
ref.x = zeros(1, numel(s.vars));  ref.lb = ref.x;  ref.ub = ref.x;
for i = 1:numel(s.vars)
    j = strcmp(o.names, s.vars{i});  ref.x(i) = x(j);  ref.lb(i) = o.lb(j);  ref.ub(i) = o.ub(j);
end
ref.name = ['KIN_v01 (' Tg.source ')'];
end

function X = local_path(Tg, X0)
n = numel(Tg.d);  X = zeros(n, 2);
for i = 1:n, X(i,:) = Tg.P(i,:) + (Tg.R(:,:,i) * (X0(:) - Tg.P0(:)))'; end
end
