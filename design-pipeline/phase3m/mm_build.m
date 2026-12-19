function [p, o, F] = mm_build(s)
% MM_BUILD  Turns mm_settings into Phase 3's inputs at model size.
%   p  Phase 3 parameters (mw_params) changed for the model: chord and span x scale, TPU strips in lined slots
%      (s.skin_type: hidden rubber, roller belt or roller slot), no air loads (one load case with q = 0: skin, straps, friction, tail weight),
%      aluminium links with real bolts (p.hw_model, used by Phase 3's mw_hardware).
%   o  Phase 3 search settings (mw_opt_settings) with the length bounds x scale (free mode) or the follow box
%      round the chosen design (follow mode), and the model's rules.
%   F  the starting design: F.x (model mm), where it came from, the follow box half-widths F.hw.
if nargin < 1, s = mm_settings(); end
p3 = char(java.io.File(s.phase3_dir).getCanonicalPath());
addpath(p3);
p = mw_params();  o = mw_opt_settings();
sc = s.scale;

%% ---- size --------------------------------------------------------------------------------------
p.station.chord_m = p.station.chord_m * sc;
if isfield(s, 'span_mm') && isnumeric(s.span_mm)          % 13 Dec 2026: model span set directly (mm_settings s.span_mm)
    p.station.span_per_mech_m = s.span_mm / 1000 / s.n_mech;
else
    p.station.span_per_mech_m = p.station.span_per_mech_m * sc;
end
b = p.station.span_per_mech_m * 1000;                     % span per mechanism [mm]

%% ---- skin: TPU strips, in the layout s.skin_type ------------------------------------------
if ~any(strcmp(s.skin_type, {'rubber_slot', 'belt', 'roller_slot'}))
    error('s.skin_type must be ''rubber_slot'', ''belt'' or ''roller_slot''.');
end
p.skin.type = s.skin_type;  p.skin.motion = s.motion;
D11 = s.skin_E_MPa * s.skin_t_mm^3 / 12;                  % TPU bending stiffness per mm of span
dkMax = 1000 * 2 * s.skin_strain_max / s.skin_t_mm;       % strain = (t/2) x curvature change
% belt (roller belt, Lucas)
bt = p.skin.belt;
bt.t_carbon_mm = s.skin_t_mm;  bt.D11_Nmm = D11;  bt.dk_max_per_m = dkMax;
bt.E_rubber_MPa = s.belt_rubber_E_MPa;  bt.t_rubber_mm = s.belt_rubber_t_mm;  bt.prestretch = s.belt_prestretch;
bt.cold_factor = 1;  bt.margin_mm = s.belt_margin_mm;  bt.liner_mm = s.belt_liner_mm;
bt.peak_strain_max = s.belt_strain_max;
p.skin.belt = bt;
% roller slot
rl = p.skin.roller;
rl.t_carbon_mm = s.skin_t_mm;  rl.D11_Nmm = D11;  rl.E_carbon_MPa = s.skin_E_MPa;  rl.dk_max_per_m = dkMax;
rl.margin_mm = s.roller_margin_mm;  rl.roller_d_mm = s.roller_d_mm;  rl.spacing_mm = s.roller_spacing_mm;
rl.pocket_h_mm = s.roller_pocket_h_mm;
p.skin.roller = rl;
% hidden rubber
r = p.skin.rubber;
r.t_carbon_mm  = s.skin_t_mm;                              % the "strip" is TPU here
r.D11_Nmm      = D11;
r.dk_max_per_m = dkMax;
r.E_MPa        = s.strap_E_MPa;
r.t_mm         = s.strap_t_mm * s.strap_width_mm / b;      % mw_rubber spreads the strap over the span
r.prestretch   = s.strap_prestretch;  r.strain_max = s.strap_strain_max;
r.cold_factor  = 1;                                         % room temperature
r.mu           = s.mu_slot;
r.guide_mm     = s.slot_guide_mm;  r.margin_mm = s.slot_margin_mm;
r.anchor_mm    = s.strap_anchor_mm;  r.anchor_frac = s.strap_anchor_frac;
r.pocket_h_mm  = s.pocket_h_mm;
p.skin.rubber = r;

%% ---- fit -------------------------------------------------------------------------------------------
p.fit.mode = 'sized';
p.fit.skin_t_mm = s.skin_t_mm + strcmp(s.skin_type, 'belt') * s.belt_liner_mm;   % belt: liner under it
p.fit.clearance_mm = s.fit_clear_mm;
p.fit.tail_trim_mm = p.fit.tail_trim_mm * sc;               % end of the tail bars that is part of the link-4 plate

%% ---- loads: no air ----------------------------------------------------------------------------------
p.aero.loads = 'fixed';  p.aero.own = [];                   % 'fixed' with q = 0 gives zero air load
lc = p.cases(1);
lc.name = 'Model, no air load';  lc.q_Pa = 0;  lc.regime = 'landing';  lc.deltas = [];
lc.locked = false;  lc.n_g = 1;  lc.active = true;  lc.is_limit = true;  lc.cold = false;
p.cases = lc;  p.primary_case = 1;
p.lock.type = 'none';
p.mass.tail_kg_per_m = s.tail_mass_kg / p.station.span_per_mech_m;
p.screw.mu_guide = s.screw_mu_guide;

%% ---- aluminium links and bolts ------------------------------------------------------------------
p.pin.d_min_mm = s.bolt_min;  p.pin.shear_planes = s.shear_planes;
p.lug.t_over_d = s.plate_t / s.bolt_min;                    % lug thickness = plate (strength check in mw_stress)
p.bush.wall_mm = 0;  p.bush.Fty_MPa = Inf;                  % no bushings: bolt straight in the hole
p.hw_model = struct('bolt_sizes', s.bolt_sizes, 'bolt_min', s.bolt_min, 'pin_clear', s.pin_clear, ...
    'rim', s.rim, 'plate_t', s.plate_t, 'bar_w', s.bar_w, 'tail_web_w', s.tail_web_w);

%% ---- output -----------------------------------------------------------------------------------------
p.act.ref_force_N = NaN;  p.out.make_plots = false;  p.out.save_csv = false;  p.design.use = 0;

%% ---- search settings ----------------------------------------------------------------------------
isLen = ~ismember(o.names, {'ang_BOP_deg', 'ang_PD_deg', 'yO_frac'});
if strcmp(s.skin_type, 'roller_slot')       % Phase 3's wider bounds for the roller slot (mw_opt_settings)
    o.ub(strcmp(o.names, 'yO_frac')) = max(o.ub(strcmp(o.names, 'yO_frac')), 0.95);
    o.ub(strcmp(o.names, 'L_OP')) = max(o.ub(strcmp(o.names, 'L_OP')), 600);
    o.ub(strcmp(o.names, 'OC')) = max(o.ub(strcmp(o.names, 'OC')), 300);
    o.lb(strcmp(o.names, 'L_PD')) = min(o.lb(strcmp(o.names, 'L_PD')), 20);
end
o.lb(isLen) = o.lb(isLen) * sc;  o.ub(isLen) = o.ub(isLen) * sc;  o.x0(isLen) = o.x0(isLen) * sc;
o.use_belt_rules = s.use_belt_rules;
o.roller_len_tol = s.roller_len_tol;  o.roller_shape_rule = false;   % as Phase 3 (roller slot only)
o.use_spar_rule = s.use_front_limit;  o.spar_frac = s.front_limit_frac;  o.screw_ahead_mm = s.screw_ahead_mm;
if ~s.use_shape_rule, o.shape_tol_frac = Inf; end
o.seed = s.seed;  o.n_refine = s.n_refine;  o.refine_evals = s.refine_evals;  o.n_top = s.n_top;
o.ga_stall = s.ga_stall;
if strcmp(s.mode, 'free'), o.ga_pop = s.free_ga_pop;  o.ga_generations = s.free_ga_generations;
else, o.ga_pop = s.ga_pop;  o.ga_generations = s.ga_generations; end
o.ga_elite = max(2, round(0.05 * o.ga_pop));

%% ---- starting (followed) design ---------------------------------------------------------------
F.mode = s.mode;  F.run = s.follow_run;  F.design = s.follow_design;  F.scale = sc;
F.x = o.x0;  F.source = 'Phase 3 baseline linkage x scale';
if ~isempty(s.follow_run)
    rd = mw_run_path(fullfile(p3, 'results'), s.follow_run);       % 'run_009' finds run_009_rubber_slot
    [T, tn] = mw_readcsv(fullfile(rd, 'top_designs.csv'));
    if s.follow_design > size(T, 1), error('%s has only %d top designs.', s.follow_run, size(T, 1)); end
    xf = zeros(1, numel(o.names));
    for i = 1:numel(o.names), xf(i) = T(s.follow_design, strcmp(tn, o.names{i})); end
    F.x_full = xf;
    xf(isLen) = xf(isLen) * sc;
    F.x = xf;  F.source = sprintf('%s design %d x %.4g', s.follow_run, s.follow_design, sc);
    st = fullfile(rd, 'settings_mw_params.txt');
    if isfile(st) && isempty(regexp(fileread(st), ['p\.skin\.type\s*=\s*''' s.skin_type ''''], 'once'))
        warning('mm:skin', '%s was searched with another skin type than s.skin_type = ''%s''.', s.follow_run, s.skin_type);
    end
end
F.hw = (o.ub - o.lb) / 2;
if strcmp(s.mode, 'follow')
    c = p.station.chord_m * 1000;  dm = s.follow_tol * c;     % allowed move [mm]
    hw = dm * ones(1, numel(o.names));
    j = strcmp(o.names, 'ang_BOP_deg');  hw(j) = min(45, dm / F.x(strcmp(o.names, 'L_OB')) * 180/pi);
    j = strcmp(o.names, 'ang_PD_deg');   hw(j) = min(45, dm / F.x(strcmp(o.names, 'L_PD')) * 180/pi);
    G = mw_setup(mw_apply_design(p, F.x));
    j = strcmp(o.names, 'yO_frac');      hw(j) = dm / G.thick(G.xs);
    F.hw = hw;
    o.lb = F.x - hw;  o.ub = F.x + hw;
    pos = ismember(o.names, {'L_OB', 'L_OP', 'L_PD', 'L_AB'});
    o.lb(pos) = max(o.lb(pos), 1);
    j = strcmp(o.names, 'yO_frac');  o.lb(j) = max(o.lb(j), 0.05);  o.ub(j) = min(o.ub(j), 0.95);
    if s.follow_tol == 0, o.ub = o.lb + 1e-9; end
elseif strcmp(s.mode, 'free')
    F.x = min(max(F.x, o.lb), o.ub);                     % the followed design is still one of the starting designs
else
    error('s.mode must be ''follow'' or ''free''.');
end
o.x0 = F.x;
end
