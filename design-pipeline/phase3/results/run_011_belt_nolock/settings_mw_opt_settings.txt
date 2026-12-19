function o = mw_opt_settings()
% MW_OPT_SETTINGS  Every setting of the Phase 3 design search. Edit here, then re-run the run_* scripts.
% Lengths are in mm at full scale (the search sets p.mech.scale = 1).

%% ---- Design variables: name, lower bound, upper bound, baseline value ------------------
%            name        lower  upper  baseline   meaning
V = { 'L_OB',        50,   260,  114;   ... crank arm O-B on link 3
      'ang_BOP_deg', 30,   150,   90;   ... angle at O from OP round to OB
      'H_A',        -80,   220,  114;   ... slider rail height above O
      'L_OP',       150,   500,  285;   ... O-P on link 3
      'L_PD',        40,   220,  114;   ... P-D on link 4
      'ang_PD_deg', -160,  160,   90;   ... angle at P from the tail chord round to PD
      'xC',        -250,     0,    0;   ... ground pivot C: distance aft of O (negative = ahead)
      'OC',         -80,   200,  114;   ... ground pivot C: distance below O (negative = above)
      'L_AB',       120,   600,  456;   ... link 2, slider pin A to B
      'yO_frac',    0.25,  0.75, 0.50};  % height of O through the thickness (0 lower skin, 1 upper skin)
o.names = V(:,1)';  o.lb = cell2mat(V(:,2))';  o.ub = cell2mat(V(:,3))';  o.x0 = cell2mat(V(:,4))';
% Roller slot only (29 Nov 2026): a constant-length upper skin needs O higher in the section and a longer O-P
% (a probe reached 0.005 % length change with yO_frac 0.82 and L_OP 510 mm), so these bounds are wider for it.
pp = mw_params();
if strcmp(pp.skin.type, 'roller_slot')
    o.ub(strcmp(o.names, 'yO_frac')) = 0.95;  o.ub(strcmp(o.names, 'L_OP')) = 600;
    o.ub(strcmp(o.names, 'OC')) = 300;        o.lb(strcmp(o.names, 'L_PD')) = 20;
end

%% ---- Hard rules ---------------------------------------------------------------------------
o.use_belt_rules = true;    % ON since 2 Dec 2026 (run_010 was searched with it off: its designs reach ~52 %)
                           % was: false.    % roller belt (skin type 'belt', 26 Nov 2026): rubber peak strain <= p.skin.belt.peak_strain_max
                           % and carbon curvature change <= p.skin.belt.dk_max_per_m. Off until the limits are agreed.
% roller slot (skin type 'roller_slot', 29 Nov 2026). Only used with that skin type:
o.roller_len_tol = 0.002;   % upper skin length must stay within this fraction of its cruise length (0.2 %)
o.roller_shape_rule = false; % false = the tail-path rule (o.shape_tol_frac) is not applied: a constant-length
                           % upper skin needs a different tail path from the reference one. Check the top
                           % designs with run_xfoil_check (own-shape loads).
o.use_spar_rule = false;    % OFF (user's choice, 2 Dec 2026). With it off, o.spar_frac, o.screw_ahead_mm and
                           % o.spar_in_search do nothing (no spar or actuator-body check). Was briefly: true, 0.50
                           %     % rear spar rule (24 Nov 2026, replaces the old slider zone): every point fixed
o.spar_frac     = 0.50;    % to the structure (pivot C, the slider's whole travel) must sit aft of the rear
                           % spar at this fraction of chord, and the slider must stay ahead of the flexible
                           % section. Typical transport rear spars sit at 55-70 % chord, 65 % most common; the
                           % A320 value is not public. run_search ignores this rule and records the positions,
                           % so run_refine and run_spar_sweep can apply any value without a new search.
o.spar_in_search = true;   % 2 Dec 2026: the search applies the spar rule too (with a 590 mm actuator body most
                           % designs would otherwise fail it in the polish); false = search ignores it (as before)
o.screw_ahead_mm = 590;    % length of the screw body ahead of the slider's most forward position [mm]
                           % 590 since 2 Dec 2026 = the actuator body (L16 118 mm at 1:5, as Phase 3p); was: 0
o.reach_deg     = 40;      % the linkage must still assemble, without toggling, up to this flap angle
o.shape_tol_frac = 0.10;   % the tail's front face must stay within this fraction of the flexible length
                           % of the reference path (the flap shape the air loads were computed for)
o.max_rail_angle_deg  = 15;   % link AB may lean at most this far from the screw axis. Screw constraint:
                              % keeps the side load on the guide below tan(15 deg) = 27 % of the AB force
                              % (was 45 deg before 24 Nov 2026)
o.trans_angle_min_deg = 40;   % transmission angle at B (AB on OB) and at D (CD on PD) must stay 40-140 deg
% (the fit rule itself, p.fit.min_gap_frac, lives in mw_params.m)

%% ---- What "better" means -------------------------------------------------------------------
% score = w_force * peak actuator force / ref_force + w_pin * peak pin force / ref_pin
%       + w_pinsum * (sum of the six pins' own peak forces) / ref_pinsum        (limit cases)
o.w_force = 1.0;   o.ref_force_N = 100e3;
o.w_pin   = 0.5;   o.ref_pin_N   = 150e3;
o.w_pinsum = 0.25; o.ref_pinsum_N = 500e3;   % pins A B O P D C, each at its own worst pose (30 Nov 2026). 0 = off
%       + w_stroke * ref_stroke / screw stroke   (2 Dec 2026: a longer stroke is better. 0 = off, as runs before 2 Dec)
o.w_stroke = 0.5;  o.ref_stroke_mm = 100;    % 32 -> 40 mm stroke lowers the score by 0.31 (same form as Phase 3p, which used 0.3)

%% ---- Solvers (24 Nov 2026) -----------------------------------------------------------------
% Both toolbox solvers need the Global Optimization Toolbox; without it the original method is used.
% To reproduce run_002: 'random' and 'fminsearch'.
o.search_solver = 'ga';             % 'ga' (genetic algorithm, about 14 min) or 'random' (o.N random designs, about 6 min)
o.polish_solver = 'patternsearch';  % 'patternsearch' or 'fminsearch'
o.ga_pop        = 120;     % designs per generation. 2 Dec 2026: 120 (was 200), with good starting designs below
o.ga_generations = 80;     % most generations (was 150). 120 x 80 x 0.15 s per design = 24 min at most
o.ga_stall      = 25;      % stop early if the best design has not improved for this many generations (was 50)
o.ga_elite      = 6;       % best designs copied unchanged into the next generation (5 % of the population; was 10)
o.ga_seed_file  = 'ga_seed_designs.csv';   % 2 Dec 2026: designs put into the first generation besides the baseline
                           % (phase3 folder; columns = o.names, then a source note). '' = random start as before.
                           % Holds the run_010 designs with rubber <= 21 %, prun_002 designs 1-5, KIN_v01, run_010 top 5
o.ga_crossover  = 0.8;     % share of new designs made by mixing two parents (the rest by mutation)

%% ---- Search size ---------------------------------------------------------------------------
o.N           = 40000;     % random designs tried in the random search
o.seed        = 1;         % random seed, so the search is repeatable
o.fast_deltas = [-2 0 5 10 15 20 25 30];   % flap angles checked in the fast evaluation
o.fast_link_samples = 9;   % points checked along each link in the fast evaluation
o.n_refine    = 8;         % how many of the best designs are polished
o.refine_evals = 500;      % evaluations allowed per polished design
o.refine_gap_margin = 1.05; % polishing aims for 5 % spare gap, so the full model (more poses) still passes
o.n_top       = 5;         % designs kept in top_designs.csv

%% ---- Robustness check ----------------------------------------------------------------------
o.load_factor_check = 1.30;   % top designs are re-run with all air loads multiplied by this
end
