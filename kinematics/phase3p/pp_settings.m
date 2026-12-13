function s = pp_settings()
% PP_SETTINGS  Settings of Phase 3p: a new internal mechanism that reproduces a REQUIRED tail motion (1 Dec 2026).
% Rule: the skin stays exactly the same as long as the rigid tail passes through exactly the same positions at every
% flap angle; everything inside may change. Full scale, mm, airfoil axes (x from the leading edge, y up), flap down +.
% Edit here, then run run_tail_search.

%% ---- Where things are ---------------------------------------------------------------------------
s.phase3_dir = fullfile(fileparts(mfilename('fullpath')), '..', 'phase3');

%% ---- Required tail motion ------------------------------------------------------------------------
s.target_run    = 'run_004';  % the tail motion of KIN_v01 Design 1 = Phase 3 run_004 design 1 (matches the spec's
s.target_design = 1;          % E/T table to 0.06 mm), taken from it with mw_pose
s.tol_mm        = 0.5;        % E and T must stay within this of the required positions...
s.check_step_deg = 0.5;       % ...checked every this many degrees from -2 to +30 (the spec asks every 1 deg)

%% ---- Fixed geometry and loads (Phase 3's mw_params.m for everything not listed here) --------------
s.span_mm   = 1267;           % model span at full scale (chord / 3)
s.n_mech    = 2;              % mechanisms at z = 317 and 950 mm, so each carries span / 2 of the air load
s.skin_type = 'belt';         % Attempt 3 roller belt (mw_params.m p.skin.belt: carbon 1.834 mm, rubber 2 mm, 5 %
                              % pre-stretch, margin 15 mm). This motion gives carbon 1136 / 1060 mm, rubber 134 mm
s.lock      = 'none';         % no cruise lock: the screw holds the flap in every case, cruise included

%% ---- Rules for the internals --------------------------------------------------------------------
s.clearance_mm   = 2;         % free space between any link or lug and the inside of the belt (flexible skin and tail)
s.min_stroke_mm  = 25;        % screw stroke from -2 to +30 deg must be at least this (5 mm at 1:5)
s.spar_frac      = 0.50;      % fixed structure starts at the 50 % chord spar: no ground pivot, rail mount or
                              % actuator body ahead of it
s.act_length_mm  = 590;       % actuator body length behind the slider, full scale (Actuonix L16: 118 mm at 1:5)
s.act_max_stroke_mm = 250;    % longest stroke the actuator can give, full scale (L16-50: 50 mm at 1:5)
s.act_half_h_mm  = 50;        % half the actuator's height, full scale (about 10 mm at 1:5): body kept inside the wing
s.slider_aft_frac = 0.70;     % slider (cross bar) stays ahead of the flexible zone: aft-most position <= 70 % chord
s.trans_min_deg  = 40;        % rod angles at B (AB on OB) and D (CD on PD) stay 40-140 deg (KIN_v01: 41 deg)
s.rail_max_deg   = 15;        % link AB may lean at most this far from the screw axis (Phase 3's screw rule)
s.reach_deg      = 40;        % the linkage must still assemble without a dead point up to here (beyond +30)

%% ---- What "better" means ------------------------------------------------------------------------
% score = w_force x peak screw force / ref + w_pin x peak pin force / ref + w_stroke x ref_stroke / stroke
% (all limit cases, cruise included: there is no lock). Lower is better.
s.w_force  = 1.0;   s.ref_force_N  = 100e3;
s.w_pin    = 0.5;   s.ref_pin_N    = 150e3;
s.w_stroke = 0.3;   s.ref_stroke_mm = 100;   % more stroke = lower score

%% ---- Design variables (2 Dec 2026: Phase 3's own layout and variables) -----------------------------
% The linkage is laid out exactly as in Phase 3 (mw_opt_settings.m): O on the 70 % chord line, O-P and the screw rail
% horizontal at 0 deg, link 4 = P-D with the tail, link 5 = C-D, crank O-B, link AB. With the tail motion fixed, O
% and P are fixed at KIN_v01's place (it is the only place on the 70 % line where P's path is a circle round O), so
% yO_frac and L_OP stay at KIN_v01's values. C must sit at the centre of D's path, so xC and OC follow from D.
% The search varies these six, within Phase 3's own bounds (mw_opt_settings.m):
s.vars = {'L_PD', 'ang_PD_deg', 'L_OB', 'ang_BOP_deg', 'H_A', 'L_AB'};

%% ---- Search ------------------------------------------------------------------------------------
s.seed = 1;
s.ga_pop = 100;  s.ga_generations = 80;  s.ga_stall = 25;    % 6 variables; about 0.11 s per design: about 10-20 min
s.n_refine = 6;  s.refine_evals = 400;  s.n_top = 5;
s.gap_margin = 1.05;          % polish aims for 5 % spare fitting room
end
