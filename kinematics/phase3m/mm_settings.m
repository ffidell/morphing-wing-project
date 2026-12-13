function s = mm_settings()
% MM_SETTINGS  Every setting of Phase 3m (design search for the physical model). Edit here, then run
% run_model_search. Lengths in mm AT MODEL SIZE unless the name says otherwise.
% Phase 3m uses Phase 3's code (geometry, poses, skin, forces, fit) with the model's own inputs: TPU skin, no air
% loads, aluminium links with real bolts, and a goal of a LONG screw stroke instead of small forces.

%% ---- Where Phase 3 is ------------------------------------------------------------------------
s.phase3_dir = fullfile(fileparts(mfilename('fullpath')), '..', 'phase3');

%% ---- Free search, or follow a chosen full-size design -----------------------------------------
s.mode          = 'free';   % 'follow' = stay near one chosen Phase 3 design (scaled to model size)
                              % 'free'   = new search over the whole design space (Phase 3 bounds x scale)
s.follow_run    = 'run_011';  % Phase 3 run to take the design from (starting design in free mode too). 13 Dec 2026: was run_010
s.follow_design = 1;          % row of that run's top_designs.csv. 13 Dec 2026: run_011 D1 = the final design (was 4)
s.follow_tol    = 0.05;       % follow: how far each design value may move, as a fraction of the MODEL chord
                              % (0.05 x 760 mm = 38 mm for lengths; angles and the O height are converted so their
                              % pivot moves about the same). 0 = no change: the design is only scaled.
s.w_follow      = 0.2;        % follow: pull back toward the followed design (0 = only the hard limits above)

%% ---- Model size ------------------------------------------------------------------------------
s.scale  = 1/5.5;             % model / full size (chord 3.8 m -> 690.9 mm, Lucas's Attempt 3.1.2; was 1/5 until 13 Dec 2026). Bolt sizes and plate stock do NOT scale.
s.n_mech = 2;                 % mechanisms along the model span (Lucas's Attempt 3.1.2: 2)
s.span_mm = 210;              % whole model span [mm], shared by the n_mech mechanisms (Lucas's Attempt 3.1.2: 210).
                              % 'auto' = n_mech x 1 m x scale, as before 13 Dec 2026

%% ---- Links: aluminium (6061-T6, waterjet or laser cut) -----------------------------------------
% Material values are Phase 3's (p.mat in mw_params.m). Sizes as Phase 6 builds them:
s.bolt_sizes = [3 4 5 6 8 10 12 16 20 24];   % metric bolt sizes the pins can snap to [M] (M3, M4 added 13 Dec 2026)
s.bolt_min   = 3;             % smallest bolt [M] (was 5 until 13 Dec 2026; strength sizing still applies)
s.pin_clear  = 0.2;           % hole = bolt + this [mm]
s.rim        = 2;             % material round each hole [mm]: lug radius = hole/2 + rim (bigger if strength needs it)
s.plate_t    = 3;             % aluminium plate thickness of every link [mm] (stock 2, 3, 4, 5, 6, 8, 10, 12)
s.bar_w      = 'auto';        % smallest width of a link bar [mm]; 'auto' = one lug diameter of the smallest bolt
                              % (Phase 6 draws each bar as wide as its lugs)
s.tail_web_w = 3;             % smallest width of the link-4 bars where they merge into the tail-rib plate (last
                              % 70 mm x scale before E and T) [mm]: there only strength sets the width
s.shear_planes = 1;           % bolts in single shear between two link layers

%% ---- Flexible skin -----------------------------------------------------------------------------
% Which skin layout (same models as Phase 3's p.skin.type; the strips are TPU in all three):
%   'rubber_slot' = hidden rubber (Phase 6 layout): both strips slide into lined slots at 70 % chord, pulled back
%                   in by rubber straps inside the wing. The only one Phase 6 can build in SolidWorks.
%   'belt'        = roller belt (Lucas): strips fixed at 70 % chord, running over the tail, joined by a rubber
%                   section round a roller in the trailing edge
%   'roller_slot' = upper strip fixed at both ends (kept near constant length), lower strip slides through
%                   rollers in a slot at 70 % chord (no friction)
s.skin_type    = 'belt';        % 13 Dec 2026: was 'roller belt', which mm_build rejects ('belt' = the roller belt)
% -- TPU strips (all three types) --
s.skin_E_MPa   = 26;          % TPU Young's modulus [MPa]. Datasheets for "95A" range 9-67 MPa: measure your spool
s.skin_t_mm    = 1.0;         % TPU skin thickness [mm] (1.0 = Lucas's Attempt 3.1.2, TPU 95A; was 1.5 until 13 Dec 2026)
s.skin_strain_max = 0.05;     % largest bending strain allowed in the TPU (5 %) -> curvature-change limit 2*strain/t.
                              % Keeps the permanent set small (TPU softens and creeps over the first cycles)
% -- rubber_slot only --
s.mu_slot      = 0.25;        % TPU sliding on a UHMW-PE or PTFE tape liner [EST: PTFE-treated TPU measured 0.22-0.28].
                              % Measure: tilt a lined board until a TPU offcut slides, mu = tan(angle)
s.liner_t_mm   = 0.2;         % liner tape thickness per slot face [mm] (information for the CAD slot gap)
s.motion       = 'deploy';    % friction direction checked: 'deploy' (flap going down) or 'retract'
s.slot_guide_mm  = 20;        % length over which each slot guides its strip (sets the pinch at the mouth) [mm]
s.slot_margin_mm = 5;         % strip kept inside the slot at its most pulled-out [mm]
s.pocket_h_mm    = 10;        % depth of each slot + strap pocket inward from the skin (kept clear of links) [mm]
% Rubber straps pulling each strip back into its slot (one strap per strip, per mechanism)
s.strap_E_MPa      = 2.47;    % natural rubber about 50 Shore A [EST +-25 %]
s.strap_t_mm       = 2;       % strap thickness [mm]
s.strap_width_mm   = 20;      % total strap width per strip per mechanism [mm]
s.strap_prestretch = 0.02;    % strain with the strip slid furthest in (keeps it taut)
s.strap_strain_max = 0.50;    % strain with the strip pulled furthest out (strap length is sized from these two).
                              % Full size uses 0.21 (fatigue over an aircraft's life); a model doing a few hundred
                              % cycles can take 0.5. With 0.21 the straps are 5.3 x the strip travel and the upper
                              % one does not fit ahead of the slot at model size (run_009 D5: 121 mm needed, 114 room)
s.strap_anchor_mm  = 10;      % length taken by each strap anchor and the strip-strap joint [mm]
s.strap_anchor_frac = 0.55;   % strap anchors must sit aft of this fraction of chord
% -- belt only --
s.belt_rubber_E_MPa  = 2.47;  % rubber section round the trailing-edge roller [EST +-25 %]
s.belt_rubber_t_mm   = 1.5;   % its thickness [mm]
s.belt_prestretch    = 0.05;  % rubber strain on the shortest belt path (as Phase 3)
s.belt_margin_mm     = 5;     % TPU-rubber joint never closer than this to the roller [mm]
s.belt_liner_mm      = 0.2;   % low-friction liner under the belt on the tail [mm]
s.use_belt_rules     = false; % rubber peak strain and TPU curvature limits as rules (off, as in Phase 3)
s.belt_strain_max    = 0.50;  % rubber peak strain limit when use_belt_rules is on (model: 0.5, full size 0.21)
% -- roller_slot only --
s.roller_len_tol     = 0.02;  % upper TPU strip may stretch at most this much (2 %). Full size: 0.2 % (carbon
                              % hardly stretches); TPU stretches easily, but the stretch pulls on the tail
s.roller_d_mm        = 6;     % roller diameter [mm] [EST: small pins or 623-size bearings]
s.roller_spacing_mm  = 20;    % distance between the mouth roller pair and the back pair [mm]
s.roller_margin_mm   = 5;     % strip kept inside the slot at its most pulled-out, and spare slot depth [mm]
s.roller_pocket_h_mm = 10;    % depth of the roller slot pocket inward from the lower skin [mm]

%% ---- Fit inside the model ----------------------------------------------------------------------
s.fit_clear_mm = 1;           % free space between any link or lug and the inside of the skin [mm] (Phase 6 fit_clear)

%% ---- Loads: NO air loads. Only skin bending, strap tension, slot friction and the tail's weight ---
s.tail_mass_kg = 0.05;        % printed tail + link 4 per mechanism [kg] [EST], at its centroid, 1 g down

%% ---- Screw and where it may go -----------------------------------------------------------------
s.max_screw_force_N = 300;    % rule: largest screw force allowed [N] (turned by hand or a small motor) [EST]
s.max_stroke_mm     = 10;     % rule: largest screw stroke, -2 to +30 deg [mm] (13 Dec 2026: Lucas's actuator has 10 mm). Inf = off
s.screw_mu_guide    = 0.10;   % slider guide friction (as Phase 3)
s.use_front_limit   = true;   % rule: the slider (whole travel), the screw body ahead of it and pivot C stay
s.front_limit_frac  = 0.40;   %   aft of this fraction of chord, and the slider stays ahead of the flexible section
s.screw_ahead_mm    = 0;      %   screw body ahead of the slider's most forward position [mm]
s.use_shape_rule    = true;   % rule: the tail follows the Phase 3 reference flap path (same 10 % tolerance)

%% ---- What "better" means -----------------------------------------------------------------------
% score = w_stroke x ref_stroke / stroke  +  w_force x screw force / ref_force  +  w_follow x distance from the
%         followed design (follow mode). Lower is better, so a LONGER stroke lowers the score.
s.w_stroke      = 1.0;
s.ref_stroke_mm = 'start';    % 'start' = stroke of the starting design at model size, or a number [mm]
s.w_force       = 0.1;
s.ref_force_N   = 100;

%% ---- Search ------------------------------------------------------------------------------------
s.seed           = 1;
s.ga_pop         = 100;       % follow mode (small space)
s.ga_generations = 60;
s.free_ga_pop    = 200;       % free mode (whole space)
s.free_ga_generations = 150;
s.ga_stall       = 20;        % stop early if the best has not improved for this many generations
s.n_refine       = 5;         % best different designs polished with patternsearch
s.refine_evals   = 400;       % evaluations per polish
s.n_top          = 5;         % designs kept in top_designs.csv
end
