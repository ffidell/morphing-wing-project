function p = mw_params()
% MW_PARAMS  Every input of the morphing-flap model. Edit values here, then run main_morphing_wing.
% Units: lengths in mm unless the name says _m, forces in N, stresses in MPa, angles in degrees.

%% ---- Wing station and chordwise layout ------------------------------------------------
p.station.chord_m        = 3.8;    % local wing chord at the chosen station [m] (kink, derived value)
p.station.span_per_mech_m = 1.0;   % wing span carried by ONE mechanism [m]
p.layout.x_flex_start    = 0.70;   % flexible section starts here [fraction of chord]. Fixed structure ahead.
p.layout.x_flex_end      = 0.85;   % flexible section ends here; solid tail from here to the trailing edge
p.airfoil.file           = 'sc20414.dat';   % coordinate file in the data folder (Selig format)

%% ---- Deflection range (flap down positive) -------------------------------------------
p.sweep.delta_min_deg    = -2;
p.sweep.delta_max_deg    = 30;
p.sweep.n_points         = 65;     % number of poses in the sweep

%% ---- Linkage proportions (SolidWorks set). These are scaled by mech.scale ------------
p.link.L_AB = 80;        % link 2: slider pin A to pin B
p.link.L_OB = 20;        % link 3: ground pivot O to B   (OB is perpendicular to OP)
p.link.L_OP = 50;        % link 3: O to P
p.link.L_PD = 20;        % link 4: P to D                (PD is perpendicular to the tail chord)
p.link.L_PT = 50;        % only used for the automatic scale: O-to-tail-face distance = L_OP + L_PT
p.link.H_A  = 20;        % height of the slider rail above O
p.link.OC   = 20;        % ground pivot C is this far below O
p.link.L_CD = 'auto';    % link 5 length. 'auto' = value that closes the loop at neutral, or a number
p.link.ang_BOP_deg = 90; % angle at O from OP round to OB (counter-clockwise). 90 = original right angle
p.link.ang_PD_deg  = 90; % angle at P from the tail chord round to PD. 90 = original right angle
p.link.xC = 0;           % ground pivot C: distance aft of O (negative = ahead of O). 0 = directly below O

%% ---- Placement of the linkage inside the airfoil -------------------------------------
p.mech.scale    = 'auto';  % 'auto' = flexible length / (L_OP + L_PT), or a number (mm per unit)
p.mech.yO_frac  = 0.50;    % height of O through the thickness at x_flex_start: 0 = lower skin, 1 = upper skin
p.mech.tilt_deg = 0;       % rotation of the whole linkage (and slider rail) about O, + = nose up

%% ---- Fit rule -------------------------------------------------------------------------
p.fit.mode = 'sized';      % 'sized' (24 Nov 2026): each pin needs its lug radius, each link half its width,
                           %   plus skin thickness and clearance, from the skin. Sizes come from the forces.
                           % 'fraction': the old rule, a gap of min_gap_frac x local thickness at pin centres
                           %   and link centrelines.
p.fit.skin_t_mm    = 'auto'; % 'sized': skin thickness to keep clear of [mm]. 'auto' = belt: carbon + liner
                           % (about 2.1 mm); stretch: p.skin.t_mm. Or a number (5 until 26 Nov 2026).
p.fit.clearance_mm = 3;    % 'sized': free space between hardware and the inside of the skin [mm]
                           % (5 until 24 Nov 2026; 3 leaves some margin for the skin flexing under air load)
p.fit.min_gap_frac = 0.10; % 'fraction': every pin and link must stay this fraction of the local thickness from the skin
p.fit.min_gap_mm   = 0;    % 'fraction': extra absolute minimum gap [mm]; the larger of the two rules applies
p.fit.n_link_samples = 21; % points checked along each link
p.fit.rigid_tail  = true; % option B (26 Nov 2026): link 4 and the tail rib are ONE plate, so E and T are rigid
                           % points (no pins, no lugs). Bars P-E, P-T and D-T blend into the plate, which is
                           % trimmed to stay inside the belt track. false = E and T are pin joints (before).
p.fit.tail_trim_mm = 70;   % rigid_tail: last length of bars P-E, P-T, D-T [mm] that is part of the plate (trimmed
                           % to the belt track, section given back by a gusset; Lucas CAD: 70 mm), not checked
p.fit.attach_skip = 0.2;   % rigid_tail = false: fraction of bars ending at T or E next to that end not checked
%% ---- Air loads -------------------------------------------------------------------------
p.aero.model = 'attached'; % 'attached' = no flow separation (conservative), 'viscous' = with separation
p.aero.own   = [];         % design-specific XFOIL loads (from run_xfoil_check, see README); [] = use the tables
p.aero.loads = 'load_factor';  % 'load_factor' (24 Nov 2026): each case's load factor n_g and aircraft mass set the
                               %   lift the section must carry, and the angle of attack is found from the tables
                               %   (data/aero_tables_alpha.csv). 'fixed': the old tables, angle of attack 5 deg
                               %   (landing) and CL 0.68 (cruise) whatever the case; reproduces run_002.
p.aero.alpha_max_deg = [12, 4];  % highest angle of attack used (landing, cruise). If the needed lift is not
                               %   reached by then, the section is taken as stalled: loads at this angle, flagged.
% Wing data for turning the load factor into section lift (A320-200)
p.wing.S_m2        = 122.4;    % wing reference area
p.wing.span_m      = 34.1;
p.wing.eta_station = 0.37;     % spanwise position of the station, fraction of the half span (kink)
p.wing.k_section   = 'schrenk';% section lift coefficient / wing lift coefficient at the station:
                               %   'schrenk' = average of the real chord and an elliptic chord (about 1.06 here),
                               %   or a number (1 = the section carries the wing's average lift coefficient)
% Load cases. q = dynamic pressure [Pa]. regime 'landing' uses the low-speed table over the sweep;
% 'cruise' uses the high-speed table and is evaluated at the listed deflections only.
kt = 0.514444;  rho0 = 1.225;
k = 1;
p.cases(k).name   = 'Limit, flaps down (VFE 177 kt)';
p.cases(k).q_Pa   = 0.5*rho0*(177*kt)^2;
p.cases(k).regime = 'landing';   p.cases(k).deltas = [];        % [] = whole sweep
p.cases(k).locked = false;       % true = flap held by the mechanical lock in this case (see p.lock)
p.cases(k).n_g    = 2.0;         p.cases(k).active = true;   p.cases(k).is_limit = true;
p.cases(k).mass_kg = 64500;      % maximum landing weight (flaps-extended limit load factor 2.0)
p.cases(k).cold   = true;        % belt: rubber at -55 C (cold-soaked after cruise; worst case for tension)
k = 2;
p.cases(k).name   = 'Limit, cruise (VMO 350 kt)';
p.cases(k).q_Pa   = 0.5*rho0*(350*kt)^2;
p.cases(k).regime = 'cruise';    p.cases(k).deltas = [-2 0];     % used only when p.lock.type = 'none'
p.cases(k).locked = true;
p.cases(k).n_g    = 2.5;         p.cases(k).active = true;   p.cases(k).is_limit = true;
p.cases(k).mass_kg = 78000;      % maximum take-off weight, A320-200 (manoeuvre limit +2.5 g)
p.cases(k).cold   = true;
k = 3;
p.cases(k).name   = 'Typical approach (136 kt)';
p.cases(k).q_Pa   = 0.5*rho0*(136*kt)^2;
p.cases(k).regime = 'landing';   p.cases(k).deltas = [];
p.cases(k).locked = false;
p.cases(k).n_g    = 1.0;         p.cases(k).active = true;   p.cases(k).is_limit = false;
p.cases(k).mass_kg = 64500;
p.cases(k).cold   = true;
k = 4;
p.cases(k).name   = 'Typical cruise (M 0.78, FL370)';
p.cases(k).q_Pa   = 0.7*21663*0.78^2;       % 0.7 * static pressure * Mach^2
p.cases(k).regime = 'cruise';    p.cases(k).deltas = [-2 0];     % used only when p.lock.type = 'none'
p.cases(k).locked = true;
p.cases(k).n_g    = 1.0;         p.cases(k).active = true;   p.cases(k).is_limit = false;
p.cases(k).mass_kg = 65000;      % mid-cruise weight (Phase 1)
p.cases(k).cold   = true;
k = 5;
p.cases(k).name   = 'Limit, cruise -1 g (VMO 350 kt)';
p.cases(k).q_Pa   = 0.5*rho0*(350*kt)^2;
p.cases(k).regime = 'cruise';    p.cases(k).deltas = [-2 0];     % used only when p.lock.type = 'none'
p.cases(k).locked = true;
p.cases(k).n_g    = -1.0;        p.cases(k).active = true;   p.cases(k).is_limit = true;
p.cases(k).mass_kg = 78000;      % manoeuvre limit -1 g: reverses the load on the flap, the lock and the pins.
                                 % Only used with p.aero.loads = 'load_factor'.
p.cases(k).cold   = true;
p.primary_case = 1;        % case used for the detailed plots and stress tables

%% ---- Flexible skin -------------------------------------------------------------------------
% p.skin.type chooses how the flexible skins act on the tail:
%   'belt'    = roller belt (Attempt 3, Lucas, 26 Nov 2026; default since then). Two carbon strips
%               (IM7/8552 +-45, 14 plies) fixed at 70 % chord top and bottom, running over the flexible zone
%               and most of the tail, joined by a natural-rubber section that wraps a roller in the trailing
%               edge. The carbon only bends; the rubber takes the change in total length. Worked out by
%               mw_belt.m with the same method as Lucas's a3_belt_kin01.m. Friction neglected (pure roller).
%   'roller_slot' = (29 Nov 2026) carbon on both sides, moulded in the cruise shape. Upper skin fixed at both
%               ends, kept at nearly constant length by the search (o.roller_len_tol), so it only bends. Lower
%               skin fixed to the tail at T; its front end slides in and out of a slot at 70 % chord, held by
%               rollers with no friction. Worked out by mw_roller.m.
%   'rubber_slot' = hidden rubber (30 Nov 2026): carbon on both sides, fixed to the tail (E, T). Both front ends
%               slide in and out of lined slots at 70 % chord (no rollers), each pulled back in by a rubber
%               strap inside the wing anchored further forward. Worked out by mw_rubber.m.
%   'stretch' = soft skin (e.g. silicone) fixed at BOTH ends; it stretches and pulls on the tail.
%               (Team decision 21 Nov 2026, replaced by the belt on 26 Nov 2026.)
%   'sliding' = stiff skin moulded in the cruise shape, with one end sliding (Attempt 2 comparison).
p.skin.type = 'belt';

% -- used when type = 'belt' --
% Values from "Attempt 3 - Data for kinematics update (KIN01).md" and its per-degree export (Lucas).
p.skin.belt.t_carbon_mm  = 1.834;  % carbon: 14 plies x 0.131 mm, IM7/8552 +-45
p.skin.belt.D11_Nmm      = 26414;  % carbon bending stiffness per mm of span, cold-dry (stiffest = largest
                                   % screw force). Hot-wet: 24872. From the ply data in the material handover.
p.skin.belt.E_rubber_MPa = 2.47;   % natural rubber, about 50 Shore A (Gent relation) [EST +-25 %]
p.skin.belt.t_rubber_mm  = 2.0;    % rubber thickness at the roller
p.skin.belt.prestretch   = 0.05;   % rubber strain on the shortest belt path (minimum over the sweep)
p.skin.belt.cold_factor  = 3.0;    % rubber modulus multiplier in cold cases (p.cases(k).cold) [EST x2-x10]
p.skin.belt.margin_mm    = 15;     % carbon-rubber joint never closer than this to the roller
p.skin.belt.liner_mm     = 0.3;    % low-friction liner under the belt on the tail
p.skin.belt.step_deg     = 0.5;    % angle step of the belt table (as Lucas)
% Limits (Lucas, CAD README, and the material handover) - used by the search when o.use_belt_rules is on:
p.skin.belt.peak_strain_max = 0.21;  % rubber peak strain (membrane + roller): Lake-Lindley threshold, 150 um flaws
p.skin.belt.dk_max_per_m    = 5;     % carbon curvature change from the moulded shape [1/m] (0.46 % strain at
                                     % 1.83 mm). Fatigue-limited surface strain of the laminate is about 0.55 %.

% -- used when type = 'roller_slot' --
p.skin.roller.t_carbon_mm  = 1.834;  % IM7/8552 +-45, 14 plies (same laminate as the belt)
p.skin.roller.D11_Nmm      = 26414;  % bending stiffness per mm of span, cold-dry (as the belt)
p.skin.roller.E_carbon_MPa = 21200;  % in-plane modulus along the skin, +-45 laminate, cold-dry: 18 900 MPa from
                                     % the ply data in the material handover (laminate theory) x 1.12 (CTD factor)
p.skin.roller.dk_max_per_m = 5;      % carbon curvature change limit [1/m] (as the belt)
p.skin.roller.margin_mm    = 20;     % strip kept inside the slot at its most pulled-out, and spare slot depth
p.skin.roller.roller_d_mm  = 12;     % roller diameter [EST]
p.skin.roller.spacing_mm   = 60;     % distance between the mouth roller pair and the back pair [EST]
p.skin.roller.pocket_h_mm  = 30;     % depth of the slot pocket inward from the lower skin (rollers + strip) [EST]
p.skin.roller.step_deg     = 0.5;    % angle step of the roller-slot table

% -- used when type = 'rubber_slot' (hidden rubber, 30 Nov 2026) --
p.skin.rubber.t_carbon_mm  = 1.834;  % carbon strips: IM7/8552 +-45, 14 plies (as the belt and roller slot)
p.skin.rubber.D11_Nmm      = 26414;  % carbon bending stiffness per mm of span, cold-dry
p.skin.rubber.dk_max_per_m = 5;      % carbon curvature change limit [1/m] (as the belt)
p.skin.rubber.E_MPa        = 2.47;   % rubber straps: natural rubber about 50 Shore A, as the belt rubber [EST +-25 %]
p.skin.rubber.t_mm         = 2.0;    % rubber strap thickness, full span width (as the belt rubber)
p.skin.rubber.prestretch   = 0.02;   % rubber strain with the strip slid furthest in (keeps it taut)
p.skin.rubber.strain_max   = 0.21;   % rubber strain with the strip pulled furthest out (belt rubber limit);
                                     % the strap length is sized from these two for each design
p.skin.rubber.cold_factor  = 3.0;    % rubber modulus multiplier in cold cases (as the belt) [EST x2-x10]
p.skin.rubber.mu           = 0.1;    % slot friction, low-friction liner, no rollers [EST: PTFE 0.05-0.1]
p.skin.rubber.guide_mm     = 60;     % length over which the slot guides the strip (sets the bending pinch) [EST]
p.skin.rubber.margin_mm    = 20;     % strip kept inside the slot at its most pulled-out
p.skin.rubber.anchor_mm    = 20;     % length taken by each rubber anchor and the strip-rubber joint [EST]
p.skin.rubber.anchor_frac  = 0.55;   % anchors must sit aft of this fraction of chord (room ahead of the 70 %
                                     % slots; rear spar position not chosen yet)
p.skin.rubber.pocket_h_mm  = 30;     % depth of each slot + rubber pocket inward from the skin [EST]
p.skin.rubber.step_deg     = 0.5;    % angle step of the hidden-rubber table
% -- used only when type = 'sliding' --
p.skin.mu = 0.1;           % friction coefficient at the sliding ends [EST: PTFE-lined slide 0.05-0.1].
                           % Friction acts against the sliding, so it resists the flap moving.
p.skin.motion = 'deploy';  % direction of motion friction is evaluated for: 'deploy' (flap going down)
                           % or 'retract' (flap coming up)
p.skin.bend_force_N = 748; % extra actuator force from skin bending at p.skin.bend_ref_deg, per metre of span.
                           % From the material handover (1.83 mm, hot-wet). Scaled linearly with flap angle
                           % and with span. 0 switches it off.
p.skin.bend_ref_deg = 30;  % flap angle the bend force above was quoted at

% -- used when type = 'stretch' --
% Each skin pulls on the tail with force = E * t * span * strain, along the skin.
p.skin.E_MPa   = 2;        % skin Young's modulus [MPa] (silicone, typical value)
p.skin.t_mm    = 5;        % skin thickness [mm]
p.skin.prestretch = 0.16;  % stretch built in at assembly (0.16 = 16 %), so the skin stays taut
p.skin.carries_compression = false;   % false = a skin that goes slack carries no load

%% ---- Mechanical lock (holds the flap in cruise) ------------------------------------------
% Cases with p.cases(k).locked = true are held by the lock, at p.lock.angle_deg only.
%   'none'  = no lock: the screw holds the flap in cruise, so it is sized for every case.
%   'screw' = brake on the screw or slider: the brake holds the slider. The screw carries no
%             cruise load, but link AB, the slider guide and links 3, 4, 5 still do.
%   'link3' = lock bolt from the fixed structure into link 3 at pin B, sliding in a slot that points
%             at O, so it only stops link 3 turning. The cruise load goes from the tail through
%             links 4, 5 and 3 into pin O, pin C and the bolt. Link AB, the slider and the screw
%             carry nothing. The bolt load is reported as the lock force and added to pin B.
p.lock.type      = 'none';
p.lock.angle_deg = 0;      % flap angle at which the lock engages (cruise position)

%% ---- Screw actuator ---------------------------------------------------------------------
% A screw (ball or lead screw) may only be loaded along its axis. The slider guide takes the side
% load from link AB, and the guide friction adds to what the screw must push:
%   screw force = |force along the rail| + mu_guide * |side load|
% This is the "actuator force" in every output, and the one the search minimises.
% The limit on how far AB may lean from the screw axis is o.max_rail_angle_deg in mw_opt_settings.m.
p.screw.mu_guide = 0.10;   % guide friction coefficient [EST: 0.1 PTFE plain slide, 0.005 rolling rail]

%% ---- Weight (0 = ignored) --------------------------------------------------------------
p.mass.tail_kg_per_m = 0;  % mass of the solid tail per metre of span [kg/m], multiplied by the case n_g

%% ---- Material: 6061-T6 typical handbook values (replace with your supplier's data) ---
p.mat.name     = '6061-T6';
p.mat.E_MPa    = 68900;    % Young's modulus
p.mat.Fty_MPa  = 276;      % tensile yield
p.mat.Fbry_MPa = 386;      % bearing yield at e/D = 2.0
p.mat.Fbry_eD15_MPa = 342; % bearing yield at e/D = 1.5: 386 x 54/61, the e/D 1.5 / 2.0 ratio of the 6061-T6
                           % forging bearing yields (54 and 61 ksi) in NASA's Materials Data Handbook: Aluminum
                           % Alloy 6061 (1972), table 7.4113. Between 1.5 and 2.0 the value is interpolated.
p.mat.Fsy_MPa  = 0.577*276;% shear yield (von Mises estimate)
p.mat.safety_factor = 1.5; % applied on yield at limit load
p.mat.density_kg_m3 = 2700;

%% ---- Link section and pins (NaN = not chosen yet: the code then reports what is needed)
p.sec.plate_t_mm   = NaN;  % plate thickness of the waterjet links
p.sec.link_w_mm    = NaN;  % in-plane width of each link arm
p.pin.d_mm         = NaN;  % pin diameter
p.pin.shear_planes = 2;    % 2 = double shear (clevis, default since 24 Nov 2026), 1 = single shear
p.pin.clearance_mm = 0.1;  % pin-to-hole clearance used for the free-play estimate (illustrative)
% Pin, bushing and lug hardware (sources: design-pipeline\phase1\pin_materials.md)
p.pin.material     = '15-5PH H1025 (AMS 5659)';
p.pin.Ftu_MPa      = 1069; % minimum ultimate tensile strength
p.pin.Fty_MPa      = 1000; % minimum tensile yield. Pin shear yield = 0.577 x this
p.pin.E_MPa        = 196000;
p.pin.d_min_mm     = 6;    % smallest pin used
p.bush.material    = 'Ni-Al bronze C63000 (AMS 4640)';
p.bush.wall_mm     = 2;    % bushing wall between pin and lug: hole = pin diameter + 2 x wall
p.bush.Fty_MPa     = 469;  % bushing yield (bearing on the bushing is checked against this)
p.lug.e_over_D     = 1.5;  % lug edge distance / hole diameter: lug outer radius = e_over_D x hole diameter
                           % (2.0 until 24 Nov 2026). At 1.5 the lug can also fail by shear-out (tear-out) or
                           % net-section tension, so mw_hardware checks both and enlarges the lug if needed;
                           % the bearing allowable is taken at this e/D (p.mat.Fbry_MPa, p.mat.Fbry_eD15_MPa).
p.lug.t_over_d     = 1.0;  % lug thickness / pin diameter (sets the bearing area and the pin bending arm)
p.sec.arm_aspect   = 5;    % width / thickness assumed for the bending arms in the mass estimate
p.sec.strut_aspect = 1;    % width / thickness of the triangle bars of links 3 and 4 in the sized fit check
                           % (1 = square bar; 2 until 24 Nov 2026).
                           % Thickness is out of the plane, so it costs no space inside the wing: a lower
                           % ratio (thicker plate) gives narrower bars that buckle less.

%% ---- XFOIL (only for run_xfoil_check: air loads on each design's own bent shape) ----------
% XFOIL 6.99 for Windows is a free download from MIT (web.mit.edu/drela/Public/web/xfoil).
% Put xfoil.exe in the data folder, on the Windows PATH, or give its full path here.
p.xfoil.exe        = '';   % '' = look in the data folder, then on the PATH
p.xfoil.timeout_s  = 60;   % a run that takes longer is stopped and counted as failed
p.xfoil.calibrate  = true; % true = add only the design's difference from the baseline to the tables (see run_xfoil_check)
p.xfoil.alpha_landing_deg = 5;     % same settings as the air-load tables (Phase 1)
p.xfoil.cl_cruise  = 0.68;
p.xfoil.mach       = [0.2, 0.707];  % landing, cruise
p.xfoil.Re         = [18e6, 22e6];  % landing, cruise (chord 3.8 m)

%% ---- Actuator reference (plots only, not a design limit) -----------------------------
p.act.ref_force_N = 40e3;  % about a 50 mm bore cylinder at 3000 psi. Change or set NaN to hide.

%% ---- Which design to run -----------------------------------------------------------------
p.design.use = 0;          % 0 = the values in this file. 1, 2, 3... = that row of results/top_designs.csv

%% ---- Output -----------------------------------------------------------------------------
p.out.make_plots   = true;
p.out.save_csv     = true;  % writes results/*.csv next to this file
p.out.run_selfcheck = true; % virtual-work and loop-closure checks
p.out.plot_deltas  = [-2 0 15 30];   % poses drawn in the geometry figure
end
