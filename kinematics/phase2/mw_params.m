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

%% ---- Placement of the linkage inside the airfoil -------------------------------------
p.mech.scale    = 'auto';  % 'auto' = flexible length / (L_OP + L_PT), or a number (mm per unit)
p.mech.yO_frac  = 0.50;    % height of O through the thickness at x_flex_start: 0 = lower skin, 1 = upper skin
p.mech.tilt_deg = 0;       % rotation of the whole linkage (and slider rail) about O, + = nose up

%% ---- Fit rule -------------------------------------------------------------------------
p.fit.min_gap_frac = 0.10; % every pin and link must stay this fraction of the local thickness from the skin
p.fit.min_gap_mm   = 0;    % extra absolute minimum gap [mm]; the larger of the two rules applies

%% ---- Air loads -------------------------------------------------------------------------
p.aero.model = 'attached'; % 'attached' = no flow separation (conservative), 'viscous' = with separation
% Load cases. q = dynamic pressure [Pa]. regime 'landing' uses the low-speed table over the sweep;
% 'cruise' uses the high-speed table and is evaluated at the listed deflections only.
kt = 0.514444;  rho0 = 1.225;
k = 1;
p.cases(k).name   = 'Limit, flaps down (VFE 177 kt)';
p.cases(k).q_Pa   = 0.5*rho0*(177*kt)^2;
p.cases(k).regime = 'landing';   p.cases(k).deltas = [];        % [] = whole sweep
p.cases(k).n_g    = 2.0;         p.cases(k).active = true;
k = 2;
p.cases(k).name   = 'Limit, cruise (VMO 350 kt)';
p.cases(k).q_Pa   = 0.5*rho0*(350*kt)^2;
p.cases(k).regime = 'cruise';    p.cases(k).deltas = [-2 0];
p.cases(k).n_g    = 2.5;         p.cases(k).active = true;
k = 3;
p.cases(k).name   = 'Typical approach (136 kt)';
p.cases(k).q_Pa   = 0.5*rho0*(136*kt)^2;
p.cases(k).regime = 'landing';   p.cases(k).deltas = [];
p.cases(k).n_g    = 1.0;         p.cases(k).active = true;
k = 4;
p.cases(k).name   = 'Typical cruise (M 0.78, FL370)';
p.cases(k).q_Pa   = 0.7*21663*0.78^2;       % 0.7 * static pressure * Mach^2
p.cases(k).regime = 'cruise';    p.cases(k).deltas = [-2 0];
p.cases(k).n_g    = 1.0;         p.cases(k).active = true;
p.primary_case = 1;        % case used for the detailed plots and stress tables

%% ---- Flexible skin stiffness (0 = ignored) -------------------------------------------
% Each skin is a straight spring between the fixed structure and the tail: k = E * t * span / length.
p.skin.E_MPa   = 0;        % skin Young's modulus [MPa]. 0 switches skin stiffness off.
p.skin.t_mm    = 2;        % skin thickness [mm] (only matters when E_MPa > 0)
p.skin.carries_compression = false;   % false = a skin that gets shorter goes slack (wrinkles)

%% ---- Weight (0 = ignored) --------------------------------------------------------------
p.mass.tail_kg_per_m = 0;  % mass of the solid tail per metre of span [kg/m], multiplied by the case n_g

%% ---- Material: 6061-T6 typical handbook values (replace with your supplier's data) ---
p.mat.name     = '6061-T6';
p.mat.E_MPa    = 68900;    % Young's modulus
p.mat.Fty_MPa  = 276;      % tensile yield
p.mat.Fbry_MPa = 386;      % bearing yield
p.mat.Fsy_MPa  = 0.577*276;% shear yield (von Mises estimate)
p.mat.safety_factor = 1.0; % applied on yield. 1.0 = limit load must not yield

%% ---- Link section and pins (NaN = not chosen yet: the code then reports what is needed)
p.sec.plate_t_mm   = NaN;  % plate thickness of the waterjet links
p.sec.link_w_mm    = NaN;  % in-plane width of each link arm
p.pin.d_mm         = NaN;  % pin diameter
p.pin.shear_planes = 1;    % 1 = single shear (conservative), 2 = double shear (clevis)

%% ---- Actuator reference (plots only, not a design limit) -----------------------------
p.act.ref_force_N = 40e3;  % about a 50 mm bore cylinder at 3000 psi. Change or set NaN to hide.

%% ---- Output -----------------------------------------------------------------------------
p.out.make_plots   = true;
p.out.save_csv     = true;  % writes results/*.csv next to this file
p.out.run_selfcheck = true; % virtual-work and loop-closure checks
p.out.plot_deltas  = [-2 0 15 30];   % poses drawn in the geometry figure
end
