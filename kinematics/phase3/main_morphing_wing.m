    % MAIN_MORPHING_WING  Morphing-flap model: kinematics, fit inside the airfoil, air loads,
% pin and actuator forces, and link / pin sizing.
%
% How to run: open this file in MATLAB and press Run (choose "Change Folder" if asked).
% What to edit: only mw_params.m. Every input is there.
%
% Files: mw_params (inputs)   mw_setup (geometry + tables)   mw_pose (kinematics)
%        mw_skin (outer shape) mw_fit (gaps to skin)          mw_aero (external loads)
%        mw_statics (forces)   mw_stress (sizing)             mw_plots, mw_selfcheck
clear; clc; close all;
p = mw_params();
runDir = '';   % where this run's files go: the run a top design came from, else the newest run
if p.design.use > 0, [p, runDir] = mw_load_design(p, p.design.use); end   % a top design from Phase 3
G = mw_setup(p);
% 'sized' fit: the hardware sizes come from the forces, so evaluate the design once first
Hw = [];
if isfield(p.fit, 'mode') && strcmp(p.fit.mode, 'sized')
    Mh = mw_evaluate(p, mw_opt_settings(), 'full');
    Hw = Mh.hw;
    if isempty(Hw), fprintf('Note: hardware could not be sized (%s); fit shown for centrelines only.\n', Mh.reason); end
end

%% 1. Kinematic sweep and fit
deltas = linspace(p.sweep.delta_min_deg, p.sweep.delta_max_deg, p.sweep.n_points);
n = numel(deltas);
S = cell(1, n);  stroke = zeros(1, n);  theta = zeros(1, n);
pinGap = zeros(n, 6);  pinReq = zeros(n, 6);  linkGap = zeros(n, 9);  linkReq = zeros(n, 9);
for i = 1:n
    S{i} = mw_pose(G, deltas(i));
    if ~S{i}.ok
        error('The linkage cannot reach %.1f deg with these lengths. Reduce the range or change the links.', deltas(i));
    end
    stroke(i) = S{i}.stroke;  theta(i) = -S{i}.theta * 180/pi;
    F = mw_fit(G, p, S{i}, Hw);
    pinGap(i,:) = F.pinGap;  pinReq(i,:) = F.pinReq;  linkGap(i,:) = F.linkGap;  linkReq(i,:) = F.linkReq;
end
% how far past the range the linkage could go before it locks up
dLock = p.sweep.delta_max_deg;  sPrev = stroke(end);
while dLock < 120
    St = mw_pose(G, dLock + 0.5);
    if ~St.ok || St.stroke <= sPrev, break; end      % cannot assemble, or the stroke stops increasing (toggle)
    dLock = dLock + 0.5;  sPrev = St.stroke;
end

fprintf('MORPHING FLAP MODEL\n');
fprintf('Station: chord %.2f m, one mechanism per %.2f m of span\n', p.station.chord_m, p.station.span_per_mech_m);
fprintf('Layout:  fixed to %.0f%% chord, flexible %.0f%%-%.0f%%, solid tail %.0f%%-100%%\n', ...
    100*p.layout.x_flex_start, 100*p.layout.x_flex_start, 100*p.layout.x_flex_end, 100*p.layout.x_flex_end);
fprintf('Linkage scale %.3f  ->  AB %.0f, OB %.0f, OP %.0f, PD %.0f, CD %.0f, rail height %.0f, OC %.0f mm\n', ...
    G.scale, G.ell, G.a, G.d, G.r, G.LCD, G.h, G.cC);
fprintf('\nKinematics\n');
fprintf('  Stroke for %+.0f to %+.0f deg: %.1f mm (%.2f deg of flap per mm on average)\n', deltas(1), deltas(end), ...
    stroke(end) - stroke(1), (deltas(end) - deltas(1)) / (stroke(end) - stroke(1)));
fprintf('  Mid-link (link 3) angle at full deflection: %.1f deg\n', theta(end));
fprintf('  Linkage locks up (toggle point) at about %+.1f deg of flap, %.1f mm of stroke past full deflection\n', dLock, sPrev - stroke(end));
S0 = mw_pose(G, 0);
fprintf('  Slider pin A sits at %.1f%% chord at neutral\n', 100*S0.A(1)/G.c);

if isfield(p.fit, 'mode') && strcmp(p.fit.mode, 'sized')
    fprintf('\nFit inside the profile (worst pose over the sweep). Needed = hardware size + %.1f mm skin + %.0f mm clearance\n', mw_fit_skin(p), p.fit.clearance_mm);
    if isfield(p.fit, 'rigid_tail') && p.fit.rigid_tail
        fprintf('  E and T are rigid points (option B: link 4 and the tail rib are one plate); the last %.0f mm of\n  bars P-E, P-T, D-T are part of the plate, trimmed to the belt track.\n', p.fit.tail_trim_mm);
    end
else
    fprintf('\nFit inside the profile (worst pose over the sweep)\n');
end
fprintf('  %-6s %12s %12s %10s  %s\n', 'Item', 'Gap (mm)', 'Needed (mm)', 'At (deg)', 'Status');
names = [F.pinNames, F.linkNames];
gapAll = [pinGap, linkGap];  reqAll = [pinReq, linkReq];
fitOK = true;
for k = 1:numel(names)
    [~, j] = min(gapAll(:,k) ./ reqAll(:,k));
    g = gapAll(j,k);  rq = reqAll(j,k);
    if g < 0, st = 'OUTSIDE the skin';  fitOK = false;
    elseif g < rq, st = 'too close';     fitOK = false;
    else, st = 'ok';
    end
    fprintf('  %-6s %12.1f %12.1f %10.1f  %s\n', names{k}, g, rq, deltas(j), st);
end
if ~isempty(Hw) && isfield(p.fit, 'rigid_tail') && p.fit.rigid_tail
    TF = mw_tail_fitting(G, p, S, Hw);
    if TF.ratio < 1, st = 'too thin';  fitOK = false; else, st = 'ok'; end
    fprintf('  %-6s %12.1f %12.1f %10s  %s   (tail fitting: depth under the belt over all angles vs. bars it carries, at x = %.0f mm)\n', ...
        'Tail', TF.depth, TF.need, 'all', st, TF.xWorst);
    fprintf('  Tail fitting: outer edge pulled in under the belt by D-T %.1f, P-T %.1f, P-E %.1f mm (material given back inboard).\n', TF.pullIn);
end
if fitOK, fprintf('  Result: the linkage FITS with the required gap.\n');
else,     fprintf('  Result: the linkage does NOT fit with the required gap.\n'); end

%% 1b. Roller belt (p.skin.type = 'belt')
if strcmp(p.skin.type, 'belt')
    Bt = G.belt;  bp = p.skin.belt;  ib = 2:numel(Bt.d)-1;
    [~, j30] = min(abs(Bt.d - p.sweep.delta_max_deg));
    fprintf('\nRoller belt (carbon IM7/8552 %.2f mm + natural rubber %.1f mm, pure roller, per mechanism)\n', bp.t_carbon_mm, bp.t_rubber_mm);
    fprintf('  Upper skin %.1f..%.1f mm, lower %.1f..%.1f mm; total change %.1f..%+.1f mm (0 deg = 0)\n', ...
        min(Bt.Lu(ib)), max(Bt.Lu(ib)), min(Bt.Ll(ib)), max(Bt.Ll(ib)), min(Bt.net(ib)), max(Bt.net(ib)));
    fprintf('  Carbon strips from the 70 %% anchors: upper %.0f mm, lower %.0f mm. Trailing edge %.1f mm, roller r %.1f mm\n', Bt.Cu, Bt.Cl, Bt.TE_mm, Bt.roller_r_mm);
    fprintf('  Rubber: unstretched %.0f mm, in use %.0f..%.0f mm; strain %.1f..%.1f %% + %.1f %% round the roller = peak %.1f %% (limit %.0f %%)\n', ...
        Bt.L0_rubber, min(Bt.Lsil(ib)), max(Bt.Lsil(ib)), 100*min(Bt.epsM(ib)), 100*max(Bt.epsM(ib)), 100*Bt.epsB, 100*Bt.peak_strain, 100*bp.peak_strain_max);
    fprintf('  Belt tension %.0f..%.0f N at room temperature, x%.0f in cold cases\n', min(Bt.T_RT(ib)), max(Bt.T_RT(ib)), bp.cold_factor);
    fprintf('  Carbon curvature change up to %.2f /m (limit %.0f /m): surface strain %.3f %%, cycle range %.3f %%\n', ...
        Bt.dk_max_per_m, bp.dk_max_per_m, 100*Bt.carbon_strain_peak, 100*Bt.carbon_strain_range);
    fprintf('  Carbon bending: energy %.1f J at %+.0f deg; extra screw force %.0f N there (D11 %.0f N.mm, cold-dry)\n', ...
        Bt.U(j30)/1000, Bt.d(j30), Bt.dUdx(j30), bp.D11_Nmm);
    if p.out.save_csv
        beltRows = [Bt.d(ib)', Bt.xA(ib) - G.xA0, Bt.Lu(ib) - Bt.Lu(Bt.d == 0), Bt.Ll(ib) - Bt.Ll(Bt.d == 0), Bt.net(ib), ...
            100*Bt.epsM(ib), 100*(Bt.epsM(ib) + Bt.epsB), Bt.T_RT(ib), bp.cold_factor*Bt.T_RT(ib), Bt.U(ib)/1000, Bt.dUdx(ib), Bt.dUdd(ib)];
    end
end

%% 1c. Roller slot (p.skin.type = 'roller_slot')
if strcmp(p.skin.type, 'roller_slot')
    Rt = G.roller;  rp = p.skin.roller;  ir = 2:numel(Rt.d)-1;
    [~, j30] = min(abs(Rt.d - p.sweep.delta_max_deg));
    fprintf('\nRoller slot (carbon IM7/8552 %.2f mm both sides, moulded at 0 deg, frictionless rollers, per mechanism)\n', rp.t_carbon_mm);
    fprintf('  Upper skin (fixed at both ends): length change %+.3f..%+.3f %% (rule +-%.2f %%); tension up to %.1f kN\n', ...
        100*min(Rt.epsU(ir)), 100*max(Rt.epsU(ir)), 100*o_len_tol(), max(Rt.Tu(ir))/1000);
    fprintf('  Lower skin: free length %.1f..%.1f mm; slides %.1f mm into the slot, %.1f mm out; strip inside %.1f..%.1f mm\n', ...
        min(Rt.Ll(ir)), max(Rt.Ll(ir)), Rt.travel_in, Rt.pull_out, min(Rt.inside(ir)), max(Rt.inside(ir)));
    fprintf('  Slot pocket: %.0f mm long, %.0f mm deep (rollers %.0f mm, pairs %.0f mm apart)\n', Rt.pocket_len, rp.pocket_h_mm, rp.roller_d_mm, rp.spacing_mm);
    fprintf('  Carbon curvature change: upper %.2f /m, lower %.2f /m (limit %.0f /m)\n', Rt.dk_up, Rt.dk_lo, rp.dk_max_per_m);
    fprintf('  Bending at %+.0f deg: energy %.1f J, extra screw force %.0f N; mouth moment %.1f N.m, roller-pair force %.0f N\n', ...
        Rt.d(j30), Rt.U(j30)/1000, Rt.dUdx(j30), Rt.M_mouth(j30)/1000, Rt.N_roller(j30));
    if p.out.save_csv
        rollRows = [Rt.d(ir)', Rt.xA(ir) - G.xA0, 100*Rt.epsU(ir), Rt.Tu(ir), Rt.Ll(ir), Rt.inside(ir), ...
            Rt.U(ir)/1000, Rt.dUdx(ir), Rt.dUdd(ir), Rt.M_mouth(ir), Rt.N_roller(ir)];
    end
end

%% 1d. Hidden rubber (p.skin.type = 'rubber_slot')
if strcmp(p.skin.type, 'rubber_slot')
    Rb = G.rubber;  rp = p.skin.rubber;  ir = 2:numel(Rb.d)-1;
    [~, j30] = min(abs(Rb.d - p.sweep.delta_max_deg));
    fprintf('\nHidden rubber (carbon IM7/8552 %.2f mm both sides, slots at 70 %% chord, rubber %.1f mm, friction %.2f, per mechanism)\n', ...
        rp.t_carbon_mm, rp.t_mm, rp.mu);
    nm = {'Upper', 'Lower'};
    for j = 1:2
        fprintf('  %s strip: free length %.1f..%.1f mm (out %.1f, in %.1f mm); rubber %.0f mm unstretched, strain %.0f..%.0f %%,\n', ...
            nm{j}, min(Rb.Lf(ir,j)), max(Rb.Lf(ir,j)), Rb.pull_out(j), Rb.slide_in(j), Rb.Lr(j), 100*rp.prestretch, 100*rp.strain_max);
        fprintf('    tension %.0f..%.0f N (x%.0f cold); slot + rubber need %.0f mm, room to %.0f %% chord %.0f mm\n', ...
            min(Rb.T_RT(ir,j)), max(Rb.T_RT(ir,j)), rp.cold_factor, Rb.need(j), 100*rp.anchor_frac, Rb.room(j));
    end
    fprintf('  Carbon curvature change: upper %.2f /m, lower %.2f /m (limit %.0f /m)\n', Rb.dk(1), Rb.dk(2), rp.dk_max_per_m);
    fprintf('  Bending at %+.0f deg: energy %.1f J, extra screw force %.0f N; mouth moments %.1f / %.1f N.m\n', ...
        Rb.d(j30), Rb.U(j30)/1000, Rb.dUdx(j30), Rb.M_mouth(j30,1)/1000, Rb.M_mouth(j30,2)/1000);
    if p.out.save_csv
        rubRows = [Rb.d(ir)', Rb.xA(ir) - G.xA0, Rb.Lf(ir,:), Rb.inside(ir,:), 100*Rb.strain(ir,:), Rb.T_RT(ir,:), ...
            Rb.U(ir)/1000, Rb.dUdx(ir), Rb.dUdd(ir), Rb.M_mouth(ir,:)];
    end
end
%% 2. Loads, forces and sizing for every active case
out.delta = deltas;  out.stroke = stroke;
out.pinRatio = pinGap ./ pinReq;  out.linkRatioMin = min(linkGap ./ linkReq, [], 2);
out.cases = cell(1, numel(p.cases));
fprintf('\nForces per mechanism (air-load model: %s)\n', p.aero.model);
fprintf('  Actuator = screw force including guide friction. Lock: %s.\n', p.lock.type);
if isfield(p.aero, 'loads') && strcmp(p.aero.loads, 'load_factor')
    fprintf('  Loads from the load factor: section CL = %.3f x wing CL (k_section), wing CL = n x mass x g / (q x %.1f m2).\n', G.kSec, p.wing.S_m2);
else
    fprintf('  Loads from the fixed tables (angle of attack 5 deg landing, CL 0.68 cruise).\n');
end
fprintf('  %-34s %9s %12s %9s %12s %12s %9s\n', 'Case', 'q (kPa)', 'Actuator kN', 'at deg', 'Max pin kN', 'Pin', 'Lock kN');
for k = 1:numel(p.cases)
    lc = p.cases(k);
    if ~mw_case_active(p, lc), continue; end
    [dd, lockd] = mw_case_deltas(p, lc, deltas);
    m = numel(dd);
    r = struct();
    r.name = lc.name;  r.delta = dd;
    r.locked = lockd;  r.lock = zeros(1, m);  r.alpha = nan(1, m);  r.cl_need = nan(1, m);  r.stall = zeros(1, m);
    r.Fact = zeros(1, m);  r.pin = zeros(m, 6);  r.railN = zeros(1, m);  r.pinT = zeros(1, m);  r.pinE = zeros(1, m);
    r.N = zeros(m, 7);  r.M = zeros(m, 7);  r.A_req = zeros(m, 7);  r.Z_req = zeros(m, 7);  r.I_req = zeros(m, 7);
    r.w_req = nan(m, 7);  r.RF = nan(m, 7);  r.RF_buck = nan(m, 7);
    r.pinF = zeros(m, 8);  r.d_req = zeros(m, 8);  r.dt_req = zeros(m, 8);  r.RF_shear = nan(m, 8);  r.RF_bear = nan(m, 8);
    r.F4 = zeros(m, 2);  r.M4 = zeros(1, m);
    for i = 1:m
        Si = mw_pose(G, dd(i));
        W = mw_aero(G, p, lc, Si);
        R = mw_statics(G, Si, W.F4, W.M4, lockd);
        Q = mw_stress(G, p, Si, R, W);
        r.lock(i) = R.Flock;  r.alpha(i) = W.alpha;  r.cl_need(i) = W.cl_need;  r.stall(i) = W.stall;
        r.Fact(i) = R.Fscrew;  r.pin(i,:) = R.pinMag;  r.railN(i) = R.N;
        r.pinT(i) = norm(W.F_T);  r.pinE(i) = norm(W.F_E);  r.F4(i,:) = W.F4;  r.M4(i) = W.M4;
        r.N(i,:) = Q.N;  r.M(i,:) = Q.M;  r.A_req(i,:) = Q.A_req;  r.Z_req(i,:) = Q.Z_req;  r.I_req(i,:) = Q.I_req;
        r.w_req(i,:) = Q.w_req;  r.RF(i,:) = Q.RF;  r.RF_buck(i,:) = Q.RF_buck;
        r.pinF(i,:) = Q.pinF;  r.d_req(i,:) = Q.d_req;  r.dt_req(i,:) = Q.dt_req;
        r.RF_shear(i,:) = Q.RF_shear;  r.RF_bear(i,:) = Q.RF_bear;
    end
    r.memNames = Q.memNames;  r.pinNames = Q.pinNames;  r.L = Q.L;
    out.cases{k} = r;
    [~, ia] = max(abs(r.Fact));  [pm, ip] = max(r.pin(:));  [~, jp] = ind2sub(size(r.pin), ip);
    pn = {'A','B','O','P','D','C'};
    fprintf('  %-34s %9.2f %12.1f %9.1f %12.1f %12s %9.1f\n', lc.name, lc.q_Pa/1000, r.Fact(ia)/1000, dd(ia), pm/1000, pn{jp}, max(r.lock)/1000);
    if ~all(isnan(r.alpha))
        st = '';  if any(r.stall == 1), st = sprintf(', lift not reached below stall at %d of %d angles', sum(r.stall == 1), m); end
        if any(r.stall == -1), st = [st, sprintf(', below the lowest table angle at %d angles', sum(r.stall == -1))]; end
        fprintf('  %-34s n = %+.1f, %.0f t: section CL needed %.2f, angle of attack %.1f to %.1f deg%s\n', '', lc.n_g, lc.mass_kg/1000, r.cl_need(1), min(r.alpha), max(r.alpha), st);
    end
end
if ~isnan(p.act.ref_force_N)
    fprintf('  Actuator reference: %.0f kN\n', p.act.ref_force_N/1000);
end

%% 3. Sizing table for the primary case
r = out.cases{p.primary_case};
fprintf('\nLink loads and required sections: %s, %s, safety factor %.2f on yield\n', r.name, p.mat.name, p.mat.safety_factor);
fprintf('  %-17s %8s %9s %9s %10s %10s %10s %10s\n', 'Member', 'L (mm)', 'Tens. kN', 'Comp. kN', 'Bend. N.m', 'A req mm2', 'Z req mm3', 'I req mm4');
for k = 1:7
    fprintf('  %-17s %8.0f %9.1f %9.1f %10.0f %10.0f %10.0f %10.0f\n', r.memNames{k}, r.L(k), ...
        max(max(r.N(:,k)), 0)/1000, max(max(-r.N(:,k)), 0)/1000, max(r.M(:,k))/1000, ...
        max(r.A_req(:,k)), max(r.Z_req(:,k)), max(r.I_req(:,k)));
end
fprintf('  A req = area for axial load, Z req = section modulus (I/y) for bending, I req = second moment against buckling.\n');
if isnan(p.sec.plate_t_mm)
    fprintf('  Set p.sec.plate_t_mm in mw_params to get the minimum link width, and p.sec.link_w_mm to get stresses and reserve factors.\n');
else
    fprintf('\n  With %.1f mm plate:\n  %-17s %14s', p.sec.plate_t_mm, 'Member', 'Min width mm');
    if ~isnan(p.sec.link_w_mm), fprintf(' %14s %14s', 'RF stress', 'RF buckling'); end
    fprintf('\n');
    for k = 1:7
        fprintf('  %-17s %14.1f', r.memNames{k}, max(r.w_req(:,k)));
        if ~isnan(p.sec.link_w_mm), fprintf(' %14.2f %14.2f', min(r.RF(:,k)), min(r.RF_buck(:,k))); end
        fprintf('\n');
    end
    fprintf('  RF = reserve factor = allowable / actual. It must be at least 1.\n');
end
fprintf('\n  %-5s %12s %16s %18s', 'Pin', 'Max force kN', 'Min diameter mm', 'Min d x t (mm2)');
if ~isnan(p.pin.d_mm), fprintf(' %10s %10s', 'RF shear', 'RF bearing'); end
fprintf('\n');
for k = 1:8
    fprintf('  %-5s %12.1f %16.1f %18.0f', r.pinNames{k}, max(r.pinF(:,k))/1000, max(r.d_req(:,k)), max(r.dt_req(:,k)));
    if ~isnan(p.pin.d_mm), fprintf(' %10.2f %10.2f', min(r.RF_shear(:,k)), min(r.RF_bear(:,k))); end
    fprintf('\n');
end
fprintf('  Pin diameter = largest of shear (%d shear plane(s)), bearing and pin bending. d x t = pin diameter times plate thickness needed in bearing.\n', p.pin.shear_planes);
if ~isempty(Hw)
    fprintf('\nSized hardware used in the fit check (pin %s, bushing %s, %.1f mm wall, lug e/D %.1f)\n', p.pin.material, p.bush.material, p.bush.wall_mm, p.lug.e_over_D);
    pn8 = {'A','B','O','P','D','C','T','E'};
    fprintf('  %-5s %10s %10s %14s  %s\n', 'Pin', 'Pin d mm', 'Hole mm', 'Lug radius mm', 'Lug size set by');
    for k = 1:6, fprintf('  %-5s %10.1f %10.1f %14.1f  %s\n', pn8{k}, Hw.pin_d(k), Hw.hole_D(k), Hw.lugR(k), Hw.lugGov{k}); end
    fprintf('  Lug checks (6061, thickness = %.1f x pin): bearing at e/D %.1f (%.0f MPa yield), shear-out and net section.\n', p.lug.t_over_d, p.lug.e_over_D, mw_bearing_allowable(p));
    fprintf('  Link widths (AB, CD = round bar diameter; links 3 and 4 = triangle bars from their axial forces):\n  ');
    for k = 1:9, fprintf('%s %.0f   ', Hw.linkNames{k}, Hw.linkWidth(k)); end
    fprintf('mm\n');
end

%% 3b. Link 4 built as bars (P-D, D-T, P-T, P-E, T-E): axial force in each, primary case
lc = p.cases(p.primary_case);  N4 = zeros(n, 5);
for i = 1:n
    W = mw_aero(G, p, lc, S{i});  R = mw_statics(G, S{i}, W.F4, W.M4);
    N4(i,:) = mw_link4_truss(S{i}, R, W);
end
bn = {'P-D','D-T','P-T','P-E','T-E'};
fprintf('\nLink 4 as bars: axial force over the sweep, %s (+ tension, - compression)\n', lc.name);
fprintf('  %-5s %12s %12s\n', 'Bar', 'Max tens. kN', 'Max comp. kN');
for k = 1:5
    fprintf('  %-5s %12.1f %12.1f\n', bn{k}, max(max(N4(:,k)), 0)/1000, max(max(-N4(:,k)), 0)/1000);
end

%% 4. Checks, files, plots
if p.out.run_selfcheck, mw_selfcheck(G, p, deltas(1:4:end)); end
if p.out.save_csv || p.out.make_plots   % outputs go to results/run_###/model_design<k> (k = p.design.use)
    if isempty(runDir), runDir = mw_run_folder('', '', false); end
    rd = fullfile(runDir, sprintf('model_design%d', p.design.use));
    fid = fopen(fullfile(runDir, 'run_log.txt'), 'a');
    fprintf(fid, '%s  main_morphing_wing, design %d\r\n', datestr(now, 'yyyy-mm-dd HH:MM'), p.design.use);  fclose(fid); %#ok<TNOW1,DATST>
    if ~exist(rd, 'dir'), mkdir(rd); end
    copyfile(which('mw_params'), fullfile(rd, 'settings_mw_params.txt'));
end
if p.out.save_csv
    fid = fopen(fullfile(rd, 'fit.csv'), 'w');
    fprintf(fid, 'delta_deg,stroke_mm,gapA,gapB,gapO,gapC,gapP,gapD,gapAB,gapOB,gapOP,gapBP,gapPD,gapCD,gapDT,gapPT,gapPE,min_gap_ratio\n');
    fprintf(fid, [repmat('%.4f,', 1, 17) '%.4f\n'], [deltas(:), stroke(:), pinGap, linkGap, min([out.pinRatio, linkGap./linkReq], [], 2)]');
    fclose(fid);
    for k = 1:numel(out.cases)
        r = out.cases{k};
        if isempty(r), continue; end
        fid = fopen(fullfile(rd, sprintf('forces_case%d.csv', k)), 'w');
        fprintf(fid, '%s\n', ['# ' r.name ' | forces in N per mechanism, moments in N.mm']);
        fprintf(fid, ['delta_deg,screw_N,rail_normal_N,lock_N,pinA,pinB,pinO,pinP,pinD,pinC,attachT,attachE,' ...
            'N_AB,N_CD,N_OB,N_OP,N_PD,N_PT,N_PE,M_OB,M_OP,M_PD,M_PT,M_PE,ext_Fx,ext_Fy,ext_M_about_P\n']);
        Mx = [r.delta(:), r.Fact(:), r.railN(:), r.lock(:), r.pin, r.pinT(:), r.pinE(:), r.N, r.M(:,3:7), r.F4, r.M4(:)];
        fprintf(fid, [repmat('%.4f,', 1, size(Mx,2)-1) '%.4f\n'], Mx');
        fclose(fid);
    end
    if strcmp(p.skin.type, 'belt')
        fid = fopen(fullfile(rd, 'belt.csv'), 'w');
        fprintf(fid, 'delta_deg,stroke_mm,dL_upper_mm,dL_lower_mm,dL_net_mm,rubber_membrane_pct,rubber_peak_pct,T_RT_N,T_cold_N,Ubend_J,Fscrew_bend_N,M_bend_Nmm_per_rad\n');
        fprintf(fid, [repmat('%.5g,', 1, 11) '%.5g\n'], beltRows');
        fclose(fid);
    end
    if strcmp(p.skin.type, 'roller_slot')
        fid = fopen(fullfile(rd, 'roller_slot.csv'), 'w');
        fprintf(fid, 'delta_deg,stroke_mm,upper_strain_pct,upper_tension_N,lower_free_mm,lower_inside_slot_mm,Ubend_J,Fscrew_bend_N,M_bend_Nmm_per_rad,M_mouth_Nmm,roller_pair_N\n');
        fprintf(fid, [repmat('%.5g,', 1, 10) '%.5g\n'], rollRows');
        fclose(fid);
    end
    if strcmp(p.skin.type, 'rubber_slot')
        fid = fopen(fullfile(rd, 'rubber_slot.csv'), 'w');
        fprintf(fid, ['delta_deg,stroke_mm,upper_free_mm,lower_free_mm,upper_inside_mm,lower_inside_mm,upper_rubber_strain_pct,' ...
            'lower_rubber_strain_pct,upper_T_RT_N,lower_T_RT_N,Ubend_J,Fscrew_bend_N,M_bend_Nmm_per_rad,upper_M_mouth_Nmm,lower_M_mouth_Nmm\n']);
        fprintf(fid, [repmat('%.5g,', 1, 14) '%.5g\n'], rubRows');
        fclose(fid);
    end
    extraCsv = '';
    if strcmp(p.skin.type, 'belt'), extraCsv = ' and belt.csv'; elseif strcmp(p.skin.type, 'roller_slot'), extraCsv = ' and roller_slot.csv';
    elseif strcmp(p.skin.type, 'rubber_slot'), extraCsv = ' and rubber_slot.csv'; end
    fprintf('\nSaved fit.csv, forces_case*.csv%s in %s\n', extraCsv, rd);
end
if p.out.make_plots
    mw_plots(G, p, out);
    figs = findall(0, 'Type', 'figure');   % all open figures are this run's (close all at the top)
    for f = figs(:)'
        nm = regexprep(get(f, 'Name'), '[^A-Za-z0-9]+', '_');
        if isempty(nm), nm = sprintf('figure%d', get(f, 'Number')); end
        print(f, fullfile(rd, ['fig_' lower(nm) '.png']), '-dpng', '-r130');
    end
    fprintf('Saved %d figures in %s\n', numel(figs), rd);
end

function t = o_len_tol()
o = mw_opt_settings();  t = o.roller_len_tol;
end
