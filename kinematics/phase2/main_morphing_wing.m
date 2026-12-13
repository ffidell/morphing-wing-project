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
G = mw_setup(p);

%% 1. Kinematic sweep and fit
deltas = linspace(p.sweep.delta_min_deg, p.sweep.delta_max_deg, p.sweep.n_points);
n = numel(deltas);
S = cell(1, n);  stroke = zeros(1, n);  theta = zeros(1, n);
pinGap = zeros(n, 6);  pinReq = zeros(n, 6);  linkGap = zeros(n, 6);  linkReq = zeros(n, 6);
for i = 1:n
    S{i} = mw_pose(G, deltas(i));
    if ~S{i}.ok
        error('The linkage cannot reach %.1f deg with these lengths. Reduce the range or change the links.', deltas(i));
    end
    stroke(i) = S{i}.stroke;  theta(i) = -S{i}.theta * 180/pi;
    F = mw_fit(G, p, S{i});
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

fprintf('\nFit inside the profile (worst pose over the sweep)\n');
fprintf('  %-6s %12s %12s %10s  %s\n', 'Item', 'Gap (mm)', 'Needed (mm)', 'At (deg)', 'Status');
names = [F.pinNames, F.linkNames];
gapAll = [pinGap, linkGap];  reqAll = [pinReq, linkReq];
fitOK = true;
for k = 1:12
    [~, j] = min(gapAll(:,k) ./ reqAll(:,k));
    g = gapAll(j,k);  rq = reqAll(j,k);
    if g < 0, st = 'OUTSIDE the skin';  fitOK = false;
    elseif g < rq, st = 'too close';     fitOK = false;
    else, st = 'ok';
    end
    fprintf('  %-6s %12.1f %12.1f %10.1f  %s\n', names{k}, g, rq, deltas(j), st);
end
if fitOK, fprintf('  Result: the linkage FITS with the required gap.\n');
else,     fprintf('  Result: the linkage does NOT fit with the required gap.\n'); end

%% 2. Loads, forces and sizing for every active case
out.delta = deltas;  out.stroke = stroke;
out.pinRatio = pinGap ./ pinReq;  out.linkRatioMin = min(linkGap ./ linkReq, [], 2);
out.cases = cell(1, numel(p.cases));
fprintf('\nForces per mechanism (air-load model: %s)\n', p.aero.model);
fprintf('  %-34s %9s %12s %9s %12s %12s\n', 'Case', 'q (kPa)', 'Actuator kN', 'at deg', 'Max pin kN', 'Pin');
for k = 1:numel(p.cases)
    lc = p.cases(k);
    if ~lc.active, continue; end
    if isempty(lc.deltas), dd = deltas; else, dd = lc.deltas; end
    m = numel(dd);
    r = struct();
    r.name = lc.name;  r.delta = dd;
    r.Fact = zeros(1, m);  r.pin = zeros(m, 6);  r.railN = zeros(1, m);  r.pinT = zeros(1, m);  r.pinE = zeros(1, m);
    r.N = zeros(m, 7);  r.M = zeros(m, 7);  r.A_req = zeros(m, 7);  r.Z_req = zeros(m, 7);  r.I_req = zeros(m, 7);
    r.w_req = nan(m, 7);  r.RF = nan(m, 7);  r.RF_buck = nan(m, 7);
    r.pinF = zeros(m, 8);  r.d_req = zeros(m, 8);  r.dt_req = zeros(m, 8);  r.RF_shear = nan(m, 8);  r.RF_bear = nan(m, 8);
    r.F4 = zeros(m, 2);  r.M4 = zeros(1, m);
    for i = 1:m
        Si = mw_pose(G, dd(i));
        W = mw_aero(G, p, lc, Si);
        R = mw_statics(G, Si, W.F4, W.M4);
        Q = mw_stress(G, p, Si, R, W);
        r.Fact(i) = R.Fact;  r.pin(i,:) = R.pinMag;  r.railN(i) = R.N;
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
    fprintf('  %-34s %9.2f %12.1f %9.1f %12.1f %12s\n', lc.name, lc.q_Pa/1000, r.Fact(ia)/1000, dd(ia), pm/1000, pn{jp});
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
fprintf('  Pin diameter is for %d shear plane(s). d x t = pin diameter times plate thickness needed in bearing.\n', p.pin.shear_planes);

%% 4. Checks, files, plots
if p.out.run_selfcheck, mw_selfcheck(G, p, deltas(1:4:end)); end
if p.out.save_csv
    here = fileparts(mfilename('fullpath'));
    if isempty(here), here = pwd; end
    rd = fullfile(here, 'results');
    if ~exist(rd, 'dir'), mkdir(rd); end
    fid = fopen(fullfile(rd, 'fit.csv'), 'w');
    fprintf(fid, 'delta_deg,stroke_mm,gapA,gapB,gapO,gapC,gapP,gapD,gapAB,gapOB,gapOP,gapBP,gapPD,gapCD,min_gap_ratio\n');
    fprintf(fid, [repmat('%.4f,', 1, 14) '%.4f\n'], [deltas(:), stroke(:), pinGap, linkGap, min([out.pinRatio, linkGap./linkReq], [], 2)]');
    fclose(fid);
    for k = 1:numel(out.cases)
        r = out.cases{k};
        if isempty(r), continue; end
        fid = fopen(fullfile(rd, sprintf('forces_case%d.csv', k)), 'w');
        fprintf(fid, '%s\n', ['# ' r.name ' | forces in N per mechanism, moments in N.mm']);
        fprintf(fid, ['delta_deg,actuator_N,rail_normal_N,pinA,pinB,pinO,pinP,pinD,pinC,attachT,attachE,' ...
            'N_AB,N_CD,N_OB,N_OP,N_PD,N_PT,N_PE,M_OB,M_OP,M_PD,M_PT,M_PE,ext_Fx,ext_Fy,ext_M_about_P\n']);
        Mx = [r.delta(:), r.Fact(:), r.railN(:), r.pin, r.pinT(:), r.pinE(:), r.N, r.M(:,3:7), r.F4, r.M4(:)];
        fprintf(fid, [repmat('%.4f,', 1, size(Mx,2)-1) '%.4f\n'], Mx');
        fclose(fid);
    end
    fprintf('\nSaved fit.csv and forces_case*.csv in %s\n', rd);
end
if p.out.make_plots, mw_plots(G, p, out); end
