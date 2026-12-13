function run_xfoil_check(repolish)
% RUN_XFOIL_CHECK  Air loads on each top design's OWN bent shape, from XFOIL, instead of the tables.
% The air-load tables were made for one reference flap shape. Each design bends its flexible section a
% little differently (up to the tail-path tolerance), so its real loads differ. This step:
%   1. runs XFOIL on every top design (and the baseline) at each table point (flap angle, and with the
%      load-factor model each angle of attack), with the table settings (p.xfoil, p.aero.model),
%   2. compares the coefficients with the tables,
%   3. re-checks every design with its own loads (forces, sizing, fit, all rules).
% Calibration (p.xfoil.calibrate, default on): different XFOIL builds split the load between the tail and
% the skins slightly differently (your Windows build differs from the one that made the tables by up to
% ~9 % on the tail force at +30 deg). So XFOIL is also run on the baseline, which IS the table shape, and
% each design's loads = table + (XFOIL on the design - XFOIL on the baseline), angle by angle. Only the
% effect of the design's own shape is added to the tables; the baseline reproduces the tables exactly.
% run_xfoil_check          steps 1-3
% run_xfoil_check(true)    also re-polishes each design with its own loads, then runs XFOIL again on the
%                          polished shape and re-checks it (one more turn of the loop)
% Needs XFOIL (p.xfoil.exe). Uses the newest top_designs.csv. Results in a results\run_### folder:
%   xfoil_coefficients.csv   table and XFOIL coefficients for every design, case and angle
%   xfoil_summary.csv        forces and rules with table loads and with own loads
%   xfoil_loads_design<k>.mat   the own loads; to use them: s = load('...'); p.aero.own = s.own;
%   xfoil_repolished.csv     (repolish only) the re-polished designs
if nargin < 1, repolish = false; end
o = mw_opt_settings();  p = mw_params();
topDir = mw_find_result('top_designs.csv');  [~, topName] = fileparts(topDir);
[R, ~] = mw_readcsv(fullfile(topDir, 'top_designs.csv'));
nv = numel(o.lb);  nt = size(R, 1);
X = [o.x0; R(:, 1:nv)];
labels = [{'Baseline'}, arrayfun(@(k) sprintf('Design %d', k), 1:nt, 'UniformOutput', false)];
rd = mw_run_folder(sprintf('run_xfoil_check (top designs from %s)', topName), 'xfoil_summary.csv');
mdl = 1 + strcmp(p.aero.model, 'viscous');
fprintf('XFOIL check of the top designs in results\\%s (%s flow)\n', topName, p.aero.model);

fc = fopen(fullfile(rd, 'xfoil_coefficients.csv'), 'w');
nm = {'tail_Fn','tail_Fa','tail_M','up_Rx','up_Ry','lo_Rx','lo_Ry','cl'};
fprintf(fc, 'design,regime,delta_deg,alpha_requested_deg,xfoil_ok,converged,alpha_deg,%s,%s\n', ...
    strjoin(strcat('table_', nm), ','), strjoin(strcat('xfoil_', nm), ','));
fs = fopen(fullfile(rd, 'xfoil_summary.csv'), 'w');
fprintf(fs, ['design,xfoil_runs_ok,xfoil_runs_total,max_tail_Fn_change_pct,max_tail_M_change_pct,' ...
    'screw_kN_table,screw_kN_xfoil,pin_kN_table,pin_kN_xfoil,lock_kN_table,lock_kN_xfoil,' ...
    'gap_ratio_table,gap_ratio_xfoil,passes_table,passes_xfoil,score_table,score_xfoil\n']);
fprintf('%-10s %6s %9s %9s %11s %11s %9s %9s %8s %8s\n', 'Design', 'Runs', 'dFn max', 'dM max', ...
    'Screw tab.', 'Screw own', 'Pin tab.', 'Pin own', 'Rules', 'Own');
own = cell(1, nt+1);  Mown = cell(1, nt+1);
cal = [];
if ~isfield(p.xfoil, 'calibrate') || p.xfoil.calibrate
    [~, cmpb] = local_own_loads(mw_apply_design(p, o.x0), mdl, []);   % XFOIL on the reference shape
    cal = cmpb;
    fprintf('Calibrated against XFOIL on the baseline (the table shape).\n');
end
for i = 1:nt+1
    pk = mw_apply_design(p, X(i,:));
    [own{i}, cmp, nok, ntot] = local_own_loads(pk, mdl, cal);
    for j = 1:size(cmp, 1)
        fprintf(fc, '%s,%s,%.1f,%.1f,%d,%d,%.3f,%s,%s\n', labels{i}, cmp{j,1}, cmp{j,2}, cmp{j,8}, cmp{j,3}, cmp{j,4}, cmp{j,5}, ...
            strjoin(arrayfun(@(v) sprintf('%.6g', v), cmp{j,6}, 'UniformOutput', false), ','), ...
            strjoin(arrayfun(@(v) sprintf('%.6g', v), cmp{j,7}, 'UniformOutput', false), ','));
    end
    rel = @(a, b) 100 * abs(a - b) ./ max(abs(b), 1e-9);
    dFn = 0;  dM = 0;
    for j = 1:size(cmp, 1)
        if cmp{j,3} && cmp{j,4}
            dFn = max(dFn, rel(cmp{j,7}(1), cmp{j,6}(1)));  dM = max(dM, rel(cmp{j,7}(3), cmp{j,6}(3)));
        end
    end
    M0 = mw_evaluate(pk, o, 'full');
    po = pk;  po.aero.own = own{i};
    M1 = mw_evaluate(po, o, 'full');  Mown{i} = M1;
    tf = {'FAIL', 'pass'};
    fprintf('%-10s %3d/%-2d %8.1f%% %8.1f%% %11.1f %11.1f %9.1f %9.1f %8s %8s\n', labels{i}, nok, ntot, dFn, dM, ...
        M0.peakFact/1e3, M1.peakFact/1e3, M0.peakPin/1e3, M1.peakPin/1e3, tf{1+M0.feasible}, tf{1+M1.feasible});
    fprintf(fs, '%s,%d,%d,%.4g,%.4g,%.4g,%.4g,%.4g,%.4g,%.4g,%.4g,%.4g,%.4g,%d,%d,%.4g,%.4g\n', labels{i}, nok, ntot, dFn, dM, ...
        M0.peakFact/1e3, M1.peakFact/1e3, M0.peakPin/1e3, M1.peakPin/1e3, M0.peakLock/1e3, M1.peakLock/1e3, ...
        M0.minGap, M1.minGap, M0.feasible, M1.feasible, M0.score, M1.score);
    s.own = own{i};  s.design = X(i,:);  s.label = labels{i};
    save(fullfile(rd, sprintf('xfoil_loads_design%d.mat', i-1)), '-struct', 's');
end
fclose(fc);  fclose(fs);
fprintf('dFn, dM = largest change of the tail normal force and tail moment coefficients against the tables.\n');

if repolish
    fprintf('\nRe-polishing each design with its own loads, then XFOIL again on the polished shape\n');
    fr = fopen(fullfile(rd, 'xfoil_repolished.csv'), 'w');
    fprintf(fr, '%s,screw_kN,pin_kN,gap_ratio,passes,score,max_tail_Fn_change_pct_after\n', strjoin(o.names, ','));
    psolver = mw_solver(o.polish_solver, 'polish');
    fprintf('Polish: %s\n', psolver);
    for i = 2:nt+1
        po = p;  po.aero.own = own{i};
        z0 = (X(i,:) - o.lb) ./ (o.ub - o.lb);
        z = mw_polish(z0, po, o, psolver);
        x = o.lb + z .* (o.ub - o.lb);
        pk = mw_apply_design(p, x);
        [own2, cmp2] = local_own_loads(pk, mdl, cal);      % XFOIL on the new shape
        dFn = 0;
        for j = 1:size(cmp2, 1)
            if cmp2{j,3} && cmp2{j,4}, dFn = max(dFn, 100*abs(cmp2{j,7}(1) - cmp2{j,6}(1)) / max(abs(cmp2{j,6}(1)), 1e-9)); end
        end
        pk.aero.own = own2;
        M2 = mw_evaluate(pk, o, 'full');
        fprintf('%-10s score %.3f -> %.3f | screw %.1f kN, pin %.1f kN, gap ratio %.2f, %s\n', labels{i}, Mown{i}.score, M2.score, ...
            M2.peakFact/1e3, M2.peakPin/1e3, M2.minGap, ifelse(M2.feasible, 'passes every rule', ['FAILS: ' M2.reason]));
        fprintf(fr, [repmat('%.6g,', 1, nv) '%.4g,%.4g,%.4g,%d,%.4g,%.4g\n'], x, M2.peakFact/1e3, M2.peakPin/1e3, M2.minGap, M2.feasible, M2.score, dFn);
    end
    fclose(fr);
end
fprintf('Saved in %s\n', rd);
end

function [own, cmp, nok, ntot] = local_own_loads(pk, mdl, cal)
% XFOIL at every table point for one design. Failed or unconverged runs stay NaN (the table is used there).
% Load-factor model: every flap angle x every angle of attack of data/aero_tables_alpha.csv (own.tabA).
% Fixed model: every flap angle at 5 deg (landing) / CL 0.68 (cruise), as data/aero_tables.csv (own.tab).
% cal = the cmp list of the baseline run: if given, coefficients = table + (design - baseline).
% cmp rows: {regime, delta, ok, converged, alpha_xfoil, table coefficients, own coefficients, alpha_requested}
G = mw_setup(pk);
lf = isfield(pk.aero, 'loads') && strcmp(pk.aero.loads, 'load_factor');
cmp = cell(0, 8);  nok = 0;  ntot = 0;
regs = {'landing', 'cruise'};  models = {'attached', 'viscous'};
if lf, own.tabA = cell(2, 2); else, own.tab = cell(2, 2); end
for reg = 1:2
    if lf, T = G.aeroA.tab{reg, mdl};  Al = T.Al; else, T = G.aero.tab{reg, mdl};  Al = NaN; end
    D = T.D;  C = nan(numel(D), numel(Al), 8);
    for k = 1:numel(D)
        S = mw_pose(G, D(k));
        for l = 1:numel(Al)
            ct = zeros(1, 8);
            for q = 1:8
                if lf
                    ct(q) = interpn(G.aeroA.XS, G.aeroA.XE, T.D, T.Al, T.V(:,:,:,:,q), G.aero.xs, G.aero.xe, D(k), Al(l), 'linear');
                else
                    ct(q) = interpn(G.aero.XS, G.aero.XE, T.D, T.V(:,:,:,q), G.aero.xs, G.aero.xe, D(k), 'linear');
                end
            end
            ntot = ntot + 1;
            if ~S.ok, cmp(end+1, :) = {regs{reg}, D(k), 0, 0, NaN, ct, nan(1, 8), Al(l)}; continue; end %#ok<AGROW>
            if lf, [cx, info] = mw_xfoil_coeffs(G, pk, S, regs{reg}, models{mdl}, Al(l));
            else,  [cx, info] = mw_xfoil_coeffs(G, pk, S, regs{reg}, models{mdl}); end
            if ~isempty(cal)
                j = find(strcmp(cal(:,1), regs{reg}) & abs(cell2mat(cal(:,2)) - D(k)) < 1e-9 & ...
                    (isnan(Al(l)) | abs(cell2mat(cal(:,8)) - Al(l)) < 1e-9), 1);
                if ~isempty(j) && cal{j,3} && cal{j,4}, cx = ct + (cx - cal{j,7});
                else, info.conv = false; end          % no baseline reference at this point: keep the table
            end
            if info.ok && info.conv, C(k, l, :) = reshape(cx, 1, 1, 8);  nok = nok + 1; end
            cmp(end+1, :) = {regs{reg}, D(k), info.ok, info.conv, info.alfa, ct, cx, Al(l)}; %#ok<AGROW>
        end
    end
    if lf, own.tabA{reg, mdl} = struct('D', D(:), 'Al', Al(:), 'C', C);
    else,  own.tab{reg, mdl} = struct('D', D(:), 'C', reshape(C, numel(D), 8)); end
end
end

function out = ifelse(c, a, b)
if c, out = a; else, out = b; end
end
