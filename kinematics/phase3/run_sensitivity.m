% RUN_SENSITIVITY  Changes one design variable at a time and shows its effect on the baseline.
% Lengths +/-20 %, angles +/-20 deg, O height +/-0.1, C moved 50 and 100 mm ahead of O.
% Results: sensitivity.csv and fig_sensitivity.png in a results/run_### folder (see mw_run_folder)
o = mw_opt_settings();  p = mw_params();
x0 = o.x0;  nv = numel(x0);
M0 = mw_evaluate(mw_apply_design(p, x0), o, 'full');
here = fileparts(mfilename('fullpath'));  if isempty(here), here = pwd; end
rd = mw_run_folder('run_sensitivity', 'sensitivity.csv');
fid = fopen(fullfile(rd, 'sensitivity.csv'), 'w');
fprintf(fid, 'variable,change,value,assembles,peakFact_kN,peakPin_kN,minGapRatio,stroke_mm,front_chord,dFact_pct,dPin_pct,dGap\n');
fprintf('Baseline: actuator %.1f kN, pin %.1f kN, gap ratio %.2f, stroke %.1f mm\n', M0.peakFact/1000, M0.peakPin/1000, M0.minGap, M0.stroke);
fprintf('%-13s %8s %10s %12s %10s %10s\n', 'Variable', 'Change', 'Actuator', 'Pin force', 'Gap ratio', 'Stroke');
dF = nan(nv, 2);  dP = nan(nv, 2);  dG = nan(nv, 2);
for k = 1:nv
    nm = o.names{k};
    if strcmp(nm, 'xC'), steps = [-50, -100];  lab = {'-50 mm', '-100 mm'};
    elseif ~isempty(strfind(nm, 'ang')), steps = [-20, 20];  lab = {'-20 deg', '+20 deg'}; %#ok<STREMP>
    elseif strcmp(nm, 'yO_frac'), steps = [-0.1, 0.1];  lab = {'-0.1', '+0.1'};
    else, steps = [-0.2, 0.2] * x0(k);  lab = {'-20 %', '+20 %'};
    end
    for s = 1:2
        x = x0;  x(k) = x0(k) + steps(s);
        M = mw_evaluate(mw_apply_design(p, x), o, 'full');
        asm = M.v_asm == 0;
        if asm
            dF(k,s) = 100*(M.peakFact/M0.peakFact - 1);  dP(k,s) = 100*(M.peakPin/M0.peakPin - 1);  dG(k,s) = M.minGap - M0.minGap;
            fprintf('%-13s %8s %+9.1f%% %+11.1f%% %+10.2f %9.1f\n', nm, lab{s}, dF(k,s), dP(k,s), dG(k,s), M.stroke);
        else
            fprintf('%-13s %8s   %s\n', nm, lab{s}, M.reason);
        end
        fprintf(fid, '%s,%s,%.5g,%d,%.4g,%.4g,%.4g,%.4g,%.4g,%.4g,%.4g,%.4g\n', nm, lab{s}, x(k), asm, ...
            M.peakFact/1000, M.peakPin/1000, M.minGap, M.stroke, M.front, dF(k,s), dP(k,s), dG(k,s));
    end
end
fclose(fid);
% figure: effect on actuator force and on the gap ratio
f = figure('Name', 'Sensitivity', 'Color', 'w');  try, theme(f, 'light'); catch, end
ttl = {'Change in peak actuator force (%)', 'Change in worst gap ratio'};  D = {dF, dG};
for a = 1:2
    subplot(1, 2, a);
    hb = barh(D{a});
    set(hb(1), 'FaceColor', [0.165 0.471 0.839]);  set(hb(2), 'FaceColor', [0.922 0.408 0.204]);
    set(gca, 'YTick', 1:nv, 'YTickLabel', strrep(o.names, '_', ' '), 'YDir', 'reverse', 'Color', 'w', 'XColor', 'k', 'YColor', 'k');
    grid on;  box off;  title(ttl{a}, 'Color', 'k');
    if a == 1, lg = legend({'decrease', 'increase'}, 'Location', 'southeast');  set(lg, 'TextColor', 'k', 'Color', 'w'); end
end
print(f, fullfile(rd, 'fig_sensitivity.png'), '-dpng', '-r130');
fprintf('Saved sensitivity.csv and fig_sensitivity.png in %s\n', rd);
