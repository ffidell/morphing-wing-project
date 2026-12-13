function mw_plots(G, p, out)
% MW_PLOTS  Four figures: geometry, actuator, pin forces, fit.
col = [0.165 0.471 0.839; 0.922 0.408 0.204; 0.106 0.686 0.478; 0.929 0.631 0.000; ...
       0.384 0.314 0.839; 0.890 0.286 0.282];
ink = [0.04 0.04 0.04];  grey = [0.55 0.55 0.53];

%% Figure 1: linkage inside the profile
local_fig('Geometry');
dl = p.out.plot_deltas;
for i = 1:numel(dl)
    subplot(ceil(numel(dl)/2), 2, i);  hold on
    S = mw_pose(G, dl(i));
    if ~S.ok, title(sprintf('%g deg: cannot be assembled', dl(i))); continue; end
    K = mw_skin(G, S);
    fill(K.poly(:,1), K.poly(:,2), [0.93 0.92 0.89], 'EdgeColor', ink, 'LineWidth', 1);
    fill(K.tail(:,1), K.tail(:,2), [0.80 0.79 0.75], 'EdgeColor', ink, 'LineWidth', 1);
    plot(K.flexUp(:,1), K.flexUp(:,2), '--', 'Color', col(2,:), 'LineWidth', 1.5);
    plot(K.flexLo(:,1), K.flexLo(:,2), '--', 'Color', col(2,:), 'LineWidth', 1.5);
    seg = {'A','B'; 'B','O'; 'O','P'; 'B','P'; 'P','D'; 'C','D'; 'P','T'; 'P','E'; 'D','T'; 'T','E'};
    for k = 1:size(seg,1)
        a = S.(seg{k,1});  b = S.(seg{k,2});
        plot([a(1) b(1)], [a(2) b(2)], '-', 'Color', col(1,:), 'LineWidth', 2);
    end
    plot([S.A(1)-0.06*G.c, S.A(1)+0.04*G.c], [S.A(2) S.A(2)] + (G.u(2)/G.u(1))*[-0.06 0.04]*G.c, ':', 'Color', grey);
    nm = {'A','B','O','C','P','D','T','E'};
    for k = 1:numel(nm)
        q = S.(nm{k});
        plot(q(1), q(2), 'o', 'MarkerSize', 5, 'MarkerFaceColor', 'w', 'MarkerEdgeColor', col(1,:), 'LineWidth', 1.2);
        text(q(1), q(2), ['  ' nm{k}], 'FontSize', 9, 'Color', ink, 'VerticalAlignment', 'bottom');
    end
    axis equal;  box off
    xlim([S.A(1) - 0.08*G.c, 1.02*G.c]);
    ylim([min(K.poly(:,2)) - 0.03*G.c, max(K.poly(:,2)) + 0.03*G.c]);
    xlabel('mm from leading edge');  ylabel('mm');
    title(sprintf('Flap %+g deg (orange dashed = free skin)', dl(i)));
    local_style(gca, []);
end

%% Figure 2: actuator stroke and force
local_fig('Actuator');
subplot(2,1,1);
plot(out.delta, out.stroke, '-', 'Color', col(1,:), 'LineWidth', 2);  grid on;  box off
xlabel('Flap deflection (deg)');  ylabel('Actuator stroke (mm)');
title('Actuator stroke from neutral');
local_style(gca, []);
subplot(2,1,2);  hold on
leg = {};  j = 0;
for k = 1:numel(out.cases)
    r = out.cases{k};
    if isempty(r), continue; end
    j = j + 1;
    if numel(r.delta) > 3
        plot(r.delta, r.Fact/1000, '-', 'Color', col(j,:), 'LineWidth', 2);
    else
        plot(r.delta, r.Fact/1000, 's', 'Color', col(j,:), 'MarkerFaceColor', col(j,:), 'MarkerSize', 8);
    end
    leg{end+1} = r.name; %#ok<AGROW>
end
if ~isnan(p.act.ref_force_N)
    plot([out.delta(1) out.delta(end)], [1 1]*p.act.ref_force_N/1000, '--', 'Color', grey);
    leg{end+1} = 'Actuator reference';
end
grid on;  box off;  lg = legend(leg, 'Location', 'eastoutside');
xlabel('Flap deflection (deg)');  ylabel('Actuator force (kN)');
title(sprintf('Actuator force per mechanism (%.2g m of span)', p.station.span_per_mech_m));
local_style(gca, lg);

%% Figure 3: pin forces, primary case
r = out.cases{p.primary_case};
local_fig('Pin forces');  hold on
idx = [3 1 4 6];  nm = {'Pin O', 'Pins A and B', 'Pin P', 'Pins C and D'};
for k = 1:4
    plot(r.delta, r.pin(:, idx(k))/1000, '-', 'Color', col(k,:), 'LineWidth', 2);
end
plot(r.delta, r.pinT/1000, '--', 'Color', col(5,:), 'LineWidth', 1.5);
plot(r.delta, r.pinE/1000, '--', 'Color', col(6,:), 'LineWidth', 1.5);
grid on;  box off;  lg = legend([nm, {'Tail attachment T', 'Tail attachment E'}], 'Location', 'northwest');
xlabel('Flap deflection (deg)');  ylabel('Force (kN)');
title(['Pin forces: ' r.name]);
local_style(gca, lg);

%% Figure 4: fit
local_fig('Fit');  hold on
for k = 1:6
    plot(out.delta, out.pinRatio(:,k), '-', 'Color', col(k,:), 'LineWidth', 2);
end
plot([out.delta(1) out.delta(end)], [1 1], '--', 'Color', grey);
plot(out.delta, out.linkRatioMin, ':', 'Color', ink, 'LineWidth', 1.5);
grid on;  box off
lg = legend({'A','B','O','C','P','D','Required (1.0)','Worst link'}, 'Location', 'eastoutside');
xlabel('Flap deflection (deg)');  ylabel('Gap to skin / required gap');
title('Fit inside the profile (below 1 = too close, below 0 = outside)');
local_style(gca, lg);
end

function f = local_fig(name)
% Light figure even when MATLAB runs in dark mode (theme exists from R2025a; older versions skip it)
f = figure('Name', name, 'Color', 'w');
try
    theme(f, 'light');
catch
end
end

function local_style(ax, lg)
% Explicit light colours so the figures read the same in MATLAB's light and dark modes.
k = [0.04 0.04 0.04];
set(ax, 'Color', 'w', 'XColor', k, 'YColor', k, 'GridColor', [0.15 0.15 0.15]);
set(get(ax, 'Title'), 'Color', k);
set(get(ax, 'XLabel'), 'Color', k);
set(get(ax, 'YLabel'), 'Color', k);
if ~isempty(lg)
    set(lg, 'TextColor', k, 'Color', 'w', 'EdgeColor', [0.6 0.6 0.6]);
end
end
