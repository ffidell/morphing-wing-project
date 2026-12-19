% Figure 3: Phase 1 air-load coefficients against flap angle, attached vs viscous.
% Run from ...\final project\design-pipeline\phase1 (needs aero_coefficients.csv there).
T = readtable('aero_coefficients.csv', 'TextType', 'string');
alfa = 5;                                   % landing angle of attack used in Phase 1 (0 and 8 also available)
L = T(T.regime == "landing" & abs(T.alfa - alfa) < 1e-6, :);
A = sortrows(L(L.mode == "inviscid", :), 'delta');   % attached flow
V = sortrows(L(L.mode == "viscous",  :), 'delta');   % with separation
q = {'mid_Fn', 'Mid segment (O-P) normal force, C_{Fn}';
     'tip_Fn', 'Tail segment (P-T) normal force, C_{Fn}';
     'flap_M_O', 'Flap moment about O, C_{M,O}'};
figure('Color', 'w', 'Position', [100 100 1200 380]);
if exist('theme', 'file'), theme(gcf, 'light'); end   % R2025a: force a light figure even in dark mode
tiledlayout(1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
for k = 1:3
    nexttile; hold on; grid on; box on;
    set(gca, 'Color', 'w', 'XColor', [0.15 0.15 0.15], 'YColor', [0.15 0.15 0.15], 'GridColor', [0.75 0.75 0.75]);
    plot(A.delta, A.(q{k,1}), '-o',  'Color', [0.12 0.31 0.47], 'LineWidth', 1.6, 'MarkerSize', 5, 'MarkerFaceColor', [0.12 0.31 0.47]);
    plot(V.delta, V.(q{k,1}), '--s', 'Color', [0.85 0.37 0.01], 'LineWidth', 1.6, 'MarkerSize', 5);
    xlabel('Flap angle \delta (deg, down +)'); title(q{k,2}, 'FontWeight', 'normal', 'Color', 'k');
    xlim([-2 30]); xticks(0:5:30);
    if k == 1, ylabel('Coefficient'); legend('Attached (inviscid)', 'Viscous (with separation)', 'Location', 'northwest', 'Color', 'w', 'TextColor', 'k', 'EdgeColor', [0.6 0.6 0.6]); end
end
sgtitle(sprintf('SC(2)-0414 morphing flap, landing, M 0.2, Re 18 million, \\alpha = %g deg', alfa), 'FontSize', 11, 'Color', 'k');
% Forces per (q c), moments per (q c^2), per unit span.
exportgraphics(gcf, 'fig_load_coefficients.png', 'Resolution', 300, 'BackgroundColor', 'white');
