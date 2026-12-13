function kin_compare(Ks, labels, base, hasOriginal)
% KIN_COMPARE  All designs on one page: screw stroke, flap rate, link-3 angle and AB angle against flap angle.
% The original linkage (if analysed) is the dashed black line. Saves <base>.png and <base>.pdf.
ink = [0.1 0.1 0.1];  r2d = 180/pi;
f = figure('Color', 'w', 'Units', 'centimeters', 'Position', [1 1 29.7 21], 'Visible', 'off');
try, theme(f, 'light'); catch, end
tl = tiledlayout(f, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');  tl.OuterPosition = [0 0 1 0.93];
annotation(f, 'textbox', [0.02 0.94 0.96 0.05], 'String', 'Kinematics of the top designs against the original linkage (dashed)', ...
    'EdgeColor', 'none', 'FontSize', 14, 'FontWeight', 'bold', 'Color', ink, 'HorizontalAlignment', 'center');
P = {'Screw stroke x_A - x_{A0} (mm)', @(K) K.stroke;
     'Flap rate d\delta/dx_A (deg per mm of screw)', @(K) K.ddelta;
     'Link 3 angle \theta (deg)', @(K) K.theta*r2d;
     'Link AB angle \beta (deg)', @(K) K.beta*r2d};
cl = lines(numel(Ks));
for q = 1:size(P, 1)
    ax = nexttile(tl);  hold(ax, 'on');  grid(ax, 'on');  box(ax, 'off');
    set(ax, 'Color', 'w', 'XColor', ink, 'YColor', ink, 'FontSize', 10);
    h = gobjects(0);
    for i = 1:numel(Ks)
        K = Ks{i};  y = P{q,2}(K);
        if i == 1 && hasOriginal
            h(end+1) = plot(ax, K.delta, y, '--', 'Color', ink, 'LineWidth', 1.5); %#ok<AGROW>
        else
            h(end+1) = plot(ax, K.delta, y, '-', 'Color', cl(i,:), 'LineWidth', 1.6); %#ok<AGROW>
        end
    end
    title(ax, P{q,1}, 'FontWeight', 'normal', 'Color', ink);
    xlabel(ax, ['Flap angle \delta (' char(176) ', down +)']);  xlim(ax, [Ks{1}.delta(1), Ks{1}.delta(end)]);
    if q == 1, lg = legend(ax, h, labels, 'Location', 'northwest');  set(lg, 'TextColor', ink, 'Color', 'w'); end
end
exportgraphics(f, [base '.png'], 'Resolution', 150);
exportgraphics(f, [base '.pdf'], 'ContentType', 'vector');
close(f);
end
