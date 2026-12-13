function mm_plot_compare(p, x0, x1, base, srcText)
% MM_PLOT_COMPARE  Starting design (grey, dashed) and the new design 1 (blue) at flap 0 and +30 deg, with the
% slider travel of each, at model size. Saves base.png and base.pdf.
col = [0.165 0.471 0.839];  grey = [0.55 0.55 0.53];  ink = [0.04 0.04 0.04];  org = [0.922 0.408 0.204];
G0 = mw_setup(mw_apply_design(p, x0));  G1 = mw_setup(mw_apply_design(p, x1));
f = figure('Color', 'w', 'Position', [80 80 1300 720], 'Visible', 'off');  try, theme(f, 'light'); catch, end
dl = [0, p.sweep.delta_max_deg];
for i = 1:2
    subplot(2, 1, i);  hold on
    S0 = mw_pose(G0, dl(i));  S1 = mw_pose(G1, dl(i));
    if S1.ok
        K = mw_skin(G1, S1);
        fill(K.poly(:,1), K.poly(:,2), [0.95 0.94 0.92], 'EdgeColor', ink, 'LineWidth', 0.8);
        plot(K.flexUp(:,1), K.flexUp(:,2), '--', 'Color', org, 'LineWidth', 1.2);
        plot(K.flexLo(:,1), K.flexLo(:,2), '--', 'Color', org, 'LineWidth', 1.2);
    end
    h0 = local_links(S0, grey, '--', 1.3);  h1 = local_links(S1, col, '-', 2);
    if S0.ok && S1.ok
        s0 = mw_pose(G0, p.sweep.delta_min_deg);  e0 = mw_pose(G0, p.sweep.delta_max_deg);
        s1 = mw_pose(G1, p.sweep.delta_min_deg);  e1 = mw_pose(G1, p.sweep.delta_max_deg);
        plot([s0.A(1) e0.A(1)], [s0.A(2) e0.A(2)] - 3, '-', 'Color', grey, 'LineWidth', 4);
        plot([s1.A(1) e1.A(1)], [s1.A(2) e1.A(2)] + 3, '-', 'Color', col, 'LineWidth', 4);
        st0 = e0.xA - s0.xA;  st1 = e1.xA - s1.xA;
        legend([h0 h1], {sprintf('start: %s, stroke %.1f mm', srcText, st0), sprintf('new design 1, stroke %.1f mm', st1)}, ...
            'Location', 'southwest', 'TextColor', ink, 'Interpreter', 'none');
    end
    axis equal;  box off
    xa = 0.55 * G1.c;
    if S0.ok, xa = [xa, S0.A(1), S0.C(1)]; end
    if S1.ok, xa = [xa, S1.A(1), S1.C(1)]; end
    xl = [min(xa) - 0.03*G1.c, 1.01*G1.c];
    yy = [];                                  % everything drawn inside the x range: wing outline and links
    if S1.ok, Kp = mw_skin(G1, S1);  yy = Kp.poly(Kp.poly(:,1) >= xl(1) & Kp.poly(:,1) <= xl(2), 2); end
    for SS = {S0, S1}
        if SS{1}.ok, yy = [yy; SS{1}.A(2); SS{1}.B(2); SS{1}.C(2); SS{1}.D(2); SS{1}.E(2); SS{1}.T(2)]; end %#ok<AGROW>
    end
    xlim(xl);  ylim([min(yy) - 0.02*G1.c, max(yy) + 0.02*G1.c]);   % the whole wing, at every flap angle
    title(sprintf('Model size, flap %+g deg (thick bars: slider travel over %+g to %+g deg)', dl(i), p.sweep.delta_min_deg, ...
        p.sweep.delta_max_deg), 'Color', ink);
    xlabel('mm from leading edge');  ylabel('mm');  set(gca, 'Color', 'w', 'XColor', ink, 'YColor', ink);
end
exportgraphics(f, [base '.png'], 'Resolution', 150);
exportgraphics(f, [base '.pdf'], 'ContentType', 'vector');
close(f);
end

function h = local_links(S, c, ls, lw)
h = plot(NaN, NaN, ls, 'Color', c, 'LineWidth', lw);
if ~S.ok, return; end
seg = {'A','B'; 'B','O'; 'O','P'; 'B','P'; 'P','D'; 'C','D'; 'P','T'; 'P','E'; 'D','T'; 'T','E'};
for k = 1:size(seg, 1)
    a = S.(seg{k,1});  b = S.(seg{k,2});
    plot([a(1) b(1)], [a(2) b(2)], ls, 'Color', c, 'LineWidth', lw);
end
nm = {'A','B','O','C','P','D'};
for k = 1:numel(nm)
    q = S.(nm{k});
    plot(q(1), q(2), 'o', 'MarkerSize', 4, 'MarkerFaceColor', 'w', 'MarkerEdgeColor', c);
end
end
