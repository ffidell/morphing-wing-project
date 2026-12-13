function pp_plot(p, Tg, x0, x1, base, s)
% PP_PLOT  KIN_v01 (grey, dashed) and the new design 1 (blue) at -2, 0 and +30 deg, full scale, with the required
% E and T positions (red crosses) and the 50 % spar and actuator body. Saves base.png and base.pdf.
col = [0.165 0.471 0.839];  grey = [0.55 0.55 0.53];  ink = [0.04 0.04 0.04];  red = [0.85 0.2 0.15];
G0 = mw_setup(pp_design(p, x0, Tg, s));  G1 = mw_setup(pp_design(p, x1, Tg, s));
f = figure('Color', 'w', 'Position', [60 60 1400 1000], 'Visible', 'off');  try, theme(f, 'light'); catch, end
dl = [-2 0 30];
for i = 1:3
    subplot(3, 1, i);  hold on
    S0 = mw_pose(G0, dl(i));  S1 = mw_pose(G1, dl(i));
    if S1.ok
        K = mw_skin(G1, S1);  fill(K.poly(:,1), K.poly(:,2), [0.95 0.94 0.92], 'EdgeColor', ink, 'LineWidth', 0.8);
    end
    xs = s.spar_frac * G1.c;  plot([xs xs], [G1.yl(xs) G1.yu(xs)], '-', 'Color', ink, 'LineWidth', 2);
    h0 = local_links(S0, grey, '--', 1.2);  h1 = local_links(S1, col, '-', 2);
    j = find(abs(Tg.d - dl(i)) < 1e-9, 1);
    h2 = plot([Tg.E(j,1) Tg.T(j,1)], [Tg.E(j,2) Tg.T(j,2)], 'x', 'Color', red, 'MarkerSize', 10, 'LineWidth', 2);
    if S1.ok
        u = G1.u;  a = S1.A;  m = a - s.act_length_mm * u;
        plot([m(1) a(1)], [m(2) a(2)], '-', 'Color', [col 0.35], 'LineWidth', 8);
    end
    axis equal;  box off;  xlim([0.45*G1.c, 1.01*G1.c]);
    title(sprintf('Full scale, flap %+g deg (black bar: 50 %% spar; wide blue: actuator body)', dl(i)), 'Color', ink);
    legend([h0 h1 h2], {'KIN\_v01', 'new design 1', 'required E, T'}, 'Location', 'southwest', 'TextColor', ink);
    set(gca, 'Color', 'w', 'XColor', ink, 'YColor', ink);
end
exportgraphics(f, [base '.png'], 'Resolution', 130);  exportgraphics(f, [base '.pdf'], 'ContentType', 'vector');  close(f);
end

function h = local_links(S, c, ls, lw)
h = plot(NaN, NaN, ls, 'Color', c, 'LineWidth', lw);
if ~S.ok, return; end
seg = {'A','B'; 'B','O'; 'O','P'; 'B','P'; 'P','D'; 'C','D'; 'P','T'; 'P','E'; 'D','T'; 'T','E'};
for k = 1:size(seg,1), a = S.(seg{k,1});  b = S.(seg{k,2});  plot([a(1) b(1)], [a(2) b(2)], ls, 'Color', c, 'LineWidth', lw); end
nm = {'A','B','O','C','P','D'};
for k = 1:numel(nm), q = S.(nm{k});  plot(q(1), q(2), 'o', 'MarkerSize', 5, 'MarkerFaceColor', 'w', 'MarkerEdgeColor', c); end
end
