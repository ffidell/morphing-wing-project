function f = mw_draw_geometry(G, p, deltas, ttl)
% MW_DRAW_GEOMETRY  Linkage inside the profile at several flap angles (one panel per angle).
col = [0.165 0.471 0.839];  org = [0.922 0.408 0.204];  ink = [0.04 0.04 0.04];  grey = [0.55 0.55 0.53];
f = figure('Name', ttl, 'Color', 'w');  try, theme(f, 'light'); catch, end
for i = 1:numel(deltas)
    subplot(ceil(numel(deltas)/2), 2, i);  hold on
    S = mw_pose(G, deltas(i));
    if ~S.ok, title(sprintf('%g deg: cannot be assembled', deltas(i))); continue; end
    K = mw_skin(G, S);
    fill(K.poly(:,1), K.poly(:,2), [0.93 0.92 0.89], 'EdgeColor', ink, 'LineWidth', 1);
    fill(K.tail(:,1), K.tail(:,2), [0.80 0.79 0.75], 'EdgeColor', ink, 'LineWidth', 1);
    plot(K.flexUp(:,1), K.flexUp(:,2), '--', 'Color', org, 'LineWidth', 1.5);
    plot(K.flexLo(:,1), K.flexLo(:,2), '--', 'Color', org, 'LineWidth', 1.5);
    plot(G.c*p.layout.x_flex_start*[1 1] - 0, [G.yl(G.xs) G.yu(G.xs)], ':', 'Color', grey);
    seg = {'A','B'; 'B','O'; 'O','P'; 'B','P'; 'P','D'; 'C','D'; 'P','T'; 'P','E'; 'D','T'; 'T','E'};
    for k = 1:size(seg,1)
        a = S.(seg{k,1});  b = S.(seg{k,2});
        plot([a(1) b(1)], [a(2) b(2)], '-', 'Color', col, 'LineWidth', 2);
    end
    nm = {'A','B','O','C','P','D','T','E'};
    for k = 1:numel(nm)
        q = S.(nm{k});
        plot(q(1), q(2), 'o', 'MarkerSize', 5, 'MarkerFaceColor', 'w', 'MarkerEdgeColor', col, 'LineWidth', 1.2);
        text(q(1), q(2), ['  ' nm{k}], 'FontSize', 9, 'Color', ink, 'VerticalAlignment', 'bottom');
    end
    axis equal;  box off
    xlim([min(S.A(1), 0.58*G.c) - 0.02*G.c, 1.02*G.c]);
    ylim([min(K.poly(:,2)) - 0.03*G.c, max(K.poly(:,2)) + 0.03*G.c]);
    xlabel('mm from leading edge');  ylabel('mm');
    title(sprintf('%s, flap %+g deg', ttl, deltas(i)), 'Color', ink);
    set(gca, 'Color', 'w', 'XColor', ink, 'YColor', ink);
end
end
