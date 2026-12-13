function mw_draw_fit(p, o, x, ttl, dsel)
% MW_DRAW_FIT  One design drawn with its real hardware sizes (sized fit check) in the current axes.
% Filled circle = lug, dotted circle = lug + skin + clearance (must stay inside the profile), bars drawn
% with their real in-plane width. Red = too close to the skin, blue = fits; number = gap ratio (>= 1 passes).
% dsel = flap angle [deg]; empty or missing = the tightest angle between -2 and +30 deg.
pk = mw_apply_design(p, x);  G = mw_setup(pk);  M = mw_evaluate(pk, o, 'full');  H = M.hw;
if isempty(H), title({ttl, ['hardware not sized: ' M.reason]}, 'Interpreter', 'none');  return; end
tight = '';
if nargin < 5 || isempty(dsel)
    dd = -2:1:30;  r = inf(size(dd));
    for i = 1:numel(dd)
        Si = mw_pose(G, dd(i));
        if Si.ok, Fi = mw_fit(G, pk, Si, H);  r(i) = Fi.minRatio; end
    end
    [~, iw] = min(r);  dsel = dd(iw);  tight = ' (tightest)';
end
S = mw_pose(G, dsel);
if ~S.ok, title({ttl, sprintf('%+g deg: cannot be assembled', dsel)}, 'Interpreter', 'none');  return; end
F = mw_fit(G, pk, S, H);  K = mw_skin(G, S);  hold on
red = [0.85 0.2 0.15];  blu = [0.165 0.471 0.839];  ink = [0.1 0.1 0.1];  org = [0.92 0.41 0.2];
fill(K.poly(:,1), K.poly(:,2), [0.95 0.94 0.91], 'EdgeColor', ink, 'LineWidth', 1);
fill(K.tail(:,1), K.tail(:,2), [0.82 0.81 0.77], 'EdgeColor', ink, 'LineWidth', 1);
plot(K.flexUp(:,1), K.flexUp(:,2), '--', 'Color', org, 'LineWidth', 1.2);
plot(K.flexLo(:,1), K.flexLo(:,2), '--', 'Color', org, 'LineWidth', 1.2);
ends = {'A','B'; 'O','B'; 'O','P'; 'B','P'; 'P','D'; 'C','D'; 'D','T'; 'P','T'; 'P','E'};
for k = 1:size(ends, 1)
    a = S.(ends{k,1});  b = S.(ends{k,2});  u = (b - a) / norm(b - a);  nn = [-u(2) u(1)] * H.fitLink(k);
    P = [a+nn; b+nn; b-nn; a-nn];
    if F.linkRatio(k) < 1, c = red; else, c = blu; end
    fill(P(:,1), P(:,2), c, 'FaceAlpha', 0.55, 'EdgeColor', c);
end
th = linspace(0, 2*pi, 80);
for k = 1:6
    q = S.(F.pinNames{k});  R = H.fitPin(k);  Rq = F.pinReq(k);
    if F.pinRatio(k) < 1, c = red; else, c = blu; end
    fill(q(1) + R*cos(th), q(2) + R*sin(th), c, 'FaceAlpha', 0.35, 'EdgeColor', c, 'LineWidth', 1);
    plot(q(1) + Rq*cos(th), q(2) + Rq*sin(th), ':', 'Color', c, 'LineWidth', 1.2);
    plot(q(1), q(2), 'o', 'MarkerSize', 4, 'MarkerFaceColor', 'w', 'MarkerEdgeColor', ink);
    text(q(1), q(2) + Rq + 8, sprintf('%s %.2f', F.pinNames{k}, F.pinRatio(k)), 'FontSize', 8, 'Color', c, ...
        'HorizontalAlignment', 'center', 'FontWeight', 'bold');
end
axis equal;  box off;  set(gca, 'Color', 'w', 'XColor', 'k', 'YColor', 'k');
xs = [S.A(1) S.B(1) S.C(1) S.O(1)];
xlim([min(min(xs), 0.6*G.c) - 60, 1.01*G.c]);  ylim([min(K.poly(:,2)) - 60, max(K.poly(:,2)) + 60]);
xlabel('mm from leading edge');  ylabel('mm');
title({ttl, sprintf('flap %+g deg%s: gap ratio %.2f | screw %.0f kN, pin %.0f kN', dsel, tight, F.minRatio, ...
    M.peakFact/1e3, M.peakPin/1e3)}, 'FontSize', 10, 'FontWeight', 'normal', 'Color', 'k', 'Interpreter', 'none');
end
