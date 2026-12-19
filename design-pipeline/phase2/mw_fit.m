function F = mw_fit(G, p, S)
% MW_FIT  Gap between every pin / link and the skin for one pose.
% gap > 0 = inside the profile, gap < 0 = outside. ratio = gap / required gap (>= 1 passes).
K = mw_skin(G, S);
pinNames = {'A','B','O','C','P','D'};
linkNames = {'AB','OB','OP','BP','PD','CD'};
ends = {'A','B'; 'O','B'; 'O','P'; 'B','P'; 'P','D'; 'C','D'};
F.pinNames = pinNames;  F.linkNames = linkNames;
F.pinGap = zeros(1, 6);  F.pinReq = zeros(1, 6);
for k = 1:6
    q = S.(pinNames{k});
    F.pinGap(k) = local_gap(K, q);
    F.pinReq(k) = local_req(G, p, q);
end
F.linkGap = zeros(1, 6);  F.linkReq = zeros(1, 6);
tt = linspace(0, 1, 21)';
for k = 1:6
    a = S.(ends{k,1});  b = S.(ends{k,2});
    Q = (1 - tt) * a + tt * b;
    g = zeros(size(tt));  r = zeros(size(tt));
    for i = 1:numel(tt)
        g(i) = local_gap(K, Q(i,:));  r(i) = local_req(G, p, Q(i,:));
    end
    [~, j] = min(g ./ r);
    F.linkGap(k) = g(j);  F.linkReq(k) = r(j);
end
F.pinRatio = F.pinGap ./ F.pinReq;  F.linkRatio = F.linkGap ./ F.linkReq;
F.minRatio = min([F.pinRatio, F.linkRatio]);
F.frontMost = S.A(1) / G.c;                       % chordwise position of the slider pin
end

function r = local_req(G, p, q)
r = max(p.fit.min_gap_frac * G.thick(q(1)), p.fit.min_gap_mm);
r = max(r, 1e-6);
end

function g = local_gap(K, q)
d = min(local_dist(K.upper, q), local_dist(K.lower, q));
if inpolygon(q(1), q(2), K.poly(:,1), K.poly(:,2)), g = d; else, g = -d; end
end

function d = local_dist(P, q)
a = P(1:end-1, :);  b = P(2:end, :);  ab = b - a;
aq = [q(1) - a(:,1), q(2) - a(:,2)];
L2 = sum(ab.^2, 2);  L2(L2 == 0) = eps;
t = min(max(sum(aq .* ab, 2) ./ L2, 0), 1);
c = a + [t t] .* ab;
d = sqrt(min((c(:,1) - q(1)).^2 + (c(:,2) - q(2)).^2));
end
