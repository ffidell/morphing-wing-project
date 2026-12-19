function F = mw_fit(G, p, S, H)
% MW_FIT  Gap between every pin / link and the skin for one pose.
% gap > 0 = inside the profile, gap < 0 = outside. ratio = gap / required gap (>= 1 passes).
% p.fit.mode = 'sized': required gap = hardware size (lug radius at pins, half-width along links, from
%   mw_hardware, passed in H) + skin thickness + clearance. Without H only skin + clearance is required
%   (centreline check, used as a quick first filter).
% p.fit.mode = 'fraction': required gap = min_gap_frac x local thickness (the rule before 24 Nov 2026).
if nargin < 4, H = []; end
sized = isfield(p.fit, 'mode') && strcmp(p.fit.mode, 'sized');
K = mw_skin(G, S);
pinNames = {'A','B','O','C','P','D'};
linkNames = {'AB','OB','OP','BP','PD','CD','DT','PT','PE'};
ends = {'A','B'; 'O','B'; 'O','P'; 'B','P'; 'P','D'; 'C','D'; 'D','T'; 'P','T'; 'P','E'};
nL = numel(linkNames);
F.pinNames = pinNames;  F.linkNames = linkNames;
ns = p.fit.n_link_samples;  tt = linspace(0, 1, ns)';
Q = zeros(6 + nL*ns, 2);
for k = 1:6, Q(k,:) = S.(pinNames{k}); end
for k = 1:nL
    a = S.(ends{k,1});  b = S.(ends{k,2});
    t = tt;
    if any(strcmp(ends{k,2}, {'T','E'}))      % bar ends on the tail, at the skin:
        if isfield(p.fit, 'rigid_tail') && p.fit.rigid_tail
            % option B: the last tail_trim_mm of the bar is part of the link 4 / tail-rib plate, trimmed to
            % the belt track (and given its section back by a gusset), so it is not checked as a bar
            t = tt * max(0, 1 - p.fit.tail_trim_mm / norm(b - a));
        else
            t = tt * (1 - p.fit.attach_skip);    % skip the part next to the attachment
        end
    end
    Q(6 + (k-1)*ns + (1:ns), :) = (1 - t) * a + t * b;
end
g = local_gap(K, Q);
if strcmp(p.skin.type, 'roller_slot') && isfield(G, 'roller') && ~isempty(G.roller) && G.roller.ok
    g = min(g, local_pocket(G.roller.pocket, Q));   % roller slot: keep clear of the slot pocket too
end
if strcmp(p.skin.type, 'rubber_slot') && isfield(G, 'rubber') && ~isempty(G.rubber) && G.rubber.ok
    for j = 1:2                                     % hidden rubber: keep clear of both slot + rubber pockets
        g = min(g, local_pocket(G.rubber.pocket{j}, Q));
    end
end
if sized
    extra = mw_fit_skin(p) + p.fit.clearance_mm;
    r = extra * ones(size(Q, 1), 1);
    if ~isempty(H)
        r(1:6) = r(1:6) + H.fitPin(:);
        for k = 1:nL, r(6 + (k-1)*ns + (1:ns)) = r(6 + (k-1)*ns + (1:ns)) + H.fitLink(k); end
    end
    r = max(r, 1e-6);
else
    r = max(max(p.fit.min_gap_frac * G.thick(Q(:,1)), p.fit.min_gap_mm), 1e-6);
end
F.pinGap = g(1:6)';  F.pinReq = r(1:6)';
F.linkGap = zeros(1, nL);  F.linkReq = zeros(1, nL);
for k = 1:nL
    idx = 6 + (k-1)*ns + (1:ns);
    [~, j] = min(g(idx) ./ r(idx));
    F.linkGap(k) = g(idx(j));  F.linkReq(k) = r(idx(j));
end
F.pinRatio = F.pinGap ./ F.pinReq;  F.linkRatio = F.linkGap ./ F.linkReq;
F.minRatio = min([F.pinRatio, F.linkRatio]);
F.frontMost = S.A(1) / G.c;                       % chordwise position of the slider pin
end

function g = local_gap(K, Q)
% Signed distance from each row of Q to the skin (upper and lower polylines), + = inside.
P = [K.upper; NaN NaN; K.lower];
a = P(1:end-1, :);  b = P(2:end, :);
ok = ~any(isnan(a), 2) & ~any(isnan(b), 2);
a = a(ok, :);  b = b(ok, :);  ab = b - a;
L2 = sum(ab.^2, 2)';  L2(L2 == 0) = eps;
dx = Q(:,1) - a(:,1)';  dy = Q(:,2) - a(:,2)';            % M x N
t = min(max((dx .* ab(:,1)' + dy .* ab(:,2)') ./ L2, 0), 1);
ex = dx - t .* ab(:,1)';  ey = dy - t .* ab(:,2)';
d = sqrt(min(ex.^2 + ey.^2, [], 2));
in = inpolygon(Q(:,1), Q(:,2), K.poly(:,1), K.poly(:,2));
g = d;  g(~in) = -d(~in);
end

function g = local_pocket(Pk, Q)
% Signed distance from each row of Q to the slot pocket (a closed polygon in the fixed structure):
% + = outside the pocket (clear), - = inside it.
P = [Pk; Pk(1,:)];  a = P(1:end-1, :);  ab = P(2:end, :) - a;
L2 = sum(ab.^2, 2)';
dx = Q(:,1) - a(:,1)';  dy = Q(:,2) - a(:,2)';
t = min(max((dx .* ab(:,1)' + dy .* ab(:,2)') ./ L2, 0), 1);
d = sqrt(min((dx - t .* ab(:,1)').^2 + (dy - t .* ab(:,2)').^2, [], 2));
in = inpolygon(Q(:,1), Q(:,2), Pk(:,1), Pk(:,2));
g = d;  g(in) = -d(in);
end
