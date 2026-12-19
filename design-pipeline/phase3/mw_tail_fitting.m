function T = mw_tail_fitting(G, p, Sc, H)
% MW_TAIL_FITTING  Fit check of the tail fitting: the part of the link 4 / tail-rib plate that replaces the last
% p.fit.tail_trim_mm of bars D-T, P-T and P-E (option B, p.fit.rigid_tail). mw_fit leaves that end zone out;
% this function checks it (added 28 Nov 2026).
%   Sc: cell array of poses (the operating sweep). H: sized hardware from mw_hardware (bar widths).
% The plate is rigid with link 4, so one shape must fit at every flap angle. The check works in link 4's own
% frame, which is the neutral (0 deg) pose: the skin of every pose is moved into that frame.
%   Envelope: at each chordwise station x of the zone, the lowest upper skin and the highest lower skin over
%     all poses, each moved inwards by the skin thickness and clearance (the same allowance as mw_fit).
%   Rule: the depth between the two envelopes must carry the bars the plate gathers at that station:
%     depth >= sum of each bar's vertical width (width / |cos(bar angle)|).
%     T.ratio = min over the zone of depth / needed (>= 1 passes). It is added to the fit rule.
%   Pull-in (information): how far each bar's outer edge has to move in from its own line to stay under the
%     belt. The plate gives that material back on the inboard side.
%   T.poly: the plate outline in the neutral frame (= wing coordinates at 0 deg), used by Phase 5: the convex
%     hull of the bar strips in the zone, each cut to the envelope.
names = {'D-T', 'P-T', 'P-E'};
ends = {'D', 'T'; 'P', 'T'; 'P', 'E'};
side = [-1, -1, +1];                     % the skin each bar heads for: -1 lower (T), +1 upper (E)
w = H.linkWidth(7:9);                    % D-T, P-T, P-E in mw_hardware's link order
if isfield(H, 'tailWidth'), w = H.tailWidth; end   % physical model (phase3m): bars merged into the plate
extra = mw_fit_skin(p) + p.fit.clearance_mm;
S0 = mw_pose(G, 0);
nb = 3;  a = zeros(nb, 2);  b = zeros(nb, 2);  xs = zeros(1, nb);  hv = zeros(1, nb);
for k = 1:nb
    a(k,:) = S0.(ends{k,1});  b(k,:) = S0.(ends{k,2});
    L = norm(b(k,:) - a(k,:));  u = (b(k,:) - a(k,:)) / L;
    xs(k) = b(k,1) - p.fit.tail_trim_mm * u(1);          % station where the bar enters the plate
    hv(k) = w(k) / (2 * abs(u(1)));                        % half of the bar's vertical width
end
xFace = 0.5 * (S0.T(1) + S0.E(1));
x = linspace(min(xs), xFace, 41);
yRefUp = S0.E(2);  yRefLo = S0.T(2);
envUp = inf(size(x));  envLo = -inf(size(x));  bad = false(size(x));
for i = 1:numel(Sc)
    s = Sc{i};
    K = mw_skin(G, s);
    Ub = (s.Rphi' * (K.upper - s.P)')' + S0.P;            % skin moved into link 4's neutral frame
    Lb = (s.Rphi' * (K.lower - s.P)')' + S0.P;
    yu = local_cross(Ub, x, yRefUp);  yl = local_cross(Lb, x, yRefLo);
    bad = bad | isnan(yu) | isnan(yl);
    envUp = min(envUp, yu - extra);  envLo = max(envLo, yl + extra);
end
need = zeros(size(x));
T.pullIn = zeros(1, nb);
for k = 1:nb
    in = x >= xs(k) - 1e-9;
    yc = a(k,2) + (x - a(k,1)) * (b(k,2) - a(k,2)) / (b(k,1) - a(k,1));
    need(in) = need(in) + 2 * hv(k);
    if side(k) > 0, over = yc(in) + hv(k) - envUp(in); else, over = envLo(in) - (yc(in) - hv(k)); end
    T.pullIn(k) = max([0, over]);
end
depth = envUp - envLo;
r = depth ./ max(need, eps);  r(need == 0) = inf;
r(bad) = 0;                                                 % skin not found at a station: fail safe
[T.ratio, j] = min(r);
T.depth = depth(j);  T.need = need(j);  T.xWorst = x(j);
T.names = names;  T.width = w;  T.x = x;  T.envUp = envUp;  T.envLo = envLo;
% outline: the convex hull of the bar strips in the zone, each cut to the envelope (the gusset fills between them)
Q = zeros(0, 2);
for k = 1:nb
    in = x >= xs(k) - 1e-9;
    yc = a(k,2) + (x(in) - a(k,1)) * (b(k,2) - a(k,2)) / (b(k,1) - a(k,1));
    Q = [Q; x(in)', min(max(yc' + hv(k), envLo(in)'), envUp(in)'); x(in)', min(max(yc' - hv(k), envLo(in)'), envUp(in)')]; %#ok<AGROW>
end
try
    h = convhull(Q(:,1), Q(:,2));  P = Q(h(1:end-1), :);
catch                                                       % all points on one line (bars squeezed flat by
    P = Q;                                                  % the envelope): outline only, the ratio above stands
end
P(:,2) = min(max(P(:,2), interp1(x, envLo, P(:,1))), interp1(x, envUp, P(:,1)));
T.poly = P;
end

function y = local_cross(P, x, yRef)
% y where the polyline P crosses each vertical line x (the crossing nearest yRef). NaN if none.
y = nan(size(x));
x1 = P(1:end-1, 1);  x2 = P(2:end, 1);  y1 = P(1:end-1, 2);  y2 = P(2:end, 2);
for i = 1:numel(x)
    k = find((x1 - x(i)) .* (x2 - x(i)) <= 0 & x1 ~= x2);
    if isempty(k), continue; end
    yy = y1(k) + (x(i) - x1(k)) .* (y2(k) - y1(k)) ./ (x2(k) - x1(k));
    [~, m] = min(abs(yy - yRef));
    y(i) = yy(m);
end
end
