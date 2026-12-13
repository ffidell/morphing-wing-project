function Rb = mw_rubber(G, p)
% MW_RUBBER  Hidden-rubber skin (p.skin.type = 'rubber_slot', 30 Nov 2026), worked out once per design over the
% flap range.
%   Both skins: carbon (IM7/8552 +-45), fixed to the tail (upper at E, lower at T). Their front ends slide in and
%     out of slots in the fixed structure at 70 % chord (U0 upper, L0 lower). Each slot runs forward just inside
%     the fixed skin and follows its curve (a straight slot along the tangent would leave the airfoil on the
%     convex upper surface). The slots are lined with a low-friction liner; there are no rollers.
%   Inside the wing a rubber strap pulls each strip back into its slot, from an anchor further forward on the
%     fixed structure, so the strips stay taut while their free length changes. The rubber never touches the air.
%   Rubber length: sized per design and per strip, so its strain runs from p.skin.rubber.prestretch (strip slid
%     furthest in) to p.skin.rubber.strain_max (strip pulled furthest out):
%       L_rubber = (largest - smallest free length) / (strain_max - prestretch).
%   Space: strip kept inside the slot (pull-out + margin) + stretched rubber + anchor must fit between the slot
%     mouth and the anchor limit p.skin.rubber.anchor_frac (fraction of chord). Rule in mw_evaluate.
%   Friction in each slot (mw_aero): coefficient p.skin.rubber.mu x normal force, normal force = bending pinch at
%     the mouth (2 x mouth moment / guide length) + the strip's air-load share at its front end (taken equal to
%     its share at the tail end). It acts against the sliding.
%   Both strips are moulded in the cruise (0 deg) shape, the part inside the slot to the slot's curve (the fixed
%     skin's); bending energy as in mw_roller, with both strips tracked through their slots.
% Columns: 1 = upper strip, 2 = lower strip. Forces in N for ONE mechanism, energy in N.mm, lengths in mm.
%   Lf            free length (slot mouth -> tail point)       inside    strip length inside the slot
%   dLdd          d(free length)/d(delta) [mm/deg]: + = strip being pulled out as the flap goes down
%   Lr            unstretched rubber length                    strain, T_RT   rubber strain and tension (room temp.)
%   need, room    slot length the strip + rubber + anchor needs, and the length available to the anchor limit
%                 (both measured along the fixed skin from the slot mouth)
%   M_mouth       bending moment in the strip at the slot mouth [N.mm]
%   U, dUdd, dUdx bending energy, its derivative per rad of flap and per mm of screw
%   dk, dk_max_per_m   largest curvature change from the moulded shape [1/m] (operating range)
%   pocket        {upper, lower} slot + rubber pocket outlines in wing coordinates (kept clear by mw_fit)
rp = p.skin.rubber;
b  = p.station.span_per_mech_m * 1000;
dS = p.sweep.delta_min_deg : rp.step_deg : p.sweep.delta_max_deg;
d  = [dS(1) - rp.step_deg, dS, dS(end) + rp.step_deg];     % one extra step each side for the derivatives
for j = [1, numel(d)]
    S = mw_pose(G, d(j));
    if ~S.ok, d(j) = d(j) + sign(dS(1) + dS(end) - 2*d(j)) * (rp.step_deg - 1e-4); end
end
n = numel(d);  in = 2:n-1;  i0 = find(abs(d) < 1e-9);
Rb.ok = false;  Rb.d = d;
Lf = nan(n, 2);  xA = nan(n, 1);  F = cell(n, 2);
fix = {G.fixUp, G.fixLo};
for i = 1:n
    S = mw_pose(G, d(i));
    if ~S.ok, return; end
    R = S.Rphi;
    tU = S.P + (R*(G.E0 - G.P0)')';   tL = S.P + (R*(G.T0 - G.P0)')';
    [F{i,1}.s, F{i,1}.k] = local_hermite(G.U0, tU, G.tanU0, (R*G.tanUe')');
    [F{i,2}.s, F{i,2}.k] = local_hermite(G.L0, tL, G.tanL0, (R*G.tanLe')');
    Lf(i,:) = [F{i,1}.s(end), F{i,2}.s(end)];  xA(i) = S.xA;
end
I = zeros(n, 2);  dk = zeros(n, 2);  Rb.M_mouth = zeros(n, 2);  Rb.inside = zeros(n, 2);
Rb.Lr = zeros(1, 2);  Rb.strain = zeros(n, 2);  Rb.T_RT = zeros(n, 2);  Rb.need = zeros(1, 2);  Rb.room = zeros(1, 2);
Rb.pre = zeros(1, 2);  Rb.pocket = cell(1, 2);  Rb.slot = cell(1, 2);
for j = 1:2
    SL = local_slot(fix{j}, j);                            % slot path: the fixed skin, from the mouth forward
    Rb.slot{j} = SL;
    % material coordinate s measured from the tail end; the slot starts at the free length
    Rb.pre(j) = max(Lf(in,j)) - Lf(i0,j) + rp.margin_mm;    % strip inside the slot at 0 deg
    Ls = Lf(i0,j) + Rb.pre(j);
    s = linspace(0, Ls, 2000)';  ds = s(2) - s(1);
    km = local_kfree(s, F{i0,j}, Lf(i0,j), SL);
    for i = 1:n
        dK = local_kfree(s, F{i,j}, Lf(i,j), SL) - km;
        I(i,j) = sum(dK.^2) * ds;  dk(i,j) = max(abs(dK));
        kmm = interp1(s, km, min(Lf(i,j), Ls));
        Rb.M_mouth(i,j) = rp.D11_Nmm * b * abs(F{i,j}.k(1) - kmm);
    end
    Rb.inside(:,j) = Rb.pre(j) + Lf(i0,j) - Lf(:,j);
    lo = min(Lf(in,j));  hi = max(Lf(in,j));
    Rb.Lr(j) = max(hi - lo, 1e-6) / (rp.strain_max - rp.prestretch);
    Rb.strain(:,j) = rp.prestretch + (Lf(:,j) - lo) / Rb.Lr(j);
    Rb.T_RT(:,j) = rp.E_MPa * rp.t_mm * b * Rb.strain(:,j);
    Rb.need(j) = max(Rb.inside(in,j)) + Rb.Lr(j) * (1 + rp.strain_max) + rp.anchor_mm;
    Rb.room(j) = interp1(SL.x, SL.d, rp.anchor_frac * G.c);   % along the skin, mouth to the anchor limit
    on = SL.d <= min(Rb.need(j), SL.d(end));                  % pocket: along the skin, pocket_h_mm deep inward
    Rb.pocket{j} = [SL.P(on,:); flipud(SL.P(on,:) + rp.pocket_h_mm * SL.nin(on,:))];
end
Rb.U = 0.5 * rp.D11_Nmm * b * sum(I, 2);
Rb.dUdd = zeros(n,1);  Rb.dUdx = zeros(n,1);  dr = d(:) * pi/180;
for i = 2:n-1
    Rb.dUdd(i) = (Rb.U(i+1) - Rb.U(i-1)) / (dr(i+1) - dr(i-1));   % N.mm per rad of flap
    Rb.dUdx(i) = (Rb.U(i+1) - Rb.U(i-1)) / (xA(i+1) - xA(i-1));   % N: screw force equivalent
end
Rb.dUdd([1 n]) = Rb.dUdd([2 n-1]);  Rb.dUdx([1 n]) = Rb.dUdx([2 n-1]);
Rb.dLdd = zeros(n, 2);
for j = 1:2, Rb.dLdd(:,j) = gradient(Lf(:,j), d(:)); end
Rb.Lf = Lf;  Rb.xA = xA;
Rb.travel = max(Lf(in,:)) - min(Lf(in,:));                   % free-length range of each strip [mm]
Rb.pull_out = max(Lf(in,:)) - Lf(i0,:);  Rb.slide_in = Lf(i0,:) - min(Lf(in,:));
Rb.dk = 1000 * max(dk(in,:));  Rb.dk_max_per_m = max(Rb.dk);
Rb.peak_strain = max(max(Rb.strain(in,:)));
Rb.ok = true;
end

function k = local_kfree(s, F, Lf, SL)
% curvature at distance s from the tail end: free span (F runs mouth -> tail) for s <= Lf, the slot's curve beyond
k = zeros(size(s));  on = s <= Lf;
k(on) = interp1(flipud(Lf - F.s), flipud(F.k), s(on));
k(~on) = interp1(SL.d, SL.k, min(s(~on) - Lf, SL.d(end)));
end

function SL = local_slot(P, j)
% Slot path along a fixed skin (P from the leading edge to the 70 % mouth, x increasing): distance d forward of
% the mouth, curvature k (signed for travel toward the tail, as the free strip), points and inward normals.
x = P(:,1);  y = P(:,2);
pp = spline(x, y);  d1 = fnder_local(pp, 1);  d2 = fnder_local(pp, 2);
yp = ppval(d1, x);  ypp = ppval(d2, x);
kx = ypp ./ (1 + yp.^2).^1.5;
seg = sqrt(diff(x).^2 + diff(y).^2);
dist = flipud(cumsum([0; flipud(seg)]));                   % 0 at the mouth, growing toward the leading edge
tg = [ones(size(x)), yp] ./ sqrt(1 + yp.^2);              % unit tangent toward the tail
if j == 1, nin = [tg(:,2), -tg(:,1)]; else, nin = [-tg(:,2), tg(:,1)]; end   % inward: down (upper), up (lower)
o = numel(x):-1:1;                                         % order from the mouth forward
SL = struct('d', dist(o), 'k', kx(o), 'x', x(o), 'P', [x(o), y(o)], 'nin', nin(o,:));
end

function dpp = fnder_local(pp, m)
% derivative of a piecewise polynomial (no Curve Fitting Toolbox needed)
[br, co, ~, k, dd] = unmkpp(pp);
for r = 1:m
    co = co(:, 1:end-1) .* (k-1:-1:1);  k = k - 1;
end
dpp = mkpp(br, co, dd);
end

function [s, k] = local_hermite(p0, p1, t0, t1)
L = norm(p1 - p0);  m0 = t0*L;  m1 = t1*L;  t = linspace(0, 1, 800)';
P  = (2*t.^3-3*t.^2+1)*p0 + (t.^3-2*t.^2+t)*m0 + (-2*t.^3+3*t.^2)*p1 + (t.^3-t.^2)*m1;
d1 = (6*t.^2-6*t)*p0 + (3*t.^2-4*t+1)*m0 + (-6*t.^2+6*t)*p1 + (3*t.^2-2*t)*m1;
d2 = (12*t-6)*p0 + (6*t-4)*m0 + (-12*t+6)*p1 + (6*t-2)*m1;
k = (d1(:,1).*d2(:,2) - d1(:,2).*d2(:,1)) ./ (sum(d1.^2,2).^1.5);
s = [0; cumsum(sqrt(sum(diff(P).^2, 2)))];
end
